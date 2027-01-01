// Kerf: whether a point is on a face no shell holds (not a port of an OCCT file; decision 3336).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Engine.Extrema;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.TwoD;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>
/// Whether a point is on a face that no shell holds (a face alone, or a compound's loose faces), within a tolerance, its
/// boundary included: the distance from the point to the face is at most the tolerance (decision 3336).
/// </summary>
/// <remarks>
/// <para>
/// <c>BRepClass3d_SolidClassifier</c> walks its ray only over the faces of the shape's shells (its explorer looks for SHELLs),
/// so a loose face is never walked: it called such a point ON only within an edge's or a vertex's own tolerance, or where the
/// point's projection on the surface was within 1e-12 of it (<c>OtherSegment</c>'s <c>1.e-24</c>), whatever tolerance was
/// asked. Kerf's <c>IsOnFace</c>, <c>ClassifyPoint</c> and Kerf.Modeling's <c>Face.IsInside</c> (build123d's
/// <c>Face.is_inside</c>, which has the same fault) gave it for loose faces: a point 1e-9 off a face was off it.
/// </para>
/// <para>
/// Here, in order: a point outside the face's box widened by the tolerance is off (only for the surfaces whose boxes hold
/// their faces). The point's projections on the surface over the face's parameter range (as <c>BRepExtrema_ExtPF</c> makes
/// them) are found, and each within the tolerance is a point of the face, or not. On a face that is the whole of its
/// parameters' box (a box's side, a cylinder, a sphere, a loft: every edge's curve on it runs along a side of the box), a
/// foot in the closed box is, exactly, a parameter a period off brought back first. On another face it is classified in
/// the face's parameters (<c>IntTools_FClass2d</c>) with the tolerance, which the classifier carries into the parameters by
/// the surface's resolution (in the parameter out of the face's range, the least of the two where both or neither are):
/// IN is on; ON, the band the tolerance makes about the boundary, is classified again with the face's own tolerance, as
/// <c>BRepExtrema_ExtPF</c> classifies, and IN then is on. A foot on a seam, or on a degenerate edge's iso line (a sphere's
/// pole, a cone's apex), is first moved twice the tolerance in that parameter into the face, as no boundary is there in 3D:
/// the surface goes on across a seam, and a pole is a point of the face. With no foot in the face, the face's nearest point
/// is on its boundary: a point within reach of a vertex or an edge (the larger of its own tolerance and the one asked, so a
/// point within an edge's own tolerance is on, as the classifier has it) is on. With neither, a surface whose extrema are
/// closed form leaves the point off, unless a foot stayed on the boundary with the face's own tolerance: that, and a surface
/// whose extrema were sampled, is searched by branch and bound over the whole face (<see cref="FaceNearest"/>), so neither a
/// basin the sampling stepped over nor a foot the classifier couldn't place is missed (its intersections take the larger of
/// the two resolutions of a vertex's tolerance, a band 1e-2 across a cylinder of radius 1e5). Where the projection couldn't
/// be made (a point on a cylinder's axis, a sphere's centre) or the search couldn't be finished, the distance from the point
/// to the face decides (<c>BRepExtrema_DistShapeShape</c>), never a guess.
/// </para>
/// <para>
/// What each face needs whatever the point (its surface, the extrema initialised on its range, its box, its edges' curves)
/// is made once and kept with a frozen <c>TShape</c>, as <see cref="KeptClassifiers"/> keeps a classifier: lent to one
/// caller at a time under a lock, up to four placements, orientations and callers at once, and never kept where a fit past
/// its tolerance was recorded in its making (decision 3020) or inside a working overlay.
/// </para>
/// </remarks>
internal static class LooseFaces
{
    private static readonly ConditionalWeakTable<TShape, Slots> Kept = new();

    private const int PerShape = 4;

    /// <summary>The fewest edges (or vertices) for which those near a point are found in a tree of their boxes rather
    /// than all visited (decision 3340). A hook for tests only: read when a probe is made, not safe to change while
    /// another thread makes one (the tests that change it are in one collection, not run in parallel).</summary>
    internal static int IndexFrom = 16;

    private static bool Finite(in Point3D p) => double.IsFinite(p.X) && double.IsFinite(p.Y) && double.IsFinite(p.Z);

    /// <summary>The faces of <paramref name="shape"/> that no shell holds; null where none (at once for a solid or a shell).</summary>
    internal static List<Face>? Of(in Shape shape)
    {
        if (shape.IsDefault || shape.Type is ShapeKind.Solid or ShapeKind.Shell or ShapeKind.CompositeSolid)
        {
            return null;
        }

        List<Face>? loose = null;
        for (var faces = new Explorer(shape, ShapeKind.Face, ShapeKind.Shell); faces.More(); faces.Next())
        {
            (loose ??= []).Add(ShapeCasts.Face(faces.Current()));
        }

        return loose;
    }

    /// <summary>Whether <paramref name="shape"/> has a shell, so that its classifier has faces to walk.</summary>
    internal static bool HasShells(in Shape shape) => !shape.IsDefault && new Explorer(shape, ShapeKind.Shell).More();

    /// <summary>Whether the point is on one of the faces within the tolerance; null where none says so and one couldn't be decided.</summary>
    internal static bool? IsOnAny(List<Face> faces, in Point3D point, double tolerance)
    {
        bool undecided = false;
        foreach (Face face in faces)
        {
            switch (IsOn(face, point, tolerance))
            {
                case true:
                    return true;
                case null:
                    undecided = true;
                    break;
            }
        }

        return undecided ? null : false;
    }

    /// <summary>
    /// Whether the point is on the face, its boundary included, within the tolerance (or within an edge's or a vertex's own
    /// tolerance of it); null where that couldn't be decided. An infinite tolerance holds every point at a finite distance;
    /// a negative one is taken as none.
    /// </summary>
    /// <exception cref="ArgumentException">The tolerance is NaN.</exception>
    internal static bool? IsOn(in Face face, in Point3D point, double tolerance) => IsOn(face, point, tolerance, out _);

    /// <summary>
    /// <see cref="IsOn(in Face, in Point3D, double)"/>, giving the work it took (decision 3340): the edges, vertices and
    /// polygon points it tested and the nodes of their trees it passed through, one each; a step that reads the whole face (the
    /// 2D classifier's fallback over its edges, the search, the distance) counts every edge and vertex. The same whether
    /// or not what the face needs was kept from an earlier call.
    /// </summary>
    internal static bool? IsOn(in Face face, in Point3D point, double tolerance, out long work)
    {
        work = 0;
        if (double.IsNaN(tolerance))
        {
            // The caller's: IsOnFace, ClassifyPoint and the layer's Face.IsInside pass their tolerance straight down (review 2)
            throw new KernelArgumentException("The tolerance must be a number, not NaN.", nameof(tolerance));
        }

        if (double.IsPositiveInfinity(tolerance))
        {
            return double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z);
        }

        double tol = tolerance > 0 ? tolerance : 0;
        Probe probe = Rent(face, out Slots? slots, out bool keep);
        bool? on;
        try
        {
            on = probe.IsOn(point, tol, out work);
        }
        catch
        {
            // Part used: not put back
            keep = false;
            throw;
        }
        finally
        {
            if (keep)
            {
                slots?.Return(face, probe);
            }
        }

        return on;
    }

    // What faces that aren't frozen need, kept for as long as a caller on this thread says they won't change
    [ThreadStatic]
    private static Dictionary<TShape, Slots>? t_held;

    /// <summary>
    /// Until disposed, on this thread, what a face that isn't frozen needs is kept from one call of <see cref="IsOn(in Face, in Point3D, double)"/>
    /// to the next, as a frozen face's always is: for a caller that asks many points of the faces of a shape just made and changes
    /// none of them meanwhile (the answers are the same; only the work of reading each face again is saved). Nested, the outermost holds.
    /// </summary>
    internal static IDisposable? Holding()
    {
        if (t_held is not null)
        {
            return null;
        }
        t_held = new Dictionary<TShape, Slots>(ReferenceEqualityComparer.Instance);
        return new Held();
    }

    private sealed class Held : IDisposable
    {
        public void Dispose() => t_held = null;
    }

    private static Probe Rent(in Face face, out Slots? slots, out bool keep)
    {
        slots = null;
        if (face.TShape() is { } tShape && WorkingOverlay.Current is null && (tShape.IsFrozen || t_held is not null))
        {
            if (tShape.IsFrozen)
            {
                slots = Kept.GetValue(tShape, static _ => new Slots());
            }
            else if (!t_held!.TryGetValue(tShape, out slots))
            {
                t_held.Add(tShape, slots = new Slots());
            }
            if (slots.Take(face) is { } kept)
            {
                keep = true;
                return kept;
            }
        }

        if (!InexactFits.IsWatched)
        {
            keep = true;
            return new Probe(face);
        }

        using InexactFits.Scope fits = InexactFits.Watch();
        var made = new Probe(face);
        keep = fits.Recorded.Count == 0;
        return made;
    }

    // An edge of the face as the face (turned forward) holds it: a seam is two, one each way, each with its own curve on the
    // face. Its curve, range and tolerance; its box (no wider for the tolerance); its period where it is a closed periodic
    // curve; its curve on the face (null where none, or not of the edge's parameter) and whether the face holds it reversed
    private sealed record Bound(Edge Edge, Curve3D Curve, double First, double Last, double Tolerance, double X0, double Y0, double Z0,
        double X1, double Y1, double Z1, double Size, double Period, Curve2D? OnFace, bool Reversed)
    {
        // An INTERNAL edge: the face on both sides of it, as a seam's (no boundary in 3D but its own tolerance)
        public bool Internal { get; init; }

        // Its place in the probe's bounds
        public int Index { get; init; }

        // By the arithmetic of the tree of the bounds' boxes, so the tree finds exactly the bounds this sets aside
        public double BoxDistance(in Point3D p) => BoxIndex.Distance(X0, Y0, Z0, X1, Y1, Z1, p);

        // The nearest point of the curve over the edge's range: an end, or a projection inside the range (clamped to it, a
        // projection a little past an end being no point of the edge). A closed curve is projected over a second range half
        // a period on as well, so that a foot by its seam vertex, which the projection over the range alone can miss, isn't.
        // An end that wins is then refined by Newton's method on the curve, held to the range: the projection drops an extremum
        // within its own parameter tolerance of the range's end (a stadium's arc 4.75e-8 radians past the line it meets
        // tangentially gave only the vertex, 1.07e-7 away, for 5e-8)
        public (double T, double Distance, bool AtEnd) Nearest(in Point3D p)
        {
            double t = First, d = Curve.Value(First).DistanceTo(p);
            double dl = Curve.Value(Last).DistanceTo(p);
            if (dl < d)
            {
                (t, d) = (Last, dl);
            }
            Project(p, ref _over, First, Last, 0, ref t, ref d);
            if (Period > 0)
            {
                Project(p, ref _shifted, First + (0.5 * Period), Last + (0.5 * Period), Period, ref t, ref d);
            }
            if (t == First || t == Last)
            {
                Refine(p, ref t, ref d);
            }
            return (t, d, t == First || t == Last);
        }

        // The projectors, kept with the face's probe (lent to one caller at a time)
        private ProjectPointOnCurve? _over, _shifted;

        private void Project(in Point3D p, ref ProjectPointOnCurve? projector, double from, double to, double back, ref double t, ref double d)
        {
            if (projector is null)
            {
                projector = new ProjectPointOnCurve();
                projector.Init(Curve, from, to);
            }

            projector.Perform(p);
            if (projector.NbPoints() == 0)
            {
                return;
            }

            double at = projector.LowerDistanceParameter();
            if (back > 0 && at > Last)
            {
                at -= back;
            }
            at = Math.Clamp(at, First, Last);
            double da = Curve.Value(at).DistanceTo(p);
            if (da < d)
            {
                (t, d) = (at, da);
            }
        }

        // Newton's method on the squared distance's derivative from t, each step held to the range; kept only where nearer
        private void Refine(in Point3D p, ref double t, ref double d)
        {
            double at = t;
            for (int i = 0; i < 20; i++)
            {
                Curve3D.ResD2 r = Curve.EvalD2(at);
                var w = new Vector3D(p, r.Point);
                double slope = w.Dot(r.D1), bend = w.Dot(r.D2) + r.D1.Dot(r.D1);
                if (!(bend > 0))
                {
                    break;
                }

                double next = Math.Clamp(at - (slope / bend), First, Last);
                if (Math.Abs(next - at) <= 4e-16 * (1 + Math.Abs(at)))
                {
                    break;
                }

                at = next;
                double da = Curve.Value(at).DistanceTo(p);
                if (da < d)
                {
                    (t, d) = (at, da);
                }
            }
        }
    }

    // What one face needs for any point, and the test of a point
    private sealed class Probe
    {
        private readonly Face _face;
        private readonly Face _forward;
        private readonly FaceSurfaceAdaptor? _surface;
        private readonly ExtPS? _extrema;
        private readonly bool _exact;
        private readonly double _u1, _u2, _v1, _v2, _uPeriod, _vPeriod;
        // The span the surface closes on in each parameter: its period, or where it is closed but not periodic (a loft of
        // closed sections) its whole range; 0 where open. A seam's two sides are a span apart
        private readonly double _uWrap, _vWrap;
        // Whether the face goes all the way round in u or v (its sides there are a seam), and the parameters of its
        // degenerate edges' iso lines (a sphere's poles, a cone's apex): no boundary in 3D, which a foot is moved off
        private readonly bool _uClosed, _vClosed;
        // Whether the face is the whole of its parameters' box (FaceNearest's test): then a foot in the box is in the face
        private readonly bool _natural;
        // A cone's apex where the face reaches it (one of its vertices there), else null
        private readonly Point3D? _apex;
        private readonly double[] _isoU = [], _isoV = [];
        private readonly bool _boxHolds;
        private readonly double _x0, _y0, _z0, _x1, _y1, _z1, _size;
        private readonly (Point3D Point, double Tolerance)[] _vertices;
        private readonly Bound[] _bounds;
        // Each bound's other way where it is a seam (else -1), and the nearest point of each bound to the last foot asked
        // (its distance NaN where its box set it aside)
        private readonly int[] _partner;
        private readonly double[] _nearT, _nearD;
        private readonly bool[] _nearEnd;
        // The bounds NearestBound projected for the last foot (every other's distance is NaN)
        private readonly List<int> _projected = [];
        // Of a face of many edges or vertices (decision 3340): trees of the bounds' boxes and of the vertices' points (null
        // where few: each is visited); the largest tolerance of an edge and of a vertex, and the most an edge's own reach
        // in NearBoundary (its tolerance and its size's share) adds; and lists for the trees' finds. A tree finds exactly
        // the items within a distance, a superset of those a visit of all keeps, which are then visited in their order
        private readonly BoxIndex? _boundTree, _vertexTree;
        private readonly double _largestEdgeTolerance, _largestVertexTolerance, _boundPad;
        private readonly List<int> _found = [], _nearVertices = [], _nearBounds = [];
        // The work of the call at hand: the edges, vertices and polygon points tested and the tree nodes passed
        private long _work;
        // The face's degenerate edges (a pole's, an apex's): their vertex, its tolerance, and their curve on the face as the
        // forward face holds it
        private readonly (Point3D Point, double Tolerance, Curve2D Curve, double First, double Last, bool Reversed)[] _degenerate;
        // The face's 2D classifier, made for the last tolerance asked, and that tolerance carried into each parameter. The
        // classifier is given the tolerance itself, in 3D, as IntTools_Context gives it the face's: it carries it into the
        // parameters for the point (the least of the two resolutions where the point is in both ranges or neither, the one of
        // the parameter out of its range otherwise), so carrying it first would carry it twice, too loose where a parameter
        // moves faster than the length (a cylinder of radius 1e-2: 100 times)
        // Made once (decision 3340): its polygons are the same whatever the tolerance, which it is given with each point
        private FaceClassifier2D? _classifier;
        private double _uTol = -1, _vTol = -1, _tolFor = -1;
        // The face's own tolerance carried into each parameter (NaN until asked)
        private double _ownUTol = double.NaN, _ownVTol;
        // How far in each parameter the classifier's answer can be wrong about the boundary (decision 3338): its polygons'
        // sag between the points it samples each curve on the face at, and its intersections' band; negative until known
        private double _bandU = -1, _bandV = -1;

        public Probe(in Face face)
        {
            _face = face;
            _forward = face;
            _forward.Orient(Orientation.Forward);
            var vertices = new List<(Point3D, double)>();
            for (var exp = new Explorer(face, ShapeKind.Vertex); exp.More(); exp.Next())
            {
                Vertex vertex = ShapeCasts.Vertex(exp.Current());
                vertices.Add((Tool.Pnt(vertex), Tool.Tolerance(vertex)));
            }
            _vertices = [.. vertices];

            bool onSurface = Tool.Surface(face, out _) is not null;
            var bounds = new List<Bound>();
            var degenerate = new List<(Point3D, double, Curve2D, double, double, bool)>();
            for (var exp = new Explorer(_forward, ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                if (Tool.Degenerated(edge))
                {
                    if (onSurface && Tool.CurveOnSurface(edge, _forward, out double from, out double to) is { } line
                        && Exploration.FirstVertex(edge) is { IsDefault: false } pole)
                    {
                        degenerate.Add((Tool.Pnt(pole), Tool.Tolerance(pole), line, from, to, edge.Orientation == Orientation.Reversed));
                    }

                    continue;
                }

                if (edge.Orientation == Orientation.External || Tool.Curve(edge, out double first, out double last) is not { } curve)
                {
                    // An EXTERNAL edge isn't the face's: no boundary of it
                    continue;
                }

                var edgeBox = new Box();
                global::Kerf.Engine.Measurement.Bounds.Add(edge, ref edgeBox, false);
                double x0 = double.NegativeInfinity, y0 = double.NegativeInfinity, z0 = double.NegativeInfinity;
                double x1 = double.PositiveInfinity, y1 = double.PositiveInfinity, z1 = double.PositiveInfinity, size = 0;
                if (!edgeBox.IsVoid && !edgeBox.IsOpen)
                {
                    edgeBox.Get(out x0, out y0, out z0, out x1, out y1, out z1);
                    size = Math.Sqrt(((x1 - x0) * (x1 - x0)) + ((y1 - y0) * (y1 - y0)) + ((z1 - z0) * (z1 - z0)));
                }
                double period = curve.IsPeriodic && Math.Abs(last - first - curve.Period) <= 1e-9 * curve.Period ? curve.Period : 0;
                Curve2D? pcurve = null;
                if (onSurface && Tool.CurveOnSurface(edge, _forward, out double first2d, out double last2d) is { } c2d
                    && Math.Abs(first - first2d) <= 1e-9 * (1 + Math.Abs(first)) && Math.Abs(last - last2d) <= 1e-9 * (1 + Math.Abs(last)))
                {
                    pcurve = c2d;
                }
                bounds.Add(new Bound(edge, curve, first, last, Tool.Tolerance(edge), x0, y0, z0, x1, y1, z1, size, period, pcurve,
                    edge.Orientation == Orientation.Reversed) { Internal = edge.Orientation == Orientation.Internal, Index = bounds.Count });
            }
            _bounds = [.. bounds];
            _degenerate = [.. degenerate];
            // Each bound's other way: the last other bound of the same edge, found by a set (a search of all for each is
            // quadratic in the edges: seconds at 40,000)
            _partner = new int[_bounds.Length];
            var ways = new Dictionary<Shape, List<int>>(ShapeHasher.Instance);
            for (int i = 0; i < _bounds.Length; i++)
            {
                _partner[i] = -1;
                if (!ways.TryGetValue(_bounds[i].Edge, out List<int>? same))
                {
                    ways[_bounds[i].Edge] = same = [];
                }
                same.Add(i);
            }
            foreach (List<int> same in ways.Values)
            {
                foreach (int i in same)
                {
                    int last = same[^1] != i ? same[^1] : same.Count > 1 ? same[^2] : -1;
                    _partner[i] = last;
                }
            }
            _nearT = new double[_bounds.Length];
            _nearD = new double[_bounds.Length];
            Array.Fill(_nearD, double.NaN);
            _nearEnd = new bool[_bounds.Length];
            foreach (Bound bound in _bounds)
            {
                _largestEdgeTolerance = Math.Max(_largestEdgeTolerance, bound.Tolerance);
                _boundPad = Math.Max(_boundPad, bound.Tolerance + (1e-9 * bound.Size));
            }
            foreach (var (_, tolerance) in _vertices)
            {
                _largestVertexTolerance = Math.Max(_largestVertexTolerance, tolerance);
            }
            if (_bounds.Length >= IndexFrom && double.IsFinite(_boundPad))
            {
                double[] lo = new double[3 * _bounds.Length], hi = new double[3 * _bounds.Length];
                bool numbers = true;
                for (int i = 0; i < _bounds.Length; i++)
                {
                    Bound b = _bounds[i];
                    (lo[3 * i], lo[(3 * i) + 1], lo[(3 * i) + 2]) = (b.X0, b.Y0, b.Z0);
                    (hi[3 * i], hi[(3 * i) + 1], hi[(3 * i) + 2]) = (b.X1, b.Y1, b.Z1);
                    numbers &= !double.IsNaN(b.X0 + b.Y0 + b.Z0 + b.X1 + b.Y1 + b.Z1);
                }
                _boundTree = numbers ? new BoxIndex(3, _bounds.Length, lo, hi) : null;
            }
            if (_vertices.Length >= IndexFrom && double.IsFinite(_largestVertexTolerance))
            {
                double[] at = new double[3 * _vertices.Length];
                bool numbers = true;
                for (int i = 0; i < _vertices.Length; i++)
                {
                    Point3D v = _vertices[i].Point;
                    (at[3 * i], at[(3 * i) + 1], at[(3 * i) + 2]) = (v.X, v.Y, v.Z);
                    numbers &= Finite(v);
                }
                _vertexTree = numbers ? new BoxIndex(3, _vertices.Length, at, at) : null;
            }

            if (!onSurface)
            {
                // A face of triangles: the distance alone
                return;
            }

            _surface = new FaceSurfaceAdaptor(face, false);
            SurfaceKind kind = _surface.GetType();
            if (kind is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.BSplineSurface
                or SurfaceKind.BezierSurface)
            {
                // A torus's box can be short of the face (CurveSurfaceIntersector.FaceBox); these hold theirs
                var box = new Box();
                global::Kerf.Engine.Measurement.Bounds.Add(face, ref box, false);
                if (!box.IsVoid && !box.IsOpen)
                {
                    box.Get(out _x0, out _y0, out _z0, out _x1, out _y1, out _z1);
                    _size = Math.Sqrt(((_x1 - _x0) * (_x1 - _x0)) + ((_y1 - _y0) * (_y1 - _y0)) + ((_z1 - _z0) * (_z1 - _z0)));
                    _boxHolds = double.IsFinite(_size);
                }
            }

            if (kind == SurfaceKind.OtherSurface)
            {
                return;
            }

            BrepTools.UVBounds(face, out _u1, out _u2, out _v1, out _v2);
            _uPeriod = _surface.IsUPeriodic ? _surface.UPeriod() : 0;
            _vPeriod = _surface.IsVPeriodic ? _surface.VPeriod() : 0;
            _uWrap = _uPeriod > 0 ? _uPeriod : _surface.IsUClosed ? Span(_surface.FirstUParameter(), _surface.LastUParameter()) : 0;
            _vWrap = _vPeriod > 0 ? _vPeriod : _surface.IsVClosed ? Span(_surface.FirstVParameter(), _surface.LastVParameter()) : 0;
            _uClosed = _uWrap > 0 && Math.Abs(_u2 - _u1 - _uWrap) <= 1e-9 * _uWrap;
            _vClosed = _vWrap > 0 && Math.Abs(_v2 - _v1 - _vWrap) <= 1e-9 * _vWrap;
            var isoU = new List<double>();
            var isoV = new List<double>();
            for (var exp = new Explorer(face, ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                if (Tool.Degenerated(edge) && Tool.CurveOnSurface(edge, face, out double first, out double last) is { } pcurve
                    && double.IsFinite(first) && double.IsFinite(last))
                {
                    Point2D a = pcurve.Value(first), b = pcurve.Value(last);
                    if (Math.Abs(a.Y - b.Y) <= Precision.PConfusion())
                    {
                        isoV.Add(a.Y);
                    }
                    else if (Math.Abs(a.X - b.X) <= Precision.PConfusion())
                    {
                        isoU.Add(a.X);
                    }
                }
            }
            _isoU = [.. isoU];
            _isoV = [.. isoV];
            _natural = IsNatural(face, _u1, _u2, _v1, _v2);
            if (kind == SurfaceKind.Cone)
            {
                Point3D apex = _surface.Cone().Apex;
                foreach (var (point, own) in _vertices)
                {
                    if (point.DistanceTo(apex) <= Math.Max(own, Precision.Confusion()))
                    {
                        _apex = apex;
                    }
                }
            }
            double tolSurface = Math.Min(Tool.Tolerance(face), Precision.Confusion());
            double tolU = Math.Max(_surface.UResolution(tolSurface), Precision.PConfusion());
            double tolV = Math.Max(_surface.VResolution(tolSurface), Precision.PConfusion());
            _extrema = new ExtPS();
            // Only the least distances are feet, and a sampled surface (a B-spline's) gives only the minimum refined from its
            // nearest grid point, found through a tree of the grid's cells, not the whole grid's distances each time: a foot
            // in the face settles a point on, and sampled extrema never settle one off (the search does), so a basin missed
            // costs time, not an answer
            _extrema.SetFlag(ExtFlag.ExtFlag_MIN);
            _extrema.SetAlgo(ExtAlgo.ExtAlgo_Tree);
            _extrema.Initialize(_surface, _u1, _u2, _v1, _v2, tolU, tolV);
            _exact = _extrema.IsExact;
        }

        public bool? IsOn(in Point3D p, double tol, out long work)
        {
            _work = 0;
            bool? on = Decide(p, tol);
            work = _work;
            return on;
        }

        private bool? Decide(in Point3D p, double tol)
        {
            double boxDistance = 0;
            if (_boxHolds)
            {
                double dx = Math.Max(0, Math.Max(_x0 - p.X, p.X - _x1));
                double dy = Math.Max(0, Math.Max(_y0 - p.Y, p.Y - _y1));
                double dz = Math.Max(0, Math.Max(_z0 - p.Z, p.Z - _z1));
                boxDistance = Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
                if (boxDistance > tol + Precision.Confusion() + (1e-9 * _size))
                {
                    return false;
                }
            }

            if (_extrema is null)
            {
                // Triangles, or a surface of no kind known: the distance alone, as nothing else can measure it
                if (NearBoundary(p, tol))
                {
                    return true;
                }

                _work += _bounds.Length + _vertices.Length;
                return ByDistance(_face, p, tol);
            }

            // A tolerance below a few units in the last place of the point's coordinates (1e-7 at 3e9, whose last place is
            // 4.8e-7): no distance within that of it can be told from the tolerance, so a foot within it is undecided, as is
            // off by less (the search's too); only what lies further, or an edge's or vertex's own tolerance, is told
            double magnitude = Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));
            double resolution = 4 * (Math.BitIncrement(magnitude) - magnitude);
            double unresolved = tol < resolution ? resolution : 0;

            _extrema.Perform(p);
            // How far the point whose feet are found is from the point: a foot's gap is the point's to within it
            double shift = 0;
            if (!_extrema.IsDone)
            {
                // A point the surface's extrema are infinitely many for (on a cone's or sphere's axis, a torus's core circle):
                // moved aside, off the axis or circle, so its feet are finitely many, by a millionth of the tolerance, else
                // by past the extrema's own confusion (which they take as on the axis); a foot within that of the tolerance
                // is undecided
                double scale = 1e-14 * (1 + Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z));
                foreach (double aside in new[] { Math.Max(1e-6 * tol, scale), Math.Max(4 * Precision.Confusion(), scale) })
                {
                    shift = aside;
                    _extrema.Perform(new Point3D(p.X + (0.48 * shift), p.Y + (0.6 * shift), p.Z + (0.64 * shift)));
                    if (_extrema.IsDone)
                    {
                        break;
                    }
                }

                if (!_extrema.IsDone)
                {
                    // None could be found: searched
                    return NearBoundary(p, tol) ? true : Searched(p, tol, boxDistance, unresolved);
                }
            }

            // Past the point's resolution as well as the shift
            double band = Math.Max(shift, unresolved);

            bool undecided = false;
            for (int i = 1; i <= _extrema.ExtCount; i++)
            {
                double gap = Math.Sqrt(_extrema.SquareDistance(i));
                if (!(gap <= tol + band))
                {
                    continue;
                }

                // Within the shift (or the resolution) of the tolerance: a foot in the face leaves the point undecided, not on
                bool within = gap <= tol - band;

                // A foot in the face is a point of the face within the tolerance
                _extrema.Point(i).Parameter(out double u, out double v);
                u = IntoRange(u, _u1, _u2, _uPeriod, 0);
                v = IntoRange(v, _v1, _v2, _vPeriod, 0);
                if (u < _u1 || u > _u2 || v < _v1 || v > _v2)
                {
                    // Past the face's parameters: no point of it. By a cone's apex the face reaches, a foot past the apex (on
                    // the other nappe) can stand for the near nappe's the extrema missed, rounding there, so it isn't settled
                    if (_apex is { } apex && _extrema.Point(i).Value().DistanceTo(apex) <= 2 * (tol + shift))
                    {
                        undecided = true;
                    }

                    continue;
                }

                if (_natural)
                {
                    // Exactly: the box's sides are the face's boundary, so a foot in the closed box is a point of the face
                    if (within)
                    {
                        return true;
                    }

                    undecided = true;
                    continue;
                }

                switch (InFace(u, v, _extrema.Point(i).Value(), tol))
                {
                    case Containment.In when within:
                        return true;
                    case Containment.In:
                    case Containment.Unknown:
                        undecided = true;
                        break;
                }
            }

            // No foot in the face within the tolerance: the face's nearest point to it, if within the tolerance, is on its
            // boundary
            if (NearBoundary(p, tol))
            {
                return true;
            }

            if (_exact && !undecided)
            {
                // Closed-form extrema miss none: no foot in the face within the tolerance, and no edge or vertex within reach
                return false;
            }

            // Sampled extrema can step over a basin, and a foot may be left undecided: searched
            return Searched(p, tol, boxDistance, unresolved);
        }

        // The whole face searched for a point nearer than the tolerance, no nearer than its boundary, which is further
        // (decision 2735's search), each point it meets told in or out of the face as a foot is. Where the search can't
        // finish the point is undecided: the distance (BRepExtrema) misses feet by a boundary (decision 3339), so it isn't
        // asked. Its slack, 2 % of the tolerance: proved means no point nearer than the limit less the slack, the tolerance
        // itself, so the slack changes no answer but in that band past the tolerance, and a slack much finer (1e-3) leaves
        // a ring of the surface too thin to settle within its budget about a point on the surface off the face
        private bool? Searched(in Point3D p, double tol, double boxDistance, double unresolved)
        {
            double slack = Math.Max(Math.Max(0.02 * tol, 1e-12), unresolved);
            // The search reads every edge of the face (whether the face is the whole of its parameters' box)
            _work += _bounds.Length + _vertices.Length;
            FaceNearest.Outcome search = FaceNearest.Search(_face, p, tol + slack, slack, boxDistance, (u, v) => InFace(u, v, _surface!.Value(u, v), tol));
            if (search.Nearest is { } foot && foot.Distance <= tol - unresolved)
            {
                return true;
            }

            // Off where nothing is left nearer than the tolerance: proved past the limit, or past a point found beyond the
            // tolerance by more than the slack; or every box left is further than the tolerance
            return (search.Proven && (search.Nearest is not { } beyond || beyond.Distance - slack > tol)) || search.Lower > tol + unresolved ? false : null;
        }

        // Whether a foot (its parameters in the face's range) is in the face. Near the boundary, within the classifier's band
        // of it (its polygons' sag and its intersections' band, carried into 3D at the foot), the side of the nearest edge
        // tells, exactly, or the foot is Unknown (the search then decides); further, the classifier, and where it says ON the
        // side of the nearest edge, then the classifier with the face's own tolerance; Unknown where none of them can
        private Containment InFace(double u, double v, in Point3D foot, double tol)
        {
            double margin = Margin(u, v, tol);
            (Bound? nearest, double t, double distance, bool atEnd, double blind) = NearestBound(foot, u, v, margin);
            if (blind <= margin && blind <= distance)
            {
                // Nearest is an edge whose curve on the face isn't of its parameter: no side can be read from it, and the
                // classifier isn't trusted this near
                return Containment.Unknown;
            }

            bool near = nearest is not null && distance <= margin;
            if (near)
            {
                return NearSide(nearest!, t, distance, atEnd, foot, u, v);
            }

            Containment where = Classify(u, v, tol);
            if (where != Containment.On)
            {
                return where;
            }

            // Beyond the margin: the nearest edge however far
            (nearest, t, _, atEnd, _) = NearestBound(foot, u, v, double.PositiveInfinity);
            if (nearest is not null)
            {
                Containment side = Side(nearest, t, atEnd, u, v);
                if (side != Containment.Unknown)
                {
                    return side;
                }
            }

            where = ClassifyOwn(u, v);
            return where == Containment.On ? Containment.Unknown : where;
        }

        // Within the classifier's band its In and Out aren't trusted: the side of the nearest edge, or Unknown (the search
        // then decides). A nearest point within a vertex's tolerance of the edge's end is the corner there, one point (a
        // hole's rim ending 5e-8 along a seam from the seam's own vertex), so its ends tell. Another edge as near to within
        // rounding (a rim leaving a seam tangentially, the face between them a cusp) must give the same side; a seam's other
        // way is no other edge (the nearer in the parameters is the one taken)
        private Containment NearSide(Bound nearest, double t, double distance, bool atEnd, in Point3D foot, double u, double v)
        {
            if (!atEnd && AtVertex(nearest, t) is { } end)
            {
                (t, atEnd) = (end, true);
            }

            Containment side = Side(nearest, t, atEnd, u, v);
            if (side == Containment.Unknown)
            {
                return side;
            }

            // Each edge's nearest point as NearestBound left it (an edge whose box was further than the nearest by more than
            // the window wasn't projected, and is no nearer)
            double window = (1e-9 * distance) + (1e-14 * (1 + Math.Abs(foot.X) + Math.Abs(foot.Y) + Math.Abs(foot.Z)));
            // Only those projected have a distance (every other's is NaN, which the test below passes over)
            foreach (int i in _projected)
            {
                Bound other = _bounds[i];
                double d = _nearD[i];
                if (other.Edge.IsSame(nearest.Edge) || other.OnFace is null || !(d <= distance + window))
                {
                    continue;
                }

                double to = _nearT[i];
                bool otherAtEnd = _nearEnd[i];

                if (!otherAtEnd && AtVertex(other, to) is { } otherEnd)
                {
                    (to, otherAtEnd) = (otherEnd, true);
                }

                if (Side(other, to, otherAtEnd, u, v) != side)
                {
                    return Containment.Unknown;
                }
            }

            return side;
        }

        // How near a foot must be to the boundary for the classifier's answer not to be trusted: its band in each parameter
        // carried into 3D by the surface's derivatives at the foot, twice over (a sag estimated at the middle of each step is
        // the whole sag of a quadratic, within 1.2 of a cubic's), and never less than twice the tolerance (its ON band)
        private double Margin(double u, double v, double tol)
        {
            Band();
            _surface!.D1(u, v, out _, out Vector3D du, out Vector3D dv);
            double margin = 2 * ((_bandU * du.Magnitude) + (_bandV * dv.Magnitude));
            return Math.Max(double.IsFinite(margin) ? margin : double.PositiveInfinity, 2 * tol);
        }

        // The classifier's band in each parameter: each curve on the face sampled as IntTools_FClass2d samples it (Geom2dInt's
        // sample count, four times over past two), and the most any step's chord is from the curve at its middle, in u and
        // in v; and its intersections' band, the larger of the two resolutions of the largest vertex tolerance
        // (BRepClass_Intersector's MaxTol2DCurEdge), in both
        private void Band()
        {
            if (_bandU >= 0)
            {
                return;
            }

            double sagU = 0, sagV = 0;
            foreach (Bound bound in _bounds)
            {
                if (bound.OnFace is not { } pcurve)
                {
                    continue;
                }

                int count = Geom2dCurveTool.NbSamples(new EdgeCurve2DAdaptor(bound.Edge, _forward));
                if (count <= 2)
                {
                    continue;
                }
                count *= 4;
                double step = (bound.Last - bound.First) / (count - 1);
                Point2D previous = pcurve.Value(bound.First);
                for (int k = 1; k < count; k++)
                {
                    double at = bound.First + (k * step);
                    Point2D next = pcurve.Value(k == count - 1 ? bound.Last : at);
                    Point2D middle = pcurve.Value(at - (0.5 * step));
                    sagU = Math.Max(sagU, Math.Abs(middle.X - (0.5 * (previous.X + next.X))));
                    sagV = Math.Max(sagV, Math.Abs(middle.Y - (0.5 * (previous.Y + next.Y))));
                    previous = next;
                }
            }

            double vertexTolerance = 0;
            foreach (var (_, tolerance) in _vertices)
            {
                vertexTolerance = Math.Max(vertexTolerance, tolerance);
            }
            double intersections = Math.Max(_surface!.UResolution(vertexTolerance), _surface.VResolution(vertexTolerance));
            _bandU = sagU + intersections;
            _bandV = sagV + intersections;
        }

        // The edge nearest the foot in 3D (of a seam's two ways, the one whose curve on the face is nearer its parameters),
        // the parameter of its nearest point, the distance, and whether that point is a vertex; and the distance to the
        // nearest edge with no curve on the face of its parameter; edges whose box is beyond reach are set aside (none found:
        // null and infinities). The edge whose box is nearest is projected first, so the others' boxes can be set aside
        // against it
        private (Bound? Nearest, double T, double Distance, bool AtEnd, double Blind) NearestBound(in Point3D foot, double u, double v, double reach)
        {
            Bound? nearest = null;
            double best = double.PositiveInfinity, bestGap = double.PositiveInfinity, bestT = 0, blind = double.PositiveInfinity;
            bool atEnd = false;
            int first = -1;
            double firstBox = double.PositiveInfinity;
            Point3D at = foot;
            // Of many edges, the first by the tree (decision 3340): the lowest of those whose box is nearest, as below
            bool indexed = _boundTree is not null && Finite(foot);
            if (indexed)
            {
                first = _boundTree!.Nearest(foot, out firstBox, out int looked);
                _work += looked;
            }
            else
            {
                for (int i = 0; i < _bounds.Length; i++)
                {
                    double box = _bounds[i].BoxDistance(foot);
                    if (box < firstBox)
                    {
                        (first, firstBox) = (i, box);
                    }
                }
                _work += _bounds.Length;
            }

            foreach (int i in _projected)
            {
                _nearD[i] = double.NaN;
            }
            _projected.Clear();
            double rounding = 1e-14 * (1 + Math.Abs(foot.X) + Math.Abs(foot.Y) + Math.Abs(foot.Z));
            if (first >= 0)
            {
                Visit(first);
            }

            bool linear = !indexed;
            if (indexed)
            {
                // The others in order, of those whose box is within the reach the first left: no other passes the test in
                // Visit while that reach doesn't grow. It can (a farther edge within 1e-9 of the best whose curve on the
                // face is nearer replaces it), and then the bounds are visited again, all of them, as below
                double radius = Math.Min((best * (1 + 1e-9)) + rounding, reach);
                _found.Clear();
                _work += _boundTree!.Within(foot, radius, _found);
                _found.Sort();
                foreach (int index in _found)
                {
                    if (index != first)
                    {
                        Visit(index);
                        if (Math.Min((best * (1 + 1e-9)) + rounding, reach) > radius)
                        {
                            linear = true;
                            break;
                        }
                    }
                }

                if (linear)
                {
                    foreach (int i in _projected)
                    {
                        _nearD[i] = double.NaN;
                    }
                    _projected.Clear();
                    nearest = null;
                    (best, bestGap, bestT, blind, atEnd) = (double.PositiveInfinity, double.PositiveInfinity, 0, double.PositiveInfinity, false);
                    _work += _bounds.Length;
                    Visit(first);
                }
            }

            if (linear)
            {
                for (int index = 0; index < _bounds.Length; index++)
                {
                    if (index != first)
                    {
                        Visit(index);
                    }
                }
            }

            return (nearest, bestT, best, atEnd, blind);

            void Visit(int index)
            {
                Bound bound = _bounds[index];
                if (bound.BoxDistance(at) > Math.Min((best * (1 + 1e-9)) + rounding, reach))
                {
                    return;
                }

                // A seam's two ways share the edge's curve: projected once
                int partner = _partner[index];
                var (t, d, end) = partner >= 0 && !double.IsNaN(_nearD[partner])
                    ? (_nearT[partner], _nearD[partner], _nearEnd[partner]) : bound.Nearest(at);
                _work++;
                (_nearT[index], _nearD[index], _nearEnd[index]) = (t, d, end);
                _projected.Add(index);
                if (bound.OnFace is not { } pcurve)
                {
                    blind = Math.Min(blind, d);
                    return;
                }

                double gap = pcurve.Value(t).DistanceTo(new Point2D(u, v));
                if (d < best * (1 - 1e-9) || (d <= best * (1 + 1e-9) && gap < bestGap))
                {
                    (best, bestGap, bestT, nearest, atEnd) = (d, gap, t, bound, end);
                }
            }
        }

        // Which side of the boundary the foot is on, from the nearest edge: the side of its curve on the face, the face to the
        // left of an edge as the forward face holds it. At a vertex: a pole's or apex's degenerate edge there tells (the seam's
        // two ways meet it at two corners, and between them the foot is beside the degenerate edge); otherwise every edge end
        // at the corner of the face's parameters nearest the foot (a seam's vertex is two corners; a hole's rim tangent to a
        // seam meets it with four ends), taken round the corner in order: the foot is in the face where the end before it,
        // turning anticlockwise, leaves the vertex. Unknown where it can't be told: fewer than two ends, or the foot along
        // one of them to within rounding
        private Containment Side(Bound nearest, double t, bool atEnd, double u, double v)
        {
            if (!atEnd)
            {
                // A seam (an edge the face holds both ways), or an INTERNAL edge, has the face on both sides of it in 3D
                if (nearest.Internal)
                {
                    return Containment.In;
                }

                // Another bound of the same edge (a set's find, not a search of all)
                if (_partner[nearest.Index] >= 0)
                {
                    return Containment.In;
                }

                return SideOf(nearest, t, u, v, out _);
            }

            Point3D corner = nearest.Curve.Value(t);
            foreach (var (point, tolerance, line, from, to, reversed) in _degenerate)
            {
                if (point.DistanceTo(corner) <= Math.Max(tolerance, Precision.Confusion()))
                {
                    return SideOfDegenerate(line, from, to, reversed, u, v);
                }
            }

            // The ends at the vertex (within its tolerance or theirs), each with its point on the face's parameters
            double vertexReach = 0;
            List<int>? nearVertices = VerticesNear(corner, _largestVertexTolerance);
            for (int k = 0; k < (nearVertices?.Count ?? _vertices.Length); k++)
            {
                var (vertex, tolerance) = _vertices[nearVertices?[k] ?? k];
                if (vertex.DistanceTo(corner) <= tolerance)
                {
                    vertexReach = Math.Max(vertexReach, tolerance);
                }
            }

            var ends = new List<(Bound Bound, double T, Point2D At)>();
            double least = double.PositiveInfinity;
            Point2D nearestEnd = default;
            bool inner = false;
            List<int>? nearBounds = BoundsNear(corner, Math.Max(Math.Max(_largestEdgeTolerance, vertexReach), Precision.Confusion()));
            for (int k = 0; k < (nearBounds?.Count ?? _bounds.Length); k++)
            {
                Bound bound = _bounds[nearBounds?[k] ?? k];
                double reach = Math.Max(Math.Max(bound.Tolerance, vertexReach), Precision.Confusion());
                if (bound.OnFace is not { } pcurve || bound.BoxDistance(corner) > reach)
                {
                    continue;
                }

                if (bound.Internal)
                {
                    // The face on both sides: it parts nothing at the corner
                    inner |= bound.Curve.Value(bound.First).DistanceTo(corner) <= reach || bound.Curve.Value(bound.Last).DistanceTo(corner) <= reach;
                    continue;
                }

                foreach (double end in new[] { bound.First, bound.Last })
                {
                    if (bound.Curve.Value(end).DistanceTo(corner) <= reach)
                    {
                        Point2D at = pcurve.Value(end);
                        ends.Add((bound, end, at));
                        Point2D image = Near(new Point2D(u, v), at);
                        double gap = image.DistanceTo(at);
                        if (gap < least)
                        {
                            (least, nearestEnd) = (gap, at);
                        }
                    }
                }
            }

            if (ends.Count == 0 && inner)
            {
                // Only INTERNAL edges end here: the face is all round
                return Containment.In;
            }

            // The corner nearest the foot, the foot in its image, and the ends at it (their points within the band of it)
            Band();
            double same = 2 * Math.Max(Math.Max(_bandU, _bandV), 1e-12 * (1 + Math.Abs(nearestEnd.X) + Math.Abs(nearestEnd.Y)));
            Point2D foot = Near(new Point2D(u, v), nearestEnd);
            double wu = foot.X - nearestEnd.X, wv = foot.Y - nearestEnd.Y, r = Math.Sqrt((wu * wu) + (wv * wv));
            // Ways are taken with each parameter carried into 3D by the surface's derivative at the corner (a positive scale
            // of each keeps their order round the corner), each parameter's rounding likewise (u, an angle by a radius of 1e4,
            // can be far coarser in 3D than v, a length): the way of a step (du, dv), and how far it can be wrong by rounding
            _surface!.D1(nearestEnd.X, nearestEnd.Y, out _, out Vector3D alongU, out Vector3D alongV);
            double su = alongU.Magnitude > 0 ? alongU.Magnitude : 1, sv = alongV.Magnitude > 0 ? alongV.Magnitude : 1;
            if (!double.IsFinite(su) || !double.IsFinite(sv))
            {
                (su, sv) = (1, 1);
            }
            double roundU = 1e-15 * (1 + Math.Abs(nearestEnd.X)) * su, roundV = 1e-15 * (1 + Math.Abs(nearestEnd.Y)) * sv;
            double Way(double du, double dv) => Math.Atan2(dv * sv, du * su);
            double Wrong(double du, double dv)
            {
                double x = du * su, y = dv * sv;
                return 4 * ((roundU * Math.Abs(y)) + (roundV * Math.Abs(x))) / ((x * x) + (y * y));
            }
            if (!(Wrong(wu, wv) < 0.1))
            {
                return Containment.Unknown;
            }

            // Each end's way out of the corner: from its own point towards its point as far along it as the foot is from the
            // corner (so edges leaving tangentially, a rim along a seam, part by their bend), how far that way can be wrong
            // by rounding, and whether, as the face holds it, it leaves
            var around = new List<(double Angle, double Error, bool Leaves, Edge Edge)>();
            var points = new List<Point2D>();
            foreach (var (bound, end, at) in ends)
            {
                Point2D own = Near(at, nearestEnd);
                if (own.DistanceTo(nearestEnd) > same)
                {
                    continue;
                }
                points.Add(own);

                bool fromFirst = end == bound.First;
                bound.OnFace!.D1(end, out _, out Vector2D tangent);
                double speed = tangent.Magnitude;
                double step = speed > 0 ? Math.Min(r / speed, bound.Last - bound.First) : 0;
                Point2D along = Near(bound.OnFace.Value(fromFirst ? end + step : end - step), own);
                double du = along.X - own.X, dv = along.Y - own.Y, length = Math.Sqrt((du * du) + (dv * dv));
                double error = Wrong(du, dv);
                if (!(error < 0.1))
                {
                    (du, dv) = fromFirst ? (tangent.X, tangent.Y) : (-tangent.X, -tangent.Y);
                    error = 1e-9;
                }

                around.Add((Way(du, dv), error, fromFirst != bound.Reversed, bound.Edge));
            }

            // A seam's two ways out along the same line, one each side of it: the face is on both sides, so they part
            // nothing and are set aside
            for (int i = around.Count - 1; i > 0; i--)
            {
                for (int j = i - 1; j >= 0; j--)
                {
                    if (around[i].Leaves != around[j].Leaves && around[i].Edge.IsSame(around[j].Edge)
                        && Math.Abs(Math.IEEERemainder(around[i].Angle - around[j].Angle, 2 * Math.PI)) <= around[i].Error + around[j].Error)
                    {
                        around.RemoveAt(i);
                        around.RemoveAt(j);
                        i = around.Count;
                        break;
                    }
                }
            }

            if (around.Count < 2)
            {
                return Containment.Unknown;
            }

            // The ends' points are one vertex to within its tolerance, so the foot is seen from each of them in turn: the
            // answer is the one they all give (a rim ending 5e-8 along a seam from the seam's vertex, the foot 2e-8 beside
            // it). From each: the end before the foot, turning anticlockwise, tells; Unknown where the foot is along an end
            // to within what the ways can be wrong by, or where an end that leaves and one that doesn't are too close
            // together to be put in order, one of them the end before the foot
            around.Sort((a, b) => a.Angle.CompareTo(b.Angle));
            Containment answer = Containment.Unknown;
            foreach (Point2D from in points)
            {
                double fu = foot.X - from.X, fv = foot.Y - from.Y;
                double footError = Wrong(fu, fv);
                if (!(footError < 0.1))
                {
                    return Containment.Unknown;
                }

                double towards = Way(fu, fv);
                int before = around.Count - 1;
                for (int k = 0; k < around.Count; k++)
                {
                    if (around[k].Angle <= towards)
                    {
                        before = k;
                    }
                }

                var decider = around[before];
                foreach (var (angle, error, leaves, _) in around)
                {
                    if (Math.Abs(Math.IEEERemainder(towards - angle, 2 * Math.PI)) <= footError + error + 1e-9)
                    {
                        return Containment.Unknown;
                    }

                    if (leaves != decider.Leaves && Math.Abs(Math.IEEERemainder(decider.Angle - angle, 2 * Math.PI)) <= error + decider.Error)
                    {
                        return Containment.Unknown;
                    }
                }

                Containment seen = decider.Leaves ? Containment.In : Containment.Out;
                if (answer != Containment.Unknown && seen != answer)
                {
                    return Containment.Unknown;
                }
                answer = seen;
            }

            return answer;
        }

        // The end of the edge whose vertex the point at t is within the tolerance of (at least the confusion), if any
        private double? AtVertex(Bound bound, double t)
        {
            Point3D at = bound.Curve.Value(t);
            foreach (double end in new[] { bound.First, bound.Last })
            {
                Point3D point = bound.Curve.Value(end);
                double reach = Precision.Confusion();
                List<int>? near = VerticesNear(point, _largestVertexTolerance);
                for (int k = 0; k < (near?.Count ?? _vertices.Length); k++)
                {
                    var (vertex, tolerance) = _vertices[near?[k] ?? k];
                    if (vertex.DistanceTo(point) <= tolerance)
                    {
                        reach = Math.Max(reach, tolerance);
                    }
                }

                if (point.DistanceTo(at) <= reach)
                {
                    return end;
                }
            }

            return null;
        }

        // The point's image nearest to the other in each periodic or closed parameter
        private Point2D Near(Point2D point, Point2D to)
        {
            double x = point.X, y = point.Y;
            if (_uWrap > 0)
            {
                x += _uWrap * Math.Round((to.X - x) / _uWrap);
            }
            if (_vWrap > 0)
            {
                y += _vWrap * Math.Round((to.Y - y) / _vWrap);
            }
            return new Point2D(x, y);
        }

        // The side of a degenerate edge's curve on the face (an iso line through a pole or apex) the parameters are on: In to
        // the left of it as the face holds it
        private Containment SideOfDegenerate(Curve2D line, double from, double to, bool reversed, double u, double v)
        {
            var projection = new ProjectPointOnCurve2D(new Point2D(u, v), line, from, to);
            double at = projection.NbPoints() > 0 ? Math.Clamp(projection.LowerDistanceParameter(), from, to) : from;
            line.D1(at, out Point2D on, out Vector2D tangent);
            if (reversed)
            {
                tangent = -tangent;
            }

            double wu = u - on.X, wv = v - on.Y;
            double cross = (tangent.X * wv) - (tangent.Y * wu);
            double rounding = 1e-14 * (1 + Math.Abs(on.X) + Math.Abs(on.Y) + Math.Abs(u) + Math.Abs(v));
            return !(tangent.Magnitude > 0) || Math.Abs(cross) <= tangent.Magnitude * rounding
                ? Containment.Unknown : cross > 0 ? Containment.In : Containment.Out;
        }

        // The side of the edge's curve on the face, at t, the parameters are on: In to the left of it as the face holds it.
        // The parameters are taken in the span nearest the curve's point (an edge round a closed face meets the seam at both
        // ends of the range); its tangent, as the face holds it, is given back
        private Containment SideOf(Bound bound, double t, double u, double v, out Vector2D tangent)
        {
            bound.OnFace!.D1(t, out Point2D at, out tangent);
            if (bound.Reversed)
            {
                tangent = -tangent;
            }
            // The curve on the face where the edge's own is, within its tolerance: the same parameter
            if (_surface!.Value(at.X, at.Y).DistanceTo(bound.Curve.Value(t)) > 2 * Math.Max(bound.Tolerance, Precision.Confusion()))
            {
                return Containment.Unknown;
            }

            // The side of the edge's own curve in 3D, where it is clear: the face to the left of its tangent (the curve on the
            // face's, carried by the surface's derivatives) about the surface's normal. The curve on the face can be as far as
            // the edge's tolerance from it (an approximated curve on a surface: 5.5e-7 on a cylinder of radius 1e-2 cut
            // slanted), and the edge's curve is the boundary the distance measures
            // The surface's derivatives where the curve is (by a pole the frame turns fast: a foot 1.5e-4 from a sphere's pole
            // and 2e-4 from a hole's rim, its own frame put it on the wrong side)
            Point3D foot = _surface!.Value(u, v);
            _surface.D1(at.X, at.Y, out _, out Vector3D su, out Vector3D sv);
            Vector3D along = (su * tangent.X) + (sv * tangent.Y), normal = su.Cross(sv), left = normal.Cross(along);
            var off = new Vector3D(bound.Curve.Value(t), foot);
            double leftLength = left.Magnitude, normalLength = normal.Magnitude;
            if (leftLength > 0 && normalLength > 0)
            {
                double aside = off.Dot(left) / leftLength, lifted = Math.Abs(off.Dot(normal)) / normalLength;
                if (Math.Abs(aside) > 4 * lifted && Math.Abs(aside) > 2e-15 * (1 + Math.Abs(foot.X) + Math.Abs(foot.Y) + Math.Abs(foot.Z)))
                {
                    return aside > 0 ? Containment.In : Containment.Out;
                }
            }

            if (_uWrap > 0)
            {
                u += _uWrap * Math.Round((at.X - u) / _uWrap);
            }
            if (_vWrap > 0)
            {
                v += _vWrap * Math.Round((at.Y - v) / _vWrap);
            }
            double wu = u - at.X, wv = v - at.Y;
            double cross = (tangent.X * wv) - (tangent.Y * wu);
            // Unknown where the foot is on the curve's line to within the parameters' rounding (a foot on a seam's line past its
            // vertex: its u a few units in the last place off the seam's)
            double speed = Math.Sqrt((tangent.X * tangent.X) + (tangent.Y * tangent.Y));
            double rounding = 1e-14 * (1 + Math.Abs(at.X) + Math.Abs(at.Y) + Math.Abs(u) + Math.Abs(v));
            return !(speed > 0) || Math.Abs(cross) <= speed * Math.Max(rounding, 1e-12 * Math.Sqrt((wu * wu) + (wv * wv)))
                ? Containment.Unknown : cross > 0 ? Containment.In : Containment.Out;
        }

        // Where the parameters are in the face (IntTools_FClass2d, its wires sampled once for every point of a tolerance)
        private Containment Classify(double u, double v, double tol)
        {
            if (_tolFor != tol)
            {
                _uTol = _surface!.UResolution(tol);
                _vTol = _surface.VResolution(tol);
                _tolFor = tol;
            }

            return Classified(OffSeams(u, v, _uTol, _vTol), tol);
        }

        // The 2D classifier's answer with the tolerance, as one made with it gives it (decision 3340), and its work: each
        // polygon tested, and every edge and vertex where it classified by the face's edges
        private Containment Classified(Point2D at, double tol)
        {
            _classifier ??= new FaceClassifier2D(_face, tol);
            Containment where = _classifier.PerformWith(at, tol, out long steps, out bool explored);
            _work += steps + (explored ? _bounds.Length + _vertices.Length : 0);
            return where;
        }

        // As Classify, with the face's own tolerance (as BRepExtrema_ExtPF classifies)
        private Containment ClassifyOwn(double u, double v)
        {
            double own = Tool.Tolerance(_face);
            if (double.IsNaN(_ownUTol))
            {
                _ownUTol = _surface!.UResolution(own);
                _ownVTol = _surface.VResolution(own);
            }

            return Classified(OffSeams(u, v, _ownUTol, _ownVTol), own);
        }

        // The parameters moved off a seam and off a degenerate edge's iso line into the face, past the tolerance in that
        // parameter and the classifier's band there, twice over: a foot there is in the face, the surface going on across a
        // seam and a pole or an apex being a point of the face, where the classifier reads it as on a boundary
        private Point2D OffSeams(double u, double v, double uTol, double vTol)
        {
            Band();
            double uStep = 2 * Math.Max(uTol, _bandU), vStep = 2 * Math.Max(vTol, _bandV);
            if (_uClosed && _u2 - _u1 > 4 * uStep)
            {
                u = Math.Clamp(u, _u1 + uStep, _u2 - uStep);
            }
            if (_vClosed && _v2 - _v1 > 4 * vStep)
            {
                v = Math.Clamp(v, _v1 + vStep, _v2 - vStep);
            }
            foreach (double iso in _isoV)
            {
                if (Math.Abs(v - iso) < vStep)
                {
                    v = iso + (Math.Abs(iso - _v1) <= Math.Abs(iso - _v2) ? vStep : -vStep);
                }
            }
            foreach (double iso in _isoU)
            {
                if (Math.Abs(u - iso) < uStep)
                {
                    u = iso + (Math.Abs(iso - _u1) <= Math.Abs(iso - _u2) ? uStep : -uStep);
                }
            }
            return new Point2D(u, v);
        }

        private static double Span(double first, double last) => double.IsFinite(last - first) && last > first ? last - first : 0;

        // A parameter a whole number of periods off brought into [first, last] (within tol2d) where it can be; else as given
        private static double IntoRange(double x, double first, double last, double period, double tol2d)
        {
            if (period <= 0 || !double.IsFinite(x) || (x >= first - tol2d && x <= last + tol2d))
            {
                return x;
            }

            double moved = x - (period * Math.Floor((x - first) / period));
            if (moved > last + tol2d && moved - period >= first - tol2d)
            {
                moved -= period;
            }

            return moved >= first - tol2d && moved <= last + tol2d ? moved : x;
        }

        // Whether the face is the whole of its parameters' box: every edge's curve on it runs along a side of the box (a
        // seam, a pole's degenerate edge or the box's own edge), as FaceNearest tells
        private static bool IsNatural(in Face face, double u0, double u1, double v0, double v1)
        {
            double su = 1e-9 * (1 + Math.Abs(u0) + Math.Abs(u1)), sv = 1e-9 * (1 + Math.Abs(v0) + Math.Abs(v1));
            for (var exp = new Explorer(face, ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                if (Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } curve
                    || !double.IsFinite(first) || !double.IsFinite(last))
                {
                    return false;
                }

                bool onU0 = true, onU1 = true, onV0 = true, onV1 = true;
                for (int i = 0; i <= 8; i++)
                {
                    Point2D q = curve.Value(first + ((last - first) * i / 8));
                    onU0 &= Math.Abs(q.X - u0) <= su;
                    onU1 &= Math.Abs(q.X - u1) <= su;
                    onV0 &= Math.Abs(q.Y - v0) <= sv;
                    onV1 &= Math.Abs(q.Y - v1) <= sv;
                }

                if (!(onU0 || onU1 || onV0 || onV1))
                {
                    return false;
                }
            }

            return true;
        }

        // The vertices that can be within the distance of the point, in order: of many, those the tree finds within it, with
        // a margin for the rounding of the two ways of measuring (a list valid until the next such call); null for all
        private List<int>? VerticesNear(in Point3D p, double distance)
        {
            if (_vertexTree is null || !Finite(p) || !(distance >= 0) || !double.IsFinite(distance))
            {
                _work += _vertices.Length;
                return null;
            }

            _nearVertices.Clear();
            _work += _vertexTree.Within(p, (distance * (1 + 1e-12)) + (1e-15 * (1 + Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z))), _nearVertices);
            _nearVertices.Sort();
            return _nearVertices;
        }

        // The bounds whose box can be within the distance of the point, in order: of many, those the tree finds within it
        // (by BoxDistance's arithmetic, with a margin for the rounding of its callers' sums; a list valid until the next
        // such call); null for all
        private List<int>? BoundsNear(in Point3D p, double distance)
        {
            if (_boundTree is null || !Finite(p) || !(distance >= 0) || !double.IsFinite(distance))
            {
                _work += _bounds.Length;
                return null;
            }

            _nearBounds.Clear();
            _work += _boundTree.Within(p, distance * (1 + 1e-12), _nearBounds);
            _nearBounds.Sort();
            return _nearBounds;
        }

        // Whether the point is within reach of a vertex or an edge of the face: the larger of each one's own tolerance and
        // the one asked
        private bool NearBoundary(in Point3D p, double tol)
        {
            List<int>? nearVertices = VerticesNear(p, Math.Max(tol, _largestVertexTolerance));
            for (int k = 0; k < (nearVertices?.Count ?? _vertices.Length); k++)
            {
                var (point, own) = _vertices[nearVertices?[k] ?? k];
                if (point.DistanceTo(p) <= Math.Max(tol, own))
                {
                    return true;
                }
            }

            List<int>? nearBounds = BoundsNear(p, tol + Precision.Confusion() + _boundPad);
            for (int k = 0; k < (nearBounds?.Count ?? _bounds.Length); k++)
            {
                Bound bound = _bounds[nearBounds?[k] ?? k];
                double reach = Math.Max(tol, bound.Tolerance);
                if (bound.BoxDistance(p) > reach + Precision.Confusion() + (1e-9 * bound.Size))
                {
                    continue;
                }

                (double t, double distance, _) = bound.Nearest(p);
                if (distance <= reach)
                {
                    return true;
                }
            }

            return false;
        }
    }

    // The distance from the point to the face, as the public distance gives it, against the tolerance; null where it fails,
    // or where it is warned unproved and the least it proved (the value less its uncertainty) and the value fall either side
    // of the tolerance
    private static bool? ByDistance(in Face face, in Point3D p, double tol)
    {
        Vertex vertex = new();
        new BrepBuilder().MakeVertex(ref vertex, p, Precision.Confusion());
        Result<DistanceResult> distance = MeasureOperations.DistanceBetween(vertex, face);
        if (!distance.TryGetValue(out DistanceResult? value))
        {
            return null;
        }

        // Only a distance warned unproved (a face searched short of its end) has an uncertainty past the deflection
        bool on = value.Value <= tol;
        return distance.Diagnostics.Length == 0 || on == (value.Value - value.Uncertainty <= tol) ? on : null;
    }

    private sealed class Slots
    {
        private readonly List<(Placement Placement, Orientation Orientation, Probe? Probe)> _slots = [];

        public Probe? Take(in Face face)
        {
            lock (_slots)
            {
                for (int i = 0; i < _slots.Count; i++)
                {
                    var (placement, orientation, probe) = _slots[i];
                    if (probe is not null && orientation == face.Orientation && placement.IsEqual(face.Placement))
                    {
                        _slots[i] = (placement, orientation, null);
                        return probe;
                    }
                }
                return null;
            }
        }

        public void Return(in Face face, Probe probe)
        {
            lock (_slots)
            {
                for (int i = 0; i < _slots.Count; i++)
                {
                    var (placement, orientation, held) = _slots[i];
                    if (held is null && orientation == face.Orientation && placement.IsEqual(face.Placement))
                    {
                        _slots[i] = (placement, orientation, probe);
                        return;
                    }
                }
                if (_slots.Count < PerShape)
                {
                    _slots.Add((face.Placement, face.Orientation, probe));
                }
            }
        }
    }
}
