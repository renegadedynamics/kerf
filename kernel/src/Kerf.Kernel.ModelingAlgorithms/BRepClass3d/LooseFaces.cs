// Kerf: whether a point is on a face no shell holds (not a port of an OCCT file; decision 89201).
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
/// boundary included: the distance from the point to the face is at most the tolerance (decision 89201).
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
    internal static bool? IsOn(in Face face, in Point3D point, double tolerance)
    {
        if (double.IsNaN(tolerance))
        {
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
            on = probe.IsOn(point, tol);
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

    private static Probe Rent(in Face face, out Slots? slots, out bool keep)
    {
        slots = null;
        if (face.TShape() is { IsFrozen: true } tShape && WorkingOverlay.Current is null)
        {
            slots = Kept.GetValue(tShape, static _ => new Slots());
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
        public double BoxDistance(in Point3D p)
        {
            double dx = Math.Max(0, Math.Max(X0 - p.X, p.X - X1));
            double dy = Math.Max(0, Math.Max(Y0 - p.Y, p.Y - Y1));
            double dz = Math.Max(0, Math.Max(Z0 - p.Z, p.Z - Z1));
            return Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
        }

        // The nearest point of the curve over the edge's range: an end, or a projection inside the range (clamped to it, a
        // projection a little past an end being no point of the edge). A closed curve is projected over a second range half
        // a period on as well, so that a foot by its seam vertex, which the projection over the range alone can miss, isn't
        public (double T, double Distance, bool AtEnd) Nearest(in Point3D p)
        {
            double t = First, d = Curve.Value(First).DistanceTo(p);
            double dl = Curve.Value(Last).DistanceTo(p);
            if (dl < d)
            {
                (t, d) = (Last, dl);
            }
            bool end = true;
            Project(p, First, Last, 0, ref t, ref d, ref end);
            if (Period > 0)
            {
                Project(p, First + (0.5 * Period), Last + (0.5 * Period), Period, ref t, ref d, ref end);
            }
            return (t, d, end);
        }

        private void Project(in Point3D p, double from, double to, double back, ref double t, ref double d, ref bool end)
        {
            var projection = new ProjectPointOnCurve(p, Curve, from, to);
            if (projection.NbPoints() == 0)
            {
                return;
            }

            double at = projection.LowerDistanceParameter();
            if (back > 0 && at > Last)
            {
                at -= back;
            }
            at = Math.Clamp(at, First, Last);
            double da = Curve.Value(at).DistanceTo(p);
            if (da < d)
            {
                (t, d, end) = (at, da, at == First || at == Last);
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
        // The face's 2D classifier, made for the last tolerance asked, and that tolerance carried into each parameter. The
        // classifier is given the tolerance itself, in 3D, as IntTools_Context gives it the face's: it carries it into the
        // parameters for the point (the least of the two resolutions where the point is in both ranges or neither, the one of
        // the parameter out of its range otherwise), so carrying it first would carry it twice, too loose where a parameter
        // moves faster than the length (a cylinder of radius 1e-2: 100 times)
        private FaceClassifier2D? _classifier;
        private double _uTol = -1, _vTol = -1, _tolFor = -1;
        // The same with the face's own tolerance
        private FaceClassifier2D? _own;
        private double _ownUTol, _ownVTol;
        // How far in each parameter the classifier's answer can be wrong about the boundary (decision 89203): its polygons'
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
            for (var exp = new Explorer(_forward, ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                if (Tool.Degenerated(edge) || Tool.Curve(edge, out double first, out double last) is not { } curve)
                {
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
                    edge.Orientation == Orientation.Reversed));
            }
            _bounds = [.. bounds];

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
            _extrema.Initialize(_surface, _u1, _u2, _v1, _v2, tolU, tolV);
            _exact = _extrema.IsExact;
        }

        public bool? IsOn(in Point3D p, double tol)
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
                return NearBoundary(p, tol) ? true : ByDistance(_face, p, tol);
            }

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
                    return NearBoundary(p, tol) ? true : Searched(p, tol, boxDistance);
                }
            }

            bool undecided = false;
            for (int i = 1; i <= _extrema.ExtCount; i++)
            {
                double gap = Math.Sqrt(_extrema.SquareDistance(i));
                if (!(gap <= tol + shift))
                {
                    continue;
                }

                // Within the shift of the tolerance: a foot in the face leaves the point undecided, not on
                bool within = gap <= tol - shift;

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
            return Searched(p, tol, boxDistance);
        }

        // The whole face searched for a point nearer than the tolerance, no nearer than its boundary, which is further
        // (decision 2735's search), each point it meets told in or out of the face as a foot is. Where the search can't
        // finish the point is undecided: the distance (BRepExtrema) misses feet by a boundary (decision 89204), so it isn't
        // asked. Its slack, 2 % of the tolerance: proved means no point nearer than the limit less the slack, the tolerance
        // itself, so the slack changes no answer but in that band past the tolerance, and a slack much finer (1e-3) leaves
        // a ring of the surface too thin to settle within its budget about a point on the surface off the face
        private bool? Searched(in Point3D p, double tol, double boxDistance)
        {
            double slack = Math.Max(0.02 * tol, 1e-12);
            FaceNearest.Outcome search = FaceNearest.Search(_face, p, tol + slack, slack, boxDistance, (u, v) => InFace(u, v, _surface!.Value(u, v), tol));
            if (search.Nearest is { } foot && foot.Distance <= tol)
            {
                return true;
            }

            // Off where nothing is left nearer than the tolerance: proved past the limit, or past a point found beyond the
            // tolerance by more than the slack; or every box left is further than the tolerance
            return (search.Proven && (search.Nearest is not { } beyond || beyond.Distance - slack > tol)) || search.Lower > tol ? false : null;
        }

        // Whether a foot (its parameters in the face's range) is in the face. Near the boundary, within the classifier's band
        // of it (its polygons' sag and its intersections' band, carried into 3D at the foot), the side of the nearest edge
        // tells, exactly; the classifier where further, or where that side can't be told; Unknown where neither can
        private Containment InFace(double u, double v, in Point3D foot, double tol)
        {
            (Bound? nearest, double t, double distance, bool atEnd) = NearestBound(foot, u, v);
            bool near = nearest is not null && distance <= Margin(u, v, tol);
            if (near)
            {
                Containment side = Side(nearest!, t, atEnd, u, v);
                if (side != Containment.Unknown)
                {
                    return side;
                }
            }

            Containment where = Classify(u, v, tol);
            if (where != Containment.On)
            {
                return where;
            }

            if (!near && nearest is not null)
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
        // the parameter of its nearest point, the distance, and whether that point is a vertex
        private (Bound? Nearest, double T, double Distance, bool AtEnd) NearestBound(in Point3D foot, double u, double v)
        {
            Bound? nearest = null;
            double best = double.PositiveInfinity, bestGap = double.PositiveInfinity, bestT = 0;
            bool atEnd = false;
            foreach (Bound bound in _bounds)
            {
                if (bound.OnFace is not { } pcurve || bound.BoxDistance(foot) > best * (1 + 1e-9))
                {
                    continue;
                }

                var (t, d, end) = bound.Nearest(foot);
                double gap = pcurve.Value(t).DistanceTo(new Point2D(u, v));
                if (d < best * (1 - 1e-9) || (d <= best * (1 + 1e-9) && gap < bestGap))
                {
                    (best, bestGap, bestT, nearest, atEnd) = (d, gap, t, bound, end);
                }
            }

            return (nearest, bestT, best, atEnd);
        }

        // Which side of the boundary the foot is on, from the nearest edge: the side of its curve on the face, the face to the
        // left of an edge as the forward face holds it; at a vertex, the two edges meeting there at the corner of the face's
        // parameters nearest the foot (a seam's vertex is two corners), inside both at a corner turning left, either at one
        // turning right. Unknown where it can't be told: the foot on the edge, a vertex not met by two edges (a pole)
        private Containment Side(Bound nearest, double t, bool atEnd, double u, double v)
        {
            if (!atEnd)
            {
                return SideOf(nearest, t, u, v, out _);
            }

            Point3D corner = nearest.Curve.Value(t);
            var ends = new List<(Bound Bound, double T, double Gap)>();
            foreach (Bound bound in _bounds)
            {
                double reach = Math.Max(bound.Tolerance, Precision.Confusion());
                if (bound.OnFace is not { } pcurve || bound.BoxDistance(corner) > reach)
                {
                    continue;
                }

                foreach (double end in new[] { bound.First, bound.Last })
                {
                    if (bound.Curve.Value(end).DistanceTo(corner) <= reach)
                    {
                        ends.Add((bound, end, pcurve.Value(end).DistanceTo(new Point2D(u, v))));
                    }
                }
            }

            double least = double.PositiveInfinity;
            foreach (var end in ends)
            {
                least = Math.Min(least, end.Gap);
            }
            Containment? arriving = null, leaving = null;
            Vector2D inward = default, outward = default;
            int meeting = 0;
            foreach (var (bound, end, gap) in ends)
            {
                if (gap > least + (1e-6 * (1 + least)))
                {
                    continue;
                }

                meeting++;
                Containment side = SideOf(bound, end, u, v, out Vector2D tangent);
                // The edge, as the face holds it, arrives here if it runs forwards and this is its last parameter
                if (!bound.Reversed == (end == bound.Last))
                {
                    arriving = side;
                    inward = tangent;
                }
                else
                {
                    leaving = side;
                    outward = tangent;
                }
            }

            if (meeting != 2 || arriving is not { } a || leaving is not { } l || (a == Containment.Unknown && l == Containment.Unknown))
            {
                return Containment.Unknown;
            }

            // The foot on the line of one of them past the vertex (along a seam into a hole): the other alone tells
            if (a == Containment.Unknown || l == Containment.Unknown)
            {
                return a == Containment.Unknown ? l : a;
            }

            double turn = (inward.X * outward.Y) - (inward.Y * outward.X);
            bool inside = turn >= 0 ? a == Containment.In && l == Containment.In : a == Containment.In || l == Containment.In;
            return inside ? Containment.In : Containment.Out;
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
                if (Math.Abs(aside) > 4 * lifted && Math.Abs(aside) > 1e-14 * (1 + Math.Abs(foot.X) + Math.Abs(foot.Y) + Math.Abs(foot.Z)))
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
            if (_classifier is null || _tolFor != tol)
            {
                _uTol = _surface!.UResolution(tol);
                _vTol = _surface.VResolution(tol);
                _tolFor = tol;
                _classifier = new FaceClassifier2D(_face, tol);
            }

            return _classifier.Perform(OffSeams(u, v, _uTol, _vTol));
        }

        // As Classify, with the face's own tolerance (as BRepExtrema_ExtPF classifies)
        private Containment ClassifyOwn(double u, double v)
        {
            if (_own is null)
            {
                double own = Tool.Tolerance(_face);
                _ownUTol = _surface!.UResolution(own);
                _ownVTol = _surface.VResolution(own);
                _own = new FaceClassifier2D(_face, own);
            }

            return _own.Perform(OffSeams(u, v, _ownUTol, _ownVTol));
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

        // Whether the point is within reach of a vertex or an edge of the face: the larger of each one's own tolerance and
        // the one asked
        private bool NearBoundary(in Point3D p, double tol)
        {
            foreach (var (point, own) in _vertices)
            {
                if (point.DistanceTo(p) <= Math.Max(tol, own))
                {
                    return true;
                }
            }

            foreach (Bound bound in _bounds)
            {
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
