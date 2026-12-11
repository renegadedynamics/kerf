// Kerf: whether a point is on a face no shell holds (not a port of an OCCT file; decision 89201).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Engine.Extrema;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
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

    // For the tests: on this thread, how many points the distance to the face decided, how many the branch and bound
    // search did, and how many probes were made afresh and lent
    [ThreadStatic]
    internal static int s_byDistance;

    [ThreadStatic]
    internal static int s_searched;

    [ThreadStatic]
    internal static int s_made;

    [ThreadStatic]
    internal static int s_lent;

    // For the tests and probes: on this thread, where set, each step a point took
    [ThreadStatic]
    internal static List<string>? s_route;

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
    /// Whether the point is on the face, its boundary included, within the tolerance; null only where the distance it then
    /// falls back on couldn't be computed or proved either side of the tolerance.
    /// </summary>
    internal static bool? IsOn(in Face face, in Point3D point, double tolerance)
    {
        double tol = double.IsFinite(tolerance) && tolerance > 0 ? tolerance : 0;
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
                s_lent++;
                keep = true;
                return kept;
            }
        }

        s_made++;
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

    // What one face needs for any point, and the test of a point
    private sealed class Probe
    {
        private readonly Face _face;
        private readonly FaceSurfaceAdaptor? _surface;
        private readonly ExtPS? _extrema;
        private readonly bool _exact;
        private readonly double _u1, _u2, _v1, _v2, _uPeriod, _vPeriod;
        // Whether the face goes all the way round in u or v (its sides there are a seam), and the parameters of its
        // degenerate edges' iso lines (a sphere's poles, a cone's apex): no boundary in 3D, which a foot is moved off
        private readonly bool _uClosed, _vClosed;
        // Whether the face is the whole of its parameters' box (FaceNearest's test): then a foot in the box is in the face
        private readonly bool _natural;
        private readonly double[] _isoU = [], _isoV = [];
        private readonly bool _boxHolds;
        private readonly double _x0, _y0, _z0, _x1, _y1, _z1, _size;
        private readonly (Point3D Point, double Tolerance)[] _vertices;
        // Each edge's curve, its range and tolerance, and its box (no wider for the tolerance), which a point further
        // than the reach asked from it can't be within reach of
        private readonly (Curve3D Curve, double First, double Last, double Tolerance, Box Box)[] _edges;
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

        public Probe(in Face face)
        {
            _face = face;
            var vertices = new List<(Point3D, double)>();
            for (var exp = new Explorer(face, ShapeKind.Vertex); exp.More(); exp.Next())
            {
                Vertex vertex = ShapeCasts.Vertex(exp.Current());
                vertices.Add((Tool.Pnt(vertex), Tool.Tolerance(vertex)));
            }
            _vertices = [.. vertices];

            var edges = new List<(Curve3D, double, double, double, Box)>();
            for (var exp = new Explorer(face, ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                if (!Tool.Degenerated(edge) && Tool.Curve(edge, out double first, out double last) is { } curve)
                {
                    var edgeBox = new Box();
                    global::Kerf.Engine.Measurement.Bounds.Add(edge, ref edgeBox, false);
                    edges.Add((curve, first, last, Tool.Tolerance(edge), edgeBox));
                }
            }
            _edges = [.. edges];

            if (Tool.Surface(face, out _) is null)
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
            _uClosed = _uPeriod > 0 && Math.Abs(_u2 - _u1 - _uPeriod) <= 1e-9 * _uPeriod;
            _vClosed = _vPeriod > 0 && Math.Abs(_v2 - _v1 - _vPeriod) <= 1e-9 * _vPeriod;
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
                return NearBoundary(p, tol) ? true : ByDistance(_face, p, tol);
            }

            _extrema.Perform(p);
            if (!_extrema.IsDone)
            {
                // A point the surface's extrema are infinitely many for, or none could be found
                return NearBoundary(p, tol) ? true : ByDistance(_face, p, tol);
            }

            bool band = false;
            for (int i = 1; i <= _extrema.ExtCount; i++)
            {
                if (!(Math.Sqrt(_extrema.SquareDistance(i)) <= tol))
                {
                    continue;
                }

                // A foot in the face is a point of the face within the tolerance. One in the band the tolerance asked makes
                // about the boundary may be either side of it: the face's own tolerance tells
                _extrema.Point(i).Parameter(out double u, out double v);
                if (_natural)
                {
                    // Exactly: the box's sides are the face's boundary, so a foot in the closed box is a point of the face
                    u = IntoRange(u, _u1, _u2, _uPeriod, 0);
                    v = IntoRange(v, _v1, _v2, _vPeriod, 0);
                    s_route?.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"foot {u:R} {v:R} gap {Math.Sqrt(_extrema.SquareDistance(i)):R} on the whole box"));
                    if (u >= _u1 && u <= _u2 && v >= _v1 && v <= _v2)
                    {
                        return true;
                    }

                    continue;
                }

                Containment where = Classify(u, v, tol);
                s_route?.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"foot {u:R} {v:R} gap {Math.Sqrt(_extrema.SquareDistance(i)):R}: {where} (tolerance in u, v {_uTol:R}, {_vTol:R})"));
                if (where == Containment.On)
                {
                    // The classifier's band (its intersections take the larger of the two resolutions of a vertex's
                    // tolerance: 1e-7 radians across a cylinder's seam, 1e-2 at a radius of 1e5): the side of the nearest
                    // edge the foot is on tells, and failing that the face's own tolerance
                    where = SideOfNearestEdge(IntoRange(u, _u1, _u2, _uPeriod, 0), IntoRange(v, _v1, _v2, _vPeriod, 0), _extrema.Point(i).Value());
                    s_route?.Add($"  by the nearest edge: {where}");
                    if (where == Containment.Unknown)
                    {
                        where = ClassifyOwn(u, v);
                        s_route?.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"  by the face's own tolerance ({_ownUTol:R}, {_ownVTol:R}): {where}"));
                        band |= where == Containment.On;
                    }
                }
                if (where == Containment.In)
                {
                    return true;
                }
            }

            // No foot in the face within the tolerance: the face's nearest point to it, if within the tolerance, is on its
            // boundary
            if (NearBoundary(p, tol))
            {
                s_route?.Add("near the boundary");
                return true;
            }


            if (_exact && !band)
            {
                // Closed-form extrema miss none: no foot in the face within the tolerance, and no edge or vertex within reach
                return false;
            }

            // Sampled extrema can step over a basin, and a foot left on the boundary by the classifier with the face's own
            // tolerance may be either side of it (its intersections take the larger of the two resolutions, so on a
            // cylinder of radius 1e5 its band is 1e-2 across the straight edges): the whole face searched for a point
            // nearer than the tolerance, no nearer than its boundary, which is further (decision 2735's search)
            s_searched++;
            double slack = Math.Max(1e-3 * tol, 1e-12);
            FaceNearest.Outcome search = FaceNearest.Search(_face, p, tol + slack, slack, boxDistance);
            s_route?.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"searched: {search.Nearest?.Distance:R} proven {search.Proven} lower {search.Lower:R}"));
            if (search.Nearest is { } foot && foot.Distance <= tol)
            {
                return true;
            }

            return search.Proven || search.Lower > tol ? false : ByDistance(_face, p, tol);
        }

        // Where the parameters are in the face (IntTools_FClass2d, its wires sampled once for every point of a tolerance), a
        // parameter a period off brought back into the face's range first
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

        // The parameters brought into the face's range where a period off, and moved off a seam and off a degenerate edge's
        // iso line, twice the tolerance in that parameter into the face: a foot there is in the face, the surface going on
        // across a seam and a pole or an apex being a point of the face, where the classifier reads it as on a boundary
        private Point2D OffSeams(double u, double v, double uTol, double vTol)
        {
            u = IntoRange(u, _u1, _u2, _uPeriod, uTol);
            v = IntoRange(v, _v1, _v2, _vPeriod, vTol);
            double uStep = 2 * uTol, vStep = 2 * vTol;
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

        private static double IntoRange(double x, double first, double last, double period, double tol2d)
        {
            if (period <= 0 || (x >= first - tol2d && x <= last + tol2d))
            {
                return x;
            }

            double moved = x + (period * Math.Floor((first - x) / period));
            while (moved < first - tol2d)
            {
                moved += period;
            }

            return moved <= last + tol2d ? moved : x;
        }

        // Which side of the face's boundary a foot near it is on, without the classifier's band: the boundary's nearest point
        // to the foot in 3D, on an edge's curve or at a vertex, and in the face's parameters the side of that edge's curve on
        // the face the foot is on, the face to the left of an edge as the face (turned forward) holds it. At a vertex, the
        // two edges meeting there: in where on the face's side of both at a corner turning left, of either at one turning
        // right. Unknown where that can't be told: no curve, a curve on the face away from the edge's (not of the same
        // parameter), the foot on the edge, or a vertex not met by two edges.
        private Containment SideOfNearestEdge(double u, double v, in Point3D foot)
        {
            Face forward = _face;
            forward.Orient(Orientation.Forward);
            double best = double.PositiveInfinity, bestGap = double.PositiveInfinity, bestT = 0;
            Edge? nearest = null;
            bool atEnd = false;
            for (var exp = new Explorer(forward, ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                if (Tool.Degenerated(edge))
                {
                    continue;
                }

                if (Tool.Curve(edge, out double first, out double last) is not { } curve
                    || Tool.CurveOnSurface(edge, forward, out double first2d, out double last2d) is not { } pcurve
                    || Math.Abs(first - first2d) > 1e-9 * (1 + Math.Abs(first)) || Math.Abs(last - last2d) > 1e-9 * (1 + Math.Abs(last)))
                {
                    return Containment.Unknown;
                }

                double t = first, d = curve.Value(first).DistanceTo(foot);
                double dl = curve.Value(last).DistanceTo(foot);
                if (dl < d)
                {
                    (t, d) = (last, dl);
                }
                // The nearest point a vertex only where no point inside the edge is nearer
                bool end = true;
                var projection = new ProjectPointOnCurve(foot, curve, first, last);
                if (projection.NbPoints() > 0 && projection.LowerDistance() < d)
                {
                    (t, d, end) = (projection.LowerDistanceParameter(), projection.LowerDistance(), false);
                }

                // A seam is met twice, once each way, at one distance: the curve on the face nearer the foot's parameters
                double gap = pcurve.Value(t).DistanceTo(new Point2D(u, v));
                if (d < best * (1 - 1e-9) || (d <= best * (1 + 1e-9) && gap < bestGap))
                {
                    (best, bestGap, bestT, nearest, atEnd) = (d, gap, t, edge, end);
                }
            }

            if (nearest is not { } e || best == 0)
            {
                return Containment.Unknown;
            }

            if (!atEnd)
            {
                return Side(e, forward, bestT, u, v);
            }

            // A vertex: the two edges meeting there, arriving and leaving as the face holds them
            Point3D corner = Tool.Curve(e, out _, out _)!.Value(bestT);
            Containment? arriving = null, leaving = null;
            Vector2D inward = default, outward = default;
            int meeting = 0;
            for (var exp = new Explorer(forward, ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                if (Tool.Degenerated(edge) || Tool.Curve(edge, out double first, out double last) is not { } curve
                    || Tool.CurveOnSurface(edge, forward, out _, out _) is not { } pcurve)
                {
                    continue;
                }

                bool forwards = edge.Orientation != Orientation.Reversed;
                double reach = Math.Max(Tool.Tolerance(edge), Precision.Confusion());
                foreach (double t in new[] { first, last })
                {
                    if (curve.Value(t).DistanceTo(corner) > reach || pcurve.Value(t).DistanceTo(new Point2D(u, v)) > bestGap + (1e-6 * (1 + bestGap)))
                    {
                        continue;
                    }

                    meeting++;
                    pcurve.D1(t, out _, out Vector2D tangent);
                    if (!forwards)
                    {
                        tangent = -tangent;
                    }
                    // The edge, as the face holds it, ends here if it runs forwards and this is its last parameter
                    bool ends = forwards == (t == last);
                    if (ends)
                    {
                        arriving = Side(edge, forward, t, u, v);
                        inward = tangent;
                    }
                    else
                    {
                        leaving = Side(edge, forward, t, u, v);
                        outward = tangent;
                    }
                }
            }

            if (meeting != 2 || arriving is not { } a || leaving is not { } l || a == Containment.Unknown || l == Containment.Unknown)
            {
                return Containment.Unknown;
            }

            double turn = (inward.X * outward.Y) - (inward.Y * outward.X);
            bool inside = turn >= 0 ? a == Containment.In && l == Containment.In : a == Containment.In || l == Containment.In;
            return inside ? Containment.In : Containment.Out;
        }

        // The side of the edge's curve on the face, at t, the parameters are on: In to the left of it as the face holds it
        private Containment Side(in Edge edge, in Face forward, double t, double u, double v)
        {
            if (Tool.CurveOnSurface(edge, forward, out _, out _) is not { } pcurve || Tool.Curve(edge, out _, out _) is not { } curve)
            {
                return Containment.Unknown;
            }

            pcurve.D1(t, out Point2D at, out Vector2D tangent);
            // The curve on the face where the edge's own is, within its tolerance: the same parameter
            if (_surface!.Value(at.X, at.Y).DistanceTo(curve.Value(t)) > 2 * Math.Max(Tool.Tolerance(edge), Precision.Confusion()))
            {
                return Containment.Unknown;
            }

            if (edge.Orientation == Orientation.Reversed)
            {
                tangent = -tangent;
            }
            double wu = u - at.X, wv = v - at.Y;
            double cross = (tangent.X * wv) - (tangent.Y * wu);
            double scale = Math.Sqrt((tangent.X * tangent.X) + (tangent.Y * tangent.Y)) * Math.Sqrt((wu * wu) + (wv * wv));
            return !(scale > 0) || Math.Abs(cross) <= 1e-12 * scale ? Containment.Unknown : cross > 0 ? Containment.In : Containment.Out;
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

            foreach (var (curve, first, last, own, box) in _edges)
            {
                double reach = Math.Max(tol, own);
                if (!box.IsVoid && !box.IsOpen)
                {
                    box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
                    double dx = Math.Max(0, Math.Max(x0 - p.X, p.X - x1));
                    double dy = Math.Max(0, Math.Max(y0 - p.Y, p.Y - y1));
                    double dz = Math.Max(0, Math.Max(z0 - p.Z, p.Z - z1));
                    double size = Math.Sqrt(((x1 - x0) * (x1 - x0)) + ((y1 - y0) * (y1 - y0)) + ((z1 - z0) * (z1 - z0)));
                    if (Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz)) > reach + Precision.Confusion() + (1e-9 * size))
                    {
                        continue;
                    }
                }

                var projection = new ProjectPointOnCurve(p, curve, first, last);
                if (projection.NbPoints() > 0 && projection.LowerDistance() <= reach)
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
        s_byDistance++;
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
