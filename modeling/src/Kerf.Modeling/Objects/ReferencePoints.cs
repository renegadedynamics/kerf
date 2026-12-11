using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// Points fixed in space, derived from geometry and numbers: the points 3D curves, rails and sweep paths run through
/// (decisions 84001 and 84002). There is no solving: each is found from what it is given, and a failure where geometry
/// decides there is no such point. A vertex's point is <c>vertex.Point</c>, and a point by its coordinates in a frame
/// <c>frame.FromLocalCoordinates(new Point3D(x, y, z))</c>; the forms here are the others.
/// </summary>
public static class ReferencePoints
{
    /// <summary>
    /// The point at <paramref name="fraction"/> of the edge's arc length from its start, as the edge runs (a reversed edge
    /// from its other end; a closed one from its seam vertex): 0 its start, 1 its end. The length is found to 1e-9 of it.
    /// </summary>
    /// <exception cref="ArgumentException">The edge is empty, or <paramref name="fraction"/> isn't from 0 to 1.</exception>
    public static Result<Point3D> Along(Edge edge, double fraction)
    {
        CheckFraction(fraction, nameof(fraction));
        var walk = Walk.Of(edge, nameof(edge));
        return Failures.Try(() => walk.At(fraction));
    }

    /// <summary>
    /// The point at <paramref name="fraction"/> of the wire's arc length from its start, as its edges run one after another
    /// (as <c>wire.Edges()</c> gives them, each the way it runs in the wire): 0 its start, 1 its end.
    /// </summary>
    /// <exception cref="ArgumentException">The wire is empty, or <paramref name="fraction"/> isn't from 0 to 1.</exception>
    public static Result<Point3D> Along(Wire wire, double fraction)
    {
        CheckFraction(fraction, nameof(fraction));
        var walk = Walk.Of(wire, nameof(wire));
        return Failures.Try(() => walk.At(fraction));
    }

    /// <summary>
    /// The point at <paramref name="fraction"/> of the way along the edge from <paramref name="from"/> to
    /// <paramref name="to"/>, by arc length along the edge, not in a straight line. On an open edge it runs from
    /// <paramref name="from"/> towards <paramref name="to"/> whichever comes first (backwards if <paramref name="to"/> is
    /// nearer the start); on a closed one it runs the way the edge does, from <paramref name="from"/> on round to
    /// <paramref name="to"/>, across the seam if that is between them. The same point twice is that point.
    /// </summary>
    /// <returns>The point; or a failure, <see cref="ModelingDiagnostics.PointNotOnCurve"/>, where <paramref name="from"/> or
    /// <paramref name="to"/> is further from the edge than its tolerance or <see cref="Constants.Tolerance"/>.</returns>
    /// <exception cref="ArgumentException">The edge is empty, or <paramref name="fraction"/> isn't from 0 to 1.</exception>
    public static Result<Point3D> Between(Edge edge, Point3D from, Point3D to, double fraction)
    {
        CheckFraction(fraction, nameof(fraction));
        var walk = Walk.Of(edge, nameof(edge));
        return Failures.Try(() => walk.At(walk.Between(from, to, fraction)));
    }

    /// <summary>
    /// The point at <paramref name="fraction"/> of the way along the wire from <paramref name="from"/> to
    /// <paramref name="to"/>, as for an edge (<see cref="Between(Edge, Point3D, Point3D, double)"/>), the wire running as
    /// <see cref="Along(Wire, double)"/> has it.
    /// </summary>
    /// <exception cref="ArgumentException">The wire is empty, or <paramref name="fraction"/> isn't from 0 to 1.</exception>
    public static Result<Point3D> Between(Wire wire, Point3D from, Point3D to, double fraction)
    {
        CheckFraction(fraction, nameof(fraction));
        var walk = Walk.Of(wire, nameof(wire));
        return Failures.Try(() => walk.At(walk.Between(from, to, fraction)));
    }

    /// <summary>
    /// The fraction of the edge's arc length, from its start as it runs, at <paramref name="point"/>, a point on it: what
    /// <see cref="Along(Edge, double)"/> takes to give that point. A point within <see cref="Constants.Tolerance"/> of an
    /// end is that end (0 or 1; a closed edge's seam is 0).
    /// </summary>
    /// <returns>The fraction; or a failure, <see cref="ModelingDiagnostics.PointNotOnCurve"/>, where the point is further from
    /// the edge than its tolerance or <see cref="Constants.Tolerance"/>.</returns>
    /// <exception cref="ArgumentException">The edge is empty.</exception>
    public static Result<double> FractionAt(Edge edge, Point3D point)
    {
        var walk = Walk.Of(edge, nameof(edge));
        return Failures.Try(() => walk.FractionOf(point, -1));
    }

    /// <summary>
    /// The point of the face at (<paramref name="u"/>, <paramref name="v"/>): fractions of the face's parameter ranges, its
    /// surface's own u and v scaled so 0 and 1 are the ends of the face's box in them (as <c>face.PositionAt</c>). They are
    /// not fractions of length: on a sphere, v = 0.5 is the equator, but u = 0.25 a quarter turn round it whatever v is.
    /// Unlike <c>face.PositionAt</c>, the point is checked to be in the face as trimmed.
    /// </summary>
    /// <returns>The point; or a failure, <see cref="ModelingDiagnostics.PointOutsideFace"/>, where it is on the surface but
    /// outside the face (beyond its boundary, or in a hole; within <see cref="Constants.Tolerance"/> counts as in).</returns>
    /// <exception cref="ArgumentException">The face is empty, or <paramref name="u"/> or <paramref name="v"/> isn't from 0 to
    /// 1.</exception>
    public static Result<Point3D> OnFace(Face face, double u, double v)
    {
        CheckFraction(u, nameof(u));
        CheckFraction(v, nameof(v));
        if (face.IsDefault || face.IsEmpty)
            throw new ArgumentException("The face is empty.", nameof(face));
        return Failures.Try(() =>
        {
            var point = face.PositionAt(u, v);
            if (!TopoUtil.PointOnFace(face, point))
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PointOutsideFace, string.Create(CultureInfo.InvariantCulture,
                        $"The point at ({u:G6}, {v:G6}) of the face's parameter box, {point.Describe()}, is outside the face: beyond its boundary, or in a hole."))
                    .WithShapes([face])]);
            return point;
        });
    }

    /// <summary>
    /// The point at <paramref name="radius"/> from the axis, <paramref name="angle"/> round it and <paramref name="along"/>
    /// it: origin + along·a + radius·(cos angle·x + sin angle·y), where a is the axis's direction, x is
    /// <paramref name="reference"/> made square to it, and y = a × x, so the angle turns right-handed about the axis.
    /// Quarter turns are exact (360° is 0°), and radius 0 is on the axis.
    /// </summary>
    /// <exception cref="ArgumentException">A value isn't finite; the radius is less than 0; or the reference has no length,
    /// or lies along the axis (within 1e-9 rad).</exception>
    public static Point3D Cylindrical(Axis3D axis, Vector3D reference, double radius, Angle angle, double along)
    {
        if (!double.IsFinite(radius) || radius < 0)
            throw new ArgumentException($"The radius must be finite and not less than 0, not {radius.ToString(CultureInfo.InvariantCulture)}.", nameof(radius));
        if (!double.IsFinite(along))
            throw new ArgumentException("The distance along the axis must be finite.", nameof(along));
        var (a, x, y) = Basis(axis, reference);
        var (cos, sin) = CosSin(angle, nameof(angle));
        return axis.Origin + a * along + (x * cos + y * sin) * radius;
    }

    /// <summary>
    /// The point at <paramref name="radius"/> from the axis's origin (the centre), <paramref name="azimuth"/> round the axis
    /// and <paramref name="elevation"/> above its equator: centre + radius·(cos e·(cos az·x + sin az·y) + sin e·a), with a, x
    /// and y as for <see cref="Cylindrical"/>. Elevation 90° is the pole along the axis, −90° the other, exactly.
    /// </summary>
    /// <exception cref="ArgumentException">A value isn't finite; the radius is less than 0; the elevation is outside −90° to
    /// 90°; or the reference has no length, or lies along the axis (within 1e-9 rad).</exception>
    public static Point3D Spherical(Axis3D axis, Vector3D reference, double radius, Angle azimuth, Angle elevation)
    {
        if (!double.IsFinite(radius) || radius < 0)
            throw new ArgumentException($"The radius must be finite and not less than 0, not {radius.ToString(CultureInfo.InvariantCulture)}.", nameof(radius));
        if (!double.IsFinite(elevation.Degrees) || elevation.Degrees is < -90 or > 90)
            throw new ArgumentException($"The elevation must be from -90° to 90°, not {elevation}.", nameof(elevation));
        var (a, x, y) = Basis(axis, reference);
        var (cosA, sinA) = CosSin(azimuth, nameof(azimuth));
        var (cosE, sinE) = CosSin(elevation, nameof(elevation));
        return axis.Origin + ((x * cosA + y * sinA) * cosE + a * sinE) * radius;
    }

    /// <summary>
    /// The one point where the edge crosses or touches the face (the face as trimmed; a touch is one point, and points
    /// within <see cref="Constants.Tolerance"/> are one).
    /// </summary>
    /// <returns>The point; or a failure, <see cref="ModelingDiagnostics.IntersectionCount"/>, saying how many there are
    /// (value <c>count</c>), and whether the edge lies in the face's surface along a stretch (value <c>stretches</c>, 1 if it
    /// does), which is no point.</returns>
    /// <exception cref="ArgumentException">The edge or face is empty.</exception>
    public static Result<Point3D> Intersection(Edge edge, Face face)
    {
        if (edge.IsDefault || edge.IsEmpty)
            throw new ArgumentException("The edge is empty.", nameof(edge));
        if (face.IsDefault || face.IsEmpty)
            throw new ArgumentException("The face is empty.", nameof(face));
        return Failures.Try(() =>
        {
            if (!edge.TryGetCurve(out var curve, out var range))
                throw new ArgumentException("The edge has no curve (it is degenerate).", nameof(edge));
            var hits = curve.Intersect(face.AsSurface());
            if (!hits.TryGetValue(out var found))
                throw Failures.Expected(ModelingDiagnostics.IntersectionCount, "The edge's intersection with the face couldn't be computed, so how many points they meet in isn't known.",
                                        hits.Diagnostics, shapes: [edge, face]);
            bool stretch = hits.Diagnostics.Any(d => d.Code == GeometryDiagnostics.CurveInSurface) || LiesIn(curve, range, face, found);
            var points = new List<Point3D>();
            double slack = 1e-9 * Math.Max(1, range.Maximum - range.Minimum);
            foreach (var hit in found)
            {
                double w = hit.CurveParameter;
                if (curve.IsPeriodic)
                    w = range.Minimum + Numerics.FloorMod(w - range.Minimum, curve.Period);
                bool inRange = w >= range.Minimum - slack && w <= range.Maximum + slack
                               || (curve.IsPeriodic && Math.Abs(w - range.Minimum - curve.Period) <= slack);
                if (!inRange || !TopoUtil.PointOnFace(face, hit.Point))
                    continue;
                if (!points.Any(p => p.DistanceTo(hit.Point) <= Constants.Tolerance))
                    points.Add(hit.Point);
            }
            if (points.Count == 1 && !stretch)
                return points[0];
            string where = stretch ? " and lies in the face's surface along a stretch, which is no point" : "";
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.IntersectionCount, string.Create(CultureInfo.InvariantCulture,
                    $"The edge meets the face in {points.Count} point{(points.Count == 1 ? "" : "s")}{where}; one point was asked for."))
                .WithValue("count", points.Count).WithValue("stretches", stretch ? 1 : 0).WithShapes([edge, face])]);
        });
    }

    // Whether the edge lies in the face along a stretch, which the kernel's intersection doesn't always say (a line in a
    // plane comes back as no points): two neighbouring points of 65 along the edge, and the point between them, all in
    // the face; or, round a point found, the edge in the face a hundredth of its range either side. A stretch shorter
    // than about a sixty-fourth of the edge and away from the points found isn't seen.
    private static bool LiesIn(Curve3D curve, Interval range, Face face, IEnumerable<CurveSurfaceHit> found)
    {
        double span = range.Maximum - range.Minimum;
        bool In(double w) => w >= range.Minimum && w <= range.Maximum && TopoUtil.PointOnFace(face, curve.Evaluate(w));
        const int n = 64;
        bool previous = In(range.Minimum);
        for (int i = 1; i <= n; i++)
        {
            double w = range.Minimum + span * i / n;
            bool here = In(w);
            if (previous && here && In(w - span / (2 * n)))
                return true;
            previous = here;
        }
        foreach (var hit in found)
        {
            double w = hit.CurveParameter;
            if (In(w - span / 100) && In(w + span / 100) && In(w - span / 200) && In(w + span / 200))
                return true;
        }
        return false;
    }

    internal static void CheckFraction(double fraction, string name)
    {
        if (!(fraction >= 0 && fraction <= 1))
            throw new ArgumentException($"A fraction is from 0 to 1, not {fraction.ToString(CultureInfo.InvariantCulture)}.", name);
    }

    // The axis's direction, the reference made square to it, and the third direction of a right-handed frame
    private static (Vector3D A, Vector3D X, Vector3D Y) Basis(Axis3D axis, Vector3D reference)
    {
        double length = reference.Magnitude;
        if (!(length > 0) || !double.IsFinite(length))
            throw new ArgumentException("The reference direction must have a finite length more than 0.", nameof(reference));
        Vector3D a = axis.Direction;
        var x = reference - a * a.Dot(reference);
        if (!(x.Magnitude > 1e-9 * length))
            throw new ArgumentException("The reference direction lies along the axis, so it says no direction round it.", nameof(reference));
        x = x.Normalized();
        return (a, x, a.Cross(x));
    }

    // Cosine and sine, exact at quarter turns, so a point a whole or quarter turn round lies exactly where it should
    internal static (double Cos, double Sin) CosSin(Angle angle, string name)
    {
        double degrees = angle.Degrees;
        if (!double.IsFinite(degrees))
            throw new ArgumentException("The angle must be finite.", name);
        double turn = degrees - 360 * Math.Floor(degrees / 360);
        return turn switch
        {
            0 or 360 => (1, 0),
            90 => (0, 1),
            180 => (-1, 0),
            270 => (0, -1),
            _ => (Math.Cos(angle.Radians), Math.Sin(angle.Radians)),
        };
    }

    /// <summary>
    /// A curve walked by arc length: an edge as it runs, or a wire's edges one after another as they run in it (decision
    /// 84001). Positions on it are fractions of its whole length.
    /// </summary>
    internal sealed class Walk
    {
        private readonly Edge[] _edges;
        private readonly double[] _lengths;
        private readonly double _total;

        private Walk(Edge[] edges, bool closed)
        {
            _edges = edges;
            _lengths = [.. edges.Select(e => e.Length)];
            _total = _lengths.Sum();
            IsClosed = closed;
        }

        internal bool IsClosed { get; }

        internal static Walk Of(Edge edge, string name)
        {
            if (edge.IsDefault || edge.IsEmpty)
                throw new ArgumentException("The edge is empty.", name);
            return new Walk([edge], edge.IsClosed);
        }

        internal static Walk Of(Wire wire, string name)
        {
            if (wire.IsDefault || wire.IsEmpty)
                throw new ArgumentException("The wire is empty.", name);
            var edges = wire.Edges().ToArray();
            if (edges.Length == 0)
                throw new ArgumentException("The wire has no edges.", name);
            return new Walk(edges, wire.IsClosed);
        }

        /// <summary>The point at a fraction of the whole length.</summary>
        internal Point3D At(double fraction)
        {
            if (_edges.Length == 1)
                return PointOf(_edges[0], fraction);
            double distance = fraction * _total;
            double before = 0;
            for (int i = 0; i < _edges.Length; i++)
            {
                if (_lengths[i] <= 0)
                    continue;
                if (distance <= before + _lengths[i] || i == _edges.Length - 1)
                    return PointOf(_edges[i], Math.Clamp((distance - before) / _lengths[i], 0, 1));
                before += _lengths[i];
            }
            return _edges[^1].EndPoint();
        }

        // The point at a fraction of an edge's length, its ends exactly: the kernel's arc-length inverse settles to 1e-9, so
        // PositionAt(1) on a full ellipse can miss the end by 1e-10 of the length
        internal static Point3D PointOf(Edge edge, double fraction) =>
            fraction <= 0 ? edge.StartPoint() : fraction >= 1 ? edge.EndPoint() : edge.PositionAt(fraction);

        /// <summary>The fraction of the whole length at <paramref name="fraction"/> of the way from one point on it to another.</summary>
        internal double Between(Point3D from, Point3D to, double fraction)
        {
            double a = FractionOf(from, 0), b = FractionOf(to, 1);
            if (!IsClosed)
                return a + fraction * (b - a);
            double span = b - a;
            span -= Math.Floor(span);
            double g = a + fraction * span;
            return g >= 1 ? g - 1 : g;
        }

        /// <summary>The fraction of the whole length at a point on the curve.</summary>
        internal double FractionOf(Point3D point, int which)
        {
            int best = -1;
            double nearest = double.MaxValue;
            for (int i = 0; i < _edges.Length; i++)
            {
                double d = _edges[i].DistanceTo(point);
                if (d < nearest)
                    (nearest, best) = (d, i);
            }
            double allowed = Math.Max(Constants.Tolerance, _edges[best].Tolerance);
            if (!(nearest <= allowed))
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PointNotOnCurve, string.Create(CultureInfo.InvariantCulture,
                        $"The {(which switch { 0 => "first point", 1 => "second point", _ => "point" })}, {point.Describe()}, is {nearest:G6} from the curve; it must be on it (within {allowed:G3})."))
                    .WithValue("distance", nearest).WithValue("which", Math.Max(which, 0)).WithShapes([.. _edges])]);
            double before = 0;
            for (int i = 0; i < best; i++)
                before += _lengths[i];
            return (before + EdgeFraction(_edges[best], point) * _lengths[best]) / _total;
        }

        // The fraction of an edge's length, as it runs, at a point on it: at a vertex its own parameter, else the nearest
        // point of its curve (not ParamAtPoint, whose search rounds to six digits)
        internal static double EdgeFraction(Edge edge, Point3D point)
        {
            var curve = edge.AsCurve();
            var (min, max) = (curve.Range.Minimum, curve.Range.Maximum);
            double u;
            // A closed edge's seam is its start: 0
            if (edge.StartPoint().DistanceTo(point) <= Constants.Tolerance)
                return 0;
            if (edge.EndPoint().DistanceTo(point) <= Constants.Tolerance)
                return 1;
            if (!edge.TryGetCurve(out var placed, out _) || !placed.TryProjectNearest(point, out var nearest))
                throw Failures.Expected(DiagnosticCode.NotConverged, "The point couldn't be projected onto the edge's curve.", shapes: edge);
            u = nearest.Parameter;
            if (curve.IsPeriodic)
                u = min + Numerics.FloorMod(u - min, curve.Period);
            u = Math.Clamp(u, min, max);
            double s = curve.LengthBetween(min, u) / curve.Length;
            return edge.IsForward ? s : 1 - s;
        }
    }
}
