using System.Collections.Immutable;
using System.Globalization;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// Points fixed in space, derived from geometry and numbers: the points 3D curves, rails and sweep paths run through
/// (decisions 3411 and 3412). There is no solving: each is found from what it is given, and a failure where geometry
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
    /// <paramref name="to"/> is further from the edge than its tolerance or <see cref="Constants.Tolerance"/>, or
    /// <see cref="ModelingDiagnostics.NotMeasurable"/>, where the edge passes one of them more than once (it crosses itself
    /// there, or a wire runs along the seam of a face that closes on itself), so the way between them isn't known.</returns>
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
            throw new LayerArgumentException("The face is empty.", nameof(face));
        return Failures.Try(() =>
        {
            var point = face.PositionAt(u, v);
            if (!InFace(face, point))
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
            throw new LayerArgumentException($"The radius must be finite and not less than 0, not {radius.ToString(CultureInfo.InvariantCulture)}.", nameof(radius));
        if (!double.IsFinite(along))
            throw new LayerArgumentException("The distance along the axis must be finite.", nameof(along));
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
            throw new LayerArgumentException($"The radius must be finite and not less than 0, not {radius.ToString(CultureInfo.InvariantCulture)}.", nameof(radius));
        if (!double.IsFinite(elevation.Degrees) || elevation.Degrees is < -90 or > 90)
            throw new LayerArgumentException($"The elevation must be from -90° to 90°, not {elevation}.", nameof(elevation));
        var (a, x, y) = Basis(axis, reference);
        var (cosA, sinA) = CosSin(azimuth, nameof(azimuth));
        var (cosE, sinE) = CosSin(elevation, nameof(elevation));
        return axis.Origin + ((x * cosA + y * sinA) * cosE + a * sinE) * radius;
    }

    /// <summary>
    /// Every place where the edge meets the face (as trimmed, its edges included) within the tolerance T,
    /// <see cref="Constants.Tolerance"/> unless <paramref name="options"/> sets its <c>Tolerance</c>: each crossing, touch and stretch
    /// with its extent, certified (the kernel's <c>edge.FindMeetings(face, options)</c>, decision 3223). No place within T is
    /// left out, and none further than 1.1T is given, but a meeting within an edge's or vertex's own larger tolerance of the
    /// face's boundary counts (flagged <c>OnBoundary</c>, its true distance given), as the face's classifier takes it. A run
    /// longer than <c>StretchLength</c> (1000 × T) is a stretch; its side is taken at its ends. Two crossings closer than
    /// rounding can tell (about 1e-13 apart at unit scale) read as one touch, its extent measured.
    /// </summary>
    /// <returns>The meetings in order along the edge's curve; or a failure where the work or depth limit was reached
    /// (<c>measurement.intersection-unsettled</c>), the face's classifier couldn't decide (<c>-undecided</c>), or a curve or
    /// surface is of a kind not yet certified (<c>-unsupported</c>). Never a partial answer.</returns>
    /// <exception cref="ArgumentException">The edge or face is empty, the edge is degenerate, or an option is out of range.</exception>
    public static Result<ImmutableArray<EdgeFaceMeeting>> Intersections(Edge edge, Face face, MeetingOptions? options = null)
    {
        if (edge.IsDefault || edge.IsEmpty)
            throw new LayerArgumentException("The edge is empty.", nameof(edge));
        if (face.IsDefault || face.IsEmpty)
            throw new LayerArgumentException("The face is empty.", nameof(face));
        // The options' other settings kept, their tolerance Kerf.Modeling's where they leave it unset (review 1's S4)
        options ??= new MeetingOptions();
        return edge.FindMeetings(face, options with { Tolerance = options.Tolerance ?? Constants.Tolerance });
    }

    /// <summary>
    /// The one point where the edge crosses or touches the face (<see cref="Intersections"/> at
    /// <see cref="Constants.Tolerance"/>): a crossing's point, or a touch's nearest place.
    /// </summary>
    /// <returns>The point; or a failure, <see cref="ModelingDiagnostics.IntersectionCount"/>, where there isn't exactly one
    /// crossing or touch and no stretch (values <c>crossings</c>, <c>touches</c>, <c>stretches</c>); or
    /// <see cref="Intersections"/>' own failure.</returns>
    /// <exception cref="ArgumentException">The edge or face is empty, or the edge is degenerate.</exception>
    public static Result<Point3D> Intersection(Edge edge, Face face)
    {
        var all = Intersections(edge, face);
        if (!all.TryGetValue(out var meetings))
            return Result<Point3D>.Failure(all.Diagnostics);
        int crossings = meetings.Count(m => m.Kind == MeetingKind.Crossing), touches = meetings.Count(m => m.Kind == MeetingKind.Touch);
        int stretches = meetings.Length - crossings - touches;
        if (crossings + touches == 1 && stretches == 0)
            return Result<Point3D>.Success(meetings[0].Point.Point, all.Diagnostics);
        return Result<Point3D>.Failure(Diagnostic.Error(ModelingDiagnostics.IntersectionCount, string.Create(CultureInfo.InvariantCulture,
                $"The edge meets the face in {crossings} crossing{(crossings == 1 ? "" : "s")}, {touches} touch{(touches == 1 ? "" : "es")} and {stretches} stretch{(stretches == 1 ? "" : "es")}; one crossing or touch was asked for."))
            .WithValue("crossings", crossings).WithValue("touches", touches).WithValue("stretches", stretches).WithShapes([edge, face]));
    }

    // Whether a point is on the face, its boundary included, within the tolerance: by its distance from the face. The kernel's
    // point classifier (TopoUtil.PointOnFace) takes a point a billionth off a cylindrical face as off it whatever the
    // tolerance asked
    private static bool InFace(Face face, Point3D point) => face.DistanceTo(point) <= Constants.Tolerance;

    internal static void CheckFraction(double fraction, string name)
    {
        if (!(fraction >= 0 && fraction <= 1))
            throw new LayerArgumentException($"A fraction is from 0 to 1, not {fraction.ToString(CultureInfo.InvariantCulture)}.", name);
    }

    // The axis's direction, the reference made square to it, and the third direction of a right-handed frame
    private static (Vector3D A, Vector3D X, Vector3D Y) Basis(Axis3D axis, Vector3D reference)
    {
        double length = reference.Magnitude;
        if (!(length > 0) || !double.IsFinite(length))
            throw new LayerArgumentException("The reference direction must have a finite length more than 0.", nameof(reference));
        Vector3D a = axis.Direction;
        var x = reference - a * a.Dot(reference);
        if (!(x.Magnitude > 1e-9 * length))
            throw new LayerArgumentException("The reference direction lies along the axis, so it says no direction round it.", nameof(reference));
        x = x.Normalized();
        return (a, x, a.Cross(x));
    }

    // Cosine and sine, exact at quarter turns, so a point a whole or quarter turn round lies exactly where it should
    internal static (double Cos, double Sin) CosSin(Angle angle, string name)
    {
        double degrees = angle.Degrees;
        if (!double.IsFinite(degrees))
            throw new LayerArgumentException("The angle must be finite.", name);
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
    /// 3411). Positions on it are fractions of its whole length.
    /// </summary>
    internal sealed class Walk
    {
        private readonly Edge[] _edges;
        private readonly double[] _lengths;
        private readonly double _total;

        private readonly Shape _shape;

        private Walk(Shape shape, Edge[] edges, bool closed)
        {
            _shape = shape;
            _edges = edges;
            _lengths = [.. edges.Select(e => e.Length)];
            _total = _lengths.Sum();
            IsClosed = closed;
        }

        internal bool IsClosed { get; }

        internal static Walk Of(Edge edge, string name)
        {
            if (edge.IsDefault || edge.IsEmpty)
                throw new LayerArgumentException("The edge is empty.", name);
            return new Walk(edge, [edge], edge.IsClosed);
        }

        internal static Walk Of(Wire wire, string name)
        {
            if (wire.IsDefault || wire.IsEmpty)
                throw new LayerArgumentException("The wire is empty.", name);
            var edges = wire.Edges().ToArray();
            if (edges.Length == 0)
                throw new LayerArgumentException("The wire has no edges.", name);
            return new Walk(wire, edges, wire.IsClosed);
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
            if (CurvePlaces.Several(_edges, IsClosed, point) is { } places)
                throw CurvePlaces.Ambiguous(_shape, point, places, "the way between the points");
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
