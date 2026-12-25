using System.Collections.Immutable;
using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// A point a <see cref="Spline"/> passes through, with what its tangent does there (decision 3413): free where
/// <see cref="Tangents"/> is empty; otherwise every condition holds at once, measured on the curve to 1e-9 rad.
/// </summary>
/// <param name="Point">The point the spline passes through, exactly.</param>
public sealed record SplinePoint(Point3D Point)
{
    /// <summary>The conditions on the spline's tangent at the point, all at once; none leaves it free.</summary>
    public ImmutableArray<SplineTangent> Tangents { get; init; } = [];

    /// <summary>
    /// How strongly a tangent condition pulls the curve: the length of its tangent, the curve's speed there in its
    /// chord-length parametrization (where 1 is about the speed of a curve drawn evenly through its points); smaller turns
    /// tighter at the point, larger carries the direction further. Null (the default) is 1 on a closed spline (decision 84507);
    /// on an open one, a length taken from the points near it: that of the quadratic through three of them, the part of its
    /// derivative along the tangent plus the part across it. That is about 1, but not exactly, and the same however the points
    /// and the tangent are turned together (kernel decision 3652; build123d's changes with the turn, unless the tangent lies
    /// along an axis). More than 0 and finite where given.
    /// Meaningless at a free point. This weight is a tangent's length scale, as a <see cref="BridgeEnd.Weight"/> is; it is
    /// not a NURBS (rational) weight, as <see cref="BSpline"/>'s and <see cref="Bezier"/>'s weights are.
    /// </summary>
    public double? Weight { get; init; }

    /// <summary>The point with one more condition on its tangent.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="tangent"/> is null.</exception>
    public SplinePoint With(SplineTangent tangent)
    {
        LayerArgumentNullException.ThrowIfNull(tangent);
        return this with { Tangents = (Tangents.IsDefault ? [] : Tangents).Add(tangent) };
    }

    /// <summary>A free point.</summary>
    public static implicit operator SplinePoint(Point3D point) => new(point);

    /// <summary>Whether the two are the same: the same point, conditions in order, and weight.</summary>
    public bool Equals(SplinePoint? other) =>
        other is not null && Point.Equals(other.Point) && Weight == other.Weight
        && (Tangents.IsDefault ? [] : Tangents).SequenceEqual(other.Tangents.IsDefault ? [] : other.Tangents);

    /// <inheritdoc/>
    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Point);
        hash.Add(Weight);
        foreach (var t in Tangents.IsDefault ? [] : Tangents)
            hash.Add(t);
        return hash.ToHashCode();
    }
}

/// <summary>
/// A condition on a <see cref="Spline"/>'s tangent at one of its <see cref="SplinePoint"/>s (decision 3413). A direction
/// (<see cref="Along"/>, <see cref="PerpendicularTo"/>) fixes it; a plane (<see cref="TangentTo"/>,
/// <see cref="TangentToFace"/>) keeps it in that plane, the curve choosing the direction within it.
/// </summary>
public abstract record SplineTangent
{
    private protected SplineTangent() { }

    /// <summary>The curve leaves the point along <paramref name="Direction"/> (its sign counts).</summary>
    /// <param name="Direction">Any length but zero.</param>
    public sealed record Along(Vector3D Direction) : SplineTangent;

    /// <summary>
    /// The curve's direction lies in the plane (parallel to it; the point need not be on it). Within the plane, it is the
    /// direction the curve takes without this condition (its other conditions kept), projected into the plane.
    /// </summary>
    public sealed record TangentTo(Frame3D Plane) : SplineTangent;

    /// <summary>
    /// The curve leaves the point square to the plane, along the plane's normal (its <c>ZDirection</c>), never against
    /// it: reverse the frame for the other side.
    /// </summary>
    public sealed record PerpendicularTo(Frame3D Plane) : SplineTangent;

    /// <summary>
    /// The curve's direction lies in the face's tangent plane at the point, which must be on the face (within 1e-6); within
    /// that plane, as for <see cref="TangentTo"/>.
    /// </summary>
    public sealed record TangentToFace(Face Face) : SplineTangent;
}

/// <summary>
/// A spline through points, in order, exactly, with conditions on its tangent at any of them
/// (<see cref="SplinePoint"/>; decisions 3413 and 3414).
/// </summary>
public class Spline : BaseEdgeObject
{
    // The shape its points made, so a placed copy maps them and a copy around other geometry is known (decision 3415)
    private readonly Shape _made;

    /// <summary>
    /// <see cref="Spline"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error.
    /// </summary>
    /// <remarks>
    /// A failure is <see cref="ModelingDiagnostics.SplinePointsCoincident"/> (two points in a row, or the last and first of a
    /// periodic one, closer than 1e-6), <see cref="ModelingDiagnostics.SplineTangentsConflict"/> (conditions at a point that
    /// can't hold together), <see cref="ModelingDiagnostics.SplineTangentUndefined"/> (a plane condition where the curve
    /// would run square to the plane, so no direction in it is the curve's), <see cref="ModelingDiagnostics.PointNotOnFace"/>
    /// (a <see cref="SplineTangent.TangentToFace"/> point off its face), or <see cref="ModelingDiagnostics.SplineFailed"/>.
    /// </remarks>
    /// <exception cref="ArgumentException">Fewer than two points (three if periodic), a point that isn't finite, a weight
    /// that isn't more than 0 and finite, an <see cref="SplineTangent.Along"/> of no length, or a null condition.</exception>
    public static Result<Spline> Make(IEnumerable<SplinePoint> points, bool periodic = false) =>
        Failures.Try(() => new Spline(points, periodic));

    /// <summary>
    /// A spline through the points in order, with the tangent conditions they carry; closed if <paramref name="periodic"/>
    /// (give the first point once): the same curve whichever point comes first, its bend running on over the first as over
    /// every other free point (decision 84507; until 0.14 it broke there). Each point is on the curve within 1e-9 of the
    /// points' extent (or, far from the origin, what their coordinates round by), and each condition holds within 1e-9 rad.
    /// Where any point has a condition both are measured, and a miss is a failure, never a curve; through free points alone
    /// the poles are worked out to pass through them, and not measured again. Through two points with a tangent at one alone,
    /// the curve comes to a stop at the other, its derivative zero there, said with the note
    /// <see cref="ModelingDiagnostics.SplineEndStops"/> (decision 3676).
    /// </summary>
    /// <exception cref="ArgumentException">As for <see cref="Make(IEnumerable{SplinePoint}, bool)"/>.</exception>
    /// <exception cref="ModelingException">As the failures of <see cref="Make(IEnumerable{SplinePoint}, bool)"/>.</exception>
    public Spline(IEnumerable<SplinePoint> points, bool periodic = false)
        : this(Checked(points, periodic), periodic)
    {
    }

    private Spline(ImmutableArray<SplinePoint> points, bool periodic)
        : base(() => Failures.Building(() => "spline", () =>
        {
            var edge = SplineBuilder.Build(points, periodic);
            QuietChecks.SplineEnds(points, periodic);
            return edge;
        }))
    {
        Points = points;
        IsPeriodic = periodic;
        _made = Shape;
    }

    /// <summary>
    /// <see cref="Spline"/> through free points as a result rather than an exception (decision 3037).
    /// </summary>
    /// <exception cref="ArgumentException">Fewer than two points (three if periodic), or a point that isn't finite.</exception>
    public static Result<Spline> Make(IEnumerable<Point3D> points, bool periodic = false) =>
        Failures.Try(() => new Spline(points, periodic));

    /// <summary>A spline through the points, periodic (closed) if <paramref name="periodic"/>: then the same curve whichever
    /// point comes first (decision 84507).</summary>
    /// <exception cref="ArgumentException">Fewer than two points (three if periodic), or a point that isn't finite.</exception>
    public Spline(IEnumerable<Point3D> points, bool periodic = false)
        : this(Checked((points ?? throw new LayerArgumentNullException(nameof(points))).Select(p => new SplinePoint(p)), periodic), periodic)
    {
    }

    /// <summary><see cref="Spline"/> through free points as a result rather than an exception (decision 3037).</summary>
    /// <exception cref="ArgumentException">Fewer than two points, or a point that isn't finite.</exception>
    public static Result<Spline> Make(params Point3D[] points) =>
        Failures.Try(() => new Spline(points));

    /// <summary>A spline through the points.</summary>
    /// <exception cref="ArgumentException">Fewer than two points, or a point that isn't finite.</exception>
    public Spline(params Point3D[] points) : this((IEnumerable<Point3D>)points) { }

    /// <summary>The points it was made through, with their conditions, as given (where it was made: see <see cref="PointsHere"/>).</summary>
    public ImmutableArray<SplinePoint> Points { get; }

    /// <summary>Whether it was made periodic: closed, its bend running on through its first point (its direction alone, where that point has a tangent).</summary>
    public bool IsPeriodic { get; }

    /// <summary>
    /// The points as they are where the spline is now: mapped by the placement it has been moved by; null where its shape
    /// is no longer the one they made or a placement of it (an operation changed it).
    /// </summary>
    internal ImmutableArray<SplinePoint>? PointsHere()
    {
        if (this.IsEmpty || !Shape.SharesGeometryWith(_made))
            return null;
        if (TopoUtil.IsSamePlacement(_made.Placement, Shape.Placement))
            return Points;
        // A placement mirrors or turns the frame-free points as it moves the shape; its frames and faces move with it
        var move = Shape.Placement.Multiplied(_made.Placement.Inverted());
        var transform = move.Transform;
        return [.. Points.Select(p => p with
        {
            Point = p.Point.Transformed(transform),
            Tangents = [.. (p.Tangents.IsDefault ? [] : p.Tangents).Select(t => t switch
            {
                SplineTangent.Along a => new SplineTangent.Along(a.Direction.Transformed(transform)),
                SplineTangent.TangentTo t2 => new SplineTangent.TangentTo(t2.Plane.Transformed(transform)),
                SplineTangent.PerpendicularTo p2 => new SplineTangent.PerpendicularTo(p2.Plane.Transformed(transform)),
                SplineTangent.TangentToFace f => (SplineTangent)new SplineTangent.TangentToFace(f.Face.Moved(move)),
                _ => t,
            })],
        })];
    }

    private static ImmutableArray<SplinePoint> Checked(IEnumerable<SplinePoint> points, bool periodic)
    {
        LayerArgumentNullException.ThrowIfNull(points);
        var list = points.ToImmutableArray();
        int least = periodic ? 3 : 2;
        if (list.Length < least)
            throw new LayerArgumentException($"A {(periodic ? "periodic " : "")}spline needs at least {least} points, not {list.Length}.", nameof(points));
        for (int i = 0; i < list.Length; i++)
        {
            var p = list[i] ?? throw new LayerArgumentException($"Point {i} is null.", nameof(points));
            if (!double.IsFinite(p.Point.X) || !double.IsFinite(p.Point.Y) || !double.IsFinite(p.Point.Z))
                throw new LayerArgumentException($"Point {i} isn't finite: {p.Point}.", nameof(points));
            if (p.Weight is { } w && (!(w > 0) || !double.IsFinite(w)))
                throw new LayerArgumentException($"Point {i}'s weight must be more than 0 and finite, not {w.ToString(CultureInfo.InvariantCulture)}.", nameof(points));
            foreach (var t in p.Tangents.IsDefault ? [] : p.Tangents)
            {
                switch (t)
                {
                    case null:
                        throw new LayerArgumentException($"Point {i} has a null tangent condition.", nameof(points));
                    case SplineTangent.Along a when !(a.Direction.Magnitude > 0) || !double.IsFinite(a.Direction.Magnitude):
                        throw new LayerArgumentException($"Point {i}'s Along direction must have a finite length more than 0.", nameof(points));
                    case SplineTangent.TangentToFace f when f.Face.IsDefault || f.Face.IsEmpty:
                        throw new LayerArgumentException($"Point {i}'s TangentToFace has an empty face.", nameof(points));
                }
            }
        }
        return list;
    }
}

/// <summary>How a <see cref="Spline"/> is made from its points and conditions, and checked (decision 3413).</summary>
internal static class SplineBuilder
{
    /// <summary>The most the curve's tangent may differ from a condition, measured, in radians.</summary>
    internal const double AngleBound = 1e-9;

    /// <summary>The most a point may be off the curve, as a fraction of the points' extent, measured.</summary>
    internal const double DeviationBound = 1e-9;

    // Under this fraction of its length, a free tangent projected into a plane has no direction there
    private const double Undefined = 1e-6;

    /// <summary>A derivative by chord length, about 1 where a curve runs on, under which the curve has stopped: what is left
    /// is rounding, and points anywhere.</summary>
    internal const double Stopped = 1e-9;

    internal static Edge Build(ImmutableArray<SplinePoint> points, bool periodic) => BuildWithParameters(points, periodic, plainWhereFree: true).Edge;

    /// <summary>
    /// The spline's edge, and the parameter of each point on it: chord length, given to the kernel, except that free points
    /// alone, not closed, make the kernel's spline as it always has where <paramref name="plainWhereFree"/> (its parameters are then
    /// the kernel's own, and those returned are only the chord lengths).
    /// </summary>
    internal static (Edge Edge, double[] Parameters) BuildWithParameters(ImmutableArray<SplinePoint> points, bool periodic, bool plainWhereFree = false)
    {
        var at = points.Select(p => p.Point).ToList();
        for (int i = 1; i < at.Count + (periodic ? 1 : 0); i++)
        {
            var a = at[i - 1];
            var b = at[i % at.Count];
            double d = a.DistanceTo(b);
            if (d <= Constants.Tolerance)
                throw Coincident(i % at.Count, i - 1, d, periodic && i == at.Count);
        }

        // Free points only, open: the kernel's spline as it has always been made. A closed one is Kerf's own (EvenLoop)
        if (plainWhereFree && !periodic && points.All(p => p.Tangents.IsDefaultOrEmpty))
        {
            var plain = ShapeBuilders.SplineEdge(at);
            return (plain, ChordLength(at, periodic: false));
        }

        var parameters = ChordLength(at, periodic);
        // Evaluating a cubic takes the cube of its parameters: past a range of about 1e102 a closed curve came out as NaN
        if (!double.IsFinite(periodic ? 8 * parameters[^1] * parameters[^1] * parameters[^1] : parameters[^1]))
            throw Failures.Expected(ModelingDiagnostics.SplineFailed, "The spline's points are too far apart for a curve through them to be worked out.");
        // Fixed directions first; the planes then take the direction the curve takes with those alone
        var directions = new Vector3D?[points.Length];
        var planes = new List<(Vector3D Normal, string What)>[points.Length];
        bool anyPlane = false;
        for (int i = 0; i < points.Length; i++)
        {
            var (fixedDirection, normals) = Conditions(points[i], i);
            directions[i] = fixedDirection;
            planes[i] = normals;
            anyPlane |= fixedDirection is null && normals.Count > 0;
        }
        if (anyPlane)
        {
            // Through two points the kernel's curve stands still at a free end, so its derivative there is rounding and points
            // anywhere (decision 3652): the direction there is that of the quadratic through both, leaving the other end
            // along its tangent where that is fixed, else of the line between them
            var curve = at.Count == 2 ? null : Interpolate(at, directions, points, parameters, periodic).AsCurve();
            var fixedOnes = directions.ToArray();
            for (int i = 0; i < points.Length; i++)
                if (fixedOnes[i] is null && planes[i].Count > 0)
                    directions[i] = InPlanes(planes[i], curve?.Derivative(parameters[i], 1) ?? AcrossTwo(i), i);

            Vector3D AcrossTwo(int i)
            {
                var chord = (at[1] - at[0]) / parameters[1];
                return fixedOnes[1 - i] is { } other ? chord * 2 - other * (points[1 - i].Weight ?? NaturalLengths(at, fixedOnes, parameters).Lengths[1 - i]) : chord;
            }
        }
        var edge = Interpolate(at, directions, points, parameters, periodic);
        // A closed spline through free points alone isn't measured: its poles are sums of the points and derivatives, and
        // measuring them took as long as making the curve. Tests measure it, far out and with uneven steps
        if (!plainWhereFree || directions.Any(d => d is not null))
            Measure(edge, points, directions, parameters, periodic);
        return (edge, parameters);
    }

    private static readonly List<(Vector3D Normal, string What)> NoPlanes = [];

    // The conditions at a point: the one direction they fix (checked against each other and the planes), and the planes
    private static (Vector3D? Direction, List<(Vector3D Normal, string What)> Planes) Conditions(SplinePoint point, int index)
    {
        if (point.Tangents.IsDefaultOrEmpty)
            return (null, NoPlanes);
        Vector3D? direction = null;
        string? directionWhat = null;
        var planes = new List<(Vector3D, string)>();
        foreach (var t in point.Tangents)
        {
            Vector3D? d = null;
            string what;
            switch (t)
            {
                case SplineTangent.Along a:
                    d = a.Direction.Normalized();
                    what = "Along";
                    break;
                case SplineTangent.PerpendicularTo p:
                    d = (Vector3D)p.Plane.ZDirection;
                    what = "PerpendicularTo";
                    break;
                case SplineTangent.TangentTo p:
                    planes.Add(((Vector3D)p.Plane.ZDirection, "TangentTo"));
                    continue;
                case SplineTangent.TangentToFace f:
                {
                    double off = f.Face.DistanceTo(point.Point);
                    if (off > Constants.Tolerance)
                        throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PointNotOnFace, string.Create(CultureInfo.InvariantCulture,
                                $"Point {index} of the spline is {off:G6} from the face its TangentToFace names; it must be on the face (within {Constants.Tolerance:G3})."))
                            .WithValue("point", index).WithValue("distance", off).WithShapes([f.Face])]);
                    planes.Add((f.Face.NormalAt(point.Point), "TangentToFace"));
                    continue;
                }
                default:
                    continue;
            }
            if (direction is { } had)
            {
                double angle = AngleBetween(had, d.Value);
                if (angle > AngleBound)
                    throw Conflict(index, angle, $"its {directionWhat} and {what} conditions point {Degrees(angle)} apart");
            }
            else
            {
                direction = d;
                directionWhat = what;
            }
        }
        if (direction is { } fixedDirection)
            foreach (var (normal, what) in planes)
            {
                double angle = Math.Abs(Math.PI / 2 - AngleBetween(fixedDirection, normal));
                if (angle > AngleBound)
                    throw Conflict(index, angle, $"its {directionWhat} direction leaves the plane of its {what} condition at {Degrees(angle)}");
            }
        return (direction, planes);
    }

    // The direction in every plane nearest the curve's own (free) direction
    private static Vector3D InPlanes(List<(Vector3D Normal, string What)> planes, Vector3D free, int index)
    {
        // The curve's speed is about 1 where it runs on: where it stops, to turn straight back, what is left is rounding
        if (!(free.Magnitude > Stopped))
            throw Undefinedness(index, "the curve stops there and turns straight back, so it has no direction to take into the plane");
        var n0 = planes[0].Normal.Normalized();
        // The plane least parallel to the first fixes a line with it
        Vector3D? line = null;
        double best = 0;
        foreach (var (normal, _) in planes.Skip(1))
        {
            var cross = n0.Cross(normal.Normalized());
            if (cross.Magnitude > best)
            {
                best = cross.Magnitude;
                line = cross;
            }
        }
        Vector3D direction;
        if (line is { } l && best > AngleBound)
        {
            var unit = l.Normalized();
            double along = unit.Dot(free);
            if (Math.Abs(along) <= Undefined * free.Magnitude)
                throw Undefinedness(index, "the planes of its conditions meet along a line square to the direction the curve takes there");
            direction = along > 0 ? unit : -unit;
            foreach (var (normal, what) in planes)
            {
                double angle = Math.Abs(Math.PI / 2 - AngleBetween(direction, normal));
                if (angle > AngleBound)
                    throw Conflict(index, angle, $"the planes of its conditions have no common direction: the {what} plane is {Degrees(angle)} off the line the others meet in");
            }
            return direction;
        }
        var projected = free - n0 * n0.Dot(free);
        if (!(projected.Magnitude > Undefined * free.Magnitude))
            throw Undefinedness(index, "the curve runs square to the plane of its condition there, so no direction in the plane is the curve's");
        return projected.Normalized();
    }

    private static Edge Interpolate(List<Point3D> at, Vector3D?[] directions, ImmutableArray<SplinePoint> points, double[] parameters, bool periodic)
    {
        if (periodic)
            return EvenLoop(at, directions, points, parameters);
        // Every condition at its natural length, and the kernel's scaling gives that length (as it does along an axis): the
        // kernel scales them, as it always has. Otherwise each has its weight, or its natural length
        var (lengths, asKernel) = NaturalLengths(at, directions, parameters);
        bool natural = asKernel && Enumerable.Range(0, at.Count).All(i => directions[i] is null || points[i].Weight is null);
        var tangents = ImmutableArray.CreateRange(Enumerable.Range(0, at.Count).Select(i =>
            directions[i] is not { } d ? Vector3D.Zero : natural ? d : d * (points[i].Weight ?? lengths[i])));
        var options = new InterpolationOptions
        {
            Tangents = tangents,
            ScaleTangents = natural,
            Parameters = [.. parameters],
            Tolerance = Constants.Tolerance,
        };
        var interpolated = BSplineCurve3D.Interpolate([.. at], options);
        if (!interpolated.TryKeep(out var curve))
            throw Failures.Expected(ModelingDiagnostics.SplineFailed, "No B-spline passes through the points with those tangents.", interpolated.Diagnostics);
        return EdgeExtensions.FromCurve(curve);
    }

    /// <summary>
    /// The closed cubic through the points, the same curve whichever comes first (decision 84507): its bend (second
    /// derivative) runs on over every free point, the first too, and over a point with a tangent its direction does.
    /// </summary>
    /// <remarks>
    /// The kernel's periodic interpolation (OCCT's) takes the first point's tangent from the first four points and holds it,
    /// so the bend jumped there and the curve depended on where it began. Here the derivatives at all the points are solved for
    /// together. The curve is held as the kernel's was: the same knots, chord lengths, the first of them double.
    /// </remarks>
    private static Edge EvenLoop(List<Point3D> at, Vector3D?[] directions, ImmutableArray<SplinePoint> points, double[] parameters)
    {
        int n = at.Count;
        // From each point to the next: the step in the parameter, and the slope of the chord
        var steps = new double[n];
        var slopes = new Vector3D[n];
        for (int i = 0; i < n; i++)
        {
            steps[i] = parameters[i + 1] - parameters[i];
            slopes[i] = (at[i + 1 < n ? i + 1 : 0] - at[i]) / steps[i];
        }
        // At a free point, the derivative there of the quadratic through it and its neighbours, which the solution starts from. At
        // one with a direction, its weight, or 1, the speed of a curve that runs evenly by chord length: it is the same from
        // any start, and never nothing, as the quadratic's is where the points either side of a tip draw together
        var derivatives = new Vector3D[n];
        for (int i = 0; i < n; i++)
        {
            int last = i == 0 ? n - 1 : i - 1;
            derivatives[i] = directions[i] is { } d ? d * (points[i].Weight ?? 1) : (slopes[last] * steps[i] + slopes[i] * steps[last]) / (steps[last] + steps[i]);
        }
        SolveRound(derivatives, directions, steps);

        // The poles, each the polar form of a cubic piece at the three knots it stands over: the first knot double, a point
        // with a tangent double, the others single
        var multiplicities = new int[n + 1];
        int count = 0;
        for (int i = 0; i <= n; i++)
        {
            multiplicities[i] = i == 0 || i == n || directions[i] is not null ? 2 : 1;
            count += i < n ? multiplicities[i] : 0;
        }
        // The first piece uses first the pole over the last knot and the first one twice, which is made last
        var poles = new Point3D[count];
        int next = 1;
        for (int i = 0; i < n; i++)
        {
            // Over this knot twice and the next, where this knot is double: the piece's own Bézier pole beside its start
            if (multiplicities[i] == 2)
                poles[next++] = AfterStart(i);
            // Over this knot and the next two, or the next twice where that is double: from this piece or the one after it,
            // which give the same, the longer of them, which it is the less beyond
            int following = i + 1 < n ? i + 1 : 0;
            Point3D pole;
            if (multiplicities[i + 1] == 2)
                pole = BeforeEnd(i);
            else if (steps[i] >= steps[following])
                pole = AfterStart(i) + (BeforeEnd(i) - AfterStart(i)) * (1 + steps[following] / steps[i]);
            else
                pole = AfterStart(following) - (BeforeEnd(following) - AfterStart(following)) * (steps[i] / steps[following]);
            poles[next < count ? next++ : 0] = pole;
        }
        return EdgeExtensions.FromCurve(new BSplineCurve3D([.. poles], parameters, multiplicities, 3, periodic: true));

        // The Bézier poles of the piece from point i to the next, beside its start and its end
        Point3D AfterStart(int i) => at[i] + derivatives[i] * (steps[i] / 3);
        Point3D BeforeEnd(int i)
        {
            int end = i + 1 < n ? i + 1 : 0;
            return at[end] - derivatives[end] * (steps[i] / 3);
        }
    }

    // The derivatives at a closed spline's free points, those at points with a direction given; each free one's natural
    // derivative (its quadratic's) is given in its place. One equation for each free point,
    // that its bend is the same from both sides: its derivative and a half share of its neighbours' (each by the step on the
    // other side) make one and a half times its natural one. Each stands over its neighbours' shares, so elimination needs no
    // pivoting; the equations close round, which one more solution (Sherman and Morrison's) allows for
    private static void SolveRound(Vector3D[] derivatives, Vector3D?[] directions, double[] steps)
    {
        int n = derivatives.Length;
        if (n == 2)
        {
            // Out and back along one line: each is the other's only neighbour, and their natural derivatives are nothing
            for (int i = 0; i < 2; i++)
                if (directions[i] is null)
                    derivatives[i] = directions[1 - i] is null ? Vector3D.Zero : derivatives[1 - i] * -0.5;
            return;
        }
        double[] before = new double[n], after = new double[n], diagonal = new double[n], round = new double[n];
        for (int i = 0; i < n; i++)
        {
            diagonal[i] = 1;
            if (directions[i] is not null)
                continue;
            double last = steps[i == 0 ? n - 1 : i - 1];
            after[i] = 0.5 * last / (last + steps[i]);
            before[i] = 0.5 - after[i];
            derivatives[i] *= 1.5;
        }
        double first = before[0], end = after[n - 1];   // the two that close it round
        diagonal[0] += 1;
        diagonal[n - 1] += first * end;
        round[0] = -1;
        round[n - 1] = end;
        for (int i = 1; i < n; i++)
        {
            double f = before[i] / diagonal[i - 1];
            diagonal[i] -= f * after[i - 1];
            derivatives[i] -= derivatives[i - 1] * f;
            round[i] -= f * round[i - 1];
        }
        derivatives[n - 1] /= diagonal[n - 1];
        round[n - 1] /= diagonal[n - 1];
        for (int i = n - 2; i >= 0; i--)
        {
            derivatives[i] = (derivatives[i] - derivatives[i + 1] * after[i]) / diagonal[i];
            round[i] = (round[i] - after[i] * round[i + 1]) / diagonal[i];
        }
        var share = (derivatives[0] - derivatives[n - 1] * first) / (1 + round[0] - first * round[n - 1]);
        for (int i = 0; i < n; i++)
            derivatives[i] -= share * round[i];
    }

    // The natural length of each unit direction, and whether the kernel's scaling (GeomAPI_Interpolate's ScaleTangents)
    // gives every one of them. Both take the derivative of the quadratic (or, through two points, linear) Lagrange
    // interpolation of a window of points, which moves on by one at each tangent after the first and stops at the end. The
    // kernel takes its size as |x| + |y| + |z| over the direction's own, which changes as the model is turned (decision
    // 3652). Here it is the part along the direction plus the part across it: the same however the model is turned, and
    // the kernel's own where the direction lies along an axis and the derivative in a coordinate plane with it
    private static (double[] Lengths, bool AsKernel) NaturalLengths(List<Point3D> at, Vector3D?[] directions, double[] parameters)
    {
        int n = at.Count;
        int degree = n == 2 ? 1 : 2;
        var lengths = new double[n];
        bool asKernel = true;
        int index = 0;
        for (int i = 0; i < n; i++)
        {
            if (directions[i] is not { } d)
                continue;
            double u = parameters[i];
            var derivative = Vector3D.Zero;
            for (int j = 0; j <= degree; j++)
            {
                double tj = parameters[index + j];
                double sum = 0;
                for (int m = 0; m <= degree; m++)
                {
                    if (m == j)
                        continue;
                    double product = 1 / (tj - parameters[index + m]);
                    for (int k = 0; k <= degree; k++)
                        if (k != j && k != m)
                            product *= (u - parameters[index + k]) / (tj - parameters[index + k]);
                    sum += product;
                }
                derivative += at[index + j].ToVector() * sum;
            }
            lengths[i] = Math.Abs(derivative.Dot(d)) + derivative.CrossMagnitude(d);
            double kernel = (Math.Abs(derivative.X) + Math.Abs(derivative.Y) + Math.Abs(derivative.Z)) / (Math.Abs(d.X) + Math.Abs(d.Y) + Math.Abs(d.Z));
            // The same but for rounding: the kernel's own figure, so such a curve is the kernel's bit for bit
            if (Math.Abs(kernel - lengths[i]) <= 1e-12 * lengths[i])
                lengths[i] = kernel;
            else
                asKernel = false;
            if (i != 0)
                index++;
            if (index > n - 1 - degree)
                index = n - 1 - degree;
        }
        return (lengths, asKernel);
    }

    // Chord length, the kernel's own parameters, so a unit tangent is about the curve's natural speed
    private static double[] ChordLength(List<Point3D> at, bool periodic)
    {
        var parameters = new double[at.Count + (periodic ? 1 : 0)];
        for (int i = 1; i < parameters.Length; i++)
            parameters[i] = parameters[i - 1] + at[i - 1].DistanceTo(at[i % at.Count]);
        return parameters;
    }

    // Each point on the curve and each condition's direction, as built
    private static void Measure(Edge edge, ImmutableArray<SplinePoint> points, Vector3D?[] directions, double[] parameters, bool closed)
    {
        var curve = edge.AsCurve();
        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        foreach (var p in points)
        {
            minX = Math.Min(minX, p.Point.X); maxX = Math.Max(maxX, p.Point.X);
            minY = Math.Min(minY, p.Point.Y); maxY = Math.Max(maxY, p.Point.Y);
            minZ = Math.Min(minZ, p.Point.Z); maxZ = Math.Max(maxZ, p.Point.Z);
        }
        double extent = new Vector3D(maxX - minX, maxY - minY, maxZ - minZ).Magnitude;
        // A closed spline's points far from the origin round by more than that of a small extent
        double rounding = closed ? ToleranceRule.NumericFactor * new[] { maxX, maxY, maxZ, -minX, -minY, -minZ }.Max() : 0;
        double allowed = Math.Max(DeviationBound * extent, rounding);
        for (int i = 0; i < points.Length; i++)
        {
            double deviation = curve.Evaluate(parameters[i]).DistanceTo(points[i].Point);
            if (!(deviation <= allowed))
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.SplineFailed, string.Create(CultureInfo.InvariantCulture,
                        $"The spline misses its point {i} by {deviation:G3}, more than {DeviationBound:G1} of the points' extent ({extent:G6})."))
                    .WithValue("point", i).WithValue("deviation", Said(deviation))]);
            if (directions[i] is not { } wanted)
                continue;
            var derivative = curve.Derivative(parameters[i], 1);
            if (derivative.Magnitude == 0)
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.SplineFailed, string.Create(CultureInfo.InvariantCulture,
                        $"The spline stops at its point {i}, so it doesn't take the direction its conditions ask there. Give the point a {(points[i].Weight is null ? "" : "larger ")}Weight."))
                    .WithValue("point", i)]);
            double angle = AngleBetween(derivative, wanted);
            if (!(angle <= AngleBound))
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.SplineFailed, string.Create(CultureInfo.InvariantCulture,
                        $"The spline's tangent at its point {i} is {angle:G3} rad from the one its conditions ask, more than {AngleBound:G1} rad."))
                    .WithValue("point", i).WithValue("angle", Said(angle))]);
        }

        // A diagnostic's values are finite: past what a number holds, the largest there is
        static double Said(double value) => double.IsFinite(value) ? value : double.MaxValue;
    }

    /// <summary>The angle between two vectors, in radians, accurate near 0 and π.</summary>
    internal static double AngleBetween(Vector3D a, Vector3D b) => Math.Atan2(a.CrossMagnitude(b), a.Dot(b));

    private static string Degrees(double radians) => string.Create(CultureInfo.InvariantCulture, $"{radians * 180 / Math.PI:G6}°");

    private static ModelingException Coincident(int point, int previous, double distance, bool closing) =>
        Failures.Failed([Diagnostic.Error(ModelingDiagnostics.SplinePointsCoincident, string.Create(CultureInfo.InvariantCulture,
                $"The spline's points {previous} and {point} are {distance:G3} apart, closer than {Constants.Tolerance:G3}: no curve passes through them in turn.{(closing ? " A periodic spline closes itself: give its first point once." : "")}"))
            .WithValue("point", point).WithValue("distance", distance)]);

    private static ModelingException Conflict(int point, double angle, string why) =>
        Failures.Failed([Diagnostic.Error(ModelingDiagnostics.SplineTangentsConflict, string.Create(CultureInfo.InvariantCulture,
                $"The tangent conditions at the spline's point {point} can't hold together: {why}."))
            .WithValue("point", point).WithValue("angle", angle)]);

    private static ModelingException Undefinedness(int point, string why) =>
        Failures.Failed([Diagnostic.Error(ModelingDiagnostics.SplineTangentUndefined, string.Create(CultureInfo.InvariantCulture,
                $"The spline's tangent at its point {point} isn't defined by its conditions: {why}. Give a direction (Along) there."))
            .WithValue("point", point)]);
}
