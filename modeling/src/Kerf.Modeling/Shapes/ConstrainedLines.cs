using System.Collections.Immutable;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// A target for a constrained arc or line: an edge (or axis) to be tangent to, with an optional
/// <see cref="Kerf.Geometry.Tangency"/> qualifier, or a point to pass through.
/// </summary>
public readonly record struct Tangent
{
    private Tangent(Edge? edge, Axis3D? axis, Point3D? point, Tangency tangency) => (Edge, Axis, Point, Tangency) = (edge, axis, point, tangency);

    /// <summary>The edge to be tangent to.</summary>
    public Edge? Edge { get; }

    /// <summary>The axis to be tangent to (or, for an oriented line, to measure from).</summary>
    public Axis3D? Axis { get; }

    /// <summary>The point to pass through.</summary>
    public Point3D? Point { get; }

    /// <summary>Which side of an edge the solution lies on.</summary>
    public Tangency Tangency { get; }

#pragma warning disable CS1591 // Conversions from each kind of target
    public static implicit operator Tangent(Edge edge) => new(edge, null, null, Tangency.Any);
    public static implicit operator Tangent(BaseEdgeObject edge) => new(edge.Edge, null, null, Tangency.Any);
    public static implicit operator Tangent(Axis3D axis) => new(null, axis, null, Tangency.Any);
    public static implicit operator Tangent(Point3D point) => new(null, null, point, Tangency.Any);
    public static implicit operator Tangent(Vertex vertex) => new(null, null, vertex.Point, Tangency.Any);
#pragma warning restore CS1591

    /// <summary>An edge as a target, the solution on the side <paramref name="tangency"/> says.</summary>
    public Tangent(Edge edge, Tangency tangency) : this(edge, null, null, tangency) { }

    /// <summary>An axis as a target, the solution on the side <paramref name="tangency"/> says.</summary>
    public Tangent(Axis3D axis, Tangency tangency) : this(null, axis, null, tangency) { }

    /// <summary>The target with an axis made into an edge.</summary>
    internal Tangent Resolved() => Axis is { } a ? new Tangent(ShapeBuilders.AxisEdge(a), null, null, Tangency) : this;

    internal bool IsPoint => Point is not null;
}

public static partial class EdgeExtensions
{


    /// <summary>The targets with axes made into edges, points last (a stable sort, as build123d's).</summary>
    internal static List<Tangent> Sorted(params Tangent[] tangents) => [.. tangents.Select(t => t.Resolved()).OrderBy(t => t.IsPoint)];
}

/// <summary>The constrained arc and line solvers of build123d's topology/constrained_lines.py, over the kernel's
/// <see cref="Tangents2D"/> (OCCT's Geom2dGcc).</summary>
internal static class ConstrainedSolvers
{
    // The XY plane for 3D to 2D projection and for building edges from 2D curves
    private static readonly Plane3D PlnXY = new(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
    private static readonly PlaneSurface SurfXY = new(PlnXY);

    // A target as the solvers take it, with the 2D curve and range of an edge (null for a point)
    internal sealed record GccArg(TangentTarget2D Target, Curve2D? H2d, double First, double Last)
    {
        public bool IsEdge => H2d is not null;
    }

    private static double NormOnPeriod(double u, double first, double period) =>
        Math.Abs(u - first) < Constants.Tolerance ? first : Numerics.FloorMod(u - first, period) + first;

    private static double ForwardDelta(double u1, double u2, double first, double period)
    {
        var delta = NormOnPeriod(u2, first, period) - NormOnPeriod(u1, first, period);
        return delta < 0.0 ? delta + period : delta;
    }

    // The edge's curve in Frame3D.XY's coordinates, bounded by the edge's range
    internal static GccArg EdgeToQualified2D(Edge edge, Tangency tangency)
    {
        if (!edge.TryGetCurve(out var curve3d, out var range))
            throw new LayerArgumentException("Can't create a qualified curve from an edge without a 3D curve");
        var h2d = Failures.Get(curve3d.ToCurve2D(PlnXY), () => "express the edge in Frame3D.XY");
        // The values match GccEnt_Position, as Kerf.Geometry.Tangency's do
        return new GccArg(TangentTarget2D.Tangent(h2d, range, (global::Kerf.Geometry.Tangency)(int)tangency), h2d, range.Minimum, range.Maximum);
    }

    private static GccArg AsGccArg(Tangent t)
    {
        if (t.Edge is { } edge)
        {
            if (edge.IsEmpty)
                throw new LayerArgumentException("Can't create a qualified curve from empty edge");
            return EdgeToQualified2D(edge, t.Tangency);
        }
        var p = t.Point!.Value;
        return new GccArg(TangentTarget2D.Through(new Point2D(p.X, p.Y)), null, 0, 0);
    }

    // The solutions, or the solver's failure (or no solution) as build123d's error
    private static ImmutableArray<T> Solved<T>(Result<ImmutableArray<T>> result, string message) =>
        result.TryKeep(out var solutions) && solutions.Length > 0 ? solutions
            : throw Failures.Expected(ModelingDiagnostics.NoSolution, message, result.IsFailure ? result.Diagnostics : default);

    private static Edge EdgeFromCircle(CircleCurve2D circle, double u1, double u2) =>
        Failures.Get(Edge.FromCurve(new TrimmedCurve2D(circle, u1, u2, true), SurfXY), () => "make an arc");

    private static bool ParamInTrim(double u, double first, double last, Curve2D h2d)
    {
        if (h2d.IsPeriodic)
            u = NormOnPeriod(u, first, h2d.Period);
        return first - Constants.Tolerance <= u && u <= last + Constants.Tolerance;
    }

    /// <summary>The forward (minor) and complementary (major) arcs of a circle between two parameters.</summary>
    internal static List<Edge> TwoArcEdgesFromParams(Circle2D circ, double u1, double u2)
    {
        var circle = new CircleCurve2D(circ);
        var period = circle.Period;
        var d = ForwardDelta(u1, u2, 0.0, period);
        var u1n = NormOnPeriod(u1, 0.0, period);
        var u2n = NormOnPeriod(u2, 0.0, period);
        if (d <= Constants.Tolerance || Math.Abs(period - d) <= Constants.Tolerance)
            return [];
        return [EdgeFromCircle(circle, u1n, u1n + d), EdgeFromCircle(circle, u2n, u2n + (period - d))];
    }

    private static double ArcLength(Edge e) => e.ToCurve().Length;

    /// <summary>The arcs to keep by sagitta: the short, the long, or both.</summary>
    private static IEnumerable<Edge> BySagitta(List<Edge> arcs, Sagitta sagitta)
    {
        if (sagitta == Sagitta.Both)
            return arcs;
        var sorted = arcs.OrderBy(ArcLength).ToList();
        return [sagitta == Sagitta.Short ? sorted[0] : sorted[^1]];
    }

    internal static Edge EdgeFromLine(Point2D p1, Point2D p2) =>
        Edge.Line(new Point3D(p1.X, p1.Y, 0), new Point3D(p2.X, p2.Y, 0)).TryKeep(out var edge)
            ? edge
            : throw Failures.Expected(ModelingDiagnostics.NoSolution, "The line between the contacts couldn't be made: they are the same point.");

    // ---- Arcs ----

    internal static ShapeList<Edge> TwoTanRadArcs(List<Tangent> tangents, double radius, Sagitta sagitta) =>
        new(TwoTanRadCircles([.. tangents.Select(AsGccArg)], radius)
            .SelectMany(found => BySagitta(TwoArcEdgesFromParams(found.Circle, found.At[0], found.At[1]), sagitta)));

    /// <summary>
    /// A circle touching two targets: where on it (<paramref name="At"/>) and on them (<paramref name="On"/>, an edge's
    /// curve's parameter; 0 for a point) the contacts are.
    /// </summary>
    internal sealed record TangentCircle(Circle2D Circle, double[] At, double[] On);

    /// <summary>
    /// An arc touching two edges that meet at a corner, with its ends on the two in turn, how far round it goes (radians), and
    /// what it would cut away: the length of the edges between it and the corner, and how far any of that reaches inside its
    /// circle, which is nothing where the circle fits in the corner.
    /// </summary>
    internal sealed record CornerArc(Edge Arc, Point3D OnFirst, Point3D OnSecond, double Sweep, Lazy<(double Length, double Inside)> Cut);

    /// <summary>
    /// The arcs of <paramref name="radius"/> that run on from the first edge, going towards <paramref name="corner"/> on it, to
    /// the second, going away from it, each with its ends on the two in turn; and whether any circle touches both. A circle
    /// touching both is cut by its contacts into two arcs, and each runs on from both edges, turns back along both (two
    /// cusps, tangent as lines all the same) or does one of each.
    /// </summary>
    internal static (List<CornerArc> Arcs, bool AnyTouches) ArcsRunningOn(Edge first, Edge second, Point3D corner, double radius)
    {
        List<GccArg> args = [EdgeToQualified2D(first, Tangency.Any), EdgeToQualified2D(second, Tangency.Any)];
        var at = new Point2D(corner.X, corner.Y);
        var arcs = new List<CornerArc>();
        bool any = false;
        foreach (var (circ, on, targets) in TwoTanRadCircles(args, radius).Select(c => (c.Circle, c.At, c.On)))
        {
            var pair = TwoArcEdgesFromParams(circ, on[0], on[1]);
            if (pair.Count == 0)
                continue;
            any = true;
            var circle = new CircleCurve2D(circ);
            // Towards the corner on the first edge and away from it on the second, against the circle's own way
            double into = -circle.Derivatives(on[0], 1).FirstDerivative.Dot(AwayFrom(at, args[0], targets[0]));
            double outOf = circle.Derivatives(on[1], 1).FirstDerivative.Dot(AwayFrom(at, args[1], targets[1]));
            var (p, q) = (circle.Evaluate(on[0]), circle.Evaluate(on[1]));
            // The first of the pair runs from the first contact to the second the circle's way, the other against it
            var sweep = ForwardDelta(on[0], on[1], 0, Math.Tau);
            if (into > 0 && outOf > 0)
                Add(pair[0], sweep);
            else if (into < 0 && outOf < 0)
                Add(pair[1], Math.Tau - sweep);

            void Add(Edge arc, double round) => arcs.Add(new(arc, new Point3D(p.X, p.Y, 0), new Point3D(q.X, q.Y, 0), round, new(() =>
            {
                var (one, other) = (CutAway(at, args[0], targets[0], circ), CutAway(at, args[1], targets[1], circ));
                return (one.Length + other.Length, Math.Max(one.Inside, other.Inside));
            })));
        }
        return (arcs, any);
    }

    // The piece of an edge between a circle touching it at u and the corner: its length, and how far it reaches inside the
    // circle. The distance to the centre is sampled along it, eight times a span and a hundred at least, and each least one
    // narrowed down
    private static (double Length, double Inside) CutAway(Point2D corner, GccArg edge, double u, Circle2D circle)
    {
        var curve = edge.H2d!;
        if (curve.IsPeriodic)
            u = NormOnPeriod(u, edge.First, curve.Period);
        double end = curve.Evaluate(edge.First).DistanceTo(corner) <= curve.Evaluate(edge.Last).DistanceTo(corner) ? edge.First : edge.Last;
        double Off(double t) => curve.Evaluate(t).DistanceTo(circle.Origin);
        int spans = (curve is TrimmedCurve2D trimmed ? trimmed.BasisCurve : curve) is BSplineCurve2D spline ? spline.Knots.Count - 1 : 1;
        int count = Math.Max(100, 8 * spans);
        double At(int i) => i == count ? end : u + (end - u) * i / count;

        double length = 0;
        var off = new double[count + 1];
        var before = curve.Evaluate(u);
        off[0] = before.DistanceTo(circle.Origin);
        for (int i = 1; i <= count; i++)
        {
            var point = curve.Evaluate(At(i));
            length += point.DistanceTo(before);
            off[i] = point.DistanceTo(circle.Origin);
            before = point;
        }
        double least = off.Min();
        for (int i = 0; i <= count; i++)
        {
            // Lowest of its neighbours: the least between them, by thirds
            if ((i > 0 && off[i - 1] < off[i]) || (i < count && off[i + 1] < off[i]))
                continue;
            var (from, to) = (At(Math.Max(0, i - 1)), At(Math.Min(count, i + 1)));
            for (int step = 0; step < 30; step++)
            {
                var (a, b) = (from + (to - from) / 3, to - (to - from) / 3);
                var (atA, atB) = (Off(a), Off(b));
                least = Math.Min(least, Math.Min(atA, atB));
                if (atA < atB)
                    to = b;
                else
                    from = a;
            }
        }
        // From where the circle meets the edge, which is as near as the solver came
        return (length, Math.Max(0, Math.Min(circle.Radius, off[0]) - least));
    }

    // The way along an edge's curve at u, going away from the end of it at the corner
    private static Vector2D AwayFrom(Point2D corner, GccArg edge, double u)
    {
        var curve = edge.H2d!;
        double way = curve.Evaluate(edge.First).DistanceTo(corner) <= curve.Evaluate(edge.Last).DistanceTo(corner) ? 1 : -1;
        var along = curve.Derivatives(u, 1).FirstDerivative;
        double span = edge.Last - edge.First;
        if (along.Magnitude * span <= Constants.Tolerance)
        {
            // It stops there (two poles in one place): the way across a thousandth of it either side
            var (from, to) = (Math.Max(edge.First, u - 1e-3 * span), Math.Min(edge.Last, u + 1e-3 * span));
            along = curve.Evaluate(to) - curve.Evaluate(from);
        }
        return along * way;
    }

    // The circles of the radius touching both targets within their ranges, verified
    private static List<TangentCircle> TwoTanRadCircles(List<GccArg> args, double radius)
    {
        var circles = Solved(Tangents2D.Circles(args[0].Target, args[1].Target, radius, Constants.Tolerance), "Unable to find a tangent arc");
        var solutions = new List<TangentCircle>();
        foreach (var solution in circles)
        {
            var circ = solution.Circle;
            var center = circ.Origin;
            var solRadius = circ.Radius;
            // The solver's parameters are unstable on transformed curves (ellipses especially): verify, then correct
            var corrected = new List<double>();
            var on = new List<double>();
            bool valid = true;
            for (int j = 0; j < 2 && valid; j++)
            {
                var contact = solution.Contacts[j];
                var (uCirc, uArg) = (contact.SolutionParameter, contact.TargetParameter);
                var arg = args[j];
                if (!arg.IsEdge)
                {
                    // A point target: the tangency point is the point itself
                    var p = arg.Target.Point;
                    if (Math.Abs(p.DistanceTo(center) - solRadius) < Constants.Tolerance)
                    {
                        corrected.Add(Math.Atan2(p.Y - center.Y, p.X - center.X));
                        on.Add(0);
                    }
                    else
                        valid = false;
                    continue;
                }
                if (contact.IsCoincident)
                {
                    // The solution is the target circle itself: no single point of contact
                    valid = false;
                    continue;
                }
                var ps = arg.H2d!.Evaluate(uArg);
                if (Math.Abs(ps.DistanceTo(center) - solRadius) < Constants.Tolerance && ParamInTrim(uArg, arg.First, arg.Last, arg.H2d))
                {
                    corrected.Add(uCirc);
                    on.Add(uArg);
                    continue;
                }
                // Project the centre onto the curve to find the real tangency point
                var projected = arg.H2d.Project(new Point2D(center.X, center.Y));
                if (projected.IsEmpty)
                {
                    valid = false;
                    continue;
                }
                var uAct = projected[0].Parameter;
                var pAct = arg.H2d.Evaluate(uAct);
                if (Math.Abs(pAct.DistanceTo(center) - solRadius) > Constants.Tolerance || !ParamInTrim(uAct, arg.First, arg.Last, arg.H2d))
                {
                    valid = false;
                    continue;
                }
                corrected.Add(Math.Atan2(pAct.Y - center.Y, pAct.X - center.X));
                on.Add(uAct);
            }
            if (!valid)
                continue;
            solutions.Add(new(circ, [.. corrected], [.. on]));
        }
        return solutions;
    }

    internal static ShapeList<Edge> TwoTanOnArcs(List<Tangent> tangents, Tangent centerOn, Sagitta sagitta)
    {
        var args = tangents.Select(AsGccArg).ToList();
        var on = AsGccArg(centerOn);
        if (!on.IsEdge)
            throw new LayerArgumentException("The centre must lie on an edge (a line, circle or curve).");
        var circles = Solved(Tangents2D.CirclesCenteredOn(args[0].Target, args[1].Target, on.H2d!, new Interval(on.First, on.Last),
                                                         Constants.Tolerance),
                             "Unable to find a tangent arc with center_on constraint");
        bool Ok(int i, in TangentContact2D c) =>
            !args[i].IsEdge || (!c.IsCoincident && ParamInTrim(c.TargetParameter, args[i].First, args[i].Last, args[i].H2d!));
        var solutions = new List<Edge>();
        foreach (var solution in circles)
        {
            if (!Ok(0, solution.Contacts[0]) || !Ok(1, solution.Contacts[1]))
                continue;
            solutions.AddRange(BySagitta(TwoArcEdgesFromParams(solution.Circle, solution.Contacts[0].SolutionParameter,
                                                               solution.Contacts[1].SolutionParameter), sagitta));
        }
        return new ShapeList<Edge>(solutions.Select(e => e));
    }

    internal static ShapeList<Edge> ThreeTanArcs(List<Tangent> tangents, Sagitta sagitta)
    {
        if (tangents.Any(t => t.IsPoint))
            throw new LayerArgumentException("Three tangency targets must all be curves");
        var args = tangents.Select(AsGccArg).ToList();
        var circles = Solved(Tangents2D.Circles(args[0].Target, args[1].Target, args[2].Target, Constants.Tolerance),
                             "Unable to find a circle tangent to all three objects");
        bool Ok(int i, in TangentContact2D c) => !c.IsCoincident && ParamInTrim(c.TargetParameter, args[i].First, args[i].Last, args[i].H2d!);
        var solutions = new List<Edge>();
        foreach (var solution in circles)
        {
            // The third tangency validates the circle; it doesn't bound the arc
            if (!Ok(0, solution.Contacts[0]) || !Ok(1, solution.Contacts[1]) || !Ok(2, solution.Contacts[2]))
                continue;
            solutions.AddRange(BySagitta(TwoArcEdgesFromParams(solution.Circle, solution.Contacts[0].SolutionParameter,
                                                               solution.Contacts[1].SolutionParameter), sagitta));
        }
        return new ShapeList<Edge>(solutions.Select(e => e));
    }

    internal static ShapeList<Edge> TanCenArcs(Tangent tangent, Point3D center)
    {
        var c2d = new Point2D(center.X, center.Y);
        var arg = AsGccArg(tangent);
        var solutions = new List<Edge>();
        if (!arg.IsEdge)
        {
            // Through a point: the circle about the centre through it
            var p = arg.Target.Point;
            double dx = p.X - c2d.X, dy = p.Y - c2d.Y;
            var r = Math.Sqrt(dx * dx + dy * dy);
            if (r <= Constants.Tolerance)
                return [];   // the centre is the point: no circle
            var h2d = new CircleCurve2D(new Circle2D(new Axis2D(c2d, new Direction2D(1.0, 0.0)), r));
            solutions.Add(EdgeFromCircle(h2d, 0.0, h2d.Period));
        }
        else
        {
            var circles = Solved(Tangents2D.CirclesCenteredAt(arg.Target, c2d, Constants.Tolerance),
                                 "Unexpected: GCC failed to return a tangent circle");
            foreach (var solution in circles)
            {
                var contact = solution.Contacts[0];
                if (contact.IsCoincident || !ParamInTrim(contact.TargetParameter, arg.First, arg.Last, arg.H2d!))
                    continue;
                var h2d = new CircleCurve2D(solution.Circle);
                solutions.Add(EdgeFromCircle(h2d, 0.0, h2d.Period));
            }
        }
        return new ShapeList<Edge>(solutions.Select(e => e));
    }

    internal static ShapeList<Edge> TanOnRadArcs(Tangent tangent, Tangent centerOn, double radius)
    {
        var arg = AsGccArg(tangent);
        if (centerOn.Edge is not { } onEdge)
            throw new LayerArgumentException("The centre must lie on an edge (a line, circle or curve).");
        var on = EdgeToQualified2D(onEdge, Tangency.Any);
        var circles = Solved(Tangents2D.CirclesCenteredOn(arg.Target, on.H2d!, radius, new Interval(on.First, on.Last), Constants.Tolerance),
                             "Unable to find circle(s) for TanOnRad constraints");
        var solutions = new List<Edge>();
        foreach (var solution in circles)
        {
            var contact = solution.Contacts[0];
            if (arg.IsEdge && (contact.IsCoincident || !ParamInTrim(contact.TargetParameter, arg.First, arg.Last, arg.H2d!)))
                continue;
            // The centre must lie on the trimmed locus (it lies on the locus, so its nearest projection is itself)
            var projected = on.H2d!.Project(solution.Circle.Origin);
            if (projected.IsEmpty || !ParamInTrim(projected[0].Parameter, on.First, on.Last, on.H2d!))
                continue;
            var h2d = new CircleCurve2D(solution.Circle);
            solutions.Add(EdgeFromCircle(h2d, 0.0, h2d.Period));
        }
        return new ShapeList<Edge>(solutions.Select(e => e));
    }

    // ---- Lines ----

    internal static ShapeList<Edge> TwoTanLines(Tangent one, Tangent two)
    {
        var a1 = AsGccArg(one);
        var a2 = AsGccArg(two);
        var lines = Solved(Tangents2D.Lines(a1.Target, a2.Target, Angle.FromRadians(Constants.Tolerance)), "Unable to find common tangent line(s)");
        var edges = new List<Edge>();
        var touching = new List<Point2D>();
        foreach (var line in lines)
        {
            var (pt1, pt2) = (line.Contacts[0].Point, line.Contacts[1].Point);
            var separation = pt1.DistanceTo(pt2);
            if (double.IsNaN(separation))
                continue;   // degenerate
            // A line between two curves nearly touching is so short that the solver's tolerance is as long: two circles crossing
            // by 1e-6 had a third tangent, 1e-6 long, across them rather than along
            if (separation >= Constants.Tolerance && Touches(a1, line.Contacts[0], pt2 - pt1) && Touches(a2, line.Contacts[1], pt2 - pt1))
                edges.Add(EdgeFromLine(pt1, pt2));
            else if (separation >= NearlyTouching)
                continue;
            else if (!touching.Any(p => p.DistanceTo(pt1) < Constants.Tolerance) && TangentWhereTheyTouch(one, two, a1, a2, line.Contacts) is { } edge)
            {
                touching.Add(pt1);
                edges.Add(edge);
            }
        }
        return new ShapeList<Edge>(edges.Select(e => e));
    }

    // As short as this, a line between two curves is where they touch or cross
    private const double NearlyTouching = 1e-4;

    private static Vector2D? AlongAt(GccArg arg, TangentContact2D contact)
    {
        if (arg.H2d is not { } curve)
            return null;
        var way = curve.Derivatives(contact.TargetParameter, 1).FirstDerivative;
        return way.Magnitude > 0 ? way / way.Magnitude : null;
    }

    // Whether a line runs along what it is to touch where it does: to a degree or so, which a true tangent is far within
    private static bool Touches(GccArg arg, TangentContact2D contact, Vector2D way) =>
        AlongAt(arg, contact) is not { } along || Math.Abs(along.Cross(way)) <= 1e-2 * way.Magnitude;

    // The tangent at the point where the two touch each other (decision 87608): there are no two contacts to end it at, so it
    // is centred on the one, as long as the smaller of the two is across. Null where they cross there instead
    private static Edge? TangentWhereTheyTouch(Tangent one, Tangent two, GccArg a1, GccArg a2, IReadOnlyList<TangentContact2D> contacts)
    {
        var (way1, way2) = (AlongAt(a1, contacts[0]), AlongAt(a2, contacts[1]));
        if ((way1 ?? way2) is not { } way || (way1 is { } w1 && way2 is { } w2 && Math.Abs(w1.Cross(w2)) > 1e-4))
            return null;
        var across = new[] { one, two }.Select(Across).Where(d => d > 0).DefaultIfEmpty(0).Min();
        var (at, half) = (contacts[0].Point, way * (across / 2));
        return across > Constants.Tolerance ? EdgeFromLine(at - half, at + half) : null;
    }

    // How far across a target is: a circle's diameter, whatever part of it is given; of another curve the longest side of its
    // box; 0 for a point
    private static double Across(Tangent target)
    {
        if (target.Edge is not { } edge)
            return 0;
        if (edge.GeometryKind == GeometryKind.Circle && edge.Radius is { } radius)
            return 2 * radius;
        var box = edge.BoxWithWarnings();
        return Math.Max(box.Maximum.X - box.Minimum.X, box.Maximum.Y - box.Minimum.Y);
    }

    internal static ShapeList<Edge> TanOrientedLines(Tangent tangent, Axis3D reference, double angle)
    {
        if (Math.Abs(Math.Abs(reference.Direction.Z) - 1) < Constants.Tolerance)
            throw new LayerArgumentException("reference Axis can't be perpendicular to Frame3D.XY");
        var arg = AsGccArg(tangent);
        var thetaAbs = Math.Atan2(reference.Direction.Y, reference.Direction.X) + angle;
        var dir2d = new Direction2D(Math.Cos(thetaAbs), Math.Sin(thetaAbs));
        var refPnt = new Point2D(reference.Origin.X, reference.Origin.Y);
        var refDir = new Direction2D(reference.Direction.X, reference.Direction.Y);
        var refLin = new Line2D(new Axis2D(refPnt, refDir));
        var solved = Tangents2D.LinesAtAngle(arg.Target, refLin, Angle.FromRadians(angle), Angle.FromRadians(Constants.Tolerance));
        // Lines parallel to the reference never meet it: no edge
        if (Math.Abs(dir2d.Cross(refDir)) <= Constants.Tolerance)
            return [];
        // A solver that fails finds no line
        if (!solved.TryKeep(out var lines))
            return [];
        var edges = new List<Edge>();
        foreach (var line in lines)
        {
            var (pTan, pIsect) = (line.Contacts[0].Point, line.Contacts[1].Point);
            var separation = pTan.DistanceTo(pIsect);
            if (double.IsNaN(separation) || separation < Constants.Tolerance)
                continue;
            edges.Add(EdgeFromLine(pTan, pIsect));
        }
        return new ShapeList<Edge>(edges.Select(e => e));
    }
}
