namespace Kerf.Modeling;

/// <summary>The base of the curve objects that make several edges (<see cref="ConstrainedArcs"/>, <see cref="ConstrainedLines"/>).</summary>
public abstract class BaseCurveObject : Curve
{
    /// <summary>A curve object of the given curve.</summary>
    protected BaseCurveObject(Curve curve) : base(curve.Shape) => MadeFromNothing();

    // A curve object whose curve is made as its constructor's step: what making it warns is the object's
    private protected BaseCurveObject(Func<Curve> curve) : base(() => curve().Shape) => MadeFromNothing();
}

/// <summary>The base of the curve objects that make a wire (<see cref="Polyline"/>, <see cref="FilletPolyline"/>, …).</summary>
public abstract class BaseWireObject : Curve
{
    /// <summary>A line object of the given wire.</summary>
    protected BaseWireObject(Wire curve) : base((Shape)curve) => MadeFromNothing();

    // A wire object whose wire is made as its constructor's step: what making it warns is the object's
    private protected BaseWireObject(Func<Wire> curve) : base(() => (Shape)curve()) => MadeFromNothing();

    /// <summary>The wire this object holds.</summary>
    public Wire Wire => (Wire)Shape;

    /// <summary>The wire this object holds.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="line"/> is null.</exception>
    public static implicit operator Wire(BaseWireObject line)
    {
        LayerArgumentNullException.ThrowIfNull(line);
        return line.Wire;
    }
}

/// <summary>The base of the curve objects that make one edge (<see cref="Line"/>, <see cref="CenterArc"/>, …).</summary>
public abstract class BaseEdgeObject : Curve
{
    /// <summary>An edge object of the given edge.</summary>
    protected BaseEdgeObject(Edge curve) : base((Shape)curve) => MadeFromNothing();

    // An edge object whose edge is made as its constructor's step: what making it warns is the object's
    private protected BaseEdgeObject(Func<Edge> curve) : base(() => (Shape)curve()) => MadeFromNothing();

    /// <summary>The edge this object holds.</summary>
    public Edge Edge => (Edge)Shape;

    /// <summary>The edge this object holds.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="line"/> is null.</exception>
    public static implicit operator Edge(BaseEdgeObject line)
    {
        LayerArgumentNullException.ThrowIfNull(line);
        return line.Edge;
    }
}

/// <summary>
/// What an arc or line is trimmed to instead of being given a size, or a shape is intersected with: a shape, axis, placement,
/// plane or point. A curve ends at its first intersection with the limit.
/// </summary>
public readonly struct CurveExtent
{
    private CurveExtent(object target) => Target = target;

    // The shape, axis, placement, plane or point; read outside Kerf through Kind and TryGet (decision 3112)
    internal object Target { get; }

    /// <summary>The limit, refusing a <c>default</c> extent, which holds none: the caller's to check, as <see cref="Kind"/> says.</summary>
    /// <exception cref="ArgumentException">The extent is <c>default</c>.</exception>
    internal object Held(string paramName) =>
        Target ?? throw new LayerArgumentException("This CurveExtent is default and holds no limit: make one from a shape, point, placement, plane or axis.", paramName);

    /// <summary>What the limit is: a shape (an object's too), a point, a placement, a plane or an axis.</summary>
    /// <exception cref="InvalidOperationException">The extent is <c>default</c>, which holds nothing.</exception>
    public CurveExtentKind Kind => Target switch
    {
        Shape => CurveExtentKind.Shape,
        Point3D => CurveExtentKind.Point,
        Placement => CurveExtentKind.Placement,
        Frame3D => CurveExtentKind.Frame,
        Axis3D => CurveExtentKind.Axis,
        _ => throw new InvalidOperationException("This CurveExtent is default and holds no limit: make one from a shape, point, placement, plane or axis."),
    };

    /// <summary>The shape, if the limit is one (an object's is its shape).</summary>
    public bool TryGet(out Shape shape) => Is(out shape);

    /// <summary>The point, if the limit is one.</summary>
    public bool TryGet(out Point3D point) => Is(out point);

    /// <summary>The placement, if the limit is one.</summary>
    public bool TryGet(out Placement placement) => Is(out placement);

    /// <summary>The plane, if the limit is one.</summary>
    public bool TryGet(out Frame3D frame) => Is(out frame);

    /// <summary>The axis, if the limit is one.</summary>
    public bool TryGet(out Axis3D axis) => Is(out axis);

    private bool Is<T>(out T value) where T : struct
    {
        if (Target is T found)
        {
            value = found;
            return true;
        }
        value = default;
        return false;
    }

#pragma warning disable CS1591 // Conversions from each kind of limit
    public static implicit operator CurveExtent(Shape shape) => new(shape);
    public static implicit operator CurveExtent(Vertex shape) => new((Shape)shape);
    public static implicit operator CurveExtent(Edge shape) => new((Shape)shape);
    public static implicit operator CurveExtent(Wire shape) => new((Shape)shape);
    public static implicit operator CurveExtent(Face shape) => new((Shape)shape);
    public static implicit operator CurveExtent(Shell shape) => new((Shape)shape);
    public static implicit operator CurveExtent(Solid shape) => new((Shape)shape);
    public static implicit operator CurveExtent(Compound shape) => new((Shape)shape);
    public static implicit operator CurveExtent(ModelShape shape) => new(shape.Shape);
    public static implicit operator CurveExtent(Axis3D axis) => new(axis);
    public static implicit operator CurveExtent(Placement placement) => new(placement);
    public static implicit operator CurveExtent(Frame3D frame) => new(frame);
    public static implicit operator CurveExtent(Point3D point) => new(point);
#pragma warning restore CS1591

    /// <inheritdoc/>
    public override string ToString() => Target?.ToString() ?? "";
}

/// <summary>What a <see cref="CurveExtent"/> holds.</summary>
public enum CurveExtentKind
{
    /// <summary>A shape: a kernel shape, or an object's.</summary>
    Shape,

    /// <summary>A point.</summary>
    Point,

    /// <summary>A placement: its origin is the point.</summary>
    Placement,

    /// <summary>A plane.</summary>
    Frame,

    /// <summary>An axis.</summary>
    Axis,
}

/// <summary>Helpers shared by the curve objects.</summary>
internal static class CurveObjects
{
    /// <summary>The shorter of two arcs trimmed to a limit, or null if neither reaches it.</summary>
    internal static Edge? ShortestTrimmed(CurveExtent limit, params Edge[] arcs)
    {
        var reaching = new ShapeList<Edge>(arcs.Select(a => a.TrimToOther(limit)).Where(a => !a.IsEmpty));
        return reaching.Count == 0 ? null : reaching.OrderBy(e => e.Length).First();
    }

    /// <summary>
    /// A parabola or hyperbola trimmed where it first meets a limit. Both curves are open, so the arc may leave the start
    /// either way and has no natural end: the curve is followed each way from the start as far as the limit extends,
    /// and the shorter of the arcs that reach the limit is returned, or null if neither does.
    /// </summary>
    /// <param name="makeArc">Builds the positioned curve between two angles.</param>
    /// <param name="angleRange">The angles between which the curve stays within a given distance of the origin.</param>
    /// <param name="origin">The parabola's vertex or the hyperbola's centre.</param>
    /// <param name="size">A length typical of the curve, used as a margin.</param>
    /// <param name="startAngle">Where the arc starts.</param>
    /// <param name="limit">What to trim to.</param>
    internal static Edge? OpenConicToLimit(Func<double, double, Edge> makeArc, Func<double, (double Low, double High)> angleRange,
                                           Point3D origin, double size, double startAngle, CurveExtent limit)
    {
        limit.Held("arcExtent");
        if (limit.Target is Axis3D or Frame3D)
        {
            // Neither has an extent, so stand-ins of growing size are searched
            var anchor = limit.Target is Axis3D a ? a.Origin : ((Frame3D)limit.Target).Origin;
            var baseExtent = 10 * ((anchor - origin).Magnitude + size);
            foreach (var extent in new[] { baseExtent, 100 * baseExtent })
            {
                Shape standIn = limit.Target is Axis3D axis
                    ? ShapeBuilders.LineEdge(anchor - axis.Direction * extent, anchor + axis.Direction * extent)
                    : ShapeBuilders.RectangleFace(2 * extent, 2 * extent, (Frame3D)limit.Target);
                if (OpenConicToLimit(makeArc, angleRange, origin, size, startAngle, standIn) is { } trimmed)
                    return trimmed;
            }
            return null;
        }

        List<Point3D> limitPoints;
        if (limit.Target is Shape shape)
        {
            var box = shape.BoxWithWarnings();
            limitPoints = [];
            foreach (var x in new[] { box.Minimum.X, box.Maximum.X })
                foreach (var y in new[] { box.Minimum.Y, box.Maximum.Y })
                    foreach (var z in new[] { box.Minimum.Z, box.Maximum.Z })
                        limitPoints.Add(new Point3D(x, y, z));
        }
        else
            limitPoints = [limit.Target is Placement l ? l.Origin : (Point3D)limit.Target];

        // No part of the limit is further than this from the origin of the curve
        var reach = limitPoints.Max(p => (p - origin).Magnitude) + size;
        var (low, high) = angleRange(reach);
        var candidates = new List<Edge>();
        if (high > startAngle)
            candidates.Add(makeArc(startAngle, high));
        if (low < startAngle)
            candidates.Add(makeArc(startAngle, low).Reversed(reconstruct: true));   // built towards a smaller angle, it ends at the start
        return ShortestTrimmed(limit, [.. candidates]);
    }

    internal static AngularDirection DirectionOf(double arcSize) => arcSize >= 0 ? AngularDirection.Counterclockwise : AngularDirection.Clockwise;

    /// <summary>The failure of an arc or line that never meets its limit (decision 2008).</summary>
    internal static ModelingException NotReached(string message) => Failures.Expected(ModelingDiagnostics.ExtentNotReached, message);

    /// <summary>
    /// The solutions of a constraint solver, for a constrained object's constructor: none, or the solver finding none, is
    /// <see cref="ModelingDiagnostics.NoSolution"/>; a failure of the kernel's is said in context; the solver's checks of its
    /// arguments (a radius that isn't positive, a target of the wrong kind) stay <see cref="ArgumentException"/>s.
    /// </summary>
    internal static ShapeList<Edge> Solved(string what, Func<ShapeList<Edge>> solve)
    {
        ShapeList<Edge> edges;
        try
        {
            edges = solve();
        }
        catch (ModelingException e) when (!e.Unsaid)
        {
            throw;
        }
        catch (ModelingException e)
        {
            throw Failures.In(what, e);
        }
        catch (InvalidOperationException e)
        {
            throw Failures.Expected(ModelingDiagnostics.NoSolution, e.Message, inner: e);
        }
        return edges.Count > 0 ? edges : throw Failures.Expected(ModelingDiagnostics.NoSolution, $"No {what} fit these constraints.");
    }
}

/// <summary>
/// An airfoil described by a NACA 4-digit (or fractional) code such as "2412" or "2213.323": the first digit is the
/// maximum camber as a percentage of the chord, the second the position of the maximum camber in tenths of the chord, and
/// the last two the maximum thickness as a percentage of the chord.
/// </summary>
public class Airfoil : BaseWireObject
{
    /// <summary>
    /// <see cref="Airfoil"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Airfoil&gt;</c> holds only an Airfoil, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Airfoil> Make(string airfoilCode, int pointCount = 50, bool finiteTrailingEdge = false) =>
        Failures.Try(() => new Airfoil(airfoilCode, pointCount, finiteTrailingEdge));

    /// <summary>An airfoil of <paramref name="pointCount"/> points per surface, with a finite trailing edge if <paramref name="finiteTrailingEdge"/>.</summary>
    public Airfoil(string airfoilCode, int pointCount = 50, bool finiteTrailingEdge = false)
        : this(airfoilCode, new Deferred<(Wire Profile, List<Point3D> CamberPoints)>(() => BuildShape(airfoilCode, pointCount, finiteTrailingEdge)), finiteTrailingEdge)
    {
    }

    // The profile made as the constructor's step (what it warns is the object's), its camber points kept beside it
    private Airfoil(string code, Deferred<(Wire Profile, List<Point3D> CamberPoints)> made, bool finiteTrailingEdge) : base(() => made.Make().Profile)
    {
        (MaximumCamber, CamberPosition, Thickness) = ParseNaca4(code);
        (Code, FiniteTrailingEdge, _camberPoints) = (code, finiteTrailingEdge, made.Made.CamberPoints);
    }

    private readonly List<Point3D> _camberPoints;

    /// <summary>The NACA code.</summary>
    public string Code { get; }

    /// <summary>The maximum camber as a fraction of the chord.</summary>
    public double MaximumCamber { get; }

    /// <summary>The position along the chord of the maximum camber (0 to 1).</summary>
    public double CamberPosition { get; }

    /// <summary>The maximum thickness as a fraction of the chord.</summary>
    public double Thickness { get; }

    /// <summary>Whether the trailing edge is finite.</summary>
    public bool FiniteTrailingEdge { get; }

    /// <summary>The airfoil's camber line, where it is: moved with the airfoil by every move, locate and mirror since it
    /// was made (decision 3120).</summary>
    public Edge CamberLine => ShapeBuilders.SplineEdge(SinceBuilt is null ? _camberPoints : [.. _camberPoints.Select(SinceBuiltPoint)]);

    /// <summary>The maximum camber, its position and the thickness of a NACA 4-digit (or fractional) code.</summary>
    /// <exception cref="ArgumentException">The value isn't four digits, with or without a fraction and "NACA" before them: a five-digit code means something else.</exception>
    public static (double MaximumCamber, double CamberPosition, double Thickness) ParseNaca4(string value)
    {
        var s = value.Replace("NACA", "", StringComparison.OrdinalIgnoreCase).Trim();
        if (s.Split('.', 2)[0] is not { Length: 4 } digits || !digits.All(char.IsAsciiDigit)
            || s.Contains('.') && (s.Split('.', 2)[1] is not { Length: > 0 } fraction || !fraction.All(char.IsAsciiDigit)))
            throw new LayerArgumentException($"\"{value}\" isn't a NACA 4-digit code, such as 2412 or 2412.5.", nameof(value));
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        if (s.Contains('.'))
        {
            var parts = s.Split('.', 2);
            var (intPart, fracPart) = (parts[0], parts[1]);
            return (int.Parse(intPart[..1]) / 100.0, int.Parse(intPart[1..2]) / 10.0,
                    double.Parse($"{int.Parse(intPart[2..]):00}.{fracPart}", inv) / 100);
        }
        return (int.Parse(s[..1]) / 100.0, int.Parse(s[1..2]) / 10.0, int.Parse(s[2..]) / 100.0);
    }

    private static (Wire, List<Point3D>) BuildShape(string code, int n, bool finiteTE)
    {
        var (m, p, t) = ParseNaca4(code);
        if (n < 3)
            throw new LayerArgumentOutOfRangeException("pointCount", n, $"An airfoil needs at least 3 points a side, its ends and one between; it was given {n}.");
        return Failures.Building(() => "airfoil", () => Build(m, p, t, n, finiteTE));
    }

    private static (Wire, List<Point3D>) Build(double m, double p, double t, int n, bool finiteTE)
    {
        // The thickness distribution: yₜ = 5t[0.2969√x - 0.1260x - 0.3516x² + 0.2843x³ - 0.1015x⁴] where x is the
        // distance along the chord (0 at the leading edge, 1 at the trailing edge), t the maximum thickness as a fraction
        // of the chord, and yₜ the half-thickness there

        // Cosine-spaced x values (as numpy's linspace) for better nose resolution
        var step = Math.PI / (n - 1);
        var x = Enumerable.Range(0, n).Select(i => (1 - Math.Cos(i == n - 1 && n > 1 ? Math.PI : i * step)) / 2).ToArray();

        const double a0 = 0.2969, a1 = -0.1260, a2 = -0.3516, a3 = 0.2843;
        var a4 = finiteTE ? -0.1015 : -0.1036;
        var yt = x.Select(xi => 5 * t * (a0 * Math.Sqrt(xi) + a1 * xi + a2 * (xi * xi) + a3 * Math.Pow(xi, 3) + a4 * Math.Pow(xi, 4))).ToArray();

        // The camber line and its slope
        var yc = new double[n];
        var dycDx = new double[n];
        if (!(m == 0 || p == 0 || p == 1))
            for (int i = 0; i < n; i++)
            {
                var xi = x[i];
                if (xi < p)
                {
                    yc[i] = m / (p * p) * (2 * p * xi - xi * xi);
                    dycDx[i] = 2 * m / (p * p) * (p - xi);
                }
                else
                {
                    yc[i] = m / ((1 - p) * (1 - p)) * ((1 - 2 * p) + 2 * p * xi - xi * xi);
                    dycDx[i] = 2 * m / ((1 - p) * (1 - p)) * (p - xi);
                }
            }
        var theta = dycDx.Select(Math.Atan).ToArray();
        List<Point3D> camberPoints = [.. x.Select((xi, i) => new Point3D(xi, yc[i], 0))];

        // The upper and lower surfaces
        var upper = Enumerable.Range(0, n).Select(i => new Point3D(x[i] - yt[i] * Math.Sin(theta[i]), yc[i] + yt[i] * Math.Cos(theta[i]), 0));
        var lower = Enumerable.Range(0, n).Select(i => new Point3D(x[i] + yt[i] * Math.Sin(theta[i]), yc[i] - yt[i] * Math.Cos(theta[i]), 0));
        List<Point3D> unique = [.. upper.Reverse().Concat(lower).Distinct(PointComparer.Rounded)];
        var surface = ShapeBuilders.SplineEdge(unique, periodic: !finiteTE);
        return (finiteTE ? WireExtensions.MakeWireOrEmpty([surface, ShapeBuilders.LineEdge(surface.PositionAt(0), surface.PositionAt(1))]) : WireExtensions.MakeWireOrEmpty([surface]), camberPoints);
    }
}

/// <summary>
/// A Bézier curve of control points: non-rational, or rational with a weight for each control point.
/// </summary>
public class Bezier : BaseEdgeObject
{
    // Before D3, the public Edge.MakeBezier, which only this class used
    /// <summary>
    /// A Bézier curve, rational if <paramref name="weights"/> (one per control point) are given. The first and last
    /// control points are the ends of the curve.
    /// </summary>
    private static Edge BezierEdge(IReadOnlyList<Point3D> controlPoints, IReadOnlyList<double>? weights = null)
    {
        if (controlPoints.Count < 2)
            throw new LayerArgumentException("Give at least two control points, the start and the end.");
        if (controlPoints.Count > 25)
            throw new LayerArgumentException("The maximum number of control points is 25");
        if (weights is { Count: > 0 } && weights.Count != controlPoints.Count)
            throw new LayerArgumentException("Give a weight for each control point.");
        for (int i = 0; i < controlPoints.Count; i++)
            Checks.Finite(controlPoints[i], $"A Bézier curve's control point {i} (from 0)");
        var poles = EdgeExtensions.PointArray(controlPoints);
        BezierCurve3D curve;
        if (weights is { Count: > 0 })
            curve = new BezierCurve3D(poles, [.. weights]);
        else
            curve = new BezierCurve3D(poles);
        return EdgeExtensions.FromCurve(curve);
    }

    /// <summary>
    /// <see cref="Bezier"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Bezier&gt;</c> holds only a Bezier, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Bezier> Make(IEnumerable<Point3D> controlPoints, IReadOnlyList<double>? weights = null) =>
        Failures.Try(() => new Bezier(controlPoints, weights));

    /// <summary>A Bézier curve of the control points with optional weights.</summary>
    /// <exception cref="ArgumentException">Fewer than two or more than 25 control points, or not one weight for each.</exception>
    public Bezier(IEnumerable<Point3D> controlPoints, IReadOnlyList<double>? weights = null)
        : base(() => BuildShape([.. controlPoints], weights))
    {
    }

    private static Edge BuildShape(List<Point3D> controlPoints, IReadOnlyList<double>? weights)
    {
        // The kernel's checks, made before building, so they stay argument errors (decision 2008)
        if (controlPoints.Count < 2)
            throw new LayerArgumentException("Give at least two control points, the start and the end.");
        if (controlPoints.Count > 25)
            throw new LayerArgumentException("The maximum number of control points is 25");
        if (weights is { Count: > 0 } && weights.Count != controlPoints.Count)
            throw new LayerArgumentException("Give a weight for each control point.");
        return Failures.Building(() => "Bézier curve", () => BezierEdge(controlPoints, weights));
    }

    /// <summary>
    /// <see cref="Bezier"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Bezier&gt;</c> holds only a Bezier, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Bezier> Make(params Point3D[] controlPoints) =>
        Failures.Try(() => new Bezier(controlPoints));

    /// <summary>A non-rational Bézier curve of the control points.</summary>
    public Bezier(params Point3D[] controlPoints) : this((IEnumerable<Point3D>)controlPoints) { }
}

/// <summary>
/// An exact B-spline from control points (which pull the curve but generally aren't on it), a knot sequence (repeated
/// knots give multiplicities) and optional weights. Unlike <see cref="Spline"/>, which interpolates points, it keeps the
/// spline definition given.
/// </summary>
public class BSpline : BaseEdgeObject
{
    // Before D3, the public Edge.MakeBSpline, which only this class used
    /// <summary>
    /// An exact B-spline from control points and knots. Repeated knots become one knot with a multiplicity; optional
    /// weights (one per control point) make it rational.
    /// </summary>
    private static Edge BSplineEdge(IEnumerable<Point3D> controlPoints, IEnumerable<double> knots, int degree,
                                   IEnumerable<double>? weights = null, bool periodic = false)
    {
        var knotList = knots.ToList();
        if (knotList.Count == 0)
            throw new LayerArgumentException("B-spline requires at least one knot");
        // Down by no more than two may be apart and still be one knot, below, it is a repeated one with rounding on it
        for (int i = 0; i < knotList.Count; i++)
            if (!double.IsFinite(knotList[i]) || (i > 0 && knotList[i] < knotList[i - 1] - Constants.Tolerance))
                throw Failures.Expected(ModelingDiagnostics.ConstructionFailed, $"A B-spline's knots must be finite numbers that never go down: knot {i} (from 0) is {Formatting.Number(knotList[i])}{(i > 0 ? $", after {Formatting.Number(knotList[i - 1])}" : "")}.");
        var poleList = controlPoints.ToList();
        for (int i = 0; i < poleList.Count; i++)
            Checks.Finite(poleList[i], $"A B-spline's control point {i} (from 0)");
        // One that isn't periodic has as many knots, each counted as often as it is repeated, as this; said before the
        // kernel says its poles and degree don't match
        if (!periodic && degree >= 1 && knotList.Count != poleList.Count + degree + 1)
            throw Failures.Expected(ModelingDiagnostics.ConstructionFailed, $"A B-spline of {poleList.Count} control points and degree {degree} needs {poleList.Count + degree + 1} knots (points + degree + 1, a repeated one counted each time); it was given {knotList.Count}.");
        var uniqueKnots = new List<double> { knotList[0] };
        var multiplicities = new List<int> { 1 };
        foreach (var knot in knotList.Skip(1))
        {
            if (Math.Abs(knot - uniqueKnots[^1]) <= Constants.Tolerance)
                multiplicities[^1]++;
            else
            {
                uniqueKnots.Add(knot);
                multiplicities.Add(1);
            }
        }
        var poles = EdgeExtensions.PointArray(poleList);
        var weightList = weights?.ToList() ?? [];
        var curve = new BSplineCurve3D(poles, [.. uniqueKnots], [.. multiplicities], degree, periodic,
                                       weightList.ToArray());
        return EdgeExtensions.FromCurve(curve);
    }

    /// <summary>
    /// <see cref="BSpline"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;BSpline&gt;</c> holds only a BSpline, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<BSpline> Make(IEnumerable<Point3D> controlPoints, IEnumerable<double> knots, int degree,
                                       IEnumerable<double>? weights = null, bool periodic = false) =>
        Failures.Try(() => new BSpline(controlPoints, knots, degree, weights, periodic));

    /// <summary>A B-spline of the given degree.</summary>
    /// <exception cref="ArgumentException">No knots.</exception>
    public BSpline(IEnumerable<Point3D> controlPoints, IEnumerable<double> knots, int degree, IEnumerable<double>? weights = null,
                   bool periodic = false)
        : base(() => BuildShape(controlPoints, [.. knots], degree, weights, periodic))
    {
    }

    private static Edge BuildShape(IEnumerable<Point3D> controlPoints, List<double> knots, int degree, IEnumerable<double>? weights, bool periodic)
    {
        // A count, checked before building so it stays an argument error; whether the knots, degree and poles agree is
        // found while building (knots within the tolerance are one), so that is a ModelingException (decision 2008)
        if (knots.Count == 0)
            throw new LayerArgumentException("B-spline requires at least one knot");
        return Failures.Building(() => "B-spline", () => BSplineEdge(controlPoints, knots, degree, weights, periodic));
    }
}

/// <summary>A circular arc of a centre and radius, from a start angle over an angular size or to a limit.</summary>
public class CenterArc : BaseEdgeObject
{
    /// <summary>
    /// <see cref="CenterArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;CenterArc&gt;</c> holds only a CenterArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<CenterArc> Make(Point3D center, double radius, Angle startAngle, Angle sweepAngle) =>
        Failures.Try(() => new CenterArc(center, radius, startAngle, sweepAngle));

    /// <summary>
    /// An arc from <paramref name="startAngle"/> (from the X axis) over <paramref name="sweepAngle"/> (negative for clockwise):
    /// a whole circle for a full turn, or one past it by no more than rounding.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="sweepAngle"/> is 0, or more than a full turn.</exception>
    public CenterArc(Point3D center, double radius, Angle startAngle, Angle sweepAngle)
        : base(() =>
        {
            var sweep = SweptAngle.Degrees(sweepAngle, nameof(sweepAngle), "An arc");
            return Failures.Building(() => "arc", () => BuildShape(center, radius, startAngle.Degrees, sweep));
        })
    {
    }

    /// <summary>
    /// <see cref="CenterArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;CenterArc&gt;</c> holds only a CenterArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<CenterArc> Make(Point3D center, double radius, Angle startAngle, CurveExtent arcExtent) =>
        Failures.Try(() => new CenterArc(center, radius, startAngle, arcExtent));

    /// <summary>
    /// An arc from <paramref name="startAngle"/> to its first intersection with <paramref name="arcExtent"/>,
    /// whichever way round is shorter: so less than 180°.
    /// </summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.ExtentNotReached"/>: neither way round meets the limit; or the arc couldn't be made
    /// (<see cref="Make(Point3D, double, Angle, CurveExtent)"/> gives the same as a result).
    /// </exception>
    public CenterArc(Point3D center, double radius, Angle startAngle, CurveExtent arcExtent)
        : base(() => { arcExtent.Held("arcExtent"); return Failures.Building(() => "arc", () => BuildShape(center, radius, startAngle.Degrees, arcExtent)); })
    {
    }

    private static Edge BuildShape(Point3D center, double radius, double startAngle, double arcSize)
    {
        Checks.Finite(center, "An arc's center");
        var direction = arcSize > 0 ? AngularDirection.Counterclockwise : AngularDirection.Clockwise;
        var normalized = Numerics.FloorMod(arcSize + 360.0, 360.0);
        var endAngle = startAngle + normalized;
        if (normalized == 360.0)
            startAngle = endAngle;
        return ShapeBuilders.CircularEdge(radius, Frame3D.At(center), Angle.FromDegrees(startAngle), Angle.FromDegrees(endAngle), direction);
    }

    private static Edge BuildShape(Point3D center, double radius, double startAngle, CurveExtent limit)
    {
        Checks.Finite(center, "An arc's center");
        var startRadius = new Vector3D(1, 0, 0).Rotated(Axis3D.ZAxis, Angle.FromDegrees(startAngle)) * radius;
        var arc = ShapeBuilders.CircularEdge(radius, Frame3D.At(center, startRadius, new Vector3D(0, 0, 1)));
        return CurveObjects.ShortestTrimmed(limit, arc, arc.Reversed(reconstruct: true))
               ?? throw CurveObjects.NotReached($"CenterArc doesn't intersect arc limit {limit}");
    }
}

/// <summary>
/// The planar circular arcs on XY constrained by other objects (see <c>MakeConstrainedArcs</c>),
/// as a curve of one or more edges, optionally narrowed by a selector.
/// </summary>
public class ConstrainedArcs : BaseCurveObject
{
    // Before D3, the public ConstrainedLines.MakeConstrainedArcsCenteredOn, which only this class used
    /// <summary>
    /// The planar circular arcs on XY tangent to two objects whose centre lies on a curve (or axis): build123d's
    /// <c>make_constrained_arcs</c> with <c>center_on</c>.
    /// </summary>
    private static ShapeList<Edge> ArcsCenteredOn(Tangent first, Tangent second, Tangent centerOn,
                                                                Sagitta sagitta = Sagitta.Short) =>
        ConstrainedSolvers.TwoTanOnArcs(EdgeExtensions.Sorted(first, second), centerOn.Resolved(), sagitta);

    // Before D3, the public ConstrainedLines.MakeConstrainedArcs, which only this class used
    /// <summary>The planar circles on XY of a radius, tangent to a curve or through a point, whose centre lies on a curve.</summary>
    /// <exception cref="ArgumentException">The radius isn't positive.</exception>
    private static ShapeList<Edge> Arcs(Tangent first, double radius, Tangent centerOn)
    {
        if (radius <= 0)
            throw new LayerArgumentException("radius must be > 0.0");
        return ConstrainedSolvers.TanOnRadArcs(first.Resolved(), centerOn.Resolved(), radius);
    }

    // Before D3, the public ConstrainedLines.MakeConstrainedArcs, which only this class used
    /// <summary>The planar circles on XY with a fixed centre tangent to a curve or passing through a point.</summary>
    private static ShapeList<Edge> Arcs(Tangent first, Point3D center) =>
        ConstrainedSolvers.TanCenArcs(first.Resolved(), center);

    // Before D3, the public ConstrainedLines.MakeConstrainedArcs, which only this class used
    /// <summary>The planar circular arcs on XY tangent to three curves, between the tangency points of the first two.</summary>
    private static ShapeList<Edge> Arcs(Tangent first, Tangent second, Tangent third, Sagitta sagitta = Sagitta.Short) =>
        ConstrainedSolvers.ThreeTanArcs(EdgeExtensions.Sorted(first, second, third), sagitta);

    // Before D3, the public ConstrainedLines.MakeConstrainedArcs, which only this class used
    /// <summary>
    /// The planar circular arcs on XY of <paramref name="radius"/> tangent to two curves or passing through points: of each
    /// circle, the short arc, the long one or both between the two tangency points.
    /// </summary>
    /// <exception cref="ArgumentException">The radius isn't positive.</exception>
    /// <exception cref="ModelingException">No tangent arc exists (<see cref="ModelingDiagnostics.NoSolution"/>).</exception>
    private static ShapeList<Edge> Arcs(Tangent first, Tangent second, double radius, Sagitta sagitta = Sagitta.Short)
    {
        if (radius <= 0)
            throw new LayerArgumentException("radius must be > 0.0");
        return ConstrainedSolvers.TwoTanRadArcs(EdgeExtensions.Sorted(first, second), radius, sagitta);
    }

    /// <summary>
    /// <see cref="ConstrainedArcs"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ConstrainedArcs&gt;</c> holds only a ConstrainedArcs, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ConstrainedArcs> Make(Tangent first, Tangent second, double radius, Sagitta sagitta = Sagitta.Short,
                                               Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null) =>
        Failures.Try(() => new ConstrainedArcs(first, second, radius, sagitta, selector));

    /// <summary>The arcs of a radius tangent to (or through) two objects.</summary>
    public ConstrainedArcs(Tangent first, Tangent second, double radius, Sagitta sagitta = Sagitta.Short,
                           Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null)
        : base(() => Select(CurveObjects.Solved("arcs", () => Arcs(first, second, radius, sagitta)), selector))
    {
    }

    /// <summary>
    /// <see cref="ConstrainedArcs"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ConstrainedArcs&gt;</c> holds only a ConstrainedArcs, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ConstrainedArcs> Make(Tangent first, Tangent second, Tangent third, Sagitta sagitta = Sagitta.Short,
                                               Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null) =>
        Failures.Try(() => new ConstrainedArcs(first, second, third, sagitta, selector));

    /// <summary>The arcs tangent to three objects.</summary>
    public ConstrainedArcs(Tangent first, Tangent second, Tangent third, Sagitta sagitta = Sagitta.Short,
                           Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null)
        : base(() => Select(CurveObjects.Solved("arcs", () => Arcs(first, second, third, sagitta)), selector))
    {
    }

    /// <summary>
    /// <see cref="ConstrainedArcs"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ConstrainedArcs&gt;</c> holds only a ConstrainedArcs, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ConstrainedArcs> Make(Tangent first, Point3D center, Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null) =>
        Failures.Try(() => new ConstrainedArcs(first, center, selector));

    /// <summary>The circles about a centre tangent to (or through) an object.</summary>
    public ConstrainedArcs(Tangent first, Point3D center, Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null)
        : base(() => Select(CurveObjects.Solved("circles", () => Arcs(first, center)), selector))
    {
    }

    /// <summary>
    /// <see cref="ConstrainedArcs"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ConstrainedArcs&gt;</c> holds only a ConstrainedArcs, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ConstrainedArcs> Make(Tangent first, double radius, Tangent centerOn,
                                               Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null) =>
        Failures.Try(() => new ConstrainedArcs(first, radius, centerOn, selector));

    /// <summary>The circles of a radius tangent to (or through) an object, their centres on <paramref name="centerOn"/>.</summary>
    public ConstrainedArcs(Tangent first, double radius, Tangent centerOn, Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null)
        : base(() => Select(CurveObjects.Solved("circles", () => Arcs(first, radius, centerOn)), selector))
    {
    }

    private ConstrainedArcs(Curve arcs) : base(() => arcs) { }

    /// <summary>
    /// <see cref="CenteredOn"/> as a result rather than an exception (decision 3037): the arcs, or the failure it would
    /// throw as a <see cref="ModelingException"/>, with the same error (a shape it carries is on that error's
    /// <c>Shapes</c>, decision 3037).
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for <see cref="CenteredOn"/>.</exception>
    public static Result<ConstrainedArcs> MakeCenteredOn(Tangent first, Tangent second, Tangent centerOn, Sagitta sagitta = Sagitta.Short, Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null) =>
        Failures.Try(() => CenteredOn(first, second, centerOn, sagitta, selector));

    /// <summary>The arcs tangent to (or through) two objects, their centres on <paramref name="centerOn"/>.</summary>
    public static ConstrainedArcs CenteredOn(Tangent first, Tangent second, Tangent centerOn, Sagitta sagitta = Sagitta.Short,
                                             Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null) =>
        // A step (decision 3032): what solving warns of is the arcs'
        Failures.Step(() => new ConstrainedArcs(Select(CurveObjects.Solved("arcs", () => ArcsCenteredOn(first, second, centerOn, sagitta)), selector)));

    internal static Curve Select(ShapeList<Edge> edges, Func<ShapeList<Edge>, IEnumerable<Edge>>? selector)
    {
        var selected = selector is null ? [.. edges] : selector(edges)?.ToList();
        if (selected is null || !selected.Any())
            throw new LayerArgumentException("The selector must return edges, not null.");
        return new Curve(selected);
    }
}

/// <summary>
/// The planar lines on XY constrained by other objects (see <c>MakeConstrainedLines</c>), as
/// a curve of one or more edges, optionally narrowed by a selector.
/// </summary>
public class ConstrainedLines : BaseCurveObject
{
    // Before D3, the public ConstrainedLines.MakeConstrainedLines, which only this class used
    /// <summary>The planar lines on XY tangent to a curve in a direction (its X and Y), measured from a reference axis.</summary>
    private static ShapeList<Edge> Lines(Tangent first, Axis3D reference, Vector3D direction) =>
        ConstrainedSolvers.TanOrientedLines(first.Resolved(), reference, Math.Atan2(direction.Y, direction.X));

    // Before D3, the public ConstrainedLines.MakeConstrainedLines, which only this class used
    /// <summary>The planar lines on XY tangent to a curve at <paramref name="angle"/> from a reference axis.</summary>
    private static ShapeList<Edge> Lines(Tangent first, Axis3D reference, Angle angle) =>
        ConstrainedSolvers.TanOrientedLines(first.Resolved(), reference, angle.Degrees * Constants.DegToRad);

    // Before D3, the public ConstrainedLines.MakeConstrainedLines, which only this class used
    /// <summary>The planar lines on XY tangent to two curves, or to a curve and through a point.</summary>
    private static ShapeList<Edge> Lines(Tangent first, Tangent second)
    {
        var sorted = EdgeExtensions.Sorted(first, second);
        if (sorted[0].IsPoint)
            throw new LayerArgumentException("A line tangent to two things needs at least one of them to be a curve: two points give a line through them, not a tangent one.", "first");
        return ConstrainedSolvers.TwoTanLines(sorted[0], sorted[1]);
    }

    /// <summary>
    /// <see cref="ConstrainedLines"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ConstrainedLines&gt;</c> holds only a ConstrainedLines, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ConstrainedLines> Make(Tangent first, Tangent second, Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null) =>
        Failures.Try(() => new ConstrainedLines(first, second, selector));

    /// <summary>
    /// The lines tangent to two curves, or to a curve and through a point, each from the one contact to the other. Where the
    /// two touch each other the contacts are one point, and the tangent there is centred on it, as long as the smaller of
    /// the two is across (a circle's diameter).
    /// </summary>
    /// <exception cref="ArgumentException">Both are points: there is no curve to be tangent to.</exception>
    public ConstrainedLines(Tangent first, Tangent second, Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null)
        : base(() => ConstrainedArcs.Select(CurveObjects.Solved("lines", () => Lines(first, second)), selector))
    {
    }

    /// <summary>
    /// <see cref="ConstrainedLines"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ConstrainedLines&gt;</c> holds only a ConstrainedLines, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ConstrainedLines> Make(Tangent first, Axis3D reference, Angle angle,
                                                Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null) =>
        Failures.Try(() => new ConstrainedLines(first, reference, angle, selector));

    /// <summary>The lines tangent to a curve at <paramref name="angle"/> from a reference axis.</summary>
    public ConstrainedLines(Tangent first, Axis3D reference, Angle angle, Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null)
        : base(() => ConstrainedArcs.Select(CurveObjects.Solved("lines", () => Lines(first, reference, angle)), selector))
    {
    }

    /// <summary>
    /// <see cref="ConstrainedLines"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ConstrainedLines&gt;</c> holds only a ConstrainedLines, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ConstrainedLines> Make(Tangent first, Axis3D reference, Vector3D direction,
                                                Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null) =>
        Failures.Try(() => new ConstrainedLines(first, reference, direction, selector));

    /// <summary>The lines tangent to a curve in a direction (its X and Y) measured from a reference axis.</summary>
    public ConstrainedLines(Tangent first, Axis3D reference, Vector3D direction, Func<ShapeList<Edge>, IEnumerable<Edge>>? selector = null)
        : base(() => ConstrainedArcs.Select(CurveObjects.Solved("lines", () => Lines(first, reference, direction)), selector))
    {
    }
}

/// <summary>
/// A circular arc from a point and tangent to a tangent point on another curve; which arc <see cref="Keep.Top"/> or
/// <see cref="Keep.Bottom"/> picks depends on the geometry. Contains a solver.
/// </summary>
public class DoubleTangentArc : BaseEdgeObject
{
    /// <summary>
    /// <see cref="DoubleTangentArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;DoubleTangentArc&gt;</c> holds only a DoubleTangentArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<DoubleTangentArc> Make(Point3D point, Vector3D tangent, IShape1D other, Keep keep = Keep.Top) =>
        Failures.Try(() => new DoubleTangentArc(point, tangent, other, keep));

    /// <summary>An arc from <paramref name="point"/> along <paramref name="tangent"/>, tangent to <paramref name="other"/>.</summary>
    /// <remarks>
    /// It looks to each side of the tangent for the arc that <paramref name="other"/> lies outside the circle of;
    /// <paramref name="keep"/> chooses between the two. Where only one side has one, Top and Bottom both give it: an arc that
    /// goes round <paramref name="other"/>, touching it from outside it, isn't looked for.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="other"/> is null.</exception>
    /// <exception cref="ArgumentException">The keep isn't Top or Bottom.</exception>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.NoSolution"/>: the objects aren't in one plane, or no arc was found; or the arc
    /// couldn't be made (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public DoubleTangentArc(Point3D point, Vector3D tangent, IShape1D other, Keep keep = Keep.Top)
        : base(() => BuildShape(point, tangent, other, keep))
    {
    }

    private static Edge BuildShape(Point3D arcPoint, Vector3D tangent, IShape1D other, Keep keep)
    {
        LayerArgumentNullException.ThrowIfNull(other);
        if (keep is not (Keep.Top or Keep.Bottom))
            throw new LayerArgumentException($"Only the TOP or BOTTOM options are supported not {keep}");
        return Failures.Building(() => "double tangent arc", () => Build(arcPoint, tangent, other, keep));
    }

    private static Edge Build(Point3D arcPoint, Vector3D tangent, IShape1D other, Keep keep)
    {
        var arcTangent = tangent.Normalized();
        var coplane = ShapeBuilders.LineEdge(arcPoint, arcPoint + arcTangent).CommonPlane(other.Edges().Select(e => (IShape1D?)e))
                      ?? throw Failures.Expected(ModelingDiagnostics.NoSolution, "DoubleTangentArc only works on a single plane");
        var workplane = coplane.Reversed();   // flipped to help with TOP/BOTTOM
        var rotationAxis = Axis3D.Through(new Point3D(0, 0, 0), workplane.ZDirection);
        // Protect against massive circles that are effectively straight lines
        var maxSize = 10 * other.BoxWithWarnings().Including(arcPoint).Diagonal;

        var centers = new List<Point3D>();
        foreach (var angle in new[] { 90.0, -90.0 })
        {
            var bisector = arcTangent.Rotated(rotationAxis, Angle.FromDegrees(angle));
            var radius = Numerics.MinimizeNelderMead(r => Math.Abs(other.DistanceTo(arcPoint + bisector * r) - r), 0.0, 0.0, maxSize,
                                                   Constants.Tolerance);
            if (!(radius > 0))
                continue;   // no circle this side
            var center = arcPoint + bisector * radius;

            // Check for matching tangents
            var circle = ShapeBuilders.CircularEdge(radius, Frame3D.At(center, zDirection: rotationAxis.Direction));
            var (distance, p1, p2) = other.DistanceToWithClosestPoints(circle);
            if (distance > Constants.Tolerance)
                continue;   // they aren't touching
            var otherAxis = Axis3D.Through(p1, other.TangentAt(p1));
            var circleAxis = Axis3D.Through(p2, circle.TangentAt(p2));
            if (otherAxis.IsParallel(circleAxis, Angle.FromDegrees(0.05)))
                centers.Add(center);
        }
        if (centers.Count == 0)
            throw Failures.Expected(ModelingDiagnostics.NoSolution, "No double tangent arcs found");

        // If there are several solutions, the one wanted
        var chosen = keep == Keep.Top ? centers[0] : centers[^1];
        var (_, tangentPoint, _) = other.DistanceToWithClosestPoints(chosen);
        return new TangentArc(arcPoint, tangentPoint, arcTangent);
    }
}

/// <summary>An elliptical arc of a centre and x and y radii, over an angular size or to a limit, optionally rotated.</summary>
public class EllipticalCenterArc : BaseEdgeObject
{
    /// <summary>
    /// <see cref="EllipticalCenterArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;EllipticalCenterArc&gt;</c> holds only an EllipticalCenterArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 90° (π/2 radians).</remarks>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<EllipticalCenterArc> Make(Point3D center, double xRadius, double yRadius, Angle startAngle = default,
                                                   Angle? sweepAngle = null, Angle rotation = default) =>
        Failures.Try(() => new EllipticalCenterArc(center, xRadius, yRadius, startAngle, sweepAngle, rotation));

    /// <summary>An arc from <paramref name="startAngle"/> over <paramref name="sweepAngle"/> (negative for clockwise), rotated by <paramref name="rotation"/>.</summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 90° (π/2 radians). A full turn, or one past it by no more than rounding, is the whole ellipse.</remarks>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="sweepAngle"/> is 0, or more than a full turn.</exception>
    public EllipticalCenterArc(Point3D center, double xRadius, double yRadius, Angle startAngle = default, Angle? sweepAngle = null,
                               Angle rotation = default)
        : base(() =>
        {
            var sweep = sweepAngle is { } given ? SweptAngle.Degrees(given, nameof(sweepAngle), "An elliptical arc") : 90.0;
            return Failures.Building(() => "elliptical arc", () => ShapeBuilders.EllipticalEdge(xRadius, yRadius, startAngle: startAngle, endAngle: Angle.FromDegrees(startAngle.Degrees + sweep),
                                                                                                angularDirection: CurveObjects.DirectionOf(sweep))
                                                                                .Rotated(Axis3D.ZAxis, rotation).Translated(center.ToVector()));
        })
    {
    }

    /// <summary>
    /// <see cref="EllipticalCenterArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;EllipticalCenterArc&gt;</c> holds only an EllipticalCenterArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<EllipticalCenterArc> Make(Point3D center, double xRadius, double yRadius, Angle startAngle, CurveExtent arcExtent,
                                                   Angle rotation = default) =>
        Failures.Try(() => new EllipticalCenterArc(center, xRadius, yRadius, startAngle, arcExtent, rotation));

    /// <summary>An arc from <paramref name="startAngle"/> to its first intersection with <paramref name="arcExtent"/>, whichever way round is shorter.</summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.ExtentNotReached"/>: neither way round meets the limit; or the arc couldn't be made
    /// (<see cref="Make(Point3D, double, double, Angle, CurveExtent, Angle)"/> gives the same
    /// as a result).
    /// </exception>
    public EllipticalCenterArc(Point3D center, double xRadius, double yRadius, Angle startAngle, CurveExtent arcExtent, Angle rotation = default)
        : base(() => { arcExtent.Held("arcExtent"); return Failures.Building(() => "elliptical arc", () => BuildShape(center, xRadius, yRadius, startAngle.Degrees, arcExtent, rotation.Degrees)); })
    {
    }

    private static Edge BuildShape(Point3D center, double xRadius, double yRadius, double startAngle, CurveExtent limit, double rotation)
    {
        // The whole ellipse, beginning and ending at the start of the arc
        var curve = ShapeBuilders.EllipticalEdge(xRadius, yRadius, startAngle: Angle.FromDegrees(startAngle), endAngle: Angle.FromDegrees(startAngle + 360.0))
            .Rotated(Axis3D.ZAxis, Angle.FromDegrees(rotation)).Translated(center.ToVector());
        return CurveObjects.ShortestTrimmed(limit, curve, curve.Reversed(reconstruct: true))
               ?? throw CurveObjects.NotReached($"EllipticalCenterArc doesn't intersect arc limit {limit}");
    }
}

/// <summary>
/// An elliptical arc from a start point and tangent, of x and y radii and an angular size, placed by the angular position
/// of the start or by the direction of the major axis.
/// </summary>
public class EllipticalStartArc : BaseEdgeObject
{
    /// <summary>
    /// <see cref="EllipticalStartArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;EllipticalStartArc&gt;</c> holds only an EllipticalStartArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<EllipticalStartArc> Make(Point3D startPoint, Vector3D startTangent, double xRadius, double yRadius, Angle sweepAngle,
                                                  Angle? startAngle = null, Vector3D? majorAxisDirection = null) =>
        Failures.Try(() => new EllipticalStartArc(startPoint, startTangent, xRadius, yRadius, sweepAngle, startAngle, majorAxisDirection));

    /// <summary>
    /// An arc from <paramref name="startPoint"/> along <paramref name="startTangent"/> over <paramref name="sweepAngle"/>
    /// degrees (negative for clockwise); one of <paramref name="startAngle"/> (the start's angular position) or
    /// <paramref name="majorAxisDirection"/> (the ellipse's x direction) must be given.
    /// </summary>
    /// <exception cref="ArgumentException">Neither the start angle nor the major axis direction is given.</exception>
    public EllipticalStartArc(Point3D startPoint, Vector3D startTangent, double xRadius, double yRadius, Angle sweepAngle, Angle? startAngle = null,
                              Vector3D? majorAxisDirection = null)
        : base(() => BuildShape(startPoint, startTangent, xRadius, yRadius, SweptAngle.Degrees(sweepAngle, nameof(sweepAngle), "An elliptical arc"), startAngle?.Degrees, majorAxisDirection))
    {
    }

    private static Edge BuildShape(Point3D startPoint, Vector3D startTangent, double xRadius, double yRadius, double arcSize, double? startAngle,
                             Vector3D? majorAxisDir)
    {
        if (startAngle is null && majorAxisDir is null)
            throw new LayerArgumentException("Give a start angle or a major axis direction.");
        return Failures.Building(() => "elliptical arc", () => Build(startPoint, startTangent, xRadius, yRadius, arcSize, startAngle, majorAxisDir));
    }

    private static Edge Build(Point3D startPoint, Vector3D startTangent, double xRadius, double yRadius, double arcSize, double? startAngle,
                              Vector3D? majorAxisDir)
    {
        static Vector3D ProjectToPlane(Vector3D v, Vector3D n)
        {
            n = n.Normalized();
            return v - n * v.Dot(n);
        }

        // On the XY plane (the builder's workplane in builder mode)
        var tangent = startTangent.Normalized();
        var normal = new Vector3D(0, 0, 1);
        Vector3D xDir, yDir;
        Point3D origin;
        double angle;
        if (startAngle is { } given)
        {
            var rad = given * Constants.DegToRad;
            var planeTangent = ProjectToPlane(tangent, normal).Normalized();
            var a = -xRadius * Math.Sin(rad);
            var b = yRadius * Math.Cos(rad);
            xDir = ((planeTangent * a - normal.Cross(planeTangent) * b) * (1.0 / (a * a + b * b))).Normalized();
            yDir = normal.Cross(xDir);
            origin = startPoint - xDir * (xRadius * Math.Cos(rad)) - yDir * (yRadius * Math.Sin(rad));
            angle = given;
        }
        else if (majorAxisDir is { } major)
        {
            xDir = ProjectToPlane(major, normal).Normalized();
            yDir = normal.Cross(xDir);
            var planeTangent = ProjectToPlane(tangent, normal);
            var rad = Math.Atan2(-(planeTangent.Dot(xDir) / xRadius), planeTangent.Dot(yDir) / yRadius);
            origin = startPoint - xDir * (xRadius * Math.Cos(rad)) - yDir * (yRadius * Math.Sin(rad));
            angle = rad * Constants.RadToDeg;
        }
        else
            throw new LayerArgumentException("Give a start angle or a major axis direction.");

        var plane = Frame3D.At(origin, xDir, normal);
        return ShapeBuilders.EllipticalEdge(xRadius, yRadius, plane, Angle.FromDegrees(angle), Angle.FromDegrees(angle + arcSize), CurveObjects.DirectionOf(arcSize));
    }
}

/// <summary>A parabolic arc of a vertex and focal length, over an angular size or to a limit, optionally rotated.</summary>
public class ParabolicCenterArc : BaseEdgeObject
{
    // Before D3, the public Edge.MakeParabola, which only this class used
    /// <summary>An arc of a parabola with its vertex at the plane's origin, opening along the plane's x axis.</summary>
    /// <remarks>Left null, <paramref name="endAngle"/> 90° (π/2 radians).</remarks>
    private static Edge ParabolaEdge(double focalLength, Frame3D? plane = null, Angle startAngle = default, Angle? endAngle = null,
                                    AngularDirection angularDirection = AngularDirection.Counterclockwise)
    {
        Checks.Size(focalLength, "A parabola's focal length");
        Frame3D planeFrame = plane ?? Frame3D.XY;
        var ax2 = planeFrame;
        var parabola = new Parabola3D(ax2, focalLength);
        var arc = Failures.Get(TrimmedCurve3D.Arc(parabola, startAngle.Degrees * Constants.DegToRad, (endAngle?.Degrees ?? 90.0) * Constants.DegToRad,
                                                  angularDirection == AngularDirection.Counterclockwise), () => "arc of parabola");
        return EdgeExtensions.FromCurve(arc);
    }

    /// <summary>
    /// <see cref="ParabolicCenterArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ParabolicCenterArc&gt;</c> holds only a ParabolicCenterArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 90° (π/2 radians).</remarks>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ParabolicCenterArc> Make(Point3D vertex, double focalLength, Angle startAngle = default, Angle? sweepAngle = null,
                                                  Angle rotation = default) =>
        Failures.Try(() => new ParabolicCenterArc(vertex, focalLength, startAngle, sweepAngle, rotation));

    /// <summary>An arc from <paramref name="startAngle"/> over <paramref name="sweepAngle"/> (negative for clockwise), rotated by <paramref name="rotation"/>.</summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 90° (π/2 radians).</remarks>
    public ParabolicCenterArc(Point3D vertex, double focalLength, Angle startAngle = default, Angle? sweepAngle = null, Angle rotation = default)
        : base(() =>
        {
            var sweep = sweepAngle is { } given ? SweptAngle.Open(given, nameof(sweepAngle), "An arc of a parabola") : 90.0;
            return Failures.Building(() => "arc of parabola", () => ParabolaEdge(focalLength, startAngle: startAngle, endAngle: Angle.FromDegrees(startAngle.Degrees + sweep),
                                                                                 angularDirection: CurveObjects.DirectionOf(sweep))
                                                                    .Rotated(Axis3D.ZAxis, rotation).Translated(vertex.ToVector()));
        })
    {
    }

    /// <summary>
    /// <see cref="ParabolicCenterArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ParabolicCenterArc&gt;</c> holds only a ParabolicCenterArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ParabolicCenterArc> Make(Point3D vertex, double focalLength, Angle startAngle, CurveExtent arcExtent,
                                                  Angle rotation = default) =>
        Failures.Try(() => new ParabolicCenterArc(vertex, focalLength, startAngle, arcExtent, rotation));

    /// <summary>An arc from <paramref name="startAngle"/> to where it first meets <paramref name="arcExtent"/>, whichever way is shorter.</summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.ExtentNotReached"/>: neither way meets the limit; or the arc couldn't be made
    /// (<see cref="Make(Point3D, double, Angle, CurveExtent, Angle)"/> gives the same as a
    /// result).
    /// </exception>
    public ParabolicCenterArc(Point3D vertex, double focalLength, Angle startAngle, CurveExtent arcExtent, Angle rotation = default)
        : base(() => { arcExtent.Held("arcExtent"); return Failures.Building(() => "arc of parabola", () => BuildShape(vertex, focalLength, startAngle.Degrees, arcExtent, rotation.Degrees)); })
    {
    }

    private static Edge BuildShape(Point3D vertex, double focalLength, double startAngle, CurveExtent arcLimit, double rotation) =>
        CurveObjects.OpenConicToLimit(
            (from, to) => ParabolaEdge(focalLength, startAngle: Angle.FromDegrees(from), endAngle: Angle.FromDegrees(to),
                                            angularDirection: to >= from ? AngularDirection.Counterclockwise : AngularDirection.Clockwise)
                .Rotated(Axis3D.ZAxis, Angle.FromDegrees(rotation)).Translated(vertex.ToVector()),
            // The angle is the distance along the directrix, so a point of the parabola is at least that far from the vertex
            reach => (-reach * Constants.RadToDeg, reach * Constants.RadToDeg),
            vertex, focalLength, startAngle, arcLimit)
        ?? throw CurveObjects.NotReached($"ParabolicCenterArc doesn't intersect arc limit {arcLimit}");
}

/// <summary>A hyperbolic arc of a centre and x and y radii, over an angular size or to a limit, optionally rotated.</summary>
public class HyperbolicCenterArc : BaseEdgeObject
{
    // Before D3, the public Edge.MakeHyperbola, which only this class used
    /// <summary>A hyperbola, or an arc of one, centred on the plane's origin (default XY).</summary>
    /// <remarks>Left null, <paramref name="startAngle"/> 360° (2π radians), <paramref name="endAngle"/> 360° (2π radians).</remarks>
    private static Edge HyperbolaEdge(double xRadius, double yRadius, Frame3D? plane = null, Angle? startAngle = null, Angle? endAngle = null,
                                     AngularDirection angularDirection = AngularDirection.Counterclockwise)
    {
        Checks.Size(xRadius, "A hyperbola's X radius");
        Checks.Size(yRadius, "A hyperbola's Y radius");
        Frame3D planeFrame = plane ?? Frame3D.XY;
        var origin = planeFrame.Origin;
        var zDir = planeFrame.ZDirection.ToDirection();
        var ax1 = new Axis3D(origin, zDir);
        var ax2 = planeFrame;
        double correction;
        Hyperbola3D hyperbola;
        if (yRadius > xRadius)
        {
            correction = 90.0 * Constants.DegToRad;
            var swapped = new Hyperbola3D(ax2, yRadius, xRadius);
            hyperbola = swapped.Rotated(ax1, Angle.FromRadians(correction));
        }
        else
        {
            correction = 0.0;
            hyperbola = new Hyperbola3D(ax2, xRadius, yRadius);
        }
        {
            if ((startAngle?.Degrees ?? 360.0) == (endAngle?.Degrees ?? 360.0))
                return EdgeExtensions.FromCurve(new HyperbolaCurve3D(hyperbola));
            var arc = Failures.Get(TrimmedCurve3D.Arc(hyperbola, (startAngle?.Degrees ?? 360.0) * Constants.DegToRad - correction,
                                                      (endAngle?.Degrees ?? 360.0) * Constants.DegToRad - correction,
                                                      angularDirection == AngularDirection.Counterclockwise), () => "arc of hyperbola");
            return EdgeExtensions.FromCurve(arc);
        }
    }

    /// <summary>
    /// <see cref="HyperbolicCenterArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;HyperbolicCenterArc&gt;</c> holds only a HyperbolicCenterArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 90° (π/2 radians).</remarks>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<HyperbolicCenterArc> Make(Point3D center, double xRadius, double yRadius, Angle startAngle = default,
                                                   Angle? sweepAngle = null, Angle rotation = default) =>
        Failures.Try(() => new HyperbolicCenterArc(center, xRadius, yRadius, startAngle, sweepAngle, rotation));

    /// <summary>An arc from <paramref name="startAngle"/> over <paramref name="sweepAngle"/> (negative for clockwise), rotated by <paramref name="rotation"/>.</summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 90° (π/2 radians).</remarks>
    public HyperbolicCenterArc(Point3D center, double xRadius, double yRadius, Angle startAngle = default, Angle? sweepAngle = null,
                               Angle rotation = default)
        : base(() =>
        {
            var sweep = sweepAngle is { } given ? SweptAngle.Open(given, nameof(sweepAngle), "An arc of a hyperbola") : 90.0;
            return Failures.Building(() => "arc of hyperbola", () => HyperbolaEdge(xRadius, yRadius, startAngle: startAngle, endAngle: Angle.FromDegrees(startAngle.Degrees + sweep),
                                                                                   angularDirection: CurveObjects.DirectionOf(sweep))
                                                                     .Rotated(Axis3D.ZAxis, rotation).Translated(center.ToVector()));
        })
    {
    }

    /// <summary>
    /// <see cref="HyperbolicCenterArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;HyperbolicCenterArc&gt;</c> holds only a HyperbolicCenterArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<HyperbolicCenterArc> Make(Point3D center, double xRadius, double yRadius, Angle startAngle, CurveExtent arcExtent,
                                                   Angle rotation = default) =>
        Failures.Try(() => new HyperbolicCenterArc(center, xRadius, yRadius, startAngle, arcExtent, rotation));

    /// <summary>An arc from <paramref name="startAngle"/> to where it first meets <paramref name="arcExtent"/>, whichever way is shorter.</summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.ExtentNotReached"/>: neither way meets the limit; or the arc couldn't be made
    /// (<see cref="Make(Point3D, double, double, Angle, CurveExtent, Angle)"/> gives the same
    /// as a result).
    /// </exception>
    public HyperbolicCenterArc(Point3D center, double xRadius, double yRadius, Angle startAngle, CurveExtent arcExtent, Angle rotation = default)
        : base(() => { arcExtent.Held("arcExtent"); return Failures.Building(() => "arc of hyperbola", () => BuildShape(center, xRadius, yRadius, startAngle.Degrees, arcExtent, rotation.Degrees)); })
    {
    }

    private static Edge BuildShape(Point3D center, double xRadius, double yRadius, double startAngle, CurveExtent limit, double rotation)
    {
        Edge Hyperbola(double from, double to) =>
            HyperbolaEdge(xRadius, yRadius, startAngle: Angle.FromDegrees(from), endAngle: Angle.FromDegrees(to),
                               angularDirection: to >= from ? AngularDirection.Counterclockwise : AngularDirection.Clockwise)
                .Rotated(Axis3D.ZAxis, Angle.FromDegrees(rotation)).Translated(center.ToVector());

        // A point of the hyperbola is minor radius × sinh(angle) from its major axis, measured from where the curve crosses it
        var minorRadius = Math.Min(xRadius, yRadius);
        var axisAngle = yRadius > xRadius ? 90.0 : 0.0;
        (double, double) Within(double reach)
        {
            var halfRange = Math.Asinh(reach / minorRadius) * Constants.RadToDeg;
            return (axisAngle - halfRange, axisAngle + halfRange);
        }

        return CurveObjects.OpenConicToLimit(Hyperbola, Within, center, xRadius + yRadius, startAngle, limit)
               ?? throw CurveObjects.NotReached($"HyperbolicCenterArc doesn't intersect arc limit {limit}");
    }
}

/// <summary>
/// A helix of a pitch, height and radius, optionally tapered by a cone angle (positive to widen, negative to narrow, the
/// radius being that at the start).
/// </summary>
public class Helix : BaseEdgeObject
{
    /// <summary>
    /// <see cref="Helix"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Helix&gt;</c> holds only a Helix, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Helix> Make(double pitch, double height, double radius, Point3D? center = null, Vector3D? direction = null,
                                     Angle coneAngle = default, bool leftHanded = false) =>
        Failures.Try(() => new Helix(pitch, height, radius, center, direction, coneAngle, leftHanded));

    /// <summary>
    /// A helix about <paramref name="direction"/> through <paramref name="center"/>. The pitch and the height are measured
    /// along the axis, on a cone too: it turns height / pitch times.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="pitch"/> or <paramref name="height"/> isn't above 0 and
    /// finite, <paramref name="radius"/> isn't finite and above 0 (at least 0 on a cone), <paramref name="coneAngle"/> isn't
    /// between -90° and 90°, or the cone narrows to its tip before <paramref name="height"/>.</exception>
    public Helix(double pitch, double height, double radius, Point3D? center = null, Vector3D? direction = null, Angle coneAngle = default,
                 bool leftHanded = false)
        : base(() => Checked(pitch, height, radius, coneAngle) ?? Failures.Building(() => "helix", () => ShapeBuilders.HelixEdge(pitch, height, radius, center ?? new Point3D(0, 0, 0), direction ?? new Vector3D(0, 0, 1),
                                                                       coneAngle, leftHanded)))
    {
    }

    // The arguments a helix can't be made of, refused before anything is built (decision 3034): a pitch or height of 0 or
    // less makes no turn (the kernel refused it as "out of range"), a cylinder of radius 0 or less no surface. Never a value
    private static Edge? Checked(double pitch, double height, double radius, Angle coneAngle)
    {
        if (!(pitch > 0) || !double.IsFinite(pitch))
            throw new LayerArgumentOutOfRangeException(nameof(pitch), pitch, $"A helix's pitch must be above 0 and finite; it was {pitch}.");
        if (!(height > 0) || !double.IsFinite(height))
            throw new LayerArgumentOutOfRangeException(nameof(height), height, $"A helix's height must be above 0 and finite; it was {height}.");
        if (!double.IsFinite(radius) || radius < 0 || (radius == 0 && coneAngle.Degrees == 0))
            throw new LayerArgumentOutOfRangeException(nameof(radius), radius,
                $"A helix's radius must be finite and above 0 (at least 0 on a cone, which grows from it); it was {radius}.");
        if (!(Math.Abs(coneAngle.Degrees) < 90))
            throw new LayerArgumentOutOfRangeException(nameof(coneAngle), coneAngle,
                $"A helix's cone angle must be between -90° and 90°, from the axis; it was {Formatting.Number(coneAngle.Degrees)}°.");
        // A cone that narrows ends at its tip: past it the helix went on, on the cone's other side (decision 87602)
        if (coneAngle.Degrees < 0)
        {
            var most = radius / -Math.Tan(coneAngle.Degrees * Constants.DegToRad);
            if (height > most * (1 + Checks.Hair))
                throw radius == 0
                    ? new LayerArgumentOutOfRangeException(nameof(radius), radius, $"A helix on a cone that narrows ({Formatting.Number(coneAngle.Degrees)}°) needs a radius above 0 to start from; it was 0.")
                    : new LayerArgumentOutOfRangeException(nameof(height), height,
                        $"A helix of radius {Formatting.Number(radius)} on a cone of {Formatting.Number(coneAngle.Degrees)}° reaches the cone's tip at a height of {most.ToString("G12", System.Globalization.CultureInfo.InvariantCulture)}; its height was {Formatting.Number(height)}. Give at most that.");
        }
        return null;
    }
}

/// <summary>
/// Straight lines through successive points with their corners filleted to a radius (zero for a sharp corner), optionally
/// closed with an extra line.
/// </summary>
public class FilletPolyline : BaseWireObject
{
    /// <summary>
    /// <see cref="FilletPolyline"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;FilletPolyline&gt;</c> holds only a FilletPolyline, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<FilletPolyline> Make(IEnumerable<Point3D> points, double radius, bool close = false) =>
        Failures.Try(() => new FilletPolyline(points, radius, close));

    /// <summary>A polyline with every corner filleted to <paramref name="radius"/>.</summary>
    /// <exception cref="ArgumentException">Fewer than two points, or a radius that is negative or not finite.</exception>
    public FilletPolyline(IEnumerable<Point3D> points, double radius, bool close = false)
        : base(() => BuildShape([.. points], null, radius, close))
    {
    }

    /// <summary>
    /// <see cref="FilletPolyline"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;FilletPolyline&gt;</c> holds only a FilletPolyline, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<FilletPolyline> Make(IEnumerable<Point3D> points, IEnumerable<double> radii, bool close = false) =>
        Failures.Try(() => new FilletPolyline(points, radii, close));

    /// <summary>A polyline with each corner filleted to its own radius (one per corner, in order).</summary>
    /// <exception cref="ArgumentException">Fewer than two points, a radius count that doesn't match the corners, or a radius that is negative or not finite.</exception>
    public FilletPolyline(IEnumerable<Point3D> points, IEnumerable<double> radii, bool close = false)
        : base(() => BuildShape([.. points], [.. radii], 0, close))
    {
    }

    private static Wire BuildShape(List<Point3D> points, List<double>? radii, double radius, bool close)
    {
        // Polylines closed by the user
        if (points.Count > 0 && (points[0] - points[^1]).Magnitude < Constants.Tolerance)
        {
            close = true;
            points.RemoveAt(points.Count - 1);
        }
        if (points.Count < 2)
            throw new LayerArgumentException("A filleted polyline needs at least two points.", nameof(points));

        var openEnds = close ? 0 : 1;
        if (radii is null)
            radii = [.. Enumerable.Repeat(radius, points.Count)];
        else if (radii.Count != points.Count - openEnds * 2)
            throw new LayerArgumentException($"radius list length ({radii.Count}) must match angle count ({points.Count - openEnds * 2})");
        foreach (var r in radii)
            if (!(r >= 0) || double.IsInfinity(r))
                throw new LayerArgumentException($"radius {r} must be non-negative and finite");
        return Failures.Building(() => "fillet polyline", () => Build(points, radii, close, openEnds));
    }

    private static Wire Build(List<Point3D> points, List<double> radii, bool close, int openEnds)
    {
        // A closed polyline of two points goes there and back: it has no corner to fillet
        if (close && points.Count < 3)
            throw Failures.Expected(ModelingDiagnostics.ConstructionFailed, "A closed FilletPolyline needs three or more distinct points.");

        // The sides: side i leaves point i. One of no length is refused as a line is
        int count = points.Count, sideCount = close ? count : count - 1;
        var sides = new (Point3D From, Point3D To, Vector3D Along, double Length)[sideCount];
        for (int i = 0; i < sideCount; i++)
        {
            var (from, to) = (points[i], points[(i + 1) % count]);
            var length = (to - from).Magnitude;
            if (length <= Tolerances.Linear)
                ShapeBuilders.LineEdge(from, to);
            sides[i] = (from, to, (to - from) / length, length);
        }

        // Each corner's round, and how much it takes of its two sides, which depends on the angle between them alone: a
        // point the path goes straight on through has no corner, and a sharp one takes nothing
        var rounds = Rounds([.. Enumerable.Range(0, count).Select(i => i < openEnds || i >= count - openEnds ? 0.0 : radii[i - openEnds])]);
        if (Tight(rounds) is { } tight)
            throw DoesNotFit(tight);

        (double Radius, double Reach, double Turn)[] Rounds(double[] radius)
        {
            var made = new (double Radius, double Reach, double Turn)[count];
            for (int i = openEnds; i < count - openEnds; i++)
            {
                if (radius[i] == 0)
                    continue;
                var (before, after) = (sides[(i - 1 + count) % count].Along, sides[i].Along);
                var turn = Math.Atan2(before.Cross(after).Magnitude, before.Dot(after));
                if (radius[i] < Constants.Tolerance)
                    throw Failures.Expected(ModelingDiagnostics.FilletFailed,
                        $"The corner at {Formatting.Point(points[i])} can't be filleted with a radius of {Formatting.Number(radius[i])}: it is under the "
                        + $"tolerance of {Formatting.Number(Constants.Tolerance)}. A radius of 0 leaves the corner sharp.");
                if (radius[i] * turn < Constants.Tolerance)
                    continue;
                if (Math.PI - turn < 1e-9)
                    throw Failures.Expected(ModelingDiagnostics.FilletFailed,
                        $"The corner at {Formatting.Point(points[i])} can't be filleted: the path turns straight back on itself there, and no arc touches both of its sides.");
                made[i] = (radius[i], radius[i] * Math.Tan(turn / 2), turn);
            }
            return made;
        }

        // The first side its rounds don't fit on. Two rounds may meet on a side, or one use up an end side, exactly; past that
        // the path would turn back on itself, and a line shorter than the tolerance can't be left between them
        int? Tight((double Radius, double Reach, double Turn)[] given)
        {
            for (int i = 0; i < sideCount; i++)
            {
                var taken = given[i].Reach + given[(i + 1) % count].Reach;
                var left = sides[i].Length - taken;
                if (left < -Tolerances.Linear || (left > Tolerances.Linear && left < Constants.Tolerance && taken > 0))
                    return i;
            }
            return null;
        }

        // The figure as said, rounded down from the largest that fits to the first of fewer digits with which the whole path builds
        string? Said(double largest, Func<double, double[]> radiusOf)
        {
            for (int digits = 6; digits > 0 && largest >= Constants.Tolerance; digits--)
            {
                var unit = Math.Pow(10, Math.Floor(Math.Log10(largest)) - digits + 1);
                foreach (var steps in new[] { Math.Round(largest / unit), Math.Floor(largest / unit), Math.Floor(largest / unit) - 1 })
                {
                    var said = Formatting.Number(double.Parse((steps * unit).ToString("G6", System.Globalization.CultureInfo.InvariantCulture), System.Globalization.CultureInfo.InvariantCulture));
                    var value = double.Parse(said, System.Globalization.CultureInfo.InvariantCulture);
                    if (value < Constants.Tolerance || value > largest * (1 + 1e-9))
                        continue;
                    var tried = radiusOf(value);
                    if (tried.All(r => r == 0 || r >= Constants.Tolerance) && Tight(Rounds(tried)) is null)
                        return said;
                }
            }
            return null;
        }

        ModelingException DoesNotFit(int tight)
        {
            static string Reach(double value) => value.ToString("G6", System.Globalization.CultureInfo.InvariantCulture);
            int next = (tight + 1) % count;
            var (from, to, _, length) = sides[tight];
            var (first, second) = (rounds[tight], rounds[next]);
            var left = length - first.Reach - second.Reach;
            var side = $"the side from {Formatting.Point(from)} to {Formatting.Point(to)}, {Reach(length)} long";
            var (corner, only) = first.Reach > 0 ? (from, first) : (to, second);
            var what = first.Reach > 0 && second.Reach > 0
                ? $"the rounds at its two ends, of radius {Formatting.Number(first.Radius)} and {Formatting.Number(second.Radius)}, take {Reach(first.Reach)} and {Reach(second.Reach)} of it"
                : $"the round at {Formatting.Point(corner)}, of radius {Formatting.Number(only.Radius)}, takes {Reach(only.Reach)} of it";
            var why = left < 0
                ? $"The radius is too large for {side}: {what}."
                : $"The radius all but uses up {side}: {what}, which leaves {Reach(left)}, under the tolerance of {Formatting.Number(Constants.Tolerance)}.";

            double[] given = [.. rounds.Select(r => r.Radius)];
            // Every radius made smaller alike: the largest part of them that fits every side
            var part = Enumerable.Range(0, sideCount).Select(i => (sides[i].Length, Reach: rounds[i].Reach + rounds[(i + 1) % count].Reach))
                .Where(s => s.Reach > 0).Min(s => s.Length / s.Reach);
            var radiuses = given.Where(r => r > 0).Distinct().ToList();
            if (radiuses.Count == 1)
                return Refused(Said(radiuses[0] * part, value => [.. given.Select(r => r > 0 ? value : 0)]) is { } all
                    ? $"The largest radius that fits the whole path is {all}." : null);

            // One of the two corners' own radius, the others as they are; or, where another side is too short as well, all of them
            var single = new[] { tight, next }.Where(i => given[i] > 0).Select(i =>
            {
                var room = new[] { (Side: i, Other: (i + 1) % count), (Side: (i - 1 + count) % count, Other: (i - 1 + count) % count) }
                    .Min(s => sides[s.Side].Length - rounds[s.Other].Reach);
                return (At: points[i], Said: room > 0 ? Said(given[i] * room / rounds[i].Reach, value => [.. given.Select((r, k) => k == i ? value : r)]) : null);
            }).Where(s => s.Said is not null).Select(s => $"{s.Said} at {Formatting.Point(s.At)}").ToList();
            if (single.Count > 0)
                return Refused($"The largest radius that fits, the others as they are, is {string.Join(", or ", single)}.");
            return Refused(Said(part, value => [.. given.Select(r => r * value)]) is { } times ? $"All the radii together fit at {times} times what they are." : null);

            ModelingException Refused(string? fits) =>
                Failures.Expected(ModelingDiagnostics.FilletFailed, $"{why} {fits ?? "No radius fits it."}");
        }

        // The arcs, from the side before each corner to the side after it, and the lines left between them
        Point3D Start(int i) => points[i] + sides[i].Along * rounds[i].Reach;
        Point3D End(int i) => points[i] - sides[(i - 1 + count) % count].Along * rounds[i].Reach;
        Edge? Left(int i)
        {
            int next = (i + 1) % count;
            return sides[i].Length - rounds[i].Reach - rounds[next].Reach <= Tolerances.Linear ? null : ShapeBuilders.LineEdge(Start(i), End(next));
        }
        Edge Arc(int i)
        {
            var (before, after) = (sides[(i - 1 + count) % count].Along, sides[i].Along);
            var normal = before.Cross(after);
            var toCenter = normal.Cross(before).Normalized();
            return ShapeBuilders.CircularEdge(rounds[i].Radius, Frame3D.At(End(i) + toCenter * rounds[i].Radius, -toCenter, normal),
                                              Angle.FromDegrees(0), Angle.FromRadians(rounds[i].Turn));
        }
        var arcs = Enumerable.Range(0, count).Where(i => rounds[i].Radius > 0).Select(Arc);
        // The ends' lines first, then those between the corners, then the arcs; a closed path from the side before its first point
        int[] order = close ? [sideCount - 1, .. Enumerable.Range(0, sideCount - 1)]
            : sideCount == 1 ? [0] : [0, sideCount - 1, .. Enumerable.Range(1, sideCount - 2)];
        return WireExtensions.MakeWireOrEmpty([.. order.Select(Left).OfType<Edge>(), .. arcs]);
    }
}

/// <summary>A circular arc from a start point and tangent, of a radius, over an angular size or to a limit.</summary>
public class TangentRadiusArc : BaseEdgeObject
{
    /// <summary>
    /// <see cref="TangentRadiusArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;TangentRadiusArc&gt;</c> holds only a TangentRadiusArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<TangentRadiusArc> Make(Point3D start, Vector3D tangent, double radius, Angle sweepAngle) =>
        Failures.Try(() => new TangentRadiusArc(start, tangent, radius, sweepAngle));

    /// <summary>An arc from <paramref name="start"/> along <paramref name="tangent"/> over <paramref name="sweepAngle"/> (negative to turn the other way).</summary>
    public TangentRadiusArc(Point3D start, Vector3D tangent, double radius, Angle sweepAngle)
        : this(start, () =>
        {
            var sweep = SweptAngle.Degrees(sweepAngle, nameof(sweepAngle), "An arc");
            return Failures.Building(() => "arc", () => BuildShape(start, tangent, radius, sweep, null));
        })
    {
    }

    /// <summary>
    /// <see cref="TangentRadiusArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;TangentRadiusArc&gt;</c> holds only a TangentRadiusArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<TangentRadiusArc> Make(Point3D start, Vector3D tangent, double radius, CurveExtent arcExtent) =>
        Failures.Try(() => new TangentRadiusArc(start, tangent, radius, arcExtent));

    /// <summary>An arc from <paramref name="start"/> along <paramref name="tangent"/> to its first intersection with <paramref name="arcExtent"/>, whichever way is shorter.</summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.ExtentNotReached"/>: neither way meets the limit; or the arc couldn't be made
    /// (<see cref="Make(Point3D, Vector3D, double, CurveExtent)"/> gives the same as a result).
    /// </exception>
    public TangentRadiusArc(Point3D start, Vector3D tangent, double radius, CurveExtent arcExtent)
        : this(start, () => { arcExtent.Held("arcExtent"); return Failures.Building(() => "arc", () => BuildShape(start, tangent, radius, 360, arcExtent)); })
    {
    }

    private TangentRadiusArc(Point3D start, Func<Edge> arc) : base(arc)
    {
        _start = start;
        Point3D center = default, end = default;
        Constructing(() =>
        {
            // The arc is a circle's, so it has a center
            center = Edge.ArcCenter!.Value;
            end = Edge.PositionAt(1);
        });
        (_center, _end) = (center, end);
    }

    private readonly Point3D _start, _center, _end;

    /// <summary>The start point, where it is: moved with the arc by every move, locate and mirror since it was made
    /// (decision 3120).</summary>
    public Point3D Start => SinceBuiltPoint(_start);

    /// <summary>The end point of the arc, where it is (as <see cref="Start"/>).</summary>
    public Point3D End => SinceBuiltPoint(_end);

    /// <summary>The centre of the arc, where it is (as <see cref="Start"/>).</summary>
    public Point3D Center => SinceBuiltPoint(_center);

    private static Edge BuildShape(Point3D start, Vector3D tangent, double radius, double arcSize, CurveExtent? limit)
    {
        // Its sign was dropped: the sweep's says which way it turns
        Checks.Size(radius, "A tangent arc's radius");
        var startTangent = tangent.Normalized();
        var arcNormal = new Vector3D(0, 0, 1);
        if (Math.Abs(startTangent.Dot(arcNormal)) > Constants.Tolerance)
        {
            arcNormal = startTangent.Cross(arcNormal);
            if (arcNormal.Magnitude <= Constants.Tolerance)
                arcNormal = startTangent.Cross(new Vector3D(1, 0, 0));
            arcNormal = arcNormal.Normalized();
        }

        var arcDirection = limit is null ? Math.CopySign(1.0, arcSize) : 1;
        var normalAxis = Axis3D.Through(start, arcNormal);
        var centerPoint = start + startTangent.Rotated(normalAxis, Angle.FromDegrees(arcDirection * 90)) * Math.Abs(radius);
        var endOfArc = centerPoint + (start - centerPoint).Rotated(normalAxis, Angle.FromDegrees(arcSize));
        if (Math.Abs(arcSize) < 360)
            return ShapeBuilders.TangentArcEdge(start, startTangent, endOfArc);

        var arc = ShapeBuilders.CircularEdge(radius, Frame3D.At(centerPoint, start - centerPoint, arcNormal));
        if (limit is not { } l)
            return arc;
        var centerPoint2 = start + startTangent.Rotated(normalAxis, Angle.FromDegrees(-arcDirection * 90)) * Math.Abs(radius);
        var arc2 = ShapeBuilders.CircularEdge(radius, Frame3D.At(centerPoint2, start - centerPoint2, arcNormal));
        if (arc2.TangentAt(0).Dot(startTangent) < 0)
            arc2 = arc2.Reversed(reconstruct: true);
        return CurveObjects.ShortestTrimmed(l, arc, arc2) ?? throw CurveObjects.NotReached($"TangentRadiusArc doesn't intersect arc limit {l}");
    }
}

/// <summary>A straight line between two points.</summary>
public class Line : BaseEdgeObject
{
    /// <summary>
    /// <see cref="Line"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Line&gt;</c> holds only a Line, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Line> Make(Point3D start, Point3D end) =>
        Failures.Try(() => new Line(start, end));

    /// <summary>A line from <paramref name="start"/> to <paramref name="end"/>.</summary>
    public Line(Point3D start, Point3D end) : base(() => Failures.Building(() => "line", () => ShapeBuilders.LineEdge(start, end))) { }

    /// <summary>
    /// <see cref="Line"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Line&gt;</c> holds only a Line, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Line> Make(IEnumerable<Point3D> points) =>
        Failures.Try(() => new Line(points));

    /// <summary>A line between two points.</summary>
    /// <exception cref="ArgumentException">Not exactly two points.</exception>
    public Line(IEnumerable<Point3D> points) : this(TwoPoints(points)) { }

    private Line((Point3D Start, Point3D End) points) : this(points.Start, points.End) { }

    private static (Point3D, Point3D) TwoPoints(IEnumerable<Point3D> points)
    {
        var list = points.ToList();
        return list.Count == 2 ? (list[0], list[1]) : throw new LayerArgumentException($"A line through points needs exactly two, not {list.Count}.", nameof(points));
    }
}

/// <summary>A straight line from a point in a direction to where it first meets another curve.</summary>
public class IntersectingLine : BaseEdgeObject
{
    /// <summary>
    /// <see cref="IntersectingLine"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;IntersectingLine&gt;</c> holds only an IntersectingLine, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<IntersectingLine> Make(Point3D start, Vector3D direction, Shape other) =>
        Failures.Try(() => new IntersectingLine(start, direction, other));

    /// <summary>A line from <paramref name="start"/> along <paramref name="direction"/> to the nearest intersection with <paramref name="other"/>.</summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.ExtentNotReached"/>: the line doesn't meet the other curve; or the line couldn't be
    /// made (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public IntersectingLine(Point3D start, Vector3D direction, Shape other)
        : base(() => Failures.Building(() => "line", () => BuildShape(start, direction, other)))
    {
    }

    private static Edge BuildShape(Point3D start, Vector3D direction, Shape other)
    {
        direction = direction.Normalized();
        var axis = Axis3D.Through(start, direction);
        var points = other.Edges().SelectMany(e => e.FindIntersectionPoints(axis)).ToList();
        if (points.Count == 0)
            throw CurveObjects.NotReached("No intersections found");
        var length = points.Min(p => (start - p.Point).Magnitude);
        return ShapeBuilders.LineEdge(start, start + direction * length);
    }
}

/// <summary>
/// A straight line from a start point at an angle (or in a direction), of a length that is the line's own, or its
/// horizontal or vertical component; or to where it meets a limit.
/// </summary>
public class PolarLine : BaseEdgeObject
{
    /// <summary>
    /// <see cref="PolarLine"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;PolarLine&gt;</c> holds only a PolarLine, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<PolarLine> Make(Point3D start, double length, Angle? angle = null, Vector3D? direction = null,
                                         LengthMode lengthMode = LengthMode.Diagonal) =>
        Failures.Try(() => new PolarLine(start, length, angle, direction, lengthMode));

    /// <summary>A line of <paramref name="length"/> (measured as <paramref name="lengthMode"/>) at <paramref name="angle"/> from the X axis or along <paramref name="direction"/>.</summary>
    /// <exception cref="ArgumentException">Neither the angle nor the direction is given.</exception>
    public PolarLine(Point3D start, double length, Angle? angle = null, Vector3D? direction = null, LengthMode lengthMode = LengthMode.Diagonal)
        : base(() => BuildShape(start, length, angle?.Degrees, direction, lengthMode))
    {
    }

    /// <summary>
    /// <see cref="PolarLine"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;PolarLine&gt;</c> holds only a PolarLine, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<PolarLine> Make(Point3D start, CurveExtent lengthExtent, Angle? angle = null, Vector3D? direction = null) =>
        Failures.Try(() => new PolarLine(start, lengthExtent, angle, direction));

    /// <summary>A line at <paramref name="angle"/> from the X axis or along <paramref name="direction"/> to where it meets <paramref name="lengthExtent"/>.</summary>
    /// <exception cref="ArgumentException">Neither the angle nor the direction is given.</exception>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.ExtentNotReached"/>: the line doesn't meet the limit; or the line couldn't be made
    /// (<see cref="Make(Point3D, CurveExtent, Angle?, Vector3D?)"/> gives the same as a result).
    /// </exception>
    public PolarLine(Point3D start, CurveExtent lengthExtent, Angle? angle = null, Vector3D? direction = null)
        : base(() => BuildShape(start, lengthExtent, angle?.Degrees, direction))
    {
    }

    private static (Vector3D Direction, double Angle) Direction(double? angle, Vector3D? direction)
    {
        if (direction is { } d)
        {
            var normalized = d.Normalized();
            return (normalized, new Vector3D(1, 0, 0).AngleTo(normalized).Degrees);
        }
        if (angle is { } a)
            return (new Vector3D(1, 0, 0).Rotated(Axis3D.ZAxis, Angle.FromDegrees(a)), a);
        throw new LayerArgumentException("Give an angle or a direction.");
    }

    private static Edge BuildShape(Point3D start, double length, double? angle, Vector3D? direction, LengthMode lengthMode)
    {
        if (angle is null && direction is null)
            throw new LayerArgumentException("Give an angle or a direction.");
        return Failures.Building(() => "line", () => Build(start, length, angle, direction, lengthMode));
    }

    private static Edge Build(Point3D start, double length, double? angle, Vector3D? direction, LengthMode lengthMode)
    {
        var (dir, a) = Direction(angle, direction);
        // A line straight up has no run to give, nor a level one a rise: rounding left about 1e-16 of it, and the line was
        // 1e17 long (decision 87605)
        if (lengthMode != LengthMode.Diagonal
            && !(Math.Abs(lengthMode == LengthMode.Horizontal ? Math.Cos(a * Constants.DegToRad) : Math.Sin(a * Constants.DegToRad)) > 1e-12))
        {
            var way = angle is null ? $"along {Formatting.Point(new Point3D(dir.X, dir.Y, dir.Z))}" : $"at {Formatting.Number(a)}°";
            throw Failures.Expected(ModelingDiagnostics.NoSolution, lengthMode == LengthMode.Horizontal
                ? $"A line {way} has no run along X, so none runs {Formatting.Number(length)}. Give another angle, or the line's own length (LengthMode.Diagonal)."
                : $"A line {way} has no rise along Y, so none rises {Formatting.Number(length)}. Give another angle, or the line's own length (LengthMode.Diagonal).");
        }
        var lengthVector = lengthMode switch
        {
            LengthMode.Diagonal => dir * length,
            LengthMode.Horizontal => dir * Math.Abs(length / Math.Cos(a * Constants.DegToRad)),
            _ => dir * Math.Abs(length / Math.Sin(a * Constants.DegToRad)),
        };
        return ShapeBuilders.LineEdge(start, start + lengthVector);
    }

    private static Edge BuildShape(Point3D start, CurveExtent limit, double? angle, Vector3D? direction)
    {
        if (angle is null && direction is null)
            throw new LayerArgumentException("Give an angle or a direction.");
        // Refused before the build, which makes the layer's argument exceptions its failure
        limit.Held("lengthExtent");
        return Failures.Building(() => "line", () => Build(start, limit, angle, direction));
    }

    private static Edge Build(Point3D start, CurveExtent limit, double? angle, Vector3D? direction)
    {
        limit.Held("lengthExtent");
        var (dir, _) = Direction(angle, direction);
        if (limit.Target is Shape shape)
        {
            var maxLength = shape.BoxWithWarnings().Including(start).Diagonal;
            var trimmed = ShapeBuilders.LineEdge(start, start + dir * maxLength).TrimToOther(shape);
            return trimmed.IsEmpty ? throw CurveObjects.NotReached($"Polar line doesn't intersect length limit {limit}") : trimmed;
        }
        var polarAxis = Axis3D.Through(start, dir);
        IGeometry? contact = limit.Target switch
        {
            Axis3D axis => polarAxis.Intersect(axis),
            Frame3D plane => polarAxis.Intersect(plane),
            Placement placement => polarAxis.Intersect(placement),
            _ => polarAxis.Intersect((Point3D)limit.Target),
        };
        // A contact point that isn't behind the start
        if (contact is Point3D point && (point - start).Dot(dir) > Constants.Tolerance)
            return ShapeBuilders.LineEdge(start, point);
        throw CurveObjects.NotReached($"Polar line doesn't intersect length limit {limit}");
    }
}

/// <summary>
/// Straight lines through successive points, optionally closed with an extra line. One that doubles back along itself, or
/// crosses or touches itself, is made with the warning <see cref="ModelingDiagnostics.PolylineCrossesItself"/> (decision 3676).
/// </summary>
public class Polyline : BaseWireObject
{
    /// <summary>
    /// <see cref="Polyline"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Polyline&gt;</c> holds only a Polyline, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Polyline> Make(IEnumerable<Point3D> points, bool close = false) =>
        Failures.Try(() => new Polyline(points, close));

    /// <summary>A polyline through the points, closed if <paramref name="close"/>.</summary>
    /// <exception cref="ArgumentException">Fewer than two points.</exception>
    public Polyline(IEnumerable<Point3D> points, bool close = false) : base(() => BuildShape([.. points], close)) { }

    /// <summary>
    /// <see cref="Polyline"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Polyline&gt;</c> holds only a Polyline, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Polyline> Make(params Point3D[] points) =>
        Failures.Try(() => new Polyline(points));

    /// <summary>An open polyline through the points.</summary>
    public Polyline(params Point3D[] points) : this((IEnumerable<Point3D>)points) { }

    private static Wire BuildShape(List<Point3D> points, bool close)
    {
        if (points.Count < 2)
            throw new LayerArgumentException("A polyline needs at least two points.", nameof(points));
        return Failures.Building(() => "polyline", () => Build(points, close));
    }

    private static Wire Build(List<Point3D> points, bool close)
    {
        var edges = Enumerable.Range(0, points.Count - 1).Select(i => ShapeBuilders.LineEdge(points[i], points[i + 1])).ToList();
        if (close && (edges[0].PositionAt(0) - edges[^1].PositionAt(1)).Magnitude > 1e-5)
            edges.Add(ShapeBuilders.LineEdge(edges[^1].PositionAt(1), edges[0].PositionAt(0)));
        QuietChecks.PolylineClear(points, close);
        // The segments run end to end, so they make one wire; were that ever not so, the rest would be lost (unit 16F)
        var wires = OneD.EdgesToWires(edges.Select(e => (IShape1D)e).SelectMany(w => w.Edges()), 1e-9);
        return wires.Count == 1 ? wires[0]
            : throw Failures.Expected(ModelingDiagnostics.ConstructionFailed, $"The polyline's segments made {wires.Count} wires, not one.");
    }
}

/// <summary>
/// A circular arc between two points of a radius: the short way round (the short sagitta) or the long way. A negative
/// radius bends the arc the other way.
/// </summary>
public class RadiusArc : BaseEdgeObject
{
    /// <summary>
    /// <see cref="RadiusArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;RadiusArc&gt;</c> holds only a RadiusArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<RadiusArc> Make(Point3D startPoint, Point3D endPoint, double radius, bool shortSagitta = true) =>
        Failures.Try(() => new RadiusArc(startPoint, endPoint, radius, shortSagitta));

    /// <summary>An arc from <paramref name="startPoint"/> to <paramref name="endPoint"/> of <paramref name="radius"/>.</summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.NoSolution"/>: the radius is too small to reach the end point; or the arc couldn't
    /// be made (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public RadiusArc(Point3D startPoint, Point3D endPoint, double radius, bool shortSagitta = true)
        : base(() => Failures.Building(() => "arc", () => BuildShape(startPoint, endPoint, radius, shortSagitta)))
    {
    }

    /// <summary>Refuses an arc whose two ends are one point: it could go any way round.</summary>
    internal static void Apart(Point3D start, Point3D end)
    {
        if (start.DistanceTo(end) <= Tolerances.Linear)
            throw Failures.Expected(ModelingDiagnostics.NoSolution, $"The arc's ends are the same point, {Formatting.Point(start)}, so it could lie any way: give two points, or a CenterArc for a whole circle.");
    }

    private static Edge BuildShape(Point3D start, Point3D end, double radius, bool shortSagitta)
    {
        Apart(start, end);
        var length = (end - start).Magnitude / 2.0;
        var root = radius * radius - length * length;
        if (root <= 1e-12 * length * length && root >= -2 * Checks.Hair * length * length)
            root = 0;   // Half the way between the ends, to rounding: a half turn
        if (!(root >= 0))
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                $"Arc radius is not large enough to reach the end point: the ends are {Formatting.Number(2 * length)} apart, so it must be at least {Formatting.Number(length)}; it was {Formatting.Number(Math.Abs(radius))}.");
        var sagitta = shortSagitta ? Math.Abs(radius) - Math.Sqrt(root) : -Math.Abs(radius) - Math.Sqrt(root);
        return new SagittaArc(start, end, radius > 0 ? sagitta : -sagitta);
    }
}

/// <summary>A circular arc between two points of a sagitta: the height of the arc from the chord (negative to bend the other way).</summary>
public class SagittaArc : BaseEdgeObject
{
    /// <summary>
    /// <see cref="SagittaArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;SagittaArc&gt;</c> holds only a SagittaArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<SagittaArc> Make(Point3D startPoint, Point3D endPoint, double sagitta) =>
        Failures.Try(() => new SagittaArc(startPoint, endPoint, sagitta));

    /// <summary>An arc from <paramref name="startPoint"/> to <paramref name="endPoint"/> of <paramref name="sagitta"/>.</summary>
    public SagittaArc(Point3D startPoint, Point3D endPoint, double sagitta)
        : base(() => Failures.Building(() => "arc", () => BuildShape(startPoint, endPoint, sagitta)))
    {
    }

    private static Edge BuildShape(Point3D start, Point3D end, double sagitta)
    {
        RadiusArc.Apart(start, end);
        var midPoint = ((end.ToVector() + start.ToVector()) * 0.5).ToPoint();
        var sagittaVector = ((end - start).Normalized() * Math.Abs(sagitta)).Rotated(Axis3D.ZAxis, Angle.FromDegrees(sagitta > 0 ? 90 : -90));
        return new ThreePointArc(start, midPoint + sagittaVector, end);
    }
}

/// <summary>A circular arc between two points with a tangent at the first (or, flipping the arc, at the last).</summary>
public class TangentArc : BaseEdgeObject
{
    /// <summary>
    /// <see cref="TangentArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;TangentArc&gt;</c> holds only a TangentArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<TangentArc> Make(Point3D start, Point3D end, Vector3D tangent, bool tangentFromFirst = true) =>
        Failures.Try(() => new TangentArc(start, end, tangent, tangentFromFirst));

    /// <summary>An arc from <paramref name="start"/> to <paramref name="end"/> along <paramref name="tangent"/> at the first point, or at the last.</summary>
    public TangentArc(Point3D start, Point3D end, Vector3D tangent, bool tangentFromFirst = true)
        : base(() => Failures.Building(() => "tangent arc",
                                 () => tangentFromFirst ? Arc(start, tangent, end) : Arc(end, tangent, start)))
    {
    }

    private static Edge Arc(Point3D from, Vector3D tangent, Point3D to)
    {
        RadiusArc.Apart(from, to);
        var (way, chord) = (tangent.Normalized(), (to - from).Normalized());
        if (way.Cross(chord).Magnitude <= 1e-12)
            throw Failures.Expected(ModelingDiagnostics.NoSolution, way.Dot(chord) > 0
                ? $"The tangent at {Formatting.Point(from)} points straight at the other end, {Formatting.Point(to)}: that is a Line, not an arc."
                : $"The tangent at {Formatting.Point(from)} points straight away from the other end, {Formatting.Point(to)}, so no arc leaves along it and reaches there.");
        return ShapeBuilders.TangentArcEdge(from, way, to);
    }

    /// <summary>
    /// <see cref="TangentArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;TangentArc&gt;</c> holds only a TangentArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<TangentArc> Make(IEnumerable<Point3D> points, Vector3D tangent, bool tangentFromFirst = true) =>
        Failures.Try(() => new TangentArc(points, tangent, tangentFromFirst));

    /// <summary>An arc between two points along <paramref name="tangent"/> at the first point, or at the last.</summary>
    /// <exception cref="ArgumentException">Not exactly two points.</exception>
    public TangentArc(IEnumerable<Point3D> points, Vector3D tangent, bool tangentFromFirst = true)
        : this(Points(points, 2, "tangent_arc requires two points"), tangent, tangentFromFirst)
    {
    }

    private TangentArc(List<Point3D> points, Vector3D tangent, bool tangentFromFirst)
        : this(points[0], points[1], tangent, tangentFromFirst)
    {
    }

    internal static List<Point3D> Points(IEnumerable<Point3D> points, int count, string message)
    {
        var list = points.ToList();
        return list.Count == count ? list : throw new LayerArgumentException(message);
    }
}

/// <summary>A circular arc through three points.</summary>
public class ThreePointArc : BaseEdgeObject
{
    /// <summary>
    /// <see cref="ThreePointArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ThreePointArc&gt;</c> holds only a ThreePointArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ThreePointArc> Make(Point3D point1, Point3D point2, Point3D point3) =>
        Failures.Try(() => new ThreePointArc(point1, point2, point3));

    /// <summary>An arc from <paramref name="point1"/> through <paramref name="point2"/> to <paramref name="point3"/>.</summary>
    public ThreePointArc(Point3D point1, Point3D point2, Point3D point3)
        : base(() => Failures.Building(() => "three-point arc", () => ShapeBuilders.ThreePointArcEdge(point1, point2, point3)))
    {
    }

    /// <summary>
    /// <see cref="ThreePointArc"/> as a result rather than an exception (decision 3037): the curve, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;ThreePointArc&gt;</c> holds only a ThreePointArc, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<ThreePointArc> Make(IEnumerable<Point3D> points) =>
        Failures.Try(() => new ThreePointArc(points));

    /// <summary>An arc through three points.</summary>
    /// <exception cref="ArgumentException">Not exactly three points.</exception>
    public ThreePointArc(IEnumerable<Point3D> points)
        : this(TangentArc.Points(points, 3, "ThreePointArc requires three points"))
    {
    }

    private ThreePointArc(List<Point3D> points) : this(points[0], points[1], points[2]) { }
}
