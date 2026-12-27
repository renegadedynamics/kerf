using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// The order of geometric continuity asked at a <see cref="BridgeEnd"/>: what the bridge shares with the curve there,
/// independently of how either is parametrized.
/// </summary>
public enum GeometricContinuity
{
    /// <summary>Position only: the bridge starts at the point.</summary>
    G0 = 0,
    /// <summary>Position and tangent direction.</summary>
    G1 = 1,
    /// <summary>Position, tangent direction and curvature (its size and its direction).</summary>
    G2 = 2,
    /// <summary>Position, tangent direction, curvature and the rate at which the curvature changes along the curve.</summary>
    G3 = 3,
}

/// <summary>
/// One end of a <see cref="BridgeCurve"/>: a point on a curve (an edge, a wire or a curve object) and how the bridge meets
/// it there. <see cref="At"/> is a fraction of the curve's length from its start (0 to 1) or a point on it.
/// </summary>
/// <remarks>
/// <para>At an end of an open curve the bridge always carries on from the curve, outward: from its end it leaves along
/// the curve's direction, from its start against it. At a point inside the curve (or anywhere on a closed one) the
/// bridge's start leaves along the curve's direction, and the bridge's end arrives along it, so that curve, bridge and
/// curve run on in the curves' own directions; <see cref="Flip"/> turns the bridge the other way there.</para>
/// </remarks>
/// <param name="Curve">The curve: an edge, a wire, or a curve object holding one.</param>
/// <param name="At">Where on it: a fraction of its length (0 its start, 1 its end), or a point on it.</param>
public sealed record BridgeEnd(IShape Curve, CurvePosition At)
{
    /// <summary>What the bridge shares with the curve here (default <see cref="GeometricContinuity.G2"/>).</summary>
    public GeometricContinuity Continuity { get; init; } = GeometricContinuity.G2;

    /// <summary>
    /// The tension: the bridge's speed here as a multiple of the straight distance between its ends (its chord), so 1
    /// puts a cubic bridge's tangent pole a third of the chord out. Smaller turns tighter here; larger carries the curve's
    /// direction further. It depends only on the geometry, not on how the curve is parametrized. Positive and finite.
    /// </summary>
    public double Weight { get; init; } = 1;

    /// <summary>
    /// At a point inside the curve, leave (or arrive) against the curve's direction. Refused at an end of an open curve
    /// (<see cref="ModelingDiagnostics.BridgeFlipAtEnd"/>), where the bridge always carries on outward, unless the end is
    /// <see cref="GeometricContinuity.G0"/>, where it is passed over.
    /// </summary>
    public bool Flip { get; init; }
}

/// <summary>
/// How a <see cref="BridgeCurve"/> meets a curve at one end, measured on the bridge as built against the curve.
/// </summary>
/// <param name="Continuity">The continuity asked.</param>
/// <param name="AtCurveEnd">Whether the end is at an end of an open curve (so the bridge leaves outward).</param>
/// <param name="Gap">The distance between the bridge's end and the curve's point, in mm.</param>
/// <param name="TangentAngle">The angle between the bridge's direction and the curve's there; null where the curve has
/// no direction (asked only <see cref="GeometricContinuity.G0"/>).</param>
/// <param name="CurvatureError">The curvature difference, relative by Kerf's rule: |k1 - k2| over the larger of the two
/// curvatures and one over the chord. Measured whatever was asked; NaN where the curve has no direction.</param>
/// <param name="CurvatureRateError">The difference in the rate of change of curvature along the curves (dk/ds), relative:
/// over the larger of the two rates, the curvature over the chord and one over the chord squared. NaN where the curve has
/// no direction.</param>
public sealed record BridgeEndReport(GeometricContinuity Continuity, bool AtCurveEnd, double Gap, Angle? TangentAngle,
                                     double CurvatureError, double CurvatureRateError);

/// <summary>What a <see cref="BridgeCurve"/> is, measured after it was built.</summary>
/// <param name="Degree">The Bézier's degree: one more than the two ends' orders together (1, a line, for G0 to G0; 5 for G2
/// to G2; 7 for G3 to G3).</param>
/// <param name="Start">How it meets the start's curve.</param>
/// <param name="End">How it meets the end's curve.</param>
/// <param name="MaxCurvature">Its largest curvature, per mm, found by sampling more finely where it turns sharply and
/// refining every local largest: <see cref="FigureBasis.Measured"/>, raised by its rounding (decisions 3515, 3516); an
/// <see cref="FigureBasis.Exact"/> 0 for a line (decision 3483).</param>
/// <param name="Inflections">How many times it changes the way it bends (its binormal turning over).</param>
public sealed record BridgeReport(int Degree, BridgeEndReport Start, BridgeEndReport End, Figure MaxCurvature, int Inflections);

/// <summary>
/// A bridge between two curves: one Bézier from a point on one curve to a point on another, meeting each with the
/// continuity asked (G0 to G3), measured after it is built (decisions 3442 to 3447). Its degree is one more than the
/// two ends' orders together. At a G2 end its second pole follows the curve's curvature vector scaled by the square of
/// the bridge's speed, so it stays G2 at any <see cref="BridgeEnd.Weight"/>; at a G3 end its third pole follows the
/// rate of change of curvature likewise.
/// </summary>
/// <remarks>Replaces <c>BlendCurve</c> (0.12 and earlier; build123d's <c>BlendCurve</c>), which ran back along a curve
/// whose start (or, at its end, whose end) it was given, and was not G2 with weights other than 1 (decision 3442).</remarks>
public sealed class BridgeCurve : BaseEdgeObject
{
    /// <summary>
    /// <see cref="BridgeCurve"/> as a result rather than an exception: the bridge, or the failure its constructor would
    /// throw as a <see cref="ModelingException"/>, with the same error.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<BridgeCurve> Make(BridgeEnd start, BridgeEnd end) => Failures.Try(() => new BridgeCurve(start, end));

    /// <summary>A bridge from <paramref name="start"/> to <paramref name="end"/>.</summary>
    /// <exception cref="ArgumentNullException">An end, or its curve, is null.</exception>
    /// <exception cref="ArgumentException">
    /// An end's curve isn't an edge, a wire or a curve object holding one; its position holds neither a fraction nor a
    /// point; its fraction is outside 0 to 1; its weight isn't positive and finite; or its continuity isn't G0 to G3.
    /// </exception>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.PointNotOnCurve"/>, <see cref="ModelingDiagnostics.BridgeEndUndefined"/>,
    /// <see cref="ModelingDiagnostics.BridgeEndsCoincide"/>, <see cref="ModelingDiagnostics.BridgeFlipAtEnd"/>,
    /// <see cref="ModelingDiagnostics.BridgeLoops"/> or <see cref="ModelingDiagnostics.BridgeNotContinuous"/>
    /// (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public BridgeCurve(BridgeEnd start, BridgeEnd end)
        : this(Checked(start, nameof(start)), Checked(end, nameof(end)), new Holder())
    {
    }

    private BridgeCurve((BridgeEnd End, IShape1D Curve) start, (BridgeEnd End, IShape1D Curve) end, Holder holder)
        : base(() => Failures.Building(() => "bridge curve", () => holder.Build(start, end)))
    {
        Report = holder.Report!;
        Start = start.End;
        End = end.End;
    }

    /// <summary>How the bridge was made and how closely it meets its curves, measured on it. Its figures don't change when
    /// the bridge is moved or mirrored.</summary>
    public BridgeReport Report { get; }

    /// <summary>The start as given.</summary>
    public BridgeEnd Start { get; }

    /// <summary>The end as given.</summary>
    public BridgeEnd End { get; }

    // Carries the report out of the base constructor's step, which builds the edge
    private sealed class Holder
    {
        public BridgeReport? Report;

        public Edge Build((BridgeEnd End, IShape1D Curve) start, (BridgeEnd End, IShape1D Curve) end)
        {
            var (edge, report) = Bridges.Build(start, end);
            Report = report;
            return edge;
        }
    }

    // Each end's checks that need no geometry: argument errors (decision 2008)
    private static (BridgeEnd, IShape1D) Checked(BridgeEnd end, string name)
    {
        LayerArgumentNullException.ThrowIfNull(end, name);
        if (end.Curve is null)
            throw new LayerArgumentNullException(name, $"The {name}'s curve is null.");
        if (end.At.Value is null && end.At.Point is null)
            throw new LayerArgumentException($"The {name}'s position is default and holds neither a fraction nor a point.", name);
        if (end.At.Value is { } value && !(value >= 0 && value <= 1))
            throw new LayerArgumentOutOfRangeException(name, value, $"The {name}'s position along its curve must be from 0 to 1.");
        if (!(end.Weight > 0) || !double.IsFinite(end.Weight))
            throw new LayerArgumentOutOfRangeException(name, end.Weight, $"The {name}'s weight must be positive and finite.");
        if (end.Continuity is not (GeometricContinuity.G0 or GeometricContinuity.G1 or GeometricContinuity.G2 or GeometricContinuity.G3))
            throw new LayerArgumentOutOfRangeException(name, end.Continuity, $"The {name}'s continuity must be G0, G1, G2 or G3.");
        var shape = end.Curve.AsShape();
        if (shape.IsDefault)
            throw new LayerArgumentException($"The {name}'s curve is empty.", name);
        if (shape.Type == ShapeKind.Compound)
        {
            var wires = shape.SubShapes<Wire>().ToList();
            var edges = shape.SubShapes<Edge>().ToList();
            if (shape.SubShapes<Face>().Any() || !(edges.Count == 1 || wires.Count == 1 && wires[0].Edges().Count == edges.Count))
                throw new LayerArgumentException($"The {name}'s curve must be one edge or one wire, not a compound of {edges.Count} edges.", name);
            shape = edges.Count == 1 ? edges[0] : wires[0];
        }
        if (shape.Type is not (ShapeKind.Edge or ShapeKind.Wire))
            throw new LayerArgumentException($"The {name}'s curve must be an edge, a wire or a curve object, not a {TopoUtil.KindName(shape)}.", name);
        return (end, TopoUtil.As1D(shape));
    }
}

/// <summary>The construction and measures of <see cref="BridgeCurve"/> (decisions 3442 to 3447).</summary>
internal static class Bridges
{
    // How close a point must be to a curve's end, or a wire's joint, to be at it
    private const double AtTolerance = Constants.Tolerance;
    // The positional rule: an edge's tolerance, as the loft's
    private const double GapTolerance = 1e-7;
    // A curve's speed under this share of its mean speed has no direction (a Bézier whose control point sits on its end)
    private const double NoSpeed = 1e-9;
    // Under this share of its mean speed a curve's curvature is ill-conditioned, and a join's miss is said to be that
    private const double SlowSpeed = 1e-3;
    // Samples along the bridge for its shape checks (crossing, cusp, curvature, inflections)
    private const int Samples = 96;
    // Two pieces of the bridge closer than this share of its chord touch
    private const double TouchTolerance = 1e-7;

    /// <summary>A place on a curve, oriented the way the bridge leaves it: from the curve into the bridge.</summary>
    /// <param name="Point">The point.</param>
    /// <param name="Tangent">The unit direction into the bridge; zero where the curve has no direction.</param>
    /// <param name="Curvature">The curvature vector (toward the center of curvature, its length the curvature).</param>
    /// <param name="Rate">dk/ds, with s increasing into the bridge.</param>
    internal readonly record struct Frame(Point3D Point, Vector3D Tangent, Vector3D Curvature, Vector3D Rate)
    {
        public bool HasDirection => Tangent.Magnitude > 0;
    }

    /// <summary>
    /// The frame from a curve's first three derivatives at a point, its tangent along <paramref name="sign"/> times the
    /// first. With v = |d1|: k = ((d1 × d2) × d1)/v⁴ and dk/ds = (1/v) dk/dt, where
    /// dk/dt = ((d1 × d3) × d1 + (d1 × d2) × d2)/v⁴ − 4 (d1·d2)/v² k. Reversing the direction keeps k and turns dk/ds.
    /// </summary>
    internal static Frame FromDerivatives(Point3D p, Vector3D d1, Vector3D d2, Vector3D d3, double sign)
    {
        double v2 = d1.Dot(d1), v = Math.Sqrt(v2), v4 = v2 * v2;
        var c = d1.Cross(d2);
        var k = c.Cross(d1) * (1 / v4);
        var dk = (d1.Cross(d3).Cross(d1) + c.Cross(d2)) * (1 / v4) - k * (4 * d1.Dot(d2) / v2);
        return new Frame(p, d1 * (sign / v), k, dk * (sign / v));
    }

    private sealed record Located(Frame Frame, bool AtCurveEnd, double Speed);

    internal static (Edge, BridgeReport) Build((BridgeEnd End, IShape1D Curve) start, (BridgeEnd End, IShape1D Curve) end)
    {
        // The two points first, so that coinciding ends are said before anything about either end's direction
        var startPoint = PointOn(start.End, start.Curve, 0);
        var endPoint = PointOn(end.End, end.Curve, 1);
        double chord = (endPoint.Point - startPoint.Point).Magnitude;
        if (!(chord > AtTolerance))
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.BridgeEndsCoincide, string.Create(CultureInfo.InvariantCulture,
                    $"The bridge's two ends are the same point, {startPoint.Point.Describe()} ({chord:G3} apart), so there is nothing to bridge."))
                .WithValue("distance", chord).WithValue("x", startPoint.Point.X).WithValue("y", startPoint.Point.Y).WithValue("z", startPoint.Point.Z)]);
        var a = Locate(start.End, start.Curve, startPoint, 0, chord);
        var b = Locate(end.End, end.Curve, endPoint, 1, chord);

        int c0 = (int)start.End.Continuity, c1 = (int)end.End.Continuity, n = c0 + c1 + 1;
        var poles = new Point3D[n + 1];
        var fromStart = Poles(a.Frame, c0, start.End.Weight * chord, n);
        var fromEnd = Poles(b.Frame, c1, end.End.Weight * chord, n);
        for (int i = 0; i <= c0; i++)
            poles[i] = fromStart[i];
        for (int i = 0; i <= c1; i++)
            poles[n - i] = fromEnd[i];
        Edge edge = n == 1 ? new Line(poles[0], poles[1]).Edge : EdgeExtensions.FromCurve(new BezierCurve3D(poles));

        // Measured on the bridge as built, against each curve's frame
        var curve = edge.AsCurve();
        var range = curve.Range;
        var startReport = Measured(start.End, a, MeasuredFrame(curve, range.Minimum, 1), chord, 0);
        var endReport = Measured(end.End, b, MeasuredFrame(curve, range.Maximum, -1), chord, 1);
        var (most, inflections, slowest) = n == 1 ? (0.0, 0, chord) : Shape(curve, chord);
        // A line's is an exact 0; else measured (decision 3516), raised by its rounding (decision 3515): a curvature from
        // the first and second derivatives of a Bézier of degree n on [0, 1] whose poles reach M rounds by about
        // eps M (n² / v² + 3 n k / v), its derivatives' rounding (n eps M and n² eps M) over their sizes, v its slowest speed
        // (|r'|, which a short weight makes far less than the chord) and k v² the second derivative's; four times that, for
        // the differences of poles the derivatives are made of (a second difference reaches 4 M) and the evaluation's own
        // steps (calibrated: MeasuredRoundingTests' slow Béziers read up to about half the allowance at one times)
        double scale = 4 * poles.Max(p => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)))) * n * (n + 3 * most * slowest) / (slowest * slowest);
        return (edge, new BridgeReport(n, startReport, endReport, n == 1 ? new Figure(0, FigureBasis.Exact) : Figure.Measured(most, scale), inflections));
    }

    /// <summary>
    /// The poles from one end, Q0 to Q(level): for a degree-n Bézier leaving with speed s along the frame's tangent U,
    /// with no tangential acceleration or its rate there (any reparametrization keeps the geometry), B' = sU,
    /// B'' = s²k and B''' = s³ dk/ds; B'(0) = n ΔQ0, B''(0) = n(n−1) Δ²Q0, B'''(0) = n(n−1)(n−2) Δ³Q0.
    /// </summary>
    private static Point3D[] Poles(Frame f, int level, double speed, int n)
    {
        var q = new Point3D[level + 1];
        q[0] = f.Point;
        if (level >= 1)
            q[1] = q[0] + f.Tangent * (speed / n);
        if (level >= 2)
            q[2] = q[1] + (q[1] - q[0]) + f.Curvature * (speed * speed / (n * (n - 1)));
        if (level >= 3)
            q[3] = q[2] + (q[2] - q[1]) * 2 - (q[1] - q[0]) + f.Rate * (speed * speed * speed / (n * (n - 1) * (n - 2)));
        return q;
    }

    private static Frame MeasuredFrame(EdgeCurve curve, double t, double sign) =>
        FromDerivatives(curve.Evaluate(t), curve.Derivative(t, 1), curve.Derivative(t, 2), curve.Derivative(t, 3), sign);

    private readonly record struct OnCurve(Point3D Point, EdgeCurve Curve, double Param, bool Forward);

    /// <summary>The point of an end on its curve; a point given must be on it.</summary>
    private static OnCurve PointOn(BridgeEnd end, IShape1D shape, int which)
    {
        if (end.At.Point is { } given)
        {
            // Within the tolerance ParameterAtPoint takes a point on the curve at
            double off = shape.DistanceTo(given);
            if (!(off <= Constants.Tolerance))
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PointNotOnCurve, string.Create(CultureInfo.InvariantCulture,
                        $"The bridge's {Name(which)} point, {given.Describe()}, is {off:G6} from its curve; it must be on it (within {Constants.Tolerance:G3})."))
                    .WithValue("distance", off).WithValue("which", which).WithShapes([shape.AsShape()])]);
        }
        if (end.At.Point is { } at && end.Continuity > 0 && shape.PlacesOf(at) is { } places)
            throw CurvePlaces.Ambiguous(shape.AsShape(), at, places, $"the direction the bridge's {Name(which)} takes");
        double u = end.At.Value ?? shape.ParameterAtPoint(end.At.Point!.Value);
        var (curve, param, forward) = shape.OcctParamAt(u);
        return new OnCurve(curve.Evaluate(param), curve, param, forward);
    }

    private static string Name(int which) => which == 0 ? "start" : "end";

    /// <summary>The end's frame on its curve, turned the way the bridge leaves it, refusing an end with none.</summary>
    private static Located Locate(BridgeEnd end, IShape1D shape, OnCurve on, int which, double size)
    {
        var p = on.Point;
        int level = (int)end.Continuity;
        bool closed = (shape.StartPoint() - shape.EndPoint()).Magnitude <= AtTolerance;
        bool atStart = !closed && (p - shape.StartPoint()).Magnitude <= AtTolerance;
        bool atEnd = !closed && !atStart && (p - shape.EndPoint()).Magnitude <= AtTolerance;
        // Direction means nothing at a G0 end, so Flip is passed over there (review 1 of BRG)
        if ((atStart || atEnd) && end.Flip && level >= 1)
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.BridgeFlipAtEnd, string.Create(CultureInfo.InvariantCulture,
                    $"The bridge's {Name(which)} is at the {(atStart ? "start" : "end")} of its curve and is flipped. At an end of a curve the bridge always carries on from it, outward; flipped, it would run back along the curve. Leave Flip unset there."))
                .WithValue("end", which).WithShapes([shape.AsShape()])]);
        // The way into the bridge along the curve's direction: at an end, outward; inside, the start leaves along the curve
        // and the end arrives along it (so leaves it backward), each turned by Flip
        double sign = atEnd ? 1 : atStart ? -1 : (which == 0) ^ end.Flip ? 1 : -1;
        // At an end of its edge's range the parameter is that bound exactly, where the edge's curve is evaluated on the
        // span inside the edge (a trimmed edge may end at a knot of a longer B-spline it keeps: review 1 of BRG)
        var range = on.Curve.Range;
        double width = range.Maximum - range.Minimum;
        double param = on.Param;
        bool atBound = false;
        if (Math.Abs(param - range.Minimum) <= 1e-9 * width)
            (param, atBound) = (range.Minimum, true);
        else if (Math.Abs(param - range.Maximum) <= 1e-9 * width)
            (param, atBound) = (range.Maximum, true);
        var (frame, speed) = FrameAt(on.Curve, param, on.Forward, sign, p);
        if (level >= 1)
        {
            if (!frame.HasDirection)
                throw Undefined(which, p, shape, "its curve's speed falls to nothing there (as a Bézier's does where a control point sits on its end), so it has no direction to continue", null);
            if (shape.AsShape().TryAs<Wire>(out var wire))
            {
                // A wire's joint (its start, where it closes): the edges either side must agree to the order asked
                var edges = wire.Edges();
                int joints = closed ? edges.Count : edges.Count - 1;
                for (int i = 0; i < joints; i++)
                {
                    if ((p - edges[i].EndPoint()).Magnitude > AtTolerance)
                        continue;
                    var before = Bound(edges[i], true);
                    var after = Bound(edges[(i + 1) % edges.Count], false);
                    Agree(FrameAt(before.Curve, before.Param, before.Forward, sign, p).Frame, FrameAt(after.Curve, after.Param, after.Forward, sign, p).Frame,
                          level, which, p, shape, size, "the wire's edges meet there");
                }
            }
            else if (closed && atBound)
                // A closed edge's seam: its curve's two ends must agree as a closed wire's joint does (review 1 of BRG)
                Agree(FrameAt(on.Curve, range.Maximum, on.Forward, sign, p).Frame, FrameAt(on.Curve, range.Minimum, on.Forward, sign, p).Frame,
                      level, which, p, shape, size, "it is at the seam where its closed curve starts and ends");
            // A B-spline's knot inside the edge where the curve is less continuous than asked, at the point or within
            // AtTolerance of it: the pieces either side must agree. At the edge's own end the side inside the edge is the
            // curve (its seam and a wire's joints are above), but a knot inside the edge within AtTolerance of the end is a
            // corner hidden in a stub past it (review 2 of BRG); one within 1e-12 of the range is the end itself
            if (on.Curve.TryGetBSpline(out var spline))
                Knot(spline, on, param, atBound, range, sign, level, which, shape, size);
        }
        return new Located(frame, atStart || atEnd, speed);
    }

    /// <summary>An edge's curve, and its parameter at the edge's start or end as the edge runs, exactly the range's bound.</summary>
    private static (EdgeCurve Curve, double Param, bool Forward) Bound(Edge edge, bool end)
    {
        var curve = edge.AsCurve();
        bool forward = edge.IsForward;
        return (curve, end == forward ? curve.Range.Maximum : curve.Range.Minimum, forward);
    }

    // The frame, and the curve's speed there as a share of its mean speed over its range
    private static (Frame Frame, double Speed) FrameAt(EdgeCurve curve, double param, bool forward, double sign, Point3D p)
    {
        var d1 = curve.Derivative(param, 1);
        // The curve's mean speed over its range: below a share of it, it has no direction there
        var range = curve.Range;
        double mean = curve.Length / Math.Max(range.Maximum - range.Minimum, double.Epsilon);
        double share = d1.Magnitude / mean;
        if (!(share > NoSpeed))
            return (new Frame(p, default, default, default), share);
        var d2 = curve.Derivative(param, 2);
        var d3 = curve.Derivative(param, 3);
        // The edge's own direction: its odd derivatives turned where it runs against its curve
        double s = forward ? sign : -sign;
        return (FromDerivatives(p, d1, d2, d3, s), share);
    }

    private static void Knot(BSplineCurve3D spline, OnCurve on, double param, bool atBound, Interval range, double sign, int level, int which,
                             IShape1D shape, double size)
    {
        var knots = spline.Knots;
        double width = spline.LastParameter - spline.FirstParameter;
        double edgeWidth = range.Maximum - range.Minimum;
        for (int i = 0; i < knots.Count; i++)
        {
            if (!spline.IsPeriodic && (i == 0 || i == knots.Count - 1))
                continue;
            if (spline.Degree - spline.Multiplicities[i] >= level)
                continue;
            double k = knots[i];
            // Inside the edge (a periodic curve's knots are taken where the edge's range holds them)
            if (k < range.Minimum - 1e-12 * edgeWidth || k > range.Maximum + 1e-12 * edgeWidth)
                continue;
            if (atBound && Math.Abs(k - param) <= 1e-12 * edgeWidth)
                continue;
            bool near = !atBound && Math.Abs(k - param) <= 1e-9 * width;
            if (!near && !((on.Curve.Evaluate(k) - on.Point).Magnitude <= AtTolerance))
                continue;
            // The pieces either side of the knot, each evaluated at its end there
            Frame before, after;
            try
            {
                double lo = i > 0 ? knots[i - 1] : knots[i] - (knots[^1] - knots[^2]);
                double hi = i < knots.Count - 1 ? knots[i + 1] : knots[i] + (knots[1] - knots[0]);
                var left = spline.Segmented(lo, knots[i]);
                var right = spline.Segmented(knots[i], hi);
                before = FromDerivatives(on.Point, left.Derivative(knots[i], 1), left.Derivative(knots[i], 2), left.Derivative(knots[i], 3), on.Forward ? sign : -sign);
                after = FromDerivatives(on.Point, right.Derivative(knots[i], 1), right.Derivative(knots[i], 2), right.Derivative(knots[i], 3), on.Forward ? sign : -sign);
            }
            catch (Exception e) when (e is not ModelingException)
            {
                throw Undefined(which, on.Point, shape, "it is at a knot of its B-spline where the curve may break, and the pieces either side couldn't be measured", null);
            }
            Agree(before, after, level, which, on.Point, shape, size, "it is at a knot of its B-spline");
        }
    }

    // The two sides of a joint must agree to the level asked, by Kerf's rule
    private static void Agree(Frame x, Frame y, int level, int which, Point3D p, IShape1D shape, double size, string where)
    {
        if (!x.HasDirection || !y.HasDirection)
            throw Undefined(which, p, shape, $"{where}, and one side's speed falls to nothing", null);
        double angle = Angle(x.Tangent, y.Tangent);
        if (angle > ContinuityRule.AngularTolerance)
            throw Undefined(which, p, shape, string.Create(CultureInfo.InvariantCulture, $"{where} at a corner of {angle * 180 / Math.PI:G4}°, so it has no one direction"), ("angle", angle));
        double curvature = ContinuityRule.CurvatureError(x.Curvature, y.Curvature, size);
        if (level >= 2 && curvature > ContinuityRule.CurvatureTolerance)
            throw Undefined(which, p, shape, string.Create(CultureInfo.InvariantCulture, $"{where} and its curvature jumps there ({x.Curvature.Magnitude:G4} and {y.Curvature.Magnitude:G4} per mm), so it has no one curvature for G2"), ("curvature-error", curvature));
        double rate = ContinuityRule.CurvatureRateError(x.Rate, y.Rate, Math.Max(x.Curvature.Magnitude, y.Curvature.Magnitude), size);
        if (level >= 3 && rate > ContinuityRule.CurvatureTolerance)
            throw Undefined(which, p, shape, string.Create(CultureInfo.InvariantCulture, $"{where} and its curvature's rate of change jumps there (relative difference {rate:G3}), so it has no one rate for G3"), ("rate-error", rate));
    }

    private static ModelingException Undefined(int which, Point3D p, IShape1D shape, string why, (string Name, double Value)? figure)
    {
        var error = Diagnostic.Error(ModelingDiagnostics.BridgeEndUndefined, string.Create(CultureInfo.InvariantCulture,
                $"The bridge's {Name(which)} at {p.Describe()} can't continue its curve: {why}."))
            .WithValue("end", which).WithValue("x", p.X).WithValue("y", p.Y).WithValue("z", p.Z).WithShapes([shape.AsShape()]);
        if (figure is { } f)
            error = error.WithValue(f.Name, f.Value);
        return Failures.Failed([error]);
    }

    // The angle between two unit vectors, accurate near 0
    private static double Angle(Vector3D x, Vector3D y) => Math.Atan2(x.Cross(y).Magnitude, x.Dot(y));

    /// <summary>The end's measures, refusing one that misses what was asked by Kerf's rule.</summary>
    private static BridgeEndReport Measured(BridgeEnd end, Located curve, Frame bridge, double size, int which)
    {
        var c = curve.Frame;
        double gap = (bridge.Point - c.Point).Magnitude;
        double? angle = c.HasDirection && bridge.HasDirection ? Angle(c.Tangent, bridge.Tangent) : null;
        double curvature = c.HasDirection && bridge.HasDirection ? ContinuityRule.CurvatureError(c.Curvature, bridge.Curvature, size) : double.NaN;
        double rate = c.HasDirection && bridge.HasDirection
            ? ContinuityRule.CurvatureRateError(c.Rate, bridge.Rate, Math.Max(c.Curvature.Magnitude, bridge.Curvature.Magnitude), size)
            : double.NaN;
        int level = (int)end.Continuity;
        (string What, double Figure, double Tolerance)? missed =
            !(gap <= GapTolerance) ? ("is off its curve's point by", gap, GapTolerance)
            : level >= 1 && !(angle <= ContinuityRule.AngularTolerance) ? ("turns from its curve's direction by (radians)", angle ?? double.NaN, ContinuityRule.AngularTolerance)
            : level >= 2 && !(curvature <= ContinuityRule.CurvatureTolerance) ? ("differs in curvature from its curve, relatively, by", curvature, ContinuityRule.CurvatureTolerance)
            : level >= 3 && !(rate <= ContinuityRule.CurvatureTolerance) ? ("differs in its curvature's rate of change from its curve, relatively, by", rate, ContinuityRule.CurvatureTolerance)
            : null;
        if (missed is { } m)
        {
            // Kerf (lane FIN, decision 3485): a figure that isn't finite (an angle where a curve has no direction, an error
            // that couldn't be measured) is said in the words and left out of the values, which must be finite
            var failure = Diagnostic.Error(ModelingDiagnostics.BridgeNotContinuous, string.Create(CultureInfo.InvariantCulture,
                    $"The bridge's {Name(which)}, asked {end.Continuity}, {m.What} {(double.IsFinite(m.Figure) ? m.Figure.ToString("G3", CultureInfo.InvariantCulture) : "an amount that couldn't be measured (a curve without a direction there)")}, past Kerf's tolerance of {m.Tolerance:G3}, measured on the bridge as built. {Why(curve.Speed)}"))
                .WithValue("end", which).WithValue("continuity", level);
            foreach (var (name, value) in new[] { ("gap", gap), ("angle", angle ?? double.NaN), ("curvature-error", curvature), ("rate-error", rate) })
                if (double.IsFinite(value))
                    failure = failure.WithValue(name, value);
            throw Failures.Failed([failure.WithValue("tolerance", m.Tolerance)]);
        }
        return new BridgeEndReport(end.Continuity, curve.AtCurveEnd, gap, angle is { } r ? Kerf.Geometry.Angle.FromRadians(r) : null, curvature, rate);
    }

    // What most likely kept a join from the rule: a curve all but stopped there, whose curvature is ill-conditioned, or else
    // input beyond the arithmetic (review 1 of BRG)
    private static string Why(double speed) => speed < SlowSpeed
        ? string.Create(CultureInfo.InvariantCulture, $"The curve all but stops there (its speed is {speed:G3} of its mean), so its curvature there is ill-conditioned: move the end off that point, or ask a lower continuity.")
        : "The input is likely too extreme for the arithmetic (a weight far from 1, or a curve far from the origin for its size).";

    /// <summary>
    /// The bridge's shape, sampled: refuses one that crosses or touches itself or stops (a cusp), and gives its largest
    /// curvature (refined about the largest sample) and its inflections.
    /// </summary>
    private static (double MaxCurvature, int Inflections, double Slowest) Shape(EdgeCurve curve, double chord)
    {
        var range = curve.Range;
        double T(int i, int count) => range.Minimum + (range.Maximum - range.Minimum) * i / count;
        // Samples, refined where the bridge turns sharply between two of them
        var ts = new List<double>(Samples * 2);
        var tangents = new Vector3D[Samples + 1];
        for (int i = 0; i <= Samples; i++)
            tangents[i] = curve.Derivative(T(i, Samples), 1);
        for (int i = 0; i < Samples; i++)
        {
            ts.Add(T(i, Samples));
            var (x, y) = (tangents[i], tangents[i + 1]);
            if (x.Magnitude == 0 || y.Magnitude == 0 || Angle(x, y) > Math.PI / 9)
                for (int j = 1; j < 16; j++)
                    ts.Add(T(i * 16 + j, Samples * 16));
        }
        ts.Add(range.Maximum);

        // Curvature, inflections and the slowest point
        double most = 0, mostAt = ts[0], slowest = double.MaxValue, slowestAt = ts[0];
        int inflections = 0;
        Vector3D? lastBend = null;
        var points = new Point3D[ts.Count];
        double flat = 1e-9 / chord;
        for (int i = 0; i < ts.Count; i++)
        {
            points[i] = curve.Evaluate(ts[i]);
            var d1 = curve.Derivative(ts[i], 1);
            var d2 = curve.Derivative(ts[i], 2);
            double v = d1.Magnitude;
            if (v < slowest)
                (slowest, slowestAt) = (v, ts[i]);
            if (v == 0)
                continue;
            var bend = d1.Cross(d2);
            double k = bend.Magnitude / (v * v * v);
            if (k > most)
                (most, mostAt) = (k, ts[i]);
            if (k > flat)
            {
                if (lastBend is { } last && last.Dot(bend) < 0)
                    inflections++;
                lastBend = bend;
            }
        }
        double step = (range.Maximum - range.Minimum) / (Samples * 16);
        double Speed(double t) => curve.Derivative(t, 1).Magnitude;
        double Curvature(double t)
        {
            var d1 = curve.Derivative(t, 1);
            double v = d1.Magnitude;
            return v == 0 ? double.PositiveInfinity : d1.Cross(curve.Derivative(t, 2)).Magnitude / (v * v * v);
        }
        var (st, sv) = Golden(Speed, slowestAt, step * 16, range, minimize: true);
        if (sv < slowest)
            (slowest, slowestAt) = (sv, st);
        if (!(slowest > NoSpeed * chord))
        {
            var p = curve.Evaluate(slowestAt);
            throw Loops(p, (slowestAt - range.Minimum) / (range.Maximum - range.Minimum), "stops and turns back there (a cusp)");
        }
        // Every local largest of the samples refined by Brent's method between its neighbors (decision 3516): one span (a
        // Bézier) at 96 points and more where it turns sharply, every peak, not only the largest
        var (kv, _) = DenseMeasure.LargestAt(Curvature, [.. ts]);
        most = Math.Max(most, kv);

        // Crossing or touching itself: segments not next to each other within their sampling error of each other
        int count = points.Length - 1;
        var sag = new double[count];
        for (int i = 0; i < count; i++)
        {
            var mid = curve.Evaluate(0.5 * (ts[i] + ts[i + 1]));
            sag[i] = 2 * (mid - (points[i] + (points[i + 1] - points[i]) * 0.5)).Magnitude + 1e-9 * chord;
        }
        for (int i = 0; i < count; i++)
            for (int j = i + 2; j < count; j++)
            {
                double reach = sag[i] + sag[j];
                if (!BoxesMeet(points[i], points[i + 1], points[j], points[j + 1], reach))
                    continue;
                var (d, s, t) = SegmentDistance(points[i], points[i + 1], points[j], points[j + 1]);
                if (!(d <= reach))
                    continue;
                // Near enough to look closer: the least distance between the two pieces of the bridge themselves
                var (gap, u, at) = Closest(curve, ts[i], ts[i + 1], ts[j], ts[j + 1], ts[i] + s * (ts[i + 1] - ts[i]), ts[j] + t * (ts[j + 1] - ts[j]));
                if (gap <= TouchTolerance * chord)
                    throw Loops(at, (u - range.Minimum) / (range.Maximum - range.Minimum), "crosses or touches itself there");
            }
        return (most, inflections, slowest);
    }

    private static ModelingException Loops(Point3D p, double t, string what) =>
        Failures.Failed([Diagnostic.Error(ModelingDiagnostics.BridgeLoops, string.Create(CultureInfo.InvariantCulture,
                $"The bridge asked for {what}, at {p.Describe()}: it would meet its ends' conditions, but not as a curve anyone means. Lower a weight, or move an end."))
            .WithValue("x", p.X).WithValue("y", p.Y).WithValue("z", p.Z).WithValue("t", t)]);

    // A golden-section search for the extreme of f within reach of t, kept in the range
    private static (double T, double Value) Golden(Func<double, double> f, double t, double reach, Interval range, bool minimize)
    {
        double lo = Math.Max(range.Minimum, t - reach), hi = Math.Min(range.Maximum, t + reach);
        double g = (Math.Sqrt(5) - 1) / 2;
        double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo);
        double sign = minimize ? 1 : -1;
        double f1 = sign * f(x1), f2 = sign * f(x2);
        for (int i = 0; i < 40; i++)
        {
            if (f1 < f2)
            {
                (hi, x2, f2) = (x2, x1, f1);
                x1 = hi - g * (hi - lo);
                f1 = sign * f(x1);
            }
            else
            {
                (lo, x1, f1) = (x1, x2, f2);
                x2 = lo + g * (hi - lo);
                f2 = sign * f(x2);
            }
        }
        return f1 < f2 ? (x1, sign * f1) : (x2, sign * f2);
    }

    private static bool BoxesMeet(Point3D a0, Point3D a1, Point3D b0, Point3D b1, double reach) =>
        Math.Max(a0.X, a1.X) + reach >= Math.Min(b0.X, b1.X) && Math.Max(b0.X, b1.X) + reach >= Math.Min(a0.X, a1.X)
        && Math.Max(a0.Y, a1.Y) + reach >= Math.Min(b0.Y, b1.Y) && Math.Max(b0.Y, b1.Y) + reach >= Math.Min(a0.Y, a1.Y)
        && Math.Max(a0.Z, a1.Z) + reach >= Math.Min(b0.Z, b1.Z) && Math.Max(b0.Z, b1.Z) + reach >= Math.Min(a0.Z, a1.Z);

    /// <summary>
    /// The least distance between the bridge's pieces over [a0, a1] and [b0, b1], from (s, t): Gauss–Newton on
    /// |B(s) − B(t)|², kept in the pieces, which converges quadratically where they cross. The distance, s, and B(s).
    /// </summary>
    private static (double Distance, double S, Point3D At) Closest(EdgeCurve curve, double a0, double a1, double b0, double b1, double s, double t)
    {
        for (int i = 0; i < 24; i++)
        {
            var d = curve.Evaluate(s) - curve.Evaluate(t);
            var ds = curve.Derivative(s, 1);
            var dt = curve.Derivative(t, 1);
            // Minimizing |d + ds δs − dt δt|²: the normal equations
            double h11 = ds.Dot(ds), h22 = dt.Dot(dt), h12 = -ds.Dot(dt), g1 = d.Dot(ds), g2 = -d.Dot(dt);
            double det = h11 * h22 - h12 * h12;
            if (!(det > 1e-24 * h11 * h22))
                break;
            double step1 = -(g1 * h22 - g2 * h12) / det, step2 = -(h11 * g2 - h12 * g1) / det;
            double ns = Math.Clamp(s + step1, a0, a1), nt = Math.Clamp(t + step2, b0, b1);
            if (ns == s && nt == t)
                break;
            (s, t) = (ns, nt);
        }
        var p = curve.Evaluate(s);
        return ((p - curve.Evaluate(t)).Magnitude, s, p);
    }

    // The least distance between two segments, and where it is on each (0 to 1 along them)
    private static (double Distance, double S, double T) SegmentDistance(Point3D p0, Point3D p1, Point3D q0, Point3D q1)
    {
        var d1 = p1 - p0;
        var d2 = q1 - q0;
        var r = p0 - q0;
        double a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r);
        double s, t;
        if (a <= 0 && e <= 0)
            return ((p0 - q0).Magnitude, 0, 0);
        if (a <= 0)
            (s, t) = (0, Math.Clamp(f / e, 0, 1));
        else
        {
            double c = d1.Dot(r);
            if (e <= 0)
                (s, t) = (Math.Clamp(-c / a, 0, 1), 0);
            else
            {
                double b = d1.Dot(d2), denom = a * e - b * b;
                s = denom > 0 ? Math.Clamp((b * f - c * e) / denom, 0, 1) : 0;
                t = (b * s + f) / e;
                if (t < 0)
                    (t, s) = (0, Math.Clamp(-c / a, 0, 1));
                else if (t > 1)
                    (t, s) = (1, Math.Clamp((b - c) / a, 0, 1));
            }
        }
        var onP = p0 + d1 * s;
        var onQ = q0 + d2 * t;
        return ((onP - onQ).Magnitude, s, t);
    }
}
