// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;

namespace Kerf.Topology;

/// <summary>
/// An edge's curve in world coordinates, over the edge's range: made once (<see cref="Edge.ToCurve"/>), queried many
/// times. OCCT's <c>BRepAdaptor_Curve</c>.
/// </summary>
/// <remarks>
/// An evaluator keeps caches of the curve's spans, so it is not safe to use from several threads at once: make one per
/// thread. Lengths and discretisation are the measurement area's.
/// </remarks>
public sealed class EdgeCurve
{
    private readonly EdgeCurveAdaptor _curve;

    internal EdgeCurve(Edge edge)
    {
        Edge = edge;
        _curve = new EdgeCurveAdaptor(edge);
    }

    /// <summary>The edge.</summary>
    public Edge Edge { get; }

    /// <summary>The edge's parameter range.</summary>
    public Interval Range => new(_curve.FirstParameter(), _curve.LastParameter());

    /// <summary>What kind of curve the edge lies on.</summary>
    public CurveKind Kind => _curve.GetType();

    /// <summary>True if the curve is closed.</summary>
    public bool IsClosed => _curve.IsClosed;

    /// <summary>True if the curve is periodic.</summary>
    public bool IsPeriodic => _curve.IsPeriodic;

    /// <summary>The period of a periodic curve.</summary>
    /// <exception cref="InvalidOperationException">The curve isn't periodic.</exception>
    public double Period => IsPeriodic ? _curve.Period() : throw new InvalidOperationException("The curve is not periodic.");

    /// <summary>The curve's continuity.</summary>
    public Continuity Continuity => _curve.Continuity();

    /// <summary>The point at parameter <paramref name="parameter"/>.</summary>
    public Point3D Evaluate(double parameter) => _curve.EvalD0(parameter);

    /// <summary>The point and the derivatives up to <paramref name="order"/> (0 to 3) at parameter <paramref name="parameter"/>.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="order"/> is not 0 to 3.</exception>
    public CurveDerivatives Derivatives(double parameter, int order)
    {
        switch (order)
        {
            case 0:
                return new CurveDerivatives(0, _curve.EvalD0(parameter));
            case 1:
            {
                Curve3D.ResD1 r = _curve.EvalD1(parameter);
                return new CurveDerivatives(1, r.Point, r.D1);
            }
            case 2:
            {
                Curve3D.ResD2 r = _curve.EvalD2(parameter);
                return new CurveDerivatives(2, r.Point, r.D1, r.D2);
            }
            case 3:
            {
                Curve3D.ResD3 r = _curve.EvalD3(parameter);
                return new CurveDerivatives(3, r.Point, r.D1, r.D2, r.D3);
            }
            default:
                throw new KernelArgumentOutOfRangeException(nameof(order), order, "The order must be 0 to 3.");
        }
    }

    /// <summary>The first derivative at <paramref name="parameter"/>: the tangent, not normalised.</summary>
    public Vector3D Tangent(double parameter) => _curve.EvalD1(parameter).D1;

    /// <summary>The derivative of order <paramref name="order"/> (1 or more) at <paramref name="parameter"/>.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="order"/> is less than 1.</exception>
    public Vector3D Derivative(double parameter, int order)
    {
        KernelArgumentOutOfRangeException.ThrowIfLessThan(order, 1);
        return _curve.EvalDN(parameter, order);
    }

    /// <summary>The length of the edge's curve over its range (OCCT's <c>GCPnts_AbscissaPoint::Length</c>).</summary>
    /// <exception cref="InvalidOperationException">The curve is an offset of a B-spline whose direction is undefined in a knot
    /// span too few units in the last place wide to measure (decision 92101), saying which span; a
    /// <see cref="ResultFailureException"/> carrying the refusal's diagnostic.</exception>
    public double Length => CurveMeasures.Length(_curve);

    /// <summary>The length of the curve between two parameters: never negative, whichever of <paramref name="start"/> and
    /// <paramref name="end"/> comes first.</summary>
    /// <exception cref="InvalidOperationException">As for <c>Length</c> (decision 92101).</exception>
    public double LengthBetween(double start, double end) => CurveMeasures.Length(_curve, start, end);

    /// <summary>
    /// The parameter <paramref name="length"/> along the curve from the parameter <paramref name="from"/> (backwards for a
    /// negative length; OCCT's <c>GCPnts_AbscissaPoint</c>), measured span by span over a spline's knots (decision 2986).
    /// A length within the curve gives a parameter within its range; a length that runs past the end runs on along the
    /// curve's extension past it, as OCCT's search does, except that a spline's search may be held at its end, and then the
    /// end itself is returned: a length past the end isn't sure to land past it (decision 2988). A walk from outside the
    /// range, or along a periodic curve, is OCCT's.
    /// </summary>
    /// <returns>The parameter, or a failure with <c>measurement.length-past-end</c> (decision 2988) where a length within the
    /// curve came back past its end, or one past its end came back within it, where the extension of a spline turns back.
    /// Before 0.11 that failure threw (decision 3008).</returns>
    /// <exception cref="InvalidOperationException">The point couldn't be found.</exception>
    public Result<double> ParameterAtLength(double length, double from) =>
        ExpectedFailures.Run((curve: _curve, length, from), static a => CurveMeasures.ParameterAtLength(a.curve, a.length, a.from));

    /// <summary>
    /// Parameters along the curve, its ends included, such that the polygon through their points stays within
    /// <paramref name="deflection"/> of the curve: OCCT's <c>GCPnts_UniformDeflection</c> for a curve continuous to the
    /// second derivative, else its <c>GCPnts_QuasiUniformDeflection</c>. Empty if it couldn't be computed.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="deflection"/> isn't more than zero.</exception>
    public ImmutableArray<double> Discretize(double deflection) => CurveMeasures.Discretize(_curve, deflection);

    /// <summary>
    /// How smoothly this edge meets <paramref name="other"/> where this one's parameter <paramref name="parameter"/> and the
    /// other's <paramref name="otherU"/> meet, within the tolerances (OCCT's <c>BRepLProp::Continuity</c>): C0, G1, C1, G2 or C2.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="other"/> is null.</exception>
    /// <remarks><paramref name="angularTolerance"/>: the angular tolerance of the tangency tests; null (the default) for <see cref="Tolerances.Angular"/>, 1e-12 radians (about 5.7e-11°).</remarks>
    public Continuity ContinuityWith(EdgeCurve other, double parameter, double otherU, double linearTolerance = Tolerances.Linear, Angle? angularTolerance = null)
    {
        // The caller's null, checked here; the internal overload's check is of Kerf's own edges (review 2)
        Kerf.Engine.Foundation.KernelArgumentNullException.ThrowIfNull(other);
        return ContinuityWith(other, parameter, otherU, linearTolerance, angularTolerance?.Radians ?? Tolerances.AngularRadians);
    }

    /// <summary>
    /// How smoothly this edge meets <paramref name="other"/> where this one's parameter <paramref name="parameter"/> and the
    /// other's <paramref name="otherU"/> meet, within the tolerances (OCCT's <c>BRepLProp::Continuity</c>): C0, G1, C1, G2 or C2.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="other"/> is null.</exception>
    internal Continuity ContinuityWith(EdgeCurve other, double parameter, double otherU, double linearTolerance,
                                     double angularTolerance)
    {
        Kerf.Engine.Foundation.KernelFaults.ThrowIfNull(other);
        try
        {
            return Engine.Topology.Properties.BRepLProp.Continuity(_curve, other._curve, parameter, otherU, linearTolerance, angularTolerance);
        }
        catch (FailureException failure)
        {
            throw Refusal.Argument(failure);
        }
    }

    /// <summary>The engine's adaptor, for the operations of other areas (the frames along a curve).</summary>
    internal EdgeCurveAdaptor Adaptor => _curve;

    /// <summary>The line the edge lies on, if it is one.</summary>
    public bool TryGetLine(out Line3D line)
    {
        bool found = Kind == CurveKind.Line;
        line = found ? _curve.Line() : default;
        return found;
    }

    /// <summary>The circle the edge lies on, if it is one.</summary>
    public bool TryGetCircle(out Circle3D circle)
    {
        bool found = Kind == CurveKind.Circle;
        circle = found ? _curve.Circle() : default;
        return found;
    }

    /// <summary>The ellipse the edge lies on, if it is one.</summary>
    public bool TryGetEllipse(out Ellipse3D ellipse)
    {
        bool found = Kind == CurveKind.Ellipse;
        ellipse = found ? _curve.Ellipse() : default;
        return found;
    }

    /// <summary>The hyperbola the edge lies on, if it is one.</summary>
    public bool TryGetHyperbola(out Hyperbola3D hyperbola)
    {
        bool found = Kind == CurveKind.Hyperbola;
        hyperbola = found ? _curve.Hyperbola() : default;
        return found;
    }

    /// <summary>The parabola the edge lies on, if it is one.</summary>
    public bool TryGetParabola(out Parabola3D parabola)
    {
        bool found = Kind == CurveKind.Parabola;
        parabola = found ? _curve.Parabola() : default;
        return found;
    }

    /// <summary>The B-spline the edge lies on, in world coordinates, if it is one.</summary>
    public bool TryGetBSpline([NotNullWhen(true)] out BSplineCurve3D? curve)
    {
        curve = Kind == CurveKind.BSplineCurve ? _curve.BSpline() : null;
        return curve is not null;
    }

    /// <summary>The Bézier curve the edge lies on, in world coordinates, if it is one.</summary>
    public bool TryGetBezier([NotNullWhen(true)] out BezierCurve3D? curve)
    {
        curve = Kind == CurveKind.BezierCurve ? _curve.Bezier() : null;
        return curve is not null;
    }

    /// <summary>The offset curve the edge lies on, in world coordinates, if it is one.</summary>
    public bool TryGetOffsetCurve([NotNullWhen(true)] out OffsetCurve3D? curve)
    {
        curve = Kind == CurveKind.OffsetCurve ? _curve.OffsetCurve() : null;
        return curve is not null;
    }
}

/// <summary>
/// A wire's curve in world coordinates, its edges joined end to end: made once (<see cref="Wire.ToCurve"/>), queried many
/// times. OCCT's <c>BRepAdaptor_CompCurve</c>, whose parameter runs over each edge's range in turn.
/// </summary>
/// <remarks>
/// An evaluator keeps caches, so it is not safe to use from several threads at once: make one per thread. Beyond its ends
/// it evaluates its first or last edge.
/// </remarks>
public sealed class WireCurve
{
    private readonly WireCurveAdaptor _curve;

    internal WireCurve(Wire wire)
    {
        Wire = wire;
        _curve = new WireCurveAdaptor(wire);
    }

    /// <summary>The wire.</summary>
    public Wire Wire { get; }

    /// <summary>The parameter range: the edges' ranges laid end to end.</summary>
    public Interval Range => new(_curve.FirstParameter(), _curve.LastParameter());

    /// <summary>Whether the wire is closed.</summary>
    public bool IsClosed => _curve.IsClosed;

    /// <summary>The continuity: that of its first edge (OCCT's).</summary>
    public Continuity Continuity => _curve.Continuity();

    /// <summary>The point at <paramref name="parameter"/>.</summary>
    public Point3D Evaluate(double parameter) => _curve.EvalD0(parameter);

    /// <summary>The point and derivatives up to <paramref name="order"/> (0 to 3) at <paramref name="parameter"/>.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="order"/> is outside 0 to 3.</exception>
    public CurveDerivatives Derivatives(double parameter, int order)
    {
        switch (order)
        {
            case 0:
                return new CurveDerivatives(0, _curve.EvalD0(parameter));
            case 1:
            {
                Curve3D.ResD1 r = _curve.EvalD1(parameter);
                return new CurveDerivatives(1, r.Point, r.D1);
            }
            case 2:
            {
                Curve3D.ResD2 r = _curve.EvalD2(parameter);
                return new CurveDerivatives(2, r.Point, r.D1, r.D2);
            }
            case 3:
            {
                Curve3D.ResD3 r = _curve.EvalD3(parameter);
                return new CurveDerivatives(3, r.Point, r.D1, r.D2, r.D3);
            }
            default:
                throw new KernelArgumentOutOfRangeException(nameof(order), order, "The order must be 0 to 3.");
        }
    }

    /// <summary>The derivative of order <paramref name="order"/> (1 or more) at <paramref name="parameter"/>.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="order"/> is less than 1.</exception>
    public Vector3D Derivative(double parameter, int order)
    {
        KernelArgumentOutOfRangeException.ThrowIfLessThan(order, 1);
        return _curve.EvalDN(parameter, order);
    }

    /// <summary>The length of the wire's curve (OCCT's <c>GCPnts_AbscissaPoint::Length</c>).</summary>
    /// <exception cref="InvalidOperationException">The curve is an offset of a B-spline whose direction is undefined in a knot
    /// span too few units in the last place wide to measure (decision 92101), saying which span; a
    /// <see cref="ResultFailureException"/> carrying the refusal's diagnostic.</exception>
    public double Length => CurveMeasures.Length(_curve);

    /// <summary>The length of the curve between two parameters: never negative, whichever of <paramref name="start"/> and
    /// <paramref name="end"/> comes first.</summary>
    /// <exception cref="InvalidOperationException">As for <c>Length</c> (decision 92101).</exception>
    public double LengthBetween(double start, double end) => CurveMeasures.Length(_curve, start, end);

    /// <summary>
    /// The parameter <paramref name="length"/> along the curve from the parameter <paramref name="from"/> (backwards for a
    /// negative length; OCCT's <c>GCPnts_AbscissaPoint</c>), measured span by span over a spline's knots (decision 2986).
    /// A length within the curve gives a parameter within its range; a length that runs past the end runs on along the
    /// curve's extension past it, as OCCT's search does, except that a spline's search may be held at its end, and then the
    /// end itself is returned: a length past the end isn't sure to land past it (decision 2988). A walk from outside the
    /// range, or along a periodic curve, is OCCT's.
    /// </summary>
    /// <returns>The parameter, or a failure with <c>measurement.length-past-end</c> (decision 2988) where a length within the
    /// curve came back past its end, or one past its end came back within it, where the extension of a spline turns back.
    /// Before 0.11 that failure threw (decision 3008).</returns>
    /// <exception cref="InvalidOperationException">The point couldn't be found.</exception>
    public Result<double> ParameterAtLength(double length, double from) =>
        ExpectedFailures.Run((curve: _curve, length, from), static a => CurveMeasures.ParameterAtLength(a.curve, a.length, a.from));

    /// <summary>
    /// The points of the curve where its distance to <paramref name="point"/> is extreme (OCCT's <c>Extrema_ExtPC</c>), the
    /// nearest first (of equally near ones, the first OCCT found): empty if there are none.
    /// </summary>
    public ImmutableArray<CurvePoint> Project(Point3D point)
    {
        var extrema = new Engine.Extrema.CurvePointExtrema(point, _curve);
        if (!extrema.IsDone || extrema.ExtCount == 0)
        {
            return [];
        }

        var points = new List<CurvePoint>(extrema.ExtCount);
        for (int i = 1; i <= extrema.ExtCount; i++)
        {
            var found = extrema.Point(i);
            points.Add(new CurvePoint(found.Parameter(), found.Value(), Math.Sqrt(extrema.SquareDistance(i))));
        }

        return [.. points.OrderBy(static p => p.Distance)];
    }

    /// <summary>Parameters along the curve within <paramref name="deflection"/>, as <see cref="EdgeCurve.Discretize"/>.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="deflection"/> isn't more than zero.</exception>
    public ImmutableArray<double> Discretize(double deflection) => CurveMeasures.Discretize(_curve, deflection);

    /// <summary>The engine's adaptor, for the operations of other areas (the frames along a curve).</summary>
    internal WireCurveAdaptor Adaptor => _curve;
}

/// <summary>Lengths along curves and their discretisation: OCCT's GCPnts, shared by the curve evaluators.</summary>
internal static class CurveMeasures
{
    // OCCT's forms without a tolerance use a few Gauss points over the whole range: 1.5% out on an ellipse of ten to one,
    // and a parameter at half the length that isn't halfway along a symmetric curve (decision 1768). What the public API
    // promises is a length, so it halves the range until the answer settles (to 1e-9; a stiff spline's panels to one part
    // in 1e9 where that is looser, decision 3172)
    private const double Settled = 1e-9;

    // Kerf (decision 92101): the lengths every public double member reads (the evaluators' Length and LengthBetween,
    // Curve3D.LengthBetween, LengthAlong) can't return a failure, and no expected failure leaves the kernel (decision 3010),
    // so a length refused on a narrow span it can't measure is thrown as an operation the curve can't support, carrying the
    // diagnostic (an InvalidOperationException that Kerf.Modeling turns into its own failure; fix-up 1)
    public static double Length(Engine.Geometry.Adaptors.CurveAdaptorBase curve)
    {
        try
        {
            return Measure(curve);
        }
        catch (Engine.Foundation.UnconfirmedMeasureException e)
        {
            throw new RefusedMeasureException([e.Diagnostic], e);
        }
    }

    public static double Length(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double u1, double u2)
    {
        try
        {
            return Measure(curve, u1, u2);
        }
        catch (Engine.Foundation.UnconfirmedMeasureException e)
        {
            throw new RefusedMeasureException([e.Diagnostic], e);
        }
    }

    // The lengths, a refusal thrown as the engine's UnconfirmedMeasureException: for the engine's algorithms (a sweep's laws,
    // fix-up 2), whose operations turn it into their failure
    internal static double Measure(Engine.Geometry.Adaptors.CurveAdaptorBase curve) =>
        Breaks(curve) is { } breaks ? Sum(curve, breaks, curve.FirstParameter(), curve.LastParameter())
                                    : Engine.Measurement.AbscissaPoint.Length(curve, Settled);

    internal static double Measure(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double u1, double u2)
    {
        double lo = Math.Min(u1, u2), hi = Math.Max(u1, u2), first = curve.FirstParameter(), last = curve.LastParameter();
        // Kerf (decision 92103): a periodic curve read over a whole period, measured over a range that leaves it, is measured
        // turn by turn within it; OCCT's integration over such a range gave 0 for a whole turn of a periodic spline
        if (curve.IsPeriodic && (lo < first || hi > last) && curve.Period() is var period && period > 0
            && Math.Abs(last - first - period) <= 1e-12 * period)
        {
            return MeasureTurns(curve, lo, hi, first, last, period);
        }

        return Breaks(curve) is { } breaks ? Sum(curve, breaks, lo, hi)
                                           : Engine.Measurement.AbscissaPoint.Length(curve, lo, hi, Settled);
    }

    // The length over [lo, hi] of a curve of period [first, last]: the range taken into the period, to its end, whole turns,
    // and the rest from its start, each within the period
    private static double MeasureTurns(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double lo, double hi, double first, double last,
                                       double period)
    {
        double shift = Math.Floor((lo - first) / period) * period;
        lo = Math.Clamp(lo - shift, first, last);
        hi -= shift;
        if (hi <= last)
        {
            return Measure(curve, lo, hi);
        }

        double rest = hi - last, turns = Math.Floor(rest / period);
        rest -= turns * period;
        double sum = Measure(curve, lo, last);
        if (turns > 0)
        {
            sum += turns * Measure(curve, first, last);
        }

        return rest > 0 ? sum + Measure(curve, first, Math.Min(first + rest, last)) : sum;
    }

    public static double ParameterAtLength(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double length, double from)
    {
        double first = curve.FirstParameter(), last = curve.LastParameter();
        double slack = Engine.Foundation.Precision.PConfusion() * Math.Max(1, last - first);
        // Kerf (decision 92101, fix-up 1): a periodic spline with a knot span too few ulps wide is walked span by span, round
        // its period as often as the length asks, each narrow span measured on its non-periodic twin; OCCT's search integrated
        // it at the parameter (a point 2.1e-3 from the length asked for)
        if (curve.IsPeriodic && Engine.Measurement.NarrowSpan.AnyIn(curve) && Breaks(curve) is { } periodic)
        {
            return PeriodicWalk(curve, periodic, length, from, first, last);
        }

        // A periodic curve, or a walk from outside the range (Kerf.Modeling's positions past 0 and 1), is OCCT's as it was
        if (curve.IsPeriodic || from < first - slack || from > last + slack)
        {
            return Occt(curve, length, from);
        }

        bool forward = length >= 0, ranOn;
        double u;
        if (Breaks(curve, out double[]? all, out double leastGap) is { } breaks)
        {
            (u, ranOn) = Walk(curve, breaks, length, from, first, last);
        }
        else if (KeptStiff(curve, first, last) is { } panels)
        {
            // No length is the point itself; any other is walked to, however small (review 1, N1: an absolute floor of
            // Confusion here answered the start for lengths base measured). One within the length's precision of the end is the end
            (u, ranOn) = length == 0 ? (from, false) : Walk(curve, panels, length, from, first, last, stiff: true);
        }
        else
        {
            u = Occt(curve, length, from);
            // OCCT's search is right within a line's or conic's length and runs on along it exactly; a spline's run-on can
            // come back within the curve where its extension turns back, so whether the length runs past the end is measured
            ranOn = IsSpline(curve) && Math.Abs(length) > Length(curve, from, forward ? last : first) * (1 + Settled) + Engine.Foundation.Precision.Confusion();
            // Kerf (decision 3151): on a spline with a span narrower than SuspectSpan of its range, OCCT's point is checked by
            // the length from the start to it, and where that isn't the length asked for, the curve is walked span by span
            if (all is not null && !ranOn && leastGap < SuspectSpan * (last - first) && u >= first && u <= last
                && Math.Abs(Length(curve, Math.Min(from, u), Math.Max(from, u)) - Math.Abs(length)) > Settled * Math.Max(1, Math.Abs(length)))
            {
                (u, ranOn) = Walk(curve, all, length, from, first, last);
            }
        }

        // Kerf (decisions 2986, 2988): a length within the curve gives a parameter within its range, and one past its end a
        // parameter past that end, run on along the curve as OCCT's search does; anything else is refused, loudly
        bool beyond = forward ? u > last + slack : u < first - slack;
        if (beyond && !ranOn && Math.Abs(length) < Length(curve, from, forward ? last : first) * (1 - Settled) - Engine.Foundation.Precision.Confusion())
        {
            throw PastEnd(length, from, "the search for it ran past the curve's end, though the length is within the curve");
        }

        // OCCT's search held at the end gives the end for a length past it, as it always has (Kerf.Modeling's full round
        // reads that as the end, and its tests with it); a point within the curve for such a length is refused
        if (ranOn && !beyond && Math.Abs(u - (forward ? last : first)) > slack)
        {
            throw PastEnd(length, from, "the length runs past the curve's end, and the search along the curve's extension came back within it");
        }

        return u;
    }

    // The parameter length along a periodic curve from from: to the period's end, then whole turns, then the rest walked from
    // the period's start; the turns add whole periods to the parameter, as OCCT's search runs on round a periodic curve
    private static double PeriodicWalk(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double[] breaks, double length, double from,
                                       double first, double last)
    {
        double period = last - first;
        double shift = Math.Floor((from - first) / period) * period, f = Math.Clamp(from - shift, first, last);
        bool forward = length >= 0;
        double rest = Math.Abs(length);
        double toEnd = forward ? Sum(curve, breaks, f, last) : Sum(curve, breaks, first, f);
        if (rest <= toEnd)
        {
            return Walk(curve, breaks, length, f, first, last).U + shift;
        }

        rest -= toEnd;
        double whole = Sum(curve, breaks, first, last);
        double turns = Math.Floor(rest / whole);
        rest -= turns * whole;
        double u = Walk(curve, breaks, forward ? rest : -rest, forward ? first : last, first, last).U;
        return u + shift + ((forward ? turns + 1 : -(turns + 1)) * period);
    }

    private static double Occt(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double length, double from)
    {
        var abscissa = new Engine.Measurement.AbscissaPoint(Settled, curve, length, from);
        return abscissa.IsDone ? abscissa.Parameter() : throw new InvalidOperationException("The point at that length couldn't be found.");
    }

    private static Engine.Foundation.LengthPastEndException PastEnd(double length, double from, string why) =>
        new(Diagnostic.Error(Engine.Foundation.LengthPastEndException.Code, string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"The point {length:G6} along the curve from {from:G6} can't be given: {why}.")).WithValue("length", length).WithValue("from", from));

    // Whether a curve may have spans: a B-spline or Bézier, or an offset of one (an adaptor reads through trims); a line or
    // conic has none, and is measured as OCCT measures it without making anything (review 2)
    private static bool IsSpline(Engine.Geometry.Adaptors.CurveAdaptorBase curve) => curve is Engine.Topology.Adaptors.WireCurveAdaptor wire
        ? wire.AnySplines()
        : curve.GetType() is CurveKind.BSplineCurve or CurveKind.BezierCurve or CurveKind.OffsetCurve or CurveKind.OtherCurve;

    // Kerf (decision 2986): where the curve has knots or rational spans its intervals of CN don't break at (a quintic's
    // simple knot, which the adaptor calls CN; a cubic's 1e-3 span; an extreme weight), the length is integrated span by
    // span, which OCCT's GCPnts_AbscissaPoint misses by up to a fifth; null where those intervals already are the spans, so
    // such a curve's figures are OCCT's to the bit. OCCT's own algorithms keep GCPnts_AbscissaPoint as it is
    private static double[]? Breaks(Engine.Geometry.Adaptors.CurveAdaptorBase curve) => Breaks(curve, out _, out _);

    // As above, with every break of a spline (null otherwise) and the least gap between two of them (decision 3151)
    private static double[]? Breaks(Engine.Geometry.Adaptors.CurveAdaptorBase curve, out double[]? all, out double leastGap)
    {
        all = null;
        leastGap = double.PositiveInfinity;
        if (!IsSpline(curve))
        {
            return null;
        }

        // Kerf (fix-up 1): a curve on a surface alone isn't evaluated from a narrow span's start; where its 2D spline has one
        // that matters, its length is refused
        Engine.Measurement.NarrowSpan.RefuseOnSurfaceAlone(curve);

        // Every distinct knot, however crowded (decision 3149): breaks merged at an absolute 1e-12 left nine spans of knots k⁸
        // from 0 to one interval, its Gauss points straddling a tenth of the curve
        double[] breaks;
        if (curve is Engine.Topology.Adaptors.WireCurveAdaptor wire)
        {
            double[] own = wire.IntegrationBreaks();
            breaks = Engine.Measurement.IntegrationSpans.Merge(own, [curve.FirstParameter(), curve.LastParameter()],
                                                               Engine.Measurement.IntegrationSpans.ApartKeeping(own));
        }
        else
        {
            breaks = Engine.Measurement.IntegrationSpans.Of(curve, everyKnot: true);
        }

        // Knots closer than OCCT's parametric tolerance (decision 3149) are walked span by span too: OCCT's search settles the
        // parameter to about that, and where 1e-15 of the parameter is a pole's width (knots k⁸ about 0.5) its point was 0.04
        // along the curve from the length asked for
        all = breaks;
        leastGap = LeastGap(breaks);
        return breaks.Length > curve.NbIntervals(Continuity.CN) + 1 || leastGap < Engine.Foundation.Precision.PConfusion() || AnyNarrow(breaks)
            ? breaks : null;
    }

    // Kerf (decision 92101): whether two breaks are fewer than NarrowSpan.NarrowUlps ulps apart, so that the curve is measured
    // span by span and each narrow span from its start (Piece)
    private static bool AnyNarrow(double[] breaks)
    {
        for (int i = 1; i < breaks.Length; i++)
        {
            if (Engine.Measurement.NarrowSpan.IsNarrow(breaks[i - 1], breaks[i]))
            {
                return true;
            }
        }

        return false;
    }

    // Kerf (decision 3172): a spline whose length settles only on many subintervals (a span whose speed has a kink or comes
    // near zero, review 1, N2) is searched panel by panel over the subintervals its length settled on, as Walk searches
    // spans: OCCT's search integrates from the start at each step, each integral ran to every halving, and the noise left
    // kept its Newton steps from settling (P6: 80 steps, 0.35 s for one point). Below the threshold, OCCT's search as it was
    private const int StiffSubintervals = 256;

    // Kerf (decision 3174): the verdict, and a stiff curve's panels, are kept with a frozen curve, by the range and placement
    // it is read over, as decision 3173 keeps pole bounds: the integral over every span cost an ordinary spline 12 to 21%
    // on each point by length (review 1, S1). A verdict is the same whoever makes it, so two threads that make one at once
    // keep either. Nothing is kept for a curve that isn't frozen, a curve on a surface, a wire, or inside a working overlay
    private sealed record StiffVerdict(double First, double Last, bool Placed, Transform3D Placement, double[]? Panels);

    private sealed class StiffVerdicts
    {
        public StiffVerdict[] Kept = [];
    }

    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<Curve3D, StiffVerdicts> KeptVerdicts = new();

    // A curve is read over a few ranges and placements at most; past this many, verdicts are made and not kept
    private const int KeptPerCurve = 8;

    private static double[]? KeptStiff(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double first, double last)
    {
        (Curve3D? geometry, bool placed, Transform3D placement) = curve switch
        {
            Engine.Geometry.Adaptors.TransformedCurve t when t.Is3DCurve() => (t.GeomCurve(), true, t.Trsf()),
            Engine.Geometry.Adaptors.CurveAdaptor a when ((object)a).GetType() == typeof(Engine.Geometry.Adaptors.CurveAdaptor) => (a.Curve(), false, default(Transform3D)),
            _ => (null, false, default(Transform3D)),
        };
        if (geometry is not { IsFrozen: true } || Engine.Topology.Tools.WorkingOverlay.Current is not null || !IsSpline(curve))
        {
            return Stiff(curve, first, last);
        }

        StiffVerdicts verdicts = KeptVerdicts.GetValue(geometry, static _ => new StiffVerdicts());
        StiffVerdict[] kept = Volatile.Read(ref verdicts.Kept);
        foreach (StiffVerdict v in kept)
        {
            if (v.First.Equals(first) && v.Last.Equals(last) && v.Placed == placed && v.Placement.Equals(placement))
            {
                return v.Panels;
            }
        }

        double[]? panels = Stiff(curve, first, last);
        if (kept.Length < KeptPerCurve)
        {
            // Copied on write: a reader sees the array before or after, whole; a verdict lost to a race is made again
            Interlocked.CompareExchange(ref verdicts.Kept, [.. kept, new StiffVerdict(first, last, placed, placement, panels)], kept);
        }

        return panels;
    }

    private static double[]? Stiff(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double first, double last)
    {
        if (!IsSpline(curve))
        {
            return null;
        }

        // Span by span, as OCCT measures a curve over its intervals of CN: a smooth curve's span settles on a few
        // subintervals, and only a span whose speed varies by orders of magnitude needs hundreds
        double[] spans = Engine.Measurement.IntegrationSpans.Of(curve);
        var counts = new int[spans.Length - 1];
        bool stiff = false;
        for (int i = 0; i + 1 < spans.Length; i++)
        {
            if (spans[i + 1] > spans[i])
            {
                Engine.Measurement.Points.CurveAbscissaPoint.SettledLength(curve, spans[i], spans[i + 1], Settled, out counts[i]);
                stiff |= counts[i] >= StiffSubintervals;
            }
        }

        if (!stiff)
        {
            return null;
        }

        var panels = new List<double> { spans[0] };
        for (int i = 0; i + 1 < spans.Length; i++)
        {
            for (int k = 1; k <= counts[i]; k++)
            {
                panels.Add(k == counts[i] ? spans[i + 1] : spans[i] + ((spans[i + 1] - spans[i]) * k / counts[i]));
            }
        }

        return [.. panels];
    }

    // A stiff curve's panels settle to one part in 1e9 (decision 3172); the spans of other curves to 1e-9, as before
    // A piece in a knot span too few ulps wide to integrate over at the curve's parameter is measured from the span's start
    // (decision 92101)
    private static double Piece(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double a, double b, bool stiff = false) =>
        b > a ? Engine.Measurement.NarrowSpan.Of(curve, a, b) is { } narrow ? narrow.Length()
                : Engine.Measurement.Points.CurveAbscissaPoint.Length(curve, a, b, Settled, stiff)
              : 0;

    private static double LeastGap(double[] breaks)
    {
        double least = double.PositiveInfinity;
        for (int i = 1; i < breaks.Length; i++)
        {
            least = Math.Min(least, breaks[i] - breaks[i - 1]);
        }

        return least;
    }

    // A spline whose least span is under this fraction of its range is suspect to OCCT's search (decision 3151): the search
    // settles the parameter to about 1e-9, and where a span that narrow holds a pole's worth of the curve, its point can be
    // far from the length asked for (knots k⁴ on 97 spans: least gap 1.1e-8, the point 4.3e-3 off)
    private const double SuspectSpan = 1e-4;

    private static double Sum(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double[] breaks, double a, double b)
    {
        double sum = 0, at = a;
        foreach (double k in breaks)
        {
            if (k > at && k < b)
            {
                sum += Piece(curve, at, k);
                at = k;
            }
        }

        return sum + Piece(curve, at, b);
    }

    // The parameter length along from from (within the range), span by span, and within the span where it ends by bracketed
    // Newton steps; past the end, run on along the curve by OCCT's search, and said so
    private static (double U, bool RanOn) Walk(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double[] breaks, double length, double from,
                                               double first, double last, bool stiff = false)
    {
        bool forward = length >= 0;
        double remaining = Math.Abs(length), u = Math.Clamp(from, first, last);
        IEnumerable<double> stops = stiff ? Stops(breaks, u, first, last, forward)
            : forward ? breaks.Where(k => k > u && k < last).Append(last).Where(k => k > u).Distinct().Order().ToList()
                      : breaks.Where(k => k < u && k > first).Append(first).Where(k => k < u).Distinct().OrderDescending().ToList();
        foreach (double stop in stops)
        {
            double l = forward ? Piece(curve, u, stop, stiff) : Piece(curve, stop, u, stiff);
            if (l >= remaining)
            {
                if (stiff && stop == (forward ? last : first) && l - remaining <= Settled * Math.Max(1, Math.Abs(length)))
                {
                    return (stop, false);
                }

                return (Solve(curve, u, stop, remaining, forward, stiff), false);
            }

            remaining -= l;
            u = stop;
        }

        // Past the end: the end where it's within the length's own precision, else on along the curve as OCCT's search runs on
        if (remaining <= Settled * Math.Max(1, Math.Abs(length)))
        {
            return (u, false);
        }

        return (Occt(curve, forward ? remaining : -remaining, u), true);
    }

    // A stiff curve's panels are in order already (decision 3174, review 1, N4): the stops Walk's sort makes of them, as
    // they are reached, from the first past u, without building or sorting thousands of them on each call
    private static IEnumerable<double> Stops(double[] panels, double u, double first, double last, bool forward)
    {
        if (forward)
        {
            int i = UpperBound(panels, u);
            double previous = u;
            for (; i < panels.Length && panels[i] < last; i++)
            {
                if (panels[i] > previous)
                {
                    yield return previous = panels[i];
                }
            }

            if (last > u)
            {
                yield return last;
            }
        }
        else
        {
            int i = UpperBound(panels, Math.BitDecrement(u)) - 1;
            double previous = u;
            for (; i >= 0 && panels[i] > first; i--)
            {
                if (panels[i] < previous)
                {
                    yield return previous = panels[i];
                }
            }

            if (first < u)
            {
                yield return first;
            }
        }
    }

    // The index of the first value above x in values sorted ascending
    private static int UpperBound(double[] values, double x)
    {
        int lo = 0, hi = values.Length;
        while (lo < hi)
        {
            int mid = (lo + hi) >>> 1;
            if (values[mid] > x)
            {
                hi = mid;
            }
            else
            {
                lo = mid + 1;
            }
        }

        return lo;
    }

    // A bracket fewer than this many ulps wide is closed to two ulps and its nearest parameter picked (decision 92101, fix-up 1):
    // where 1e-15 of the parameter (4.5 ulps) moves the point by more than the length's 1e-9. The bracket is [from, the next
    // break], so on an ordinary curve it is that narrow only where the walk starts within 1e9 ulps (2.2e-7 about 1) of a
    // break; there it costs a few more halvings and a pick among a few parameters, and the point is the nearest one as before
    // (review 2 found the effect harmless). Whole spans of an ordinary curve are 1e13 ulps and more
    private const double SolveUlps = 1e9;

    private static double Solve(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double u, double stop, double target, bool forward, bool stiff = false)
    {
        double lo = Math.Min(u, stop), hi = Math.Max(u, stop), t = u + (stop - u) * 0.5;
        // The bracket closes to 1e-15 of the parameter, or on a span narrower than 1e-9 to two units in the last place
        // (decision 3149: a span of 1e-20 was given its middle, a pole's width from the point). Kerf (decision 92101, fix-up 1):
        // so does a span fewer than SolveUlps ulps wide, wherever its knots are: 50 ulps at knots near 1e6 are 5.8e-9 wide, and
        // closed to 1e-15 of the parameter (9 ulps) the point was 0.283 from the end; spans just over 1e7 ulps near 1 were 1.5e-6
        bool narrow = hi - lo < 1e-9 || hi - lo < SolveUlps * (Math.BitIncrement(Math.Max(Math.Abs(lo), Math.Abs(hi))) - Math.Max(Math.Abs(lo), Math.Abs(hi)));
        double settled = narrow ? 2 * (Math.BitIncrement(Math.Abs(t)) - Math.Abs(t)) : 1e-15 * Math.Max(1, Math.Abs(t));
        for (int i = 0; i < 100 && hi - lo > settled; i++)
        {
            double g = (forward ? Piece(curve, u, t, stiff) : Piece(curve, t, u, stiff)) - target;
            if (Math.Abs(g) <= 1e-12 * Math.Max(1, target))
            {
                return t;
            }

            // g rises with t going forward, falls with it going back
            if ((g > 0) == forward)
            {
                hi = t;
            }
            else
            {
                lo = t;
            }

            curve.D1(t, out _, out Vector3D d);
            double speed = d.Magnitude, next = speed > 0 ? t - (forward ? g : -g) / speed : double.NaN;
            t = next > lo && next < hi ? next : 0.5 * (lo + hi);
        }

        // Kerf (decision 92101): on a narrow span the bracket closes to a few parameters, an ulp of which can move the point
        // by a pole's width (1 + k⁷ on [1, 2]: the point at length 0 was 0.019 from the start); of the parameters left, the
        // one whose length is nearest the target
        if (narrow)
        {
            double best = t, bestG = double.PositiveInfinity;
            for (double c = lo; c <= hi; c = Math.BitIncrement(c))
            {
                double g = Math.Abs((forward ? Piece(curve, u, c, stiff) : Piece(curve, c, u, stiff)) - target);
                if (g < bestG)
                {
                    (best, bestG) = (c, g);
                }

                if (c - lo > 8 * settled)
                {
                    break;
                }
            }

            return best;
        }

        return t;
    }

    public static ImmutableArray<double> Discretize(Engine.Geometry.Adaptors.CurveAdaptorBase curve, double deflection)
    {
        if (!(deflection > 0))
        {
            throw new KernelArgumentOutOfRangeException(nameof(deflection), deflection, "The deflection must be more than zero.");
        }

        double first = curve.FirstParameter(), last = curve.LastParameter();
        // GCPnts_UniformDeflection gives the best results but needs C2 continuity
        if (curve.Continuity() is Continuity.C2 or Continuity.C3 or Continuity.CN)
        {
            var uniform = new Engine.Measurement.UniformDeflection();
            uniform.Initialize(curve, deflection, first, last);
            return uniform.IsDone && uniform.PointCount > 0 ? [.. Enumerable.Range(1, uniform.PointCount).Select(uniform.Parameter)] : [];
        }

        var quasi = new Engine.Measurement.QuasiUniformDeflection();
        quasi.Initialize(curve, deflection, first, last);
        return quasi.IsDone && quasi.PointCount > 0 ? [.. Enumerable.Range(1, quasi.PointCount).Select(quasi.Parameter)] : [];
    }
}

/// <summary>A surface's curvature at a point (<see cref="FaceSurface.TryGetCurvature"/>): its principal curvatures and the
/// normal they are measured towards.</summary>
/// <param name="Minimum">The smaller principal curvature: negative where the surface bends away from <paramref name="Normal"/>.</param>
/// <param name="Maximum">The larger principal curvature.</param>
/// <param name="Normal">The surface's normal there (the surface's, not the face's orientation).</param>
public readonly record struct SurfaceCurvature(double Minimum, double Maximum, Direction3D Normal)
{
    /// <summary>The mean curvature: the principal curvatures' average.</summary>
    public double Mean => (Minimum + Maximum) / 2;

    /// <summary>The Gaussian curvature: the principal curvatures' product.</summary>
    public double Gaussian => Minimum * Maximum;
}

/// <summary>
/// A face's surface in world coordinates, with the face's orientation: made once (<see cref="Face.ToSurface"/>), queried
/// many times. OCCT's <c>BRepAdaptor_Surface</c>.
/// </summary>
/// <remarks>
/// An evaluator keeps caches of the surface's patches, so it is not safe to use from several threads at once: make one
/// per thread. Curvature, classification and projection are the measurement and healing areas'.
/// </remarks>
public sealed class FaceSurface
{
    private readonly FaceSurfaceAdaptor _surface;

    internal FaceSurface(Face face)
    {
        Face = face;
        _surface = new FaceSurfaceAdaptor(face);
    }

    /// <summary>The face.</summary>
    public Face Face { get; }

    /// <summary>What kind of surface the face lies on.</summary>
    public SurfaceKind Kind => _surface.GetType();

    /// <summary>The face's parameter bounds, from its boundary.</summary>
    public (Interval U, Interval V) Bounds
        => (new Interval(_surface.FirstUParameter(), _surface.LastUParameter()), new Interval(_surface.FirstVParameter(), _surface.LastVParameter()));

    /// <summary>The point at (<paramref name="u"/>, <paramref name="v"/>).</summary>
    public Point3D Evaluate(double u, double v) => _surface.EvalD0(u, v);

    /// <summary>The point and the partial derivatives up to <paramref name="order"/> (0 to 3) at (<paramref name="u"/>,
    /// <paramref name="v"/>).</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="order"/> is not 0 to 3.</exception>
    public SurfaceDerivatives Derivatives(double u, double v, int order)
    {
        switch (order)
        {
            case 0:
                return new SurfaceDerivatives(0, _surface.EvalD0(u, v));
            case 1:
            {
                Surface.ResD1 r = _surface.EvalD1(u, v);
                return new SurfaceDerivatives(1, r.Point, r.D1U, r.D1V);
            }
            case 2:
            {
                Surface.ResD2 r = _surface.EvalD2(u, v);
                return new SurfaceDerivatives(2, r.Point, r.D1U, r.D1V, r.D2U, r.D2V, r.D2UV);
            }
            case 3:
            {
                Surface.ResD3 r = _surface.EvalD3(u, v);
                return new SurfaceDerivatives(3, r.Point, r.D1U, r.D1V, r.D2U, r.D2V, r.D2UV, r.D3U, r.D3V, r.D3UUV, r.D3UVV);
            }
            default:
                throw new KernelArgumentOutOfRangeException(nameof(order), order, "The order must be 0 to 3.");
        }
    }

    /// <summary>
    /// The face's outward normal at (<paramref name="u"/>, <paramref name="v"/>): the surface's, reversed if the face is.
    /// </summary>
    /// <exception cref="ArgumentException">The normal is undefined there (the surface is singular: a cone's apex, a
    /// sphere's pole).</exception>
    public Direction3D Normal(double u, double v)
    {
        Surface.ResD1 r = _surface.EvalD1(u, v);
        Vector3D normal = r.D1U.Cross(r.D1V);
        if (normal.Magnitude <= Tolerances.Linear * Tolerances.Linear)
        {
            throw new KernelArgumentException($"The normal is undefined at ({u}, {v}): the surface is singular there.");
        }

        var direction = new Direction3D(normal);
        return Face.Orientation == Orientation.Reversed ? direction.Reversed() : direction;
    }

    /// <summary>The plane the face lies on, if it is one.</summary>
    public bool TryGetPlane(out Plane3D plane)
    {
        bool found = Kind == SurfaceKind.Plane;
        plane = found ? _surface.Plane() : default;
        return found;
    }

    /// <summary>The cylinder the face lies on, if it is one.</summary>
    public bool TryGetCylinder(out Cylinder3D cylinder)
    {
        bool found = Kind == SurfaceKind.Cylinder;
        cylinder = found ? _surface.Cylinder() : default;
        return found;
    }

    /// <summary>The cone the face lies on, if it is one.</summary>
    public bool TryGetCone(out Cone3D cone)
    {
        bool found = Kind == SurfaceKind.Cone;
        cone = found ? _surface.Cone() : default;
        return found;
    }

    /// <summary>The sphere the face lies on, if it is one.</summary>
    public bool TryGetSphere(out Sphere3D sphere)
    {
        bool found = Kind == SurfaceKind.Sphere;
        sphere = found ? _surface.Sphere() : default;
        return found;
    }

    /// <summary>The torus the face lies on, if it is one.</summary>
    public bool TryGetTorus(out Torus3D torus)
    {
        bool found = Kind == SurfaceKind.Torus;
        torus = found ? _surface.Torus() : default;
        return found;
    }

    /// <summary>The partial derivative <paramref name="uOrder"/> times in u and <paramref name="vOrder"/> times in v (at least one
    /// in all) at (<paramref name="u"/>, <paramref name="v"/>), ignoring the face's orientation.</summary>
    /// <exception cref="ArgumentOutOfRangeException">An order is negative, or both are zero.</exception>
    public Vector3D Derivative(double u, double v, int uOrder, int vOrder)
    {
        KernelArgumentOutOfRangeException.ThrowIfNegative(uOrder);
        KernelArgumentOutOfRangeException.ThrowIfNegative(vOrder);
        if (uOrder + vOrder == 0)
        {
            throw new KernelArgumentOutOfRangeException(nameof(uOrder), "The orders can't both be zero.");
        }

        return _surface.EvalDN(u, v, uOrder, vOrder);
    }

    /// <summary>
    /// The surface's curvature at (<paramref name="u"/>, <paramref name="v"/>), if it is defined there (OCCT's
    /// <c>BRepLProp_SLProps</c>, to second order): false at a singular point, where the normal is undefined, within
    /// <paramref name="tolerance"/>.
    /// </summary>
    public bool TryGetCurvature(double u, double v, double tolerance, out SurfaceCurvature curvature)
    {
        var props = new Engine.Topology.Properties.SLProps(_surface, u, v, 2, tolerance);
        if (!props.IsCurvatureDefined())
        {
            curvature = default;
            return false;
        }

        curvature = new SurfaceCurvature(props.MinCurvature(), props.MaxCurvature(), props.Normal());
        return true;
    }
}
