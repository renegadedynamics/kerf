// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Approximation;

/// <summary>
/// Kerf (decision 97001): how far a curve on a surface runs from a 3D curve at the same parameter, the distance
/// |C(t) - S(c(t))| that an edge's tolerance states, measured over the whole range: sampled on every knot span of the 3D
/// curve and of the curve on the surface (several points a span, the knots themselves included), at every point where
/// the curve on the surface crosses one of the surface's knot lines between two samples, and with every local peak
/// refined by golden section. Sampled, so the largest found, not a proved bound; but kinks of either curve's parameter
/// (at their knots) and of the surface (at its knot lines) are sampled where they are, which even sampling misses.
/// </summary>
internal static class SameParameterDeviation
{
    // Intervals a knot span is sampled at: a span is a polynomial (or rational) piece of each curve, smooth inside, so a
    // few points and the refinement of each peak find its largest. More where there are few spans, so a single conic or
    // line is still sampled at 32 points.
    private const int MinSamplesPerSpan = 4;
    private const int SamplesOverall = 32;

    // Review 1 of lane SPM: a span of a degree-11 fit has up to ten humps, which 4 samples a span step over (a plane 1e5
    // from the origin, a rational degree-1 3D curve: 7.71e-5 off where 6.75e-5 was found). So a span gets two samples a
    // degree of the distance's pieces, the 3D curve's degree plus the curve on the surface's times the surface's, at most
    // MaxSamplesPerSpan
    private const int MaxSamplesPerSpan = 64;

    // Golden-section steps refining a peak: the bracket shrinks by 0.618 each, to 2e-7 of two sample steps after 32
    private const int RefineSteps = 32;

    // Peaks lower than this aren't refined: a stated tolerance is never below Precision.Confusion (1e-7), and a smooth
    // peak grows by refinement by the second-order term of its sample step only (a kink is at a knot, a sample)
    private const double NegligiblePeak = 1.0e-9;

    /// <summary>
    /// The largest distance found between <paramref name="curve"/> at t and <paramref name="surface"/> at
    /// <paramref name="onSurface"/>(t), for t in [<paramref name="first"/>, <paramref name="last"/>] (the curve on the
    /// surface read at t clamped to its own range); +∞ where a point can't be evaluated or is infinite.
    /// </summary>
    public static double Of(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface,
                            double first, double last)
        => Of(curve, onSurface, surface, first, last, out _);

    /// <summary>As <see cref="Of(CurveAdaptorBase, Curve2DAdaptorBase, SurfaceAdaptorBase, double, double)"/>, with the
    /// parameter where the largest distance was found.</summary>
    public static double Of(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface,
                            double first, double last, out double at)
    {
        at = first;
        if (!(last > first))
        {
            return Distance(curve, onSurface, surface, first);
        }
        try
        {
            return Measure(curve, onSurface, surface, first, last, out at);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return global::Kerf.Engine.Foundation.Precision.Infinite();
        }
    }

    private static double Measure(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface,
                                  double first, double last, out double at)
    {
        var breaks = new List<double> { first, last };
        AddBreaks(breaks, curve, first, last);
        AddBreaks(breaks, onSurface, first, last);
        breaks.Sort();
        int distinct = 1;
        for (int i = 1; i < breaks.Count; i++)
        {
            if (breaks[i] > breaks[distinct - 1])
            {
                breaks[distinct++] = breaks[i];
            }
        }
        breaks.RemoveRange(distinct, breaks.Count - distinct);
        int spans = breaks.Count - 1;
        int degree = Degree(curve) + Degree(onSurface) * Math.Max(Degree(surface, true), Degree(surface, false));
        int perSpan = Math.Max(Math.Min(MaxSamplesPerSpan, 2 * degree + 2), Math.Max(MinSamplesPerSpan, (SamplesOverall + spans - 1) / spans));
        KnotLines uKnots = SurfaceBreaks(surface, true, Continuity.CN);
        KnotLines vKnots = SurfaceBreaks(surface, false, Continuity.CN);
        // Kerf (decision 99801): where the distance may have a kink (a knot where either curve, or a knot line where the
        // surface, isn't C1), a top just before or after it lies between a sample and the kink, where the kink's own sample
        // can hide it from the refinement (the distance falling into the kink and rising out of it: neither sample a
        // peak). Such a kink is sampled a hair's width either side as well, so the top before it, or after it, is a peak
        // of the samples, refined between its neighbours, the kink one of them
        var kinks = new HashSet<double>();
        AddKinks(kinks, curve, first, last);
        AddKinks(kinks, onSurface, first, last);
        KnotLines uKinks = SurfaceBreaks(surface, true, Continuity.C1);
        KnotLines vKinks = SurfaceBreaks(surface, false, Continuity.C1);
        double lowU = Math.Min(onSurface.FirstParameter(), onSurface.LastParameter());
        double highU = Math.Max(onSurface.FirstParameter(), onSurface.LastParameter());

        // The samples in order: parameter, distance, and (for the knot lines) the surface's span at the point
        var ts = new List<double>(spans * perSpan + 1);
        var ds = new List<double>(spans * perSpan + 1);
        // For each sample, the hair (KinkSide of a sample step) of the span it lies in
        var hairs = new List<double>(spans * perSpan + 1);
        double best = 0.0;
        at = first;
        (int U, int V) previousCell = default;
        void Sample(double t, bool fromEnd, bool toEnd)
        {
            Point2D uv = onSurface.Value(Math.Clamp(t, lowU, highU));
            (int U, int V) cell = (uKnots.Cell(uv.X), vKnots.Cell(uv.Y));
            if (ts.Count > 0 && cell != previousCell)
            {
                // Crossed a knot line of the surface since the last sample: a kink of the distance may lie on it
                AddCrossings(curve, onSurface, surface, uKnots, vKnots, uKinks, vKinks, ts[^1], previousCell, t, cell, fromEnd, toEnd, lowU, highU, ts, ds);
            }
            ts.Add(t);
            ds.Add(DistanceAt(curve, surface, t, uv));
            previousCell = cell;
        }
        for (int span = 0; span < spans; span++)
        {
            if (spans > 64 && (span & 63) == 0)
            {
                Cancellation.ThrowIfRequested();
            }
            double a = breaks[span], b = breaks[span + 1];
            double hair = KinkSide * (b - a) / perSpan;
            for (int k = span == 0 ? 0 : 1; k <= perSpan; k++)
            {
                double t = k == perSpan ? b : a + (b - a) * k / perSpan;
                if (k == 1 && span > 0 && kinks.Contains(a) && a + hair > a && a + hair < t)
                {
                    Sample(a + hair, true, false);
                }
                if (k == perSpan && span + 1 < spans && kinks.Contains(b) && b - hair < b && b - hair > ts[^1])
                {
                    Sample(b - hair, k == 1, true);
                }
                Sample(t, k == 1, k == perSpan);
            }
            while (hairs.Count < ts.Count)
            {
                hairs.Add(hair);
            }
        }
        for (int i = 0; i < ds.Count; i++)
        {
            if (!double.IsFinite(ds[i]))
            {
                at = ts[i];
                return global::Kerf.Engine.Foundation.Precision.Infinite();
            }
            if (ds[i] > best)
            {
                best = ds[i];
                at = ts[i];
            }
        }
        // Every local peak refined between its neighbours
        for (int i = 0; i < ds.Count; i++)
        {
            if (ds[i] <= NegligiblePeak || (i > 0 && ds[i - 1] > ds[i]) || (i + 1 < ds.Count && ds[i + 1] > ds[i]))
            {
                continue;
            }
            int before = Neighbor(ts, i, -1), after = Neighbor(ts, i, +1);
            double value = RefinePeak(curve, onSurface, surface, ts[before], ts[after], lowU, highU, out double where);
            // Kerf (decision 99801): where a neighbor a hair away reads the same but for rounding, which of the two is the
            // higher is chance, and the top may lie past it: refined to the first sample that says more as well
            Point3D here = curve.Value(ts[i]);
            double noise = RoundingSteps * (Math.Abs(here.X) + Math.Abs(here.Y) + Math.Abs(here.Z) + ds[i]);
            int wideBefore = Telling(ts, ds, i, before, -1, 1.01 * hairs[i], noise), wideAfter = Telling(ts, ds, i, after, +1, 1.01 * hairs[i], noise);
            if (wideBefore != before || wideAfter != after)
            {
                double wider = RefinePeak(curve, onSurface, surface, ts[wideBefore], ts[wideAfter], lowU, highU, out double widerWhere);
                if (!(wider <= value))
                {
                    value = wider;
                    where = widerWhere;
                }
            }
            if (!double.IsFinite(value))
            {
                at = where;
                return global::Kerf.Engine.Foundation.Precision.Infinite();
            }
            if (value > best)
            {
                best = value;
                at = where;
            }
        }
        return best;
    }

    // Kerf (decision 99801): the sample a peak at i is refined towards on one side: the next one, past any twin of i, a
    // sample within a few rounding steps of it (a knot line's crossing is placed as a pair of samples bisected to
    // 1e-15 of t, either side of the line). A peak whose neighbor is its twin was refined only between the two, a bracket
    // of no width on that side, and a smooth top just past the twin was missed (bug33261: a top 0.0018 before a crossing,
    // 4.693976e-6, stated at the crossing's 4.693767e-6). The interval skipped is narrower than the refinement's own last
    // bracket, so nothing the refinement would find is lost by it
    private static int Neighbor(List<double> ts, int i, int side)
    {
        double twin = TwinGap * Math.Max(Math.Abs(ts[i]), 1.0);
        int j = i;
        do
        {
            int next = j + side;
            if (next < 0 || next >= ts.Count)
            {
                break;
            }
            j = next;
        }
        while (Math.Abs(ts[j] - ts[i]) <= twin);
        return j;
    }

    // From the neighbor of a peak at i on one side, the first sample there that lies further than a hair from it or whose
    // distance differs from it by more than rounding
    private static int Telling(List<double> ts, List<double> ds, int i, int neighbor, int side, double hair, double noise)
    {
        int j = neighbor;
        while (j + side >= 0 && j + side < ts.Count && Math.Abs(ts[j] - ts[i]) <= hair && Math.Abs(ds[j] - ds[i]) <= noise)
        {
            j += side;
        }
        return j;
    }

    // The rounding of a distance between two points, relative to their coordinates' size: 16 rounding steps
    private const double RoundingSteps = 16 * 2.220446049250313e-16;

    // How far either side of a kink it is sampled as well: a thousandth of the sample step there
    private const double KinkSide = 1.0e-3;

    // How close, relative to the parameter (and absolute below 1), a sample is a twin of another: four times the crossing's
    // bisection limit (1e-15)
    private const double TwinGap = 4.0e-15;

    private static double Distance(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface, double t)
    {
        double lowU = Math.Min(onSurface.FirstParameter(), onSurface.LastParameter());
        double highU = Math.Max(onSurface.FirstParameter(), onSurface.LastParameter());
        return DistanceAt(curve, surface, t, onSurface.Value(Math.Clamp(t, lowU, highU)));
    }

    private static double DistanceAt(CurveAdaptorBase curve, SurfaceAdaptorBase surface, double t, Point2D uv)
    {
        Point3D p = curve.Value(t);
        Point3D q = surface.Value(uv.X, uv.Y);
        double d = p.DistanceTo(q);
        return double.IsFinite(d) && !global::Kerf.Engine.Foundation.Precision.IsInfinite(q.X) && !global::Kerf.Engine.Foundation.Precision.IsInfinite(q.Y) && !global::Kerf.Engine.Foundation.Precision.IsInfinite(q.Z)
            ? d : double.PositiveInfinity;
    }

    // The largest distance found by golden section on [low, high], and where
    private static double RefinePeak(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface,
                                     double low, double high, double lowU, double highU, out double where)
    {
        const double ratio = 0.6180339887498949;
        double F(double t) => DistanceAt(curve, surface, t, onSurface.Value(Math.Clamp(t, lowU, highU)));
        double left = high - ratio * (high - low), right = low + ratio * (high - low);
        double leftValue = F(left), rightValue = F(right);
        double best = Math.Max(leftValue, rightValue);
        where = leftValue >= rightValue ? left : right;
        for (int step = 0; step < RefineSteps && right > left; step++)
        {
            if (leftValue > rightValue)
            {
                high = right;
                right = left;
                rightValue = leftValue;
                left = high - ratio * (high - low);
                leftValue = F(left);
                if (!(leftValue <= best))
                {
                    best = leftValue;
                    where = left;
                }
            }
            else
            {
                low = left;
                left = right;
                leftValue = rightValue;
                right = low + ratio * (high - low);
                rightValue = F(right);
                if (!(rightValue <= best))
                {
                    best = rightValue;
                    where = right;
                }
            }
        }
        return best;
    }

    // Where a step between two samples is cut into pieces by the surface's knot lines, how far along each piece it is
    // sampled: its eighths, and a thousandth from either end (the ends themselves are the crossings' own samples)
    private static ReadOnlySpan<double> PieceSamples => [KinkSide, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0 - KinkSide];

    // The points between two samples where the curve on the surface crosses the surface's knot lines (the first crossing
    // found by bisection, then the next from there; a curve that crosses a line and back between two samples is missed),
    // each a pair of samples either side of its line. Kerf (decision 99801): every crossing of the step is found before
    // any is sampled, and the pieces between them are sampled each on its own, by its own width, a kink (a line where the
    // surface isn't C1) or not. Samples placed by the step's width lost whole pieces: the hair after one line passed the
    // next line, whose own pair was dropped with the top on it (a tooth between lines closer than a thousandth of the
    // step), and a piece between two lines was sampled only at the hairs beside them. A line met at a sample itself cuts
    // the step in no pieces: the step is then sampled so only beside a kink, or where it is a span of the surface from end
    // to end (from a line, or a knot or an end of the curves, fromEnd, to another, toEnd)
    private static void AddCrossings(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface,
                                     in KnotLines uKnots, in KnotLines vKnots, in KnotLines uKinks, in KnotLines vKinks, double from,
                                     (int U, int V) fromCell, double to, (int U, int V) toCell, bool fromEnd, bool toEnd,
                                     double lowU, double highU, List<double> ts, List<double> ds)
    {
        var crossings = new List<(double Low, double High)>();
        bool kink = false;
        double start = from;
        // A pass moves at least one cell on (a line met exactly is a cell of its own, so a line may take two)
        int passes = Math.Max(uKnots.Count + vKnots.Count, Math.Abs(toCell.U - fromCell.U) + Math.Abs(toCell.V - fromCell.V)) + 2;
        while (fromCell != toCell && passes-- > 0)
        {
            if ((crossings.Count & 63) == 63)
            {
                Cancellation.ThrowIfRequested();
            }
            double low = from, high = to;
            for (int i = 0; i < 60 && high - low > 1.0e-15 * Math.Max(Math.Abs(high), 1.0); i++)
            {
                double middle = 0.5 * (low + high);
                if (middle <= low || middle >= high)
                {
                    break;
                }
                if (CellAt(onSurface, uKnots, vKnots, middle, lowU, highU) == fromCell)
                {
                    low = middle;
                }
                else
                {
                    high = middle;
                }
            }
            crossings.Add((low, high));
            kink |= CellAt(onSurface, uKinks, vKinks, low, lowU, highU) != CellAt(onSurface, uKinks, vKinks, high, lowU, highU);
            from = high;
            fromCell = CellAt(onSurface, uKnots, vKnots, high, lowU, highU);
        }
        // How many pieces there are: a line met at a sample itself, or met exactly (and so crossed twice), cuts off none
        double twin = TwinGap * Math.Max(Math.Abs(to), 1.0);
        int wide = to - crossings[^1].High > twin ? 1 : 0;
        for (int i = 0; i < crossings.Count; i++)
        {
            wide += crossings[i].Low - (i > 0 ? crossings[i - 1].High : start) > twin ? 1 : 0;
        }
        bool every = kink || wide > 1;
        void Add(double t)
        {
            if (t > ts[^1] && t < to)
            {
                ts.Add(t);
                ds.Add(DistanceAt(curve, surface, t, onSurface.Value(Math.Clamp(t, lowU, highU))));
            }
        }
        for (int i = 0; i <= crossings.Count; i++)
        {
            double end = i < crossings.Count ? crossings[i].Low : to;
            bool whole = (i > 0 || fromEnd) && (i < crossings.Count || toEnd);
            if ((every || whole) && end - start > twin)
            {
                foreach (double along in PieceSamples)
                {
                    Add(start + along * (end - start));
                }
            }
            if (i < crossings.Count)
            {
                Add(crossings[i].Low);
                Add(crossings[i].High);
                start = crossings[i].High;
            }
        }
    }

    private static (int U, int V) CellAt(Curve2DAdaptorBase onSurface, in KnotLines u, in KnotLines v, double t, double lowU, double highU)
    {
        Point2D uv = onSurface.Value(Math.Clamp(t, lowU, highU));
        return (u.Cell(uv.X), v.Cell(uv.Y));
    }

    // The degree of a curve's pieces: a B-spline's or Bézier's own, a line 1, a conic 2 (a rational quadratic), else 3
    private static int Degree(CurveAdaptorBase curve)
    {
        try
        {
            return curve.GetType() switch
            {
                CurveKind.Line => 1,
                CurveKind.BezierCurve or CurveKind.BSplineCurve => curve.Degree(),
                CurveKind.Circle or CurveKind.Ellipse or CurveKind.Hyperbola or CurveKind.Parabola => 2,
                _ => 3,
            };
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return 3;
        }
    }

    private static int Degree(Curve2DAdaptorBase curve)
    {
        try
        {
            return curve.GetType() switch
            {
                CurveKind.Line => 1,
                CurveKind.BezierCurve or CurveKind.BSplineCurve => curve.Degree(),
                CurveKind.Circle or CurveKind.Ellipse or CurveKind.Hyperbola or CurveKind.Parabola => 2,
                _ => 3,
            };
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return 3;
        }
    }

    // A surface's degree along one direction: a B-spline's or Bézier's own, a plane 1, else 2 (elementary surfaces are
    // rational quadratics in their parameters' trigonometric functions)
    private static int Degree(SurfaceAdaptorBase surface, bool alongU)
    {
        try
        {
            return surface.GetType() switch
            {
                SurfaceKind.Plane => 1,
                SurfaceKind.BezierSurface or SurfaceKind.BSplineSurface => alongU ? surface.UDegree() : surface.VDegree(),
                _ => 2,
            };
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return 2;
        }
    }

    // The surface's knot lines in one direction, sorted. Kerf (decision 99801): on a periodic surface they recur every
    // period, the first of them its seam, so a curve on the surface running past the seam crosses the lines beyond it too
    private readonly struct KnotLines(double[] lines, double origin, double period)
    {
        public int Count => lines.Length;

        // Which span of the lines a value lies in (0 below the first, a line itself a span of its own), counted on
        // through the periods
        public int Cell(double value)
        {
            if (lines.Length == 0)
            {
                return 0;
            }
            int turns = 0;
            if (period > 0 && !(value >= origin && value < origin + period))
            {
                double whole = Math.Floor((value - origin) / period);
                if (!(Math.Abs(whole) < 1.0e6))
                {
                    return 0;
                }
                turns = (int)whole;
                value -= whole * period;
            }
            int index = Array.BinarySearch(lines, value);
            return 2 * lines.Length * turns + (index >= 0 ? 2 * index + 1 : 2 * ~index);
        }
    }

    // Kerf (decision 99801): the knots inside (first, last) where the curve isn't C1, the places the distance may kink
    private static void AddKinks(HashSet<double> kinks, CurveAdaptorBase curve, double first, double last)
    {
        var found = new List<double>();
        try
        {
            AddIntervals(found, curve.NbIntervals(Continuity.C1), a => curve.Intervals(a, Continuity.C1), first, last);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return;
        }
        kinks.UnionWith(found);
    }

    private static void AddKinks(HashSet<double> kinks, Curve2DAdaptorBase curve, double first, double last)
    {
        var found = new List<double>();
        try
        {
            AddIntervals(found, curve.NbIntervals(Continuity.C1), a => curve.Intervals(a, Continuity.C1), first, last);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return;
        }
        kinks.UnionWith(found);
    }

    private static void AddIntervals(List<double> found, int count, Action<NCollection_Array1<double>> intervals, double first, double last)
    {
        if (count <= 1)
        {
            return;
        }
        var bounds = new NCollection_Array1<double>(1, count + 1);
        intervals(bounds);
        for (int i = 2; i <= count; i++)
        {
            if (bounds[i] > first && bounds[i] < last)
            {
                found.Add(bounds[i]);
            }
        }
    }

    // The 3D curve's knots inside (first, last): every knot of a B-spline (the intervals of continuity CN), or the breaks
    // of a curve built on one
    private static void AddBreaks(List<double> breaks, CurveAdaptorBase curve, double first, double last)
    {
        int count;
        try
        {
            count = curve.NbIntervals(Continuity.CN);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return;
        }
        if (count <= 1)
        {
            return;
        }
        var intervals = new NCollection_Array1<double>(1, count + 1);
        curve.Intervals(intervals, Continuity.CN);
        for (int i = 1; i <= count + 1; i++)
        {
            double t = intervals[i];
            if (t > first && t < last)
            {
                breaks.Add(t);
            }
        }
    }

    private static void AddBreaks(List<double> breaks, Curve2DAdaptorBase curve, double first, double last)
    {
        int count;
        try
        {
            count = curve.NbIntervals(Continuity.CN);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return;
        }
        if (count <= 1)
        {
            return;
        }
        var intervals = new NCollection_Array1<double>(1, count + 1);
        curve.Intervals(intervals, Continuity.CN);
        for (int i = 1; i <= count + 1; i++)
        {
            double t = intervals[i];
            if (t > first && t < last)
            {
                breaks.Add(t);
            }
        }
    }

    // The surface's interior knot lines in one direction (where it is less smooth than the continuity given), and the seam
    // of a periodic one, taken as such a line whatever its smoothness (the intervals say nothing of it); none where it
    // has none, or can't say
    private static KnotLines SurfaceBreaks(SurfaceAdaptorBase surface, bool alongU, Continuity continuity)
    {
        try
        {
            double first = alongU ? surface.FirstUParameter() : surface.FirstVParameter();
            double period = Period(surface, alongU);
            int count = alongU ? surface.NbUIntervals(continuity) : surface.NbVIntervals(continuity);
            var lines = new List<double>(count);
            if (period > 0)
            {
                lines.Add(first);
            }
            if (count > 1)
            {
                var intervals = new NCollection_Array1<double>(1, count + 1);
                if (alongU)
                {
                    surface.UIntervals(intervals, continuity);
                }
                else
                {
                    surface.VIntervals(intervals, continuity);
                }
                for (int i = 2; i <= count; i++)
                {
                    lines.Add(intervals[i]);
                }
                lines.Sort();
            }
            return new KnotLines([.. lines], first, period);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return new KnotLines([], 0.0, 0.0);
        }
    }

    // The period of a surface whose seam may be a knot line: 0 where it isn't periodic in the direction, where the seam is
    // smooth by its kind (the elementary surfaces, a revolution about its axis), or where the adaptor holds only a part of
    // the period
    private static double Period(SurfaceAdaptorBase surface, bool alongU)
    {
        try
        {
            SurfaceKind kind = surface.GetType();
            if (kind is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus or SurfaceKind.BezierSurface
                || (alongU && kind == SurfaceKind.SurfaceOfRevolution) || !(alongU ? surface.IsUPeriodic : surface.IsVPeriodic))
            {
                return 0.0;
            }
            double period = alongU ? surface.UPeriod() : surface.VPeriod();
            double held = alongU ? surface.LastUParameter() - surface.FirstUParameter() : surface.LastVParameter() - surface.FirstVParameter();
            return Math.Abs(held - period) <= global::Kerf.Engine.Foundation.Precision.PConfusion() ? period : 0.0;
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return 0.0;
        }
    }
}
