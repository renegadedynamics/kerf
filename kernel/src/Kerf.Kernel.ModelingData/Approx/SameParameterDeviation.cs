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
        double[]? uKnots = SurfaceBreaks(surface, true, Continuity.CN);
        double[]? vKnots = SurfaceBreaks(surface, false, Continuity.CN);
        // Kerf (decision 99801): where the distance may have a kink (a knot where either curve, or a knot line where the
        // surface, isn't C1), a top just before or after it lies between a sample and the kink, where the kink's own sample
        // can hide it from the refinement (the distance falling into the kink and rising out of it: neither sample a
        // peak). Such a kink is sampled a hair's width either side as well, so the top before it, or after it, is a peak
        // of the samples, refined between its neighbours, the kink one of them
        var kinks = new HashSet<double>();
        AddKinks(kinks, curve, first, last);
        AddKinks(kinks, onSurface, first, last);
        double[]? uKinks = SurfaceBreaks(surface, true, Continuity.C1);
        double[]? vKinks = SurfaceBreaks(surface, false, Continuity.C1);
        double lowU = Math.Min(onSurface.FirstParameter(), onSurface.LastParameter());
        double highU = Math.Max(onSurface.FirstParameter(), onSurface.LastParameter());

        // The samples in order: parameter, distance, and (for the knot lines) the surface's span at the point
        var ts = new List<double>(spans * perSpan + 1);
        var ds = new List<double>(spans * perSpan + 1);
        double best = 0.0;
        at = first;
        (int U, int V) previousCell = default;
        void Sample(double t)
        {
            Point2D uv = onSurface.Value(Math.Clamp(t, lowU, highU));
            (int U, int V) cell = (Cell(uKnots, uv.X), Cell(vKnots, uv.Y));
            if (ts.Count > 0 && cell != previousCell)
            {
                // Crossed a knot line of the surface since the last sample: a kink of the distance may lie on it
                AddCrossings(curve, onSurface, surface, uKnots, vKnots, uKinks, vKinks, ts[^1], previousCell, t, lowU, highU, ts, ds);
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
                    Sample(a + hair);
                }
                if (k == perSpan && span + 1 < spans && kinks.Contains(b) && b - hair < b && b - hair > ts[^1])
                {
                    Sample(b - hair);
                }
                Sample(t);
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
            double low = ts[Neighbor(ts, i, -1)], high = ts[Neighbor(ts, i, +1)];
            double value = RefinePeak(curve, onSurface, surface, low, high, lowU, highU, out double where);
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

    // The points between two samples where the curve on the surface crosses the surface's knot lines (the first crossing
    // found by bisection, then the next from there; a curve that crosses a line and back between two samples is missed)
    private static void AddCrossings(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface,
                                     double[]? uKnots, double[]? vKnots, double[]? uKinks, double[]? vKinks, double from,
                                     (int U, int V) fromCell, double to, double lowU, double highU, List<double> ts, List<double> ds)
    {
        double hair = KinkSide * (to - from);
        double DistanceHere(double t) => DistanceAt(curve, surface, t, onSurface.Value(Math.Clamp(t, lowU, highU)));
        (int, int) KinkCellAt(double t)
        {
            Point2D uv = onSurface.Value(Math.Clamp(t, lowU, highU));
            return (Cell(uKinks, uv.X), Cell(vKinks, uv.Y));
        }
        (int, int) CellAt(double t)
        {
            Point2D uv = onSurface.Value(Math.Clamp(t, lowU, highU));
            return (Cell(uKnots, uv.X), Cell(vKnots, uv.Y));
        }
        (int, int) toCell = CellAt(to);
        // Each pass crosses at least one line: no more passes than there are lines
        int passes = (uKnots?.Length ?? 0) + (vKnots?.Length ?? 0) + 2;
        while (fromCell != toCell && passes-- > 0)
        {
            double low = from, high = to;
            for (int i = 0; i < 60 && high - low > 1.0e-15 * Math.Max(Math.Abs(high), 1.0); i++)
            {
                double middle = 0.5 * (low + high);
                if (middle <= low || middle >= high)
                {
                    break;
                }
                if (CellAt(middle) == fromCell)
                {
                    low = middle;
                }
                else
                {
                    high = middle;
                }
            }
            // A line where the surface isn't C1 is a kink of the distance: sampled a hair's width either side too (99801)
            bool kink = (uKinks is not null || vKinks is not null) && KinkCellAt(low) != KinkCellAt(high);
            foreach (double t in kink ? (ReadOnlySpan<double>)[low - hair, low, high, high + hair] : [low, high])
            {
                if (t > ts[^1] && t < to)
                {
                    ts.Add(t);
                    ds.Add(DistanceHere(t));
                }
            }
            from = high;
            fromCell = CellAt(high);
        }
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

    // Which span of the sorted knot lines a value lies in (0 below the first)
    private static int Cell(double[]? knots, double value)
    {
        if (knots is null)
        {
            return 0;
        }
        int index = Array.BinarySearch(knots, value);
        return index >= 0 ? 2 * index + 1 : 2 * ~index;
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

    // The surface's interior knot lines in one direction (where it is less smooth than the continuity given), sorted, or
    // null where it has none
    private static double[]? SurfaceBreaks(SurfaceAdaptorBase surface, bool alongU, Continuity continuity)
    {
        try
        {
            int count = alongU ? surface.NbUIntervals(continuity) : surface.NbVIntervals(continuity);
            if (count <= 1)
            {
                return null;
            }
            var intervals = new NCollection_Array1<double>(1, count + 1);
            if (alongU)
            {
                surface.UIntervals(intervals, continuity);
            }
            else
            {
                surface.VIntervals(intervals, continuity);
            }
            var inside = new double[count - 1];
            for (int i = 2; i <= count; i++)
            {
                inside[i - 2] = intervals[i];
            }
            Array.Sort(inside);
            return inside;
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return null;
        }
    }
}
