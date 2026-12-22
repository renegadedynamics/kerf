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
/// Decision 99801: that measure is kept whole as a base pass, and a supplement adds to it (each piece between crossings
/// of the surface's knot lines sampled by its own width, the lines past a periodic surface's seam, a hair beside each
/// kink, each peak refined past samples that say nothing): the figure is the largest either finds, so never under the
/// base pass's. The supplement's work is bounded: past the bound the measure refuses (the infinite distance).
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
    /// surface read at t clamped to its own range); +∞ where a point can't be evaluated or is infinite, or where the curve
    /// on the surface crosses more knot lines of the surface than the measure samples (MaxSamples, MaxWork).
    /// </summary>
    public static double Of(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface,
                            double first, double last)
        => Of(curve, onSurface, surface, first, last, out _);

    /// <summary>The margin a measure is stated with where it is the figure (decision 98103: a measure isn't a bound).</summary>
    public const double Margin = 1.001;

    /// <summary>
    /// Kerf (lane KMU): the figure a sampled or optimized distance is stated by: <paramref name="figure"/> itself where the
    /// measure (<paramref name="measured"/>, this class's) finds no more; else the measure with <see cref="Margin"/>, as the
    /// samples or the search missed the peak. A measure that couldn't be made (<c>Precision.Infinite</c> or past it, as
    /// <see cref="Of(CurveAdaptorBase, Curve2DAdaptorBase, SurfaceAdaptorBase, double, double)"/> and
    /// <c>EdgeAnalysis.MeasuredSameParameterDeviation</c> say it, +∞ or NaN) leaves the figure.
    /// </summary>
    public static double Covering(double figure, double measured)
        => !NativeStatement.Value && IsMeasured(measured) && measured > figure ? Margin * measured : figure;

    // For tests only: the makers state OCCT's figures (Covering leaves every figure), for the native comparisons, as
    // NativeSameParameterStatement does for the healing; an AsyncLocal, so parallel tests don't affect each other
    private static readonly AsyncLocal<bool> NativeStatement = new();

    /// <summary>For tests only: a scope in which <see cref="Covering"/> leaves every figure as the maker states it (OCCT
    /// 8.0.1's statement), for the native comparisons; dispose it to restore the previous setting.</summary>
    internal static IDisposable NativeScope()
    {
        bool previous = NativeStatement.Value;
        NativeStatement.Value = true;
        return new Restore(previous);
    }

    private sealed class Restore(bool thePrevious) : IDisposable
    {
        private bool _isDisposed;

        public void Dispose()
        {
            if (!_isDisposed)
            {
                NativeStatement.Value = thePrevious;
                _isDisposed = true;
            }
        }
    }

    /// <summary>Whether <paramref name="measured"/> is a measure, not the mark of one that couldn't be made.</summary>
    public static bool IsMeasured(double measured) => measured < global::Kerf.Engine.Foundation.Precision.Infinite();

    /// <summary>As <see cref="Of(CurveAdaptorBase, Curve2DAdaptorBase, SurfaceAdaptorBase, double, double)"/>, with the
    /// parameter where the largest distance was found.</summary>
    public static double Of(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface,
                            double first, double last, out double at)
        => Of(curve, onSurface, surface, first, last, out at, out _);

    /// <summary>As <see cref="Of(CurveAdaptorBase, Curve2DAdaptorBase, SurfaceAdaptorBase, double, double, out double)"/>,
    /// with why a distance is infinite: <paramref name="pastBound"/> where the curve on the surface crosses more knot
    /// lines than are measured (the bound of work, decision 99801), false where a point couldn't be evaluated.</summary>
    public static double Of(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface,
                            double first, double last, out double at, out bool pastBound)
    {
        at = first;
        pastBound = false;
        if (!(last > first))
        {
            return Distance(curve, onSurface, surface, first);
        }
        try
        {
            return Measure(curve, onSurface, surface, first, last, out at, out pastBound);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return global::Kerf.Engine.Foundation.Precision.Infinite();
        }
    }

    private static double Measure(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface,
                                  double first, double last, out double at, out bool pastBound)
    {
        pastBound = false;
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
        KnotLines uLines = SurfaceBreaks(surface, true, Continuity.CN);
        KnotLines vLines = SurfaceBreaks(surface, false, Continuity.CN);
        var run = new Run(curve, onSurface, surface);

        // Kerf (decision 99801): the measure is in two parts, and its figure the largest value either meets. The base
        // pass, here, is the measure as it stood before the decision, kept sample for sample and bracket for bracket: the
        // grid (perSpan points on every knot span), the crossings of the surface's own knot lines found between two grid
        // samples (BaseCrossings), and every peak of that list refined between its two neighbors in it. What it finds is
        // never lost to anything added after it, so no later sample or bracket can make the measure read under it. It
        // only notes, besides, the crossings it found (for the supplement to use) and checks for a cancel
        double[]? uKnots = uLines.Inside, vKnots = vLines.Inside;
        var ts = new List<double>(spans * perSpan + 1);
        var ds = new List<double>(spans * perSpan + 1);
        var crossed = new List<Crossing>(0);
        List<int>? unfinished = null;
        double best = 0.0;
        at = first;
        (int U, int V) previousCell = default;
        int grid = 0;
        // Where the surface has a seam that counts, the cell of each grid sample among the lines that recur past it (for
        // the supplement; the base pass doesn't read them)
        List<(long U, long V)>? cells = uLines.Period == 0 && vLines.Period == 0 ? null : new List<(long U, long V)>(spans * perSpan + 1);
        for (int span = 0; span < spans; span++)
        {
            double a = breaks[span], b = breaks[span + 1];
            for (int k = span == 0 ? 0 : 1; k <= perSpan; k++)
            {
                run.Tick();
                double t = k == perSpan ? b : a + (b - a) * k / perSpan;
                Point2D uv = run.On(t);
                (int U, int V) cell = (Cell(uKnots, uv.X), Cell(vKnots, uv.Y));
                cells?.Add((uLines.Cell(uv.X), vLines.Cell(uv.Y)));
                if (ts.Count > 0 && cell != previousCell)
                {
                    // Crossed a knot line of the surface since the last sample: a kink of the distance may lie on it
                    if (!run.BaseCrossings(uKnots, vKnots, ts[^1], previousCell, t, cell, grid - 1, ts, ds, crossed))
                    {
                        (unfinished ??= []).Add(grid - 1);
                    }
                }
                double d = run.DistanceAt(t, uv);
                ts.Add(t);
                ds.Add(d);
                previousCell = cell;
                grid++;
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
        // Every local peak refined between its neighbours (and where each refinement ended, for the supplement)
        var ended = new List<(int Peak, double At)>();
        for (int i = 0; i < ds.Count; i++)
        {
            if (ds[i] <= NegligiblePeak || (i > 0 && ds[i - 1] > ds[i]) || (i + 1 < ds.Count && ds[i + 1] > ds[i]))
            {
                continue;
            }
            double low = ts[Math.Max(i - 1, 0)], high = ts[Math.Min(i + 1, ds.Count - 1)];
            double value = run.RefinePeak(low, high, out double where);
            ended.Add((i, where));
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

        // Kerf (decision 99801): the supplement, more parameters and never fewer. The range is cut into pieces at every knot
        // of either curve and at every crossing of a knot line of the surface (the lines of a periodic surface recurring
        // past its seam, which the base pass doesn't look for): on a piece the distance is one smooth function. A knot span
        // of the curves has perSpan points by its own width already. A piece with a crossing at an end is given the same:
        // where fewer of the grid's intervals lie in it than a knot span gets for its degree (perPiece), it is sampled at
        // that many intervals of its own width and a thousandth of its width from either end, however many sample steps it
        // spans (in one step, or over a few: a top in a span of the surface two steps wide lay between the samples of the
        // steps its lines cut). A kink (a knot where a curve, or a line where the surface, isn't C1) at an end of a wider
        // piece is sampled a thousandth of a sample step inside it: a top beside a kink, the distance falling into the
        // kink, is then a peak of the samples
        int perPiece = Math.Min(MaxSamplesPerSpan, 2 * degree + 2);
        var kinks = new HashSet<double>();
        AddKinks(kinks, curve, first, last);
        AddKinks(kinks, onSurface, first, last);
        List<double>? extra = null;
        if (cells is not null || crossed.Count > 0 || kinks.Count > 0)
        {
            // The work is bounded, and loudly (decision 99801): the pieces are counted before any is cut (from the cells
            // of the grid's samples, no bisection), and where sampling them all would take more than MaxSamples samples
            // nothing is thinned: the measure refuses, as where a point can't be evaluated
            double pieces = crossed.Count;
            for (int g = 0; cells is not null && g < cells.Count; g++)
            {
                run.Tick();
                if (cells[g].U == KnotLines.Nowhere || cells[g].V == KnotLines.Nowhere)
                {
                    at = first;
                    pastBound = true;
                    return global::Kerf.Engine.Foundation.Precision.Infinite();
                }
                if (g > 0 && !(Held(cells[g - 1]) && Held(cells[g])))
                {
                    pieces += 0.5 * (Math.Abs((double)cells[g].U - cells[g - 1].U) + Math.Abs((double)cells[g].V - cells[g - 1].V));
                }
            }
            if (!(pieces * (perPiece + 3) <= MaxSamples))
            {
                at = first;
                pastBound = true;
                return global::Kerf.Engine.Foundation.Precision.Infinite();
            }
            KnotLines uKinks = default, vKinks = default;
            bool kinkLines = false, kinkLinesKnown = false;
            List<double> added = extra = [];
            double lastExtra = first;
            var found = new List<(double Low, double High, bool Sampled)>();
            int next = 0, firstOfSpan = 0;
            bool Held((long U, long V) cell) => uLines.Holds(cell.U) && vLines.Holds(cell.V);
            // The base pass's crossings in a grid step, and any it had no passes left for
            void Take(int step, double a, double b, int firstOfSpan)
            {
                if (next >= crossed.Count || crossed[next].Step != step)
                {
                    return;
                }
                double resume = a;
                for (; next < crossed.Count && crossed[next].Step == step; next++)
                {
                    found.Add((crossed[next].Low, crossed[next].High, true));
                    resume = crossed[next].High;
                }
                if (unfinished is not null && unfinished.BinarySearch(step) >= 0)
                {
                    int k = step - firstOfSpan + 1;
                    double to = k == perSpan ? b : a + (b - a) * k / perSpan;
                    run.FindCrossings(uLines, vLines, resume, run.CellAt(uLines, vLines, resume), to, run.CellAt(uLines, vLines, to), found);
                }
            }
            for (int span = 0; span < spans; span++, firstOfSpan += perSpan)
            {
                double a = breaks[span], b = breaks[span + 1];
                double hair = KinkSide * (b - a) / perSpan;
                found.Clear();
                if (cells is not null)
                {
                    for (int k = 1; k <= perSpan; k++)
                    {
                        run.Tick();
                        int step = firstOfSpan + k - 1;
                        if (Held(cells[step]) && Held(cells[step + 1]))
                        {
                            // Short of the seam at both ends: the lines are the base pass's, and so its crossings
                            Take(step, a, b, firstOfSpan);
                            continue;
                        }
                        for (; next < crossed.Count && crossed[next].Step == step; next++)
                        {
                        }
                        if (cells[step] != cells[step + 1])
                        {
                            run.FindCrossings(uLines, vLines, a + (b - a) * (k - 1) / perSpan, cells[step], k == perSpan ? b : a + (b - a) * k / perSpan,
                                              cells[step + 1], found);
                        }
                    }
                }
                while (cells is null && next < crossed.Count && crossed[next].Step < firstOfSpan + perSpan)
                {
                    run.Tick();
                    Take(crossed[next].Step, a, b, firstOfSpan);
                }
                bool kinkAtStart = span > 0 && kinks.Contains(a), kinkAtLast = span + 1 < spans && kinks.Contains(b);
                void Extra(double t)
                {
                    if (t > lastExtra && t < last)
                    {
                        added.Add(t);
                        lastExtra = t;
                    }
                }
                if (found.Count == 0)
                {
                    if (kinkAtStart && a + hair > a && a + hair < a + (b - a) / perSpan)
                    {
                        Extra(a + hair);
                    }
                    if (kinkAtLast && b - hair < b && b - hair > a + (b - a) * (perSpan - 1) / perSpan)
                    {
                        Extra(b - hair);
                    }
                    continue;
                }
                if (!((added.Count + (double)(found.Count + 1) * (perPiece + 3)) <= MaxSamples))
                {
                    at = first;
                    pastBound = true;
                    return global::Kerf.Engine.Foundation.Precision.Infinite();
                }
                if (!kinkLinesKnown)
                {
                    uKinks = SurfaceBreaks(surface, true, Continuity.C1);
                    vKinks = SurfaceBreaks(surface, false, Continuity.C1);
                    kinkLines = uKinks.Count + vKinks.Count > 0;
                    kinkLinesKnown = true;
                }
                double start = a;
                // The first of the span's grid samples past the piece's start
                int inside = 1;
                for (int c = 0; c <= found.Count; c++)
                {
                    run.Tick();
                    double end = c < found.Count ? found[c].Low : b;
                    bool kinkAtEnd = c < found.Count
                        ? kinkLines && run.CellAt(uKinks, vKinks, found[c].Low) != run.CellAt(uKinks, vKinks, found[c].High)
                        : kinkAtLast;
                    double width = end - start;
                    if (width > TwinGap * Math.Max(Math.Abs(end), 1.0))
                    {
                        while (inside < perSpan && !(a + (b - a) * inside / perSpan > start))
                        {
                            inside++;
                        }
                        int past = inside;
                        while (past < perSpan && a + (b - a) * past / perSpan < end)
                        {
                            past++;
                        }
                        if (past - inside + 1 < perPiece)
                        {
                            Extra(start + KinkSide * width);
                            for (int j = 1; j < perPiece; j++)
                            {
                                Extra(start + width * j / perPiece);
                            }
                            Extra(start + (1.0 - KinkSide) * width);
                        }
                        else
                        {
                            if (kinkAtStart)
                            {
                                Extra(start + hair);
                            }
                            if (kinkAtEnd)
                            {
                                Extra(end - hair);
                            }
                        }
                        inside = past;
                    }
                    if (c < found.Count)
                    {
                        if (found[c].Sampled)
                        {
                            Extra(found[c].Low);
                            Extra(found[c].High);
                        }
                        start = found[c].High;
                        kinkAtStart = kinkAtEnd;
                    }
                }
            }
        }

        // The supplement's samples merged with the base's, a base sample never evaluated twice
        List<double> mt = ts, md = ds;
        int[]? origin = null;
        if (extra is { Count: > 0 })
        {
            mt = new List<double>(ts.Count + extra.Count);
            md = new List<double>(ts.Count + extra.Count);
            origin = new int[ts.Count + extra.Count];
            int i = 0, j = 0;
            while (i < ts.Count || j < extra.Count)
            {
                run.Tick();
                if (j >= extra.Count || (i < ts.Count && ts[i] <= extra[j]))
                {
                    if (j < extra.Count && extra[j] == ts[i])
                    {
                        j++;
                    }
                    origin[mt.Count] = i;
                    mt.Add(ts[i]);
                    md.Add(ds[i]);
                    i++;
                    continue;
                }
                if (++run.Work > MaxWork)
                {
                    at = first;
                    pastBound = true;
                    return global::Kerf.Engine.Foundation.Precision.Infinite();
                }
                double d = run.Distance(extra[j]);
                if (!double.IsFinite(d))
                {
                    at = extra[j];
                    return global::Kerf.Engine.Foundation.Precision.Infinite();
                }
                if (d > best)
                {
                    best = d;
                    at = extra[j];
                }
                origin[mt.Count] = -1;
                mt.Add(extra[j]);
                md.Add(d);
                j++;
            }
        }

        // Every peak of the merged samples refined in its own bracket: past any twin of it (the pair a crossing is sampled
        // as) and, where a neighbor a hair away reads the same but for rounding, which of the two is the higher being
        // chance, to the first sample that says more. Not refined again: a bracket that is the very one the base pass
        // refined, or one inside the base pass's in which that refinement itself ended (a kink's own peak between the two
        // samples a hair either side of it: the golden section that came down to the kink has searched there already)
        int spanAt = 0, endedAt = 0;
        for (int i = 0; i < md.Count; i++)
        {
            if (md[i] <= NegligiblePeak || (i > 0 && md[i - 1] > md[i]) || (i + 1 < md.Count && md[i + 1] > md[i]))
            {
                continue;
            }
            run.Tick();
            while (spanAt + 1 < spans && mt[i] > breaks[spanAt + 1])
            {
                spanAt++;
            }
            double hair = 1.01 * KinkSide * (breaks[spanAt + 1] - breaks[spanAt]) / perSpan;
            int before = Neighbor(mt, i, -1), after = Neighbor(mt, i, +1);
            if (Math.Abs(mt[before] - mt[i]) <= hair || Math.Abs(mt[after] - mt[i]) <= hair)
            {
                Point3D here = curve.Value(mt[i]);
                double noise = RoundingSteps * (Math.Abs(here.X) + Math.Abs(here.Y) + Math.Abs(here.Z) + md[i]);
                before = Telling(mt, md, i, before, -1, hair, noise, run);
                after = Telling(mt, md, i, after, +1, hair, noise, run);
            }
            int own = origin is null ? i : origin[i];
            while (endedAt < ended.Count && ended[endedAt].Peak < own)
            {
                endedAt++;
            }
            if (endedAt < ended.Count && ended[endedAt].Peak == own)
            {
                double low = ts[Math.Max(own - 1, 0)], high = ts[Math.Min(own + 1, ts.Count - 1)], where = ended[endedAt].At;
                if ((mt[before] == low && mt[after] == high) || (mt[before] >= low && mt[after] <= high && where > mt[before] && where < mt[after]))
                {
                    continue;
                }
            }
            run.Work += RefineSteps + 2;
            if (run.Work > MaxWork)
            {
                at = first;
                pastBound = true;
                return global::Kerf.Engine.Foundation.Precision.Infinite();
            }
            double value = run.RefinePeak(mt[before], mt[after], out double found);
            if (!double.IsFinite(value))
            {
                at = found;
                return global::Kerf.Engine.Foundation.Precision.Infinite();
            }
            if (value > best)
            {
                best = value;
                at = found;
            }
        }
        return best;
    }

    // The samples the supplement may add to one measure in the pieces between crossings (a piece takes up to
    // 2 x degree + 5, at most 67), and the evaluations it may spend in all (every sample of its own, those beside kinks
    // in spans with no crossing among them, at most two a knot span, and 34 for each peak it refines); the base pass is
    // not counted. About 110,000 crossings of knot lines by a line on a ruled surface, 35,000 by a cubic on a bicubic
    // one, 15,600 where the degree of the distance is 31 or more. A curve on a surface that would take more (one running
    // thousands of turns round a periodic surface of many spans) is not measured: the measure returns the infinite
    // distance, never a figure from thinner samples. The counts are of work, not of time: the same refusal on every
    // machine
    private const int MaxSamples = 1 << 20;
    private const long MaxWork = 1L << 24;

    // A crossing the base pass found: the grid step it lies in, and the pair of parameters either side of the line
    private readonly record struct Crossing(int Step, double Low, double High);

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
    private static int Telling(List<double> ts, List<double> ds, int i, int neighbor, int side, double hair, double noise, Run run)
    {
        int j = neighbor;
        while (j + side >= 0 && j + side < ts.Count && Math.Abs(ts[j] - ts[i]) <= hair && Math.Abs(ds[j] - ds[i]) <= noise)
        {
            run.Tick();
            j += side;
        }
        return j;
    }

    // The rounding of a distance between two points, relative to their coordinates' size: 16 rounding steps
    private const double RoundingSteps = 16 * 2.220446049250313e-16;

    // How far inside a piece from a kink at its end it is sampled as well: a thousandth of the sample step there, or of the
    // piece's own width where it is sampled by that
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

    // One measure's curves, its count of the supplement's work, and its checks for a cancel (one in every 256 turns of
    // any loop: a sample, a pass of a search, a step of a refinement)
    private sealed class Run(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface)
    {
        private readonly double _low = Math.Min(onSurface.FirstParameter(), onSurface.LastParameter());
        private readonly double _high = Math.Max(onSurface.FirstParameter(), onSurface.LastParameter());
        private int _ticks;

        public long Work;

        public void Tick()
        {
            if ((++_ticks & 255) == 0)
            {
                Cancellation.ThrowIfRequested();
            }
        }

        public Point2D On(double t) => onSurface.Value(Math.Clamp(t, _low, _high));

        public double DistanceAt(double t, Point2D uv) => SameParameterDeviation.DistanceAt(curve, surface, t, uv);

        public double Distance(double t) => SameParameterDeviation.DistanceAt(curve, surface, t, On(t));

        public (long U, long V) CellAt(in KnotLines u, in KnotLines v, double t)
        {
            Point2D uv = On(t);
            return (u.Cell(uv.X), v.Cell(uv.Y));
        }

        // The largest distance found by golden section on [low, high], and where
        public double RefinePeak(double low, double high, out double where)
        {
            const double ratio = 0.6180339887498949;
            double left = high - ratio * (high - low), right = low + ratio * (high - low);
            double leftValue = Distance(left), rightValue = Distance(right);
            double best = Math.Max(leftValue, rightValue);
            where = leftValue >= rightValue ? left : right;
            for (int step = 0; step < RefineSteps && right > left; step++)
            {
                Tick();
                if (leftValue > rightValue)
                {
                    high = right;
                    right = left;
                    rightValue = leftValue;
                    left = high - ratio * (high - low);
                    leftValue = Distance(left);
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
                    rightValue = Distance(right);
                    if (!(rightValue <= best))
                    {
                        best = rightValue;
                        where = right;
                    }
                }
            }
            return best;
        }

        // The base pass's: the points between two samples where the curve on the surface crosses the surface's knot lines
        // (the first crossing found by bisection, then the next from there; a curve that crosses a line and back between
        // two samples is missed), each sampled either side of its line, as the measure did before decision 99801; and
        // noted in found. False where the passes ran out before the last crossing
        public bool BaseCrossings(double[]? uKnots, double[]? vKnots, double from, (int U, int V) fromCell, double to, (int U, int V) toCell,
                                  int step, List<double> ts, List<double> ds, List<Crossing> found)
        {
            // Each pass crosses at least one line: no more passes than there are lines
            int passes = (uKnots?.Length ?? 0) + (vKnots?.Length ?? 0) + 2;
            while (fromCell != toCell && passes-- > 0)
            {
                Tick();
                double low = from, high = to;
                for (int i = 0; i < 60 && high - low > 1.0e-15 * Math.Max(Math.Abs(high), 1.0); i++)
                {
                    double middle = 0.5 * (low + high);
                    if (middle <= low || middle >= high)
                    {
                        break;
                    }
                    Point2D uv = On(middle);
                    if ((Cell(uKnots, uv.X), Cell(vKnots, uv.Y)) == fromCell)
                    {
                        low = middle;
                    }
                    else
                    {
                        high = middle;
                    }
                }
                foreach (double t in (ReadOnlySpan<double>)[low, high])
                {
                    if (t > ts[^1] && t < to)
                    {
                        ts.Add(t);
                        ds.Add(Distance(t));
                    }
                }
                found.Add(new Crossing(step, low, high));
                from = high;
                Point2D at = On(high);
                fromCell = (Cell(uKnots, at.X), Cell(vKnots, at.Y));
            }
            return fromCell == toCell;
        }

        // The supplement's: the crossings between two parameters of the lines given (a periodic surface's past its seam
        // among them), in order, each the pair of parameters either side of its line. A pass moves at least one cell on (a
        // line met exactly is a cell of its own, so a line may take two)
        public void FindCrossings(in KnotLines uLines, in KnotLines vLines, double from, (long U, long V) fromCell, double to, (long U, long V) toCell,
                                  List<(double Low, double High, bool Sampled)> found)
        {
            double moves = Math.Abs((double)toCell.U - fromCell.U) + Math.Abs((double)toCell.V - fromCell.V);
            if (moves == 1)
            {
                // One line, met exactly at one of the two parameters (a line itself is a cell of its own, an odd one): the
                // crossing is there, and that parameter its sample: no search, and no sample a rounding step beside it
                double gap = 1.0e-15 * Math.Max(Math.Abs(to), 1.0);
                bool atFrom = (((fromCell.U ^ toCell.U) != 0 ? fromCell.U : fromCell.V) & 1) == 1;
                if (atFrom && from + gap < to && CellAt(uLines, vLines, from + gap) == toCell)
                {
                    found.Add((from, from + gap, false));
                    return;
                }
                if (!atFrom && to - gap > from && CellAt(uLines, vLines, to - gap) == fromCell)
                {
                    found.Add((to - gap, to, false));
                    return;
                }
            }
            int passes = (int)Math.Min(MaxSamples, Math.Max(uLines.Count + vLines.Count, moves)) + 2;
            while (fromCell != toCell && passes-- > 0)
            {
                Tick();
                double low = from, high = to;
                for (int i = 0; i < 60 && high - low > 1.0e-15 * Math.Max(Math.Abs(high), 1.0); i++)
                {
                    double middle = 0.5 * (low + high);
                    if (middle <= low || middle >= high)
                    {
                        break;
                    }
                    if (CellAt(uLines, vLines, middle) == fromCell)
                    {
                        low = middle;
                    }
                    else
                    {
                        high = middle;
                    }
                }
                found.Add((low, high, true));
                from = high;
                fromCell = CellAt(uLines, vLines, high);
            }
        }
    }

    // Which span of the sorted knot lines a value lies in (0 below the first), as the base pass counts it
    private static int Cell(double[]? knots, double value)
    {
        if (knots is null)
        {
            return 0;
        }
        int index = Array.BinarySearch(knots, value);
        return index >= 0 ? 2 * index + 1 : 2 * ~index;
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
    // period, the first of them its seam, so a curve on the surface running past the seam crosses the lines beyond it too.
    // Inside is the lines strictly inside the surface's own range and no seam, as the base pass takes them (null for none)
    private readonly struct KnotLines(double[] lines, double[]? inside, double origin, double period)
    {
        // The cell of a value too many turns from the surface's range to number
        public const long Nowhere = long.MinValue;

        public int Count => lines?.Length ?? 0;

        public double Period => period;

        // Whether a cell lies strictly inside the surface's own range, short of its seam (any cell, without one): there the
        // lines are the ones inside, and a crossing of them the base pass's own. The seam is the first line, cell 1
        public bool Holds(long cell) => !(period > 0) || (cell >= 2 && cell <= 2L * lines.Length);

        public double[]? Inside => inside;

        // Which span of the lines a value lies in (0 below the first, a line itself a span of its own), counted on
        // through the periods in 64 bits (2 x lines x turns overflowed an int from a million turns of a thousand lines)
        public long Cell(double value)
        {
            if (lines is null || lines.Length == 0)
            {
                return 0;
            }
            long turns = 0;
            if (period > 0 && !(value >= origin && value < origin + period))
            {
                double whole = Math.Floor((value - origin) / period);
                if (!(Math.Abs(whole) < 1.152921504606847e18 / lines.Length))
                {
                    return Nowhere;
                }
                turns = (long)whole;
                value -= whole * period;
            }
            int index = Array.BinarySearch(lines, value);
            return 2L * lines.Length * turns + (index >= 0 ? 2 * index + 1 : 2 * ~index);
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
    // has none, or can't say. The lines inside are read as the measure read them before decision 99801, on their own
    private static KnotLines SurfaceBreaks(SurfaceAdaptorBase surface, bool alongU, Continuity continuity)
    {
        double[]? inside = null;
        try
        {
            int count = alongU ? surface.NbUIntervals(continuity) : surface.NbVIntervals(continuity);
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
                double[] read = new double[count - 1];
                for (int i = 2; i <= count; i++)
                {
                    read[i - 2] = intervals[i];
                }
                Array.Sort(read);
                inside = read;
            }
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            inside = null;
        }
        try
        {
            double period = Period(surface, alongU);
            if (period > 0)
            {
                double first = alongU ? surface.FirstUParameter() : surface.FirstVParameter();
                double[] lines = [first, .. inside ?? []];
                Array.Sort(lines);
                return new KnotLines(lines, inside, first, period);
            }
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
        }
        return new KnotLines(inside ?? [], inside, 0.0, 0.0);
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
