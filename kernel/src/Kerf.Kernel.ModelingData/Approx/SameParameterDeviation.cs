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
/// Decision 99803: a narrow piece whose largest distance is proved within what is found already (bounded from points
/// read from its spans' poles, or found on its polynomial) isn't sampled; everything else is, as before, so the figure isn't
/// under decision 99801's but for the rounding of the points and of their parameters. Still the largest found and no proved bound of the whole edge, except that an edge
/// with more than a few pieces that may each hold its largest distance is stated by those pieces' bound where that
/// stands no more than 1e-10 over what is found.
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
        KnotLines uLines = SurfaceBreaks(surface, true, KnotSpans.EveryKnot);
        KnotLines vLines = SurfaceBreaks(surface, false, KnotSpans.EveryKnot);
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
        long baseDistances = run.Distances, baseLocations = run.Locations;
        Polynomial? exact = null;
        Bounded? bounded = null;
        double sure = 0.0, sureAt = first;
        List<(double From, double To)>? proved = null;
        // Whether a piece too narrow to be proved lies since the last proved one
        bool apart = false;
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
            bool kinkLines = false, kinkLinesKnown = false, exactKnown = false;
            List<double> added = extra = [];
            double lastExtra = first;
            var found = new List<(double Low, double High, bool Sampled)>();
            int next = 0, firstOfSpan = 0, baseAt = 0, near = 0;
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
                if (!exactKnown)
                {
                    exact = Polynomial.For(curve, onSurface, surface, first, last, breaks, uLines, vLines);
                    bounded = Bounded.For(curve, onSurface, surface, first, last);
                    exactKnown = true;
                }
                double start = a;
                // The first of the span's grid samples past the piece's start
                int inside = 1;
                // Whether the piece before the one at hand was proved (its largest distance found on its polynomial), and
                // the crossing between the two, whose own samples are held back until the piece after it is known
                bool provedBefore = false;
                int pending = -1;
                // The proved pieces in a row (decision 99803), each with the crossing at its end, and how far into the row
                // from an end the bracket of a peak outside it may reach: two of the refinement's hairs, the widest of
                // this span's and its neighbors'
                run.Row.Clear();
                double reach = 2.1 * KinkSide * Math.Max(b - a, Math.Max(span > 0 ? a - breaks[span - 1] : 0.0, span + 1 < spans ? breaks[span + 2] - b : 0.0)) / perSpan;
                double Sample((double Start, double Width, int After, bool Sampled) piece, int k)
                    => k == 0 ? piece.Start + KinkSide * piece.Width : k == perPiece ? piece.Start + (1.0 - KinkSide) * piece.Width : piece.Start + piece.Width * k / perPiece;
                // Whether a parameter lies on a knot line of the surface itself (a line is a cell of its own, an odd one)
                bool OnLine(double t)
                {
                    (long U, long V) cell = run.CellAt(uLines, vLines, t);
                    return ((cell.U | cell.V) & 1) == 1;
                }
                void Pair(int crossing)
                {
                    if (crossing >= 0 && found[crossing].Sampled)
                    {
                        Extra(found[crossing].Low);
                        Extra(found[crossing].High);
                    }
                }
                // A row of proved pieces isn't sampled but at its two ends: there every sample the pieces had, up to the
                // first further than the reach from the end, so that every bracket a peak outside the row had is the
                // same, sample for sample
                void EndRow()
                {
                    List<(double Start, double Width, int After, bool Sampled)> row = run.Row;
                    if (row.Count == 0)
                    {
                        return;
                    }
                    double rowFrom = row[0].Start, rowTo = row[^1].Start + row[^1].Width;
                    bool whole = true;
                    for (int i = 0; i < row.Count && whole; i++)
                    {
                        for (int k = 0; k <= perPiece && row[i].Sampled; k++)
                        {
                            run.Tick();
                            double t = Sample(row[i], k);
                            Extra(t);
                            if (t - rowFrom > reach)
                            {
                                whole = false;
                                break;
                            }
                        }
                        if (whole && i + 1 < row.Count)
                        {
                            Pair(row[i].After);
                        }
                    }
                    if (!whole)
                    {
                        int i = row.Count - 1, k = perPiece;
                        bool far = false;
                        for (; i >= 0 && !far; i--)
                        {
                            for (k = perPiece; k >= 0 && row[i].Sampled; k--)
                            {
                                run.Tick();
                                if (rowTo - Sample(row[i], k) > reach)
                                {
                                    far = true;
                                    break;
                                }
                            }
                        }
                        i = far ? i + 1 : 0;
                        k = far ? k : 0;
                        for (; i < row.Count; i++, k = 0)
                        {
                            for (; k <= perPiece && row[i].Sampled; k++)
                            {
                                Extra(Sample(row[i], k));
                            }
                            if (i + 1 < row.Count)
                            {
                                Pair(row[i].After);
                            }
                        }
                    }
                    row.Clear();
                }
                for (int c = 0; c <= found.Count; c++)
                {
                    run.Tick();
                    double end = c < found.Count ? found[c].Low : b;
                    bool kinkAtEnd = c < found.Count
                        ? kinkLines && run.CellAt(uKinks, vKinks, found[c].Low) != run.CellAt(uKinks, vKinks, found[c].High)
                        : kinkAtLast;
                    double width = end - start;
                    bool wide = width > TwinGap * Math.Max(Math.Abs(end), 1.0);
                    int past = inside;
                    if (wide)
                    {
                        while (inside < perSpan && !(a + (b - a) * inside / perSpan > start))
                        {
                            inside++;
                        }
                        past = inside;
                        while (past < perSpan && a + (b - a) * past / perSpan < end)
                        {
                            past++;
                        }
                    }
                    // Kerf (decision 99803): a narrow piece isn't sampled by its width where its largest distance is proved
                    // another way: bounded from three or five of its points within what is found already, or, the
                    // distance being a polynomial of known degree on it, found on that polynomial from the degree's count
                    // of points. No sample of the piece passes either
                    // (A piece no wider than a crossing's own pair has no samples of its own. Where it is one parameter
                    // and no more, a span's very end or a parameter that lies on a knot line itself (the line is
                    // crossed there: into it and out of it), it is one of a row of proved pieces, and between two
                    // crossings that parameter's distance is taken. Otherwise, with parameters inside it (a few
                    // rounding steps of them) or between the crossings of two lines, nothing is proved of it: the
                    // surface may hold anything in that width, a tooth between two knots as close as that. It ends the
                    // row, so the pairs either side of it and the samples of the pieces beside it are taken as they
                    // were, and no proved stretch runs over it: the refinement of a peak there has the bracket it
                    // had, and does land in such a piece)
                    run.Pieces++;
                    bool between = c > 0 && c < found.Count;
                    bool narrow = !wide && (width > 0.0 || (between && !OnLine(start)));
                    bool provedHere = !wide && provedBefore && !narrow;
                    if (provedHere)
                    {
                        proved![^1] = (proved[^1].From, Math.Max(end, proved[^1].To));
                        for (int k = 0; between && k < (end == start ? 1 : 2); k++)
                        {
                            if (++run.Work > MaxWork)
                            {
                                at = first;
                                pastBound = true;
                                return global::Kerf.Engine.Foundation.Precision.Infinite();
                            }
                            double on = k == 0 ? start : end, d = run.Distance(on);
                            if (!double.IsFinite(d))
                            {
                                at = on;
                                return global::Kerf.Engine.Foundation.Precision.Infinite();
                            }
                            if (d > best)
                            {
                                best = d;
                                at = on;
                            }
                        }
                    }
                    else if (narrow)
                    {
                        apart = true;
                    }
                    if (wide && past - inside + 1 < perPiece && (bounded is not null || exact is not null))
                    {
                        if (bounded is not null)
                        {
                            run.Work += 5;
                            if (run.Work > MaxWork)
                            {
                                at = first;
                                pastBound = true;
                                return global::Kerf.Engine.Foundation.Precision.Infinite();
                            }
                            while (baseAt < ts.Count && ts[baseAt] < start)
                            {
                                baseAt++;
                            }
                            Bounded.Outcome? quick = bounded.Quick(run, start, end, best, ts, ds, baseAt);
                            provedHere = quick == Bounded.Outcome.Proved;
                            // (A piece read and not bounded holds a distance near the largest found: its middle, the
                            // curves' own, wouldn't settle it, and its polynomial does)
                            if (quick is null || (!provedHere && exact is null))
                            {
                                Bounded.Outcome outcome = bounded.Settles(run, start, end, best, out double largest, out double where);
                                if (outcome == Bounded.Outcome.NotFinite)
                                {
                                    at = where;
                                    return global::Kerf.Engine.Foundation.Precision.Infinite();
                                }
                                if (largest > best)
                                {
                                    best = largest;
                                    at = where;
                                }
                                provedHere = outcome == Bounded.Outcome.Proved;
                            }
                        }
                        if (!provedHere && exact is not null)
                        {
                            run.Work += exact.Points + 1;
                            if (run.Work > MaxWork)
                            {
                                at = first;
                                pastBound = true;
                                return global::Kerf.Engine.Foundation.Precision.Infinite();
                            }
                            Polynomial.Outcome outcome = exact.Largest(run, start, end, best, bounded is not null && bounded.Ready(start, end) ? bounded : null,
                                                                       bounded is not null && bounded.Ready(start, end) && bounded.Known,
                                                                       out double largest, out double where);
                            if (outcome == Polynomial.Outcome.NotFinite)
                            {
                                at = where;
                                return global::Kerf.Engine.Foundation.Precision.Infinite();
                            }
                            if (outcome == Polynomial.Outcome.Proved && exact.Near
                                && (near < NearPieces || !(largest - Math.Max(best, exact.Sure) <= NegligibleExcess)))
                            {
                                // The piece may hold the largest distance of all, which a bound would state a few
                                // rounding steps of its points over: the first few such of an edge are sampled as they
                                // were instead (so the figure is a distance met, the very one before), and what the
                                // polynomial is sure of on them is kept (below): a top the samples miss isn't lost. So
                                // is every such piece whose bound is over what is found and what is sure by more than
                                // is negligible beside the tolerances the figure is held against (far from the origin,
                                // where the rounding of the points is large)
                                near++;
                                if (exact.Sure > sure)
                                {
                                    sure = exact.Sure;
                                    sureAt = where;
                                }
                            }
                            else if (outcome == Polynomial.Outcome.Proved)
                            {
                                provedHere = true;
                                if (largest > best)
                                {
                                    best = largest;
                                    at = where;
                                }
                            }
                        }
                        if (provedHere)
                        {
                            run.Proved++;
                            proved ??= [];
                            if (!apart && proved.Count > 0 && start - proved[^1].To <= TwinGap * Math.Max(Math.Abs(start), 1.0))
                            {
                                proved[^1] = (proved[^1].From, end);
                            }
                            else
                            {
                                proved.Add((start, end));
                            }
                            apart = false;
                        }
                    }
                    // The crossing's own pair is sampled between two pieces not both proved
                    if (provedHere)
                    {
                        if (!provedBefore)
                        {
                            Pair(pending);
                        }
                        run.Row.Add((start, width, c < found.Count ? c : -1, wide));
                    }
                    else
                    {
                        EndRow();
                        Pair(pending);
                    }
                    pending = -1;
                    if (wide && !provedHere)
                    {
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
                    }
                    inside = past;
                    provedBefore = provedHere;
                    if (c < found.Count)
                    {
                        if (found[c].Sampled)
                        {
                            pending = c;
                        }
                        start = found[c].High;
                        kinkAtStart = kinkAtEnd;
                    }
                }
                EndRow();
            }
        }

        // The supplement's samples merged with the base's, a base sample never evaluated twice
        List<double> mt = ts, md = ds;
        int[]? origin = null;
        if (extra is { Count: > 0 })
        {
            // (The merged lists are kept from one measure to the next on a thread, up to KeptSamples: made anew for
            // every edge they are the large objects of the measure)
            int merged = ts.Count + extra.Count;
            mt = Kept(ref t_times, merged);
            md = Kept(ref t_values, merged);
            origin = t_origin is { } kept && kept.Length >= merged ? kept : new int[merged];
            t_origin = null;
            int i = 0, j = 0;
            ReadOnlySpan<double> baseTimes = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(ts),
                                 baseValues = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(ds);
            while (i < ts.Count || j < extra.Count)
            {
                run.Tick();
                if (j >= extra.Count || (i < ts.Count && ts[i] <= extra[j]))
                {
                    // The base's samples up to the next of the supplement's, as they are
                    int upTo = ts.Count;
                    if (j < extra.Count)
                    {
                        upTo = i + 1;
                        while (upTo < ts.Count && ts[upTo] <= extra[j])
                        {
                            upTo++;
                        }
                        while (j < extra.Count && extra[j] == ts[upTo - 1])
                        {
                            j++;
                        }
                    }
                    for (int k = i, to = mt.Count; k < upTo; k++, to++)
                    {
                        origin[to] = k;
                    }
                    mt.AddRange(baseTimes[i..upTo]);
                    md.AddRange(baseValues[i..upTo]);
                    i = upTo;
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
        int spanAt = 0, endedAt = 0, provedAt = 0;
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
            // Nor a bracket that lies in pieces proved: nothing in them passes the largest already found on them
            if (proved is not null)
            {
                while (provedAt < proved.Count && proved[provedAt].To < mt[before])
                {
                    provedAt++;
                }
                if (provedAt < proved.Count && proved[provedAt].From <= mt[before] && proved[provedAt].To >= mt[after])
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
        if (origin is not null && origin.Length <= KeptSamples)
        {
            (t_times, t_values, t_origin) = (mt, md, origin);
        }
        if (sure > best)
        {
            best = sure;
            at = sureAt;
        }
        t_last = new WorkDone(baseDistances, baseLocations, run.Distances - baseDistances, run.Locations - baseLocations, run.Locals, run.Arithmetic,
                              run.Pieces, run.Proved, run.Refused);
        return best;
    }

    /// <summary>The work of a measure: the distances its base pass evaluated and the points of the curve on the surface it
    /// placed besides, the same of its supplement, and the supplement's steps of arithmetic on pieces' polynomials.</summary>
    internal readonly record struct WorkDone(long BaseDistances, long BaseLocations, long Distances, long Locations, long Locals, long Arithmetic,
                                             long Pieces, long Proved, long Refused);

    [ThreadStatic]
    private static WorkDone t_last;

    // The pieces of an edge that are sampled as before decision 99803 although proved, each one that may hold the largest
    // distance of all: past them such a piece is stated by its bound
    private const int NearPieces = 4;

    // How far the bound of such a piece may stand over the largest distance found and the one sure on it and still be
    // stated: a thousandth of Precision.Confusion, under which no tolerance is held. (The bound's excess is some 5e-14 of
    // the coordinates: past coordinates of a few thousand such pieces are sampled, as before decision 99803)
    private const double NegligibleExcess = 1.0e-10;

    // The merged samples' lists of the last measure on this thread, where no longer than this
    private const int KeptSamples = 1 << 17;

    [ThreadStatic]
    private static List<double>? t_times, t_values;

    [ThreadStatic]
    private static int[]? t_origin;

    private static List<double> Kept(ref List<double>? kept, int capacity)
    {
        List<double> list = kept ?? new List<double>(capacity);
        kept = null;
        list.Clear();
        if (list.Capacity < capacity)
        {
            list.Capacity = capacity;
        }
        return list;
    }

    /// <summary>The work of the last measure made on this thread that came to a figure (for the tests that hold its cost).</summary>
    internal static WorkDone LastWork => t_last;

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

    // Kerf (decision 99803): the distance on a piece as a polynomial. Where the 3D curve and the curve on the surface are
    // polynomial splines (a line, a Bézier or B-spline curve, not rational) and the surface a polynomial one (a plane, a
    // Bézier or B-spline surface, not rational), every knot of the three among the breaks and lines the pieces are cut at,
    // the difference C(t) - S(c(t)) on a piece is a vector polynomial in t of degree at most
    // max(the 3D curve's, the curve on the surface's x (the surface's in u + in v)). That many points and one determine
    // it; they are taken at the Chebyshev points of the piece (its ends among them), where the interpolant's rounding is
    // within a small multiple (the Lebesgue constant, under 4) of the points' own. The largest distance on the piece is
    // then found on the polynomial, with bounds that hold: the sum of its Chebyshev coefficients' lengths bounds it
    // everywhere, and on an interval the larger end plus its second derivative's bound times the width squared over 8. A
    // piece whose bound is within what is found already is left; else it is halved where its bound passes that, until
    // the bound comes within 1e-12 of the largest value met. So the figure of a piece is its true largest distance less
    // at most that and the rounding of its points, which no sample of the piece and no refinement in it can pass by more.
    // One more point, off the Chebyshev ones, is evaluated and held against the polynomial: a piece that isn't the
    // polynomial it should be (an adaptor that says less than it does) is sampled as before
    // Kerf (decision 99803): a piece's largest distance bounded from three of its points, or five. Where each curve is one
    // polynomial on the piece (a line, or one span of a Bezier or B-spline curve that isn't rational) and the curve on the
    // surface stays in one span each way of a polynomial surface there (a plane, or a Bezier or B-spline surface that
    // isn't rational), the vector from the surface's point to the curve's is three times differentiable on the piece, and
    // lies no further from the parabola through its values at the piece's two ends and middle than the largest size of its
    // third derivative times |(t - start)(t - middle)(t - end)| / 6, which is at most half-width cubed times 2 / (3 sqrt 3)
    // / 6. The parabola itself is no longer than the longer of its two ends and half the size of its second difference.
    // The third derivative's size is bounded by the chain rule, each term at its largest: a derivative of a spline on a
    // span is a mean of that derivative's control points for the span, so none is larger than the largest of them. What
    // is read from the control points is checked against the curves themselves at the piece's middle, and where they
    // differ, or the piece isn't proved to stay in one span, nothing is claimed
    private sealed class Bounded
    {
        public enum Outcome { Proved, Unsettled, NotFinite }

        private const int MaxDegree = 25;
        private const int MaxCells = 1 << 14;

        // max |(x + 1) x (x - 1)| on [-1, 1], over 3!
        private const double Remainder = 0.38490017945975050 / 6.0;

        private sealed class Cell
        {
            public double ULow, UHigh, VLow, VHigh, Size;
            public double U, V, UU, UV, VV, UUU, UUV, UVV, VVV;
            public double[] Poles = [], KnotsU = [], KnotsV = [], InversesU = [], InversesV = [];
        }

        private readonly CurveAdaptorBase _curve;
        private readonly Curve2DAdaptorBase _on;
        private readonly SurfaceAdaptorBase _surface;
        private readonly double _low, _high;

        // The curve: its poles and knots (each repeated as often as it counts), or none of either for a line
        private readonly NCollection_Array1<Point3D>? _poles3;
        private readonly double[]? _flat3;
        private readonly int _degree3;
        private double _from3 = double.NaN, _to3 = double.NaN, _third3, _size3;
        private readonly double[] _local3, _knots3, _work3, _inverses3;

        // The curve on the surface, likewise; a line's two speeds
        private readonly NCollection_Array1<Point2D>? _poles2;
        private readonly double[]? _flat2;
        private readonly int _degree2;
        private double _from2 = double.NaN, _to2 = double.NaN, _size2;
        private readonly double[] _local2, _knots2, _work2, _inverses2;
        private double _u1, _u2, _u3, _v1, _v2, _v3;
        private bool _uOneWay, _vOneWay;

        // The surface: its poles and knots, or none for a plane
        private readonly NCollection_Array2<Point3D>? _net;
        private readonly double[]? _flatU, _flatV;
        private readonly int _degreeU, _degreeV;
        private readonly bool _periodicU, _periodicV;
        private readonly Dictionary<(int U, int V), Cell>? _cells;
        private readonly double[] _workA, _workB;
        private readonly double _planeU, _planeV;

        private Bounded(CurveAdaptorBase curve, Curve2DAdaptorBase on, SurfaceAdaptorBase surface,
                        NCollection_Array1<Point3D>? poles3, double[]? flat3, int degree3,
                        NCollection_Array1<Point2D>? poles2, double[]? flat2, int degree2, double lineU, double lineV,
                        NCollection_Array2<Point3D>? net, double[]? flatU, double[]? flatV, int degreeU, int degreeV, bool periodicU, bool periodicV,
                        double planeU, double planeV)
        {
            _curve = curve;
            _on = on;
            _surface = surface;
            _low = Math.Min(on.FirstParameter(), on.LastParameter());
            _high = Math.Max(on.FirstParameter(), on.LastParameter());
            _poles3 = poles3;
            _flat3 = flat3;
            _degree3 = degree3;
            _local3 = new double[(degree3 + 1) * 3];
            _work3 = new double[(degree3 + 1) * 3];
            _knots3 = new double[Math.Max(2 * degree3, 1)];
            _inverses3 = new double[degree3 * (degree3 + 1) / 2];
            _poles2 = poles2;
            _flat2 = flat2;
            _degree2 = degree2;
            _local2 = new double[(degree2 + 1) * 2];
            _work2 = new double[(degree2 + 1) * 2];
            _knots2 = new double[Math.Max(2 * degree2, 1)];
            _inverses2 = new double[degree2 * (degree2 + 1) / 2];
            if (poles2 is null)
            {
                _u1 = Math.Abs(lineU);
                _v1 = Math.Abs(lineV);
                _uOneWay = _vOneWay = true;
            }
            _net = net;
            _flatU = flatU;
            _flatV = flatV;
            _degreeU = degreeU;
            _degreeV = degreeV;
            _periodicU = periodicU;
            _periodicV = periodicV;
            _planeU = planeU;
            _planeV = planeV;
            _workA = new double[(degreeU + 1) * (degreeV + 1) * 3];
            _workB = new double[(degreeU + 1) * (degreeV + 1) * 3];
            _cells = net is null ? null : [];
        }

        // The bounds of this measure, or null where the curves or the surface aren't of the kinds bounded
        public static Bounded? For(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface, double first, double last)
        {
            try
            {
                // Only the adaptors that read their geometry at the parameter given: one that offsets or moves it has
                // other control points than its curve's
                if (((object)curve).GetType() != typeof(CurveAdaptor) || ((object)onSurface).GetType() != typeof(CurveAdaptor2D)
                    || ((object)surface).GetType() != typeof(SurfaceAdaptor))
                {
                    return null;
                }
                // The curve on the surface is read at t itself only inside its own range
                if (!(Math.Min(onSurface.FirstParameter(), onSurface.LastParameter()) <= first && Math.Max(onSurface.FirstParameter(), onSurface.LastParameter()) >= last))
                {
                    return null;
                }
                NCollection_Array1<Point3D>? poles3 = null;
                double[]? flat3 = null;
                int degree3 = 0;
                switch (curve.GetType())
                {
                    case CurveKind.Line:
                        break;
                    case CurveKind.BezierCurve when !curve.IsRational:
                        BezierCurve3D bezier3 = curve.Bezier();
                        poles3 = bezier3.InternalPoles();
                        degree3 = poles3.Length() - 1;
                        flat3 = Ends(degree3);
                        break;
                    case CurveKind.BSplineCurve when !curve.IsRational && !curve.IsPeriodic:
                        BSplineCurve3D spline3 = curve.BSpline();
                        if (!Continuous(spline3.InternalMultiplicities(), spline3.Degree, false))
                        {
                            return null;
                        }
                        poles3 = spline3.InternalPoles();
                        degree3 = spline3.Degree;
                        flat3 = Copy(spline3.InternalKnotSequence());
                        break;
                    default:
                        return null;
                }
                NCollection_Array1<Point2D>? poles2 = null;
                double[]? flat2 = null;
                int degree2 = 0;
                double lineU = 0.0, lineV = 0.0;
                switch (onSurface.GetType())
                {
                    case CurveKind.Line:
                        onSurface.D1(first, out _, out Vector2D along);
                        lineU = along.X;
                        lineV = along.Y;
                        break;
                    case CurveKind.BezierCurve when !onSurface.IsRational:
                        BezierCurve2D bezier2 = onSurface.Bezier();
                        poles2 = bezier2.InternalPoles();
                        degree2 = poles2.Length() - 1;
                        flat2 = Ends(degree2);
                        break;
                    case CurveKind.BSplineCurve when !onSurface.IsRational && !onSurface.IsPeriodic:
                        BSplineCurve2D spline2 = onSurface.BSpline();
                        if (!Continuous(spline2.InternalMultiplicities(), spline2.Degree, false))
                        {
                            return null;
                        }
                        poles2 = spline2.InternalPoles();
                        degree2 = spline2.Degree;
                        flat2 = Copy(spline2.InternalKnotSequence());
                        break;
                    default:
                        return null;
                }
                NCollection_Array2<Point3D>? net = null;
                double[]? flatU = null, flatV = null;
                int degreeU = 0, degreeV = 0;
                bool periodicU = false, periodicV = false;
                double planeU = 0.0, planeV = 0.0;
                switch (surface.GetType())
                {
                    case SurfaceKind.Plane:
                        surface.D1(0.0, 0.0, out _, out Vector3D alongU, out Vector3D alongV);
                        planeU = alongU.Magnitude;
                        planeV = alongV.Magnitude;
                        break;
                    case SurfaceKind.BezierSurface when !surface.IsURational && !surface.IsVRational:
                        net = surface.Bezier().InternalPoles();
                        degreeU = net.ColLength() - 1;
                        degreeV = net.RowLength() - 1;
                        flatU = Ends(degreeU);
                        flatV = Ends(degreeV);
                        break;
                    case SurfaceKind.BSplineSurface when !surface.IsURational && !surface.IsVRational:
                        BSplineSurface spline = surface.BSpline();
                        periodicU = spline.IsUPeriodic;
                        periodicV = spline.IsVPeriodic;
                        if (!Continuous(spline.InternalUMultiplicities(), spline.UDegree, periodicU)
                            || !Continuous(spline.InternalVMultiplicities(), spline.VDegree, periodicV))
                        {
                            return null;
                        }
                        net = spline.InternalPoles();
                        degreeU = spline.UDegree;
                        degreeV = spline.VDegree;
                        flatU = Copy(spline.InternalUKnotSequence());
                        flatV = Copy(spline.InternalVKnotSequence());
                        break;
                    default:
                        return null;
                }
                if (degree3 > MaxDegree || degree2 > MaxDegree || degreeU > MaxDegree || degreeV > MaxDegree
                    || (poles3 is not null && degree3 < 1) || (poles2 is not null && degree2 < 1) || (net is not null && (degreeU < 1 || degreeV < 1)))
                {
                    return null;
                }
                return new Bounded(curve, onSurface, surface, poles3, flat3, degree3, poles2, flat2, degree2, lineU, lineV,
                                   net, flatU, flatV, degreeU, degreeV, periodicU, periodicV, planeU, planeV);
            }
            catch (Exception e) when (e is not OperationCanceledException)
            {
                return null;
            }
        }

        // A Bezier's knots: 0 and 1, each one more time than the degree
        private static double[] Ends(int degree)
        {
            double[] flat = new double[2 * degree + 2];
            Array.Fill(flat, 1.0, degree + 1, degree + 1);
            return flat;
        }

        private static double[] Copy(NCollection_Array1<double> knots)
        {
            double[] flat = new double[knots.Length()];
            for (int i = 0; i < flat.Length; i++)
            {
                flat[i] = knots.Value(knots.Lower() + i);
            }
            return flat;
        }

        // Whether the spline is in one piece: no knot inside it (and none at all of a periodic one) counts more times
        // than the degree
        private static bool Continuous(NCollection_Array1<int> multiplicities, int degree, bool periodic)
        {
            for (int i = multiplicities.Lower() + (periodic ? 0 : 1); i <= multiplicities.Upper() - (periodic ? 0 : 1); i++)
            {
                if (multiplicities.Value(i) > degree)
                {
                    return false;
                }
            }
            return true;
        }

        // The span of the knots a parameter lies in (the last one whose start isn't past it, and that has a width), or -1
        private static int SpanOf(double[] flat, int degree, double t)
        {
            int low = degree, high = flat.Length - degree - 1;
            if (!(high > low && t >= flat[low] && t <= flat[high]))
            {
                return -1;
            }
            int a = low, b = high - 1;
            while (a < b)
            {
                int m = (a + b + 1) >> 1;
                if (flat[m] <= t)
                {
                    a = m;
                }
                else
                {
                    b = m - 1;
                }
            }
            while (a > low && !(flat[a + 1] > flat[a]))
            {
                a--;
            }
            return flat[a + 1] > flat[a] ? a : -1;
        }

        // The control points of the next derivative along a curve's span, in place: level (from 1) the derivative made,
        // the points count from that level up
        private static void Derive(double[] points, int dim, int degree, double[] knots, int level)
        {
            for (int j = degree; j >= level; j--)
            {
                double factor = (degree - level + 1) / (knots[j + degree - level] - knots[j - 1]);
                for (int c = 0; c < dim; c++)
                {
                    points[j * dim + c] = (points[j * dim + c] - points[(j - 1) * dim + c]) * factor;
                }
            }
        }

        // The B-spline functions of a span that aren't zero there, at a parameter of it: one a local pole, from the span's
        // local knots (Cox and de Boor's recurrence). Its divisors are differences of the knots, the same at every
        // parameter of the span: their inverses are made once a span (Inverses)
        private void Basis(double[] knots, double[] inverses, int degree, double t, double[] basis)
        {
            double[] left = _left, right = _right;
            basis[0] = 1.0;
            int at = 0;
            for (int j = 1; j <= degree; j++)
            {
                left[j] = t - knots[degree - j];
                right[j] = knots[degree - 1 + j] - t;
                double saved = 0.0;
                for (int r = 0; r < j; r++)
                {
                    double share = basis[r] * inverses[at++];
                    basis[r] = saved + right[r + 1] * share;
                    saved = left[j - r] * share;
                }
                basis[j] = saved;
            }
        }

        // The inverses of the recurrence's divisors, in its order: of right[r + 1] + left[j - r], the knot r past the
        // span's end less the knot j - r before it (each at least the span's own width)
        private static void Inverses(double[] knots, int degree, double[] inverses)
        {
            int at = 0;
            for (int j = 1; j <= degree; j++)
            {
                for (int r = 0; r < j; r++)
                {
                    inverses[at++] = 1.0 / (knots[degree + r] - knots[degree - j + r]);
                }
            }
        }

        // (The recurrence's own room, and the functions' of a curve or of the surface one way and the other)
        private readonly double[] _left = new double[MaxDegree + 2], _right = new double[MaxDegree + 2], _basis = new double[MaxDegree + 1],
                                  _basisOther = new double[MaxDegree + 1];

        // A point of the curve's span at hand from its local poles
        private void CurveAt(double t, out double x, out double y, out double z)
        {
            int p = _degree3;
            double[] basis = _basis;
            Basis(_knots3, _inverses3, p, t, basis);
            x = y = z = 0.0;
            for (int j = 0; j <= p; j++)
            {
                x += basis[j] * _local3[3 * j];
                y += basis[j] * _local3[3 * j + 1];
                z += basis[j] * _local3[3 * j + 2];
            }
        }

        // A point of the span at hand of the curve on the surface from its local poles
        private void OnAt(double t, out double u, out double v)
        {
            int p = _degree2;
            double[] basis = _basis;
            Basis(_knots2, _inverses2, p, t, basis);
            u = v = 0.0;
            for (int j = 0; j <= p; j++)
            {
                u += basis[j] * _local2[2 * j];
                v += basis[j] * _local2[2 * j + 1];
            }
        }

        // The curve's span the piece lies in, and the largest size of its third derivative there; false where the piece
        // isn't in one span, or the span read from the poles isn't the curve's at the middle
        private bool Curve(double start, double middle, double end, in Point3D atMiddle)
        {
            if (_poles3 is null)
            {
                return true;
            }
            if (!CurveSpan(start, middle, end))
            {
                return false;
            }
            CurveAt(middle, out double x, out double y, out double z);
            return Math.Abs(x - atMiddle.X) + Math.Abs(y - atMiddle.Y) + Math.Abs(z - atMiddle.Z) <= Check * _size3;
        }

        // The curve's span the piece lies in, its poles and the largest size of its third derivative; false where the
        // piece isn't in one span
        private bool CurveSpan(double start, double middle, double end)
        {
            if (_poles3 is null)
            {
                return true;
            }
            int p = _degree3;
            if (!(start >= _from3 && end <= _to3))
            {
                _from3 = _to3 = double.NaN;
                int a = SpanOf(_flat3!, p, middle);
                if (a < 0 || !(start >= _flat3![a] && end <= _flat3[a + 1]))
                {
                    return false;
                }
                Array.Copy(_flat3, a - p + 1, _knots3, 0, 2 * p);
                Inverses(_knots3, p, _inverses3);
                double size = 0.0;
                for (int j = 0; j <= p; j++)
                {
                    Point3D pole = _poles3.Value(_poles3.Lower() + a - p + j);
                    _local3[3 * j] = pole.X;
                    _local3[3 * j + 1] = pole.Y;
                    _local3[3 * j + 2] = pole.Z;
                    size = Math.Max(size, Math.Abs(pole.X) + Math.Abs(pole.Y) + Math.Abs(pole.Z));
                }
                double third = 0.0;
                if (p >= 3)
                {
                    Array.Copy(_local3, _work3, (p + 1) * 3);
                    Derive(_work3, 3, p, _knots3, 1);
                    Derive(_work3, 3, p, _knots3, 2);
                    Derive(_work3, 3, p, _knots3, 3);
                    for (int j = 3; j <= p; j++)
                    {
                        third = Math.Max(third, _work3[3 * j] * _work3[3 * j] + _work3[3 * j + 1] * _work3[3 * j + 1] + _work3[3 * j + 2] * _work3[3 * j + 2]);
                    }
                    third = Math.Sqrt(third);
                }
                if (!double.IsFinite(third))
                {
                    return false;
                }
                _third3 = third;
                _size3 = size;
                _from3 = _flat3[a];
                _to3 = _flat3[a + 1];
            }
            return true;
        }

        // How far a point read from the control points may lie from the curve's own, relative to the poles' size: rounding
        private const double Check = 65536 * 2.220446049250313e-16;

        // The same of the curve on the surface: the largest sizes of its first three derivatives each way, and whether
        // it runs one way in each
        private bool On(double start, double middle, double end, in Point2D atMiddle)
        {
            if (_poles2 is null)
            {
                return true;
            }
            if (!OnSpan(start, middle, end))
            {
                return false;
            }
            OnAt(middle, out double atU, out double atV);
            return Math.Abs(atU - atMiddle.X) + Math.Abs(atV - atMiddle.Y) <= Check * _size2;
        }

        private bool OnSpan(double start, double middle, double end)
        {
            if (_poles2 is null)
            {
                return true;
            }
            int p = _degree2;
            if (!(start >= _from2 && end <= _to2))
            {
                _from2 = _to2 = double.NaN;
                int a = SpanOf(_flat2!, p, middle);
                if (a < 0 || !(start >= _flat2![a] && end <= _flat2[a + 1]))
                {
                    return false;
                }
                Array.Copy(_flat2, a - p + 1, _knots2, 0, 2 * p);
                Inverses(_knots2, p, _inverses2);
                double size = 0.0;
                for (int j = 0; j <= p; j++)
                {
                    Point2D pole = _poles2.Value(_poles2.Lower() + a - p + j);
                    _local2[2 * j] = pole.X;
                    _local2[2 * j + 1] = pole.Y;
                    size = Math.Max(size, Math.Abs(pole.X) + Math.Abs(pole.Y));
                }
                Array.Copy(_local2, _work2, (p + 1) * 2);
                Span<double> u = stackalloc double[4], v = stackalloc double[4];
                u.Clear();
                v.Clear();
                bool uUp = true, uDown = true, vUp = true, vDown = true;
                for (int level = 1; level <= Math.Min(3, p); level++)
                {
                    Derive(_work2, 2, p, _knots2, level);
                    for (int j = level; j <= p; j++)
                    {
                        double x = _work2[2 * j], y = _work2[2 * j + 1];
                        u[level] = Math.Max(u[level], Math.Abs(x));
                        v[level] = Math.Max(v[level], Math.Abs(y));
                        if (level == 1)
                        {
                            uUp &= x >= 0.0;
                            uDown &= x <= 0.0;
                            vUp &= y >= 0.0;
                            vDown &= y <= 0.0;
                        }
                    }
                }
                if (!(double.IsFinite(u[1] + u[2] + u[3] + v[1] + v[2] + v[3])))
                {
                    return false;
                }
                (_u1, _u2, _u3, _v1, _v2, _v3) = (u[1], u[2], u[3], v[1], v[2], v[3]);
                _uOneWay = uUp || uDown;
                _vOneWay = vUp || vDown;
                _size2 = size;
                _from2 = _flat2[a];
                _to2 = _flat2[a + 1];
            }
            return true;
        }

        // The span of the surface one way that a parameter lies in, and how far the parameter is from the knots' own
        // range (whole periods of a periodic surface); -1 where it lies in none
        private static int SpanOf(double[] flat, int degree, bool periodic, double value, out double shift)
        {
            shift = 0.0;
            double low = flat[degree], high = flat[flat.Length - degree - 1];
            if (periodic && (value < low || value >= high))
            {
                double period = high - low;
                shift = Math.Floor((value - low) / period) * period;
                if (!double.IsFinite(shift))
                {
                    return -1;
                }
                if (value - shift >= high)
                {
                    shift += period;
                }
                else if (value - shift < low)
                {
                    shift -= period;
                }
            }
            return SpanOf(flat, degree, value - shift);
        }

        // The next derivative's control points along one way of a net (first: along u), in place
        private static void Derive(double[] net, int countV, bool alongU, int degree, double[] knots, int level, int fromU, int toU, int fromV, int toV)
        {
            if (alongU)
            {
                for (int i = degree; i >= level; i--)
                {
                    double factor = (degree - level + 1) / (knots[i + degree - level] - knots[i - 1]);
                    for (int j = fromV; j <= toV; j++)
                    {
                        int at = (i * countV + j) * 3, before = ((i - 1) * countV + j) * 3;
                        net[at] = (net[at] - net[before]) * factor;
                        net[at + 1] = (net[at + 1] - net[before + 1]) * factor;
                        net[at + 2] = (net[at + 2] - net[before + 2]) * factor;
                    }
                }
                return;
            }
            for (int j = degree; j >= level; j--)
            {
                double factor = (degree - level + 1) / (knots[j + degree - level] - knots[j - 1]);
                for (int i = fromU; i <= toU; i++)
                {
                    int at = (i * countV + j) * 3, before = at - 3;
                    net[at] = (net[at] - net[before]) * factor;
                    net[at + 1] = (net[at + 1] - net[before + 1]) * factor;
                    net[at + 2] = (net[at + 2] - net[before + 2]) * factor;
                }
            }
        }

        private static double Largest(double[] net, int countV, int fromU, int toU, int fromV, int toV)
        {
            double largest = 0.0;
            for (int i = fromU; i <= toU; i++)
            {
                for (int j = fromV; j <= toV; j++)
                {
                    int at = (i * countV + j) * 3;
                    largest = Math.Max(largest, net[at] * net[at] + net[at + 1] * net[at + 1] + net[at + 2] * net[at + 2]);
                }
            }
            return Math.Sqrt(largest);
        }

        // The surface's span (each way) at a point of it, with the largest sizes of its partial derivatives to the third
        // there; null where the point lies in none
        private Cell? CellAt(double u, double v, out double shiftU, out double shiftV)
        {
            shiftV = 0.0;
            int a = SpanOf(_flatU!, _degreeU, _periodicU, u, out shiftU);
            if (a < 0)
            {
                return null;
            }
            int b = SpanOf(_flatV!, _degreeV, _periodicV, v, out shiftV);
            if (b < 0)
            {
                return null;
            }
            if (_cells!.TryGetValue((a, b), out Cell? cell))
            {
                return cell;
            }
            if (_cells.Count >= MaxCells)
            {
                _cells.Clear();
            }
            int p = _degreeU, q = _degreeV, countV = q + 1;
            cell = new Cell
            {
                ULow = _flatU![a], UHigh = _flatU[a + 1], VLow = _flatV![b], VHigh = _flatV[b + 1],
                Poles = new double[(p + 1) * countV * 3], KnotsU = new double[2 * p], KnotsV = new double[2 * q],
                InversesU = new double[p * (p + 1) / 2], InversesV = new double[q * (q + 1) / 2],
            };
            Array.Copy(_flatU, a - p + 1, cell.KnotsU, 0, 2 * p);
            Array.Copy(_flatV, b - q + 1, cell.KnotsV, 0, 2 * q);
            Inverses(cell.KnotsU, p, cell.InversesU);
            Inverses(cell.KnotsV, q, cell.InversesV);
            int rows = _net!.ColLength(), columns = _net.RowLength();
            double size = 0.0;
            for (int i = 0; i <= p; i++)
            {
                int row = a - p + i;
                row = _periodicU ? (row % rows + rows) % rows : row;
                for (int j = 0; j <= q; j++)
                {
                    int column = b - q + j;
                    column = _periodicV ? (column % columns + columns) % columns : column;
                    if (row < 0 || row >= rows || column < 0 || column >= columns)
                    {
                        return null;
                    }
                    Point3D pole = _net.Value(_net.LowerRow() + row, _net.LowerCol() + column);
                    int at = (i * countV + j) * 3;
                    cell.Poles[at] = pole.X;
                    cell.Poles[at + 1] = pole.Y;
                    cell.Poles[at + 2] = pole.Z;
                    size = Math.Max(size, Math.Abs(pole.X) + Math.Abs(pole.Y) + Math.Abs(pole.Z));
                }
            }
            cell.Size = size;
            double[] one = _workA, other = _workB;
            int count = (p + 1) * countV * 3;
            // Along v alone
            Array.Copy(cell.Poles, other, count);
            Derive(other, countV, false, q, cell.KnotsV, 1, 0, p, 0, q);
            cell.V = Largest(other, countV, 0, p, 1, q);
            if (q >= 2)
            {
                Derive(other, countV, false, q, cell.KnotsV, 2, 0, p, 0, q);
                cell.VV = Largest(other, countV, 0, p, 2, q);
            }
            if (q >= 3)
            {
                Derive(other, countV, false, q, cell.KnotsV, 3, 0, p, 0, q);
                cell.VVV = Largest(other, countV, 0, p, 3, q);
            }
            // Once along u, then along v
            Array.Copy(cell.Poles, one, count);
            Derive(one, countV, true, p, cell.KnotsU, 1, 0, p, 0, q);
            cell.U = Largest(one, countV, 1, p, 0, q);
            Array.Copy(one, other, count);
            Derive(other, countV, false, q, cell.KnotsV, 1, 1, p, 0, q);
            cell.UV = Largest(other, countV, 1, p, 1, q);
            if (q >= 2)
            {
                Derive(other, countV, false, q, cell.KnotsV, 2, 1, p, 0, q);
                cell.UVV = Largest(other, countV, 1, p, 2, q);
            }
            if (p >= 2)
            {
                // Twice along u, then along v
                Derive(one, countV, true, p, cell.KnotsU, 2, 0, p, 0, q);
                cell.UU = Largest(one, countV, 2, p, 0, q);
                Array.Copy(one, other, count);
                Derive(other, countV, false, q, cell.KnotsV, 1, 2, p, 0, q);
                cell.UUV = Largest(other, countV, 2, p, 1, q);
            }
            if (p >= 3)
            {
                Derive(one, countV, true, p, cell.KnotsU, 3, 0, p, 0, q);
                cell.UUU = Largest(one, countV, 3, p, 0, q);
            }
            if (!double.IsFinite(cell.U + cell.V + cell.UU + cell.UV + cell.VV + cell.UUU + cell.UUV + cell.UVV + cell.VVV))
            {
                return null;
            }
            _cells[(a, b)] = cell;
            return cell;
        }

        // The surface's point in a span from the span's poles
        private void SurfaceAt(Cell cell, double u, double v, out double x, out double y, out double z)
        {
            int p = _degreeU, q = _degreeV, countV = q + 1;
            double[] basisU = _basis, basisV = _basisOther;
            Basis(cell.KnotsU, cell.InversesU, p, u, basisU);
            Basis(cell.KnotsV, cell.InversesV, q, v, basisV);
            x = y = z = 0.0;
            double[] poles = cell.Poles;
            for (int i = 0; i <= p; i++)
            {
                double rowX = 0.0, rowY = 0.0, rowZ = 0.0;
                int at = i * countV * 3;
                for (int j = 0; j <= q; j++, at += 3)
                {
                    rowX += basisV[j] * poles[at];
                    rowY += basisV[j] * poles[at + 1];
                    rowZ += basisV[j] * poles[at + 2];
                }
                x += basisU[i] * rowX;
                y += basisU[i] * rowY;
                z += basisU[i] * rowZ;
            }
        }

        // Whether the curve on the surface stays between two knots one way over the piece: it runs one way there and is
        // between them at both ends, or can't reach either from its middle at its largest speed
        private static bool Stays(double low, double high, double start, double middle, double end, bool oneWay, double speed, double half)
            => (oneWay && start >= low && start <= high && end >= low && end <= high && middle >= low && middle <= high)
               || (middle - speed * half >= low && middle + speed * half <= high);

        // The piece at hand, once its spans are known (and the curve on the surface proved to stay in the surface's): the
        // points of it can then be read from the spans' poles
        private bool _ready, _known;
        private double _readyStart, _readyEnd, _shiftU, _shiftV, _size;
        private Cell? _cell;

        /// <summary>Whether the points of the piece can be read from its spans' poles (<see cref="Local"/>).</summary>
        public bool Ready(double start, double end) => _ready && start == _readyStart && end == _readyEnd;

        /// <summary>Whether the poles of the piece at hand gave the distance of a sample the measure had already.</summary>
        public bool Known => _ready && _known;

        // The vectors read at the two ends and the middle of such a piece
        private readonly double[] _kept = new double[9];
        private double _keptMiddle;

        /// <summary>The vector <see cref="Local"/> gives at a parameter of the piece at hand, where it is one read already
        /// (an end or the middle of a piece whose poles are known).</summary>
        public bool Kept(double t, out double x, out double y, out double z)
        {
            int j = !Known ? -1 : t == _readyStart ? 0 : t == _keptMiddle ? 1 : t == _readyEnd ? 2 : -1;
            if (j < 0)
            {
                x = y = z = 0.0;
                return false;
            }
            (x, y, z) = (_kept[3 * j], _kept[3 * j + 1], _kept[3 * j + 2]);
            return true;
        }

        /// <summary>The size of the poles the piece at hand is read from (for the rounding of its points).</summary>
        public double Size => _size;

        /// <summary>
        /// The vector from the surface's point to the curve's at a parameter of the piece at hand, read from the poles of
        /// its spans (but for rounding the curves' own, as the piece's middle was checked to be); false where it isn't
        /// finite.
        /// </summary>
        public bool Local(Run run, double t, out double x, out double y, out double z, out double u, out double v)
        {
            run.Locals++;
            double px, py, pz, qx, qy, qz;
            if (_poles3 is null)
            {
                Point3D p = _curve.Value(t);
                (px, py, pz) = (p.X, p.Y, p.Z);
            }
            else
            {
                CurveAt(t, out px, out py, out pz);
            }
            if (_poles2 is null)
            {
                Point2D c = _on.Value(Math.Clamp(t, _low, _high));
                (u, v) = (c.X, c.Y);
            }
            else
            {
                OnAt(t, out u, out v);
            }
            if (_cell is null)
            {
                Point3D q = _surface.Value(u, v);
                (qx, qy, qz) = (q.X, q.Y, q.Z);
            }
            else
            {
                SurfaceAt(_cell, u - _shiftU, v - _shiftV, out qx, out qy, out qz);
            }
            x = px - qx;
            y = py - qy;
            z = pz - qz;
            return double.IsFinite(x) && double.IsFinite(y) && double.IsFinite(z) && double.IsFinite(u) && double.IsFinite(v);
        }

        /// <summary>
        /// Whether no point of the piece [start, end] lies further than best, but for the rounding of the points, without a
        /// point of the curves themselves: its two ends and its middle are read from the poles of its spans, and one of
        /// them (or one more point) is a sample the measure has already (samples[from] the first not before start), whose
        /// distance the poles must give. Null where the piece isn't one this can read (<see cref="Settles"/> then takes
        /// it); unsettled where it is read, its poles known to be the curves' own (<see cref="Known"/>), and not bounded.
        /// </summary>
        public Outcome? Quick(Run run, double start, double end, double best, List<double> samples, List<double> distances, int from)
        {
            _ready = _known = false;
            double middle = 0.5 * (start + end), half = 0.5 * (end - start);
            if (!(half > 0.0 && middle > start && middle < end) || !CurveSpan(start, middle, end) || !OnSpan(start, middle, end))
            {
                return null;
            }
            Span<double> d = stackalloc double[15], points = stackalloc double[9], length = stackalloc double[3], us = stackalloc double[3], vs = stackalloc double[3];
            double size = _poles3 is null ? 0.0 : _size3;
            for (int j = 0; j < 3; j++)
            {
                double t = j == 0 ? start : j == 1 ? middle : end;
                if (_poles3 is null)
                {
                    Point3D p = _curve.Value(t);
                    (points[3 * j], points[3 * j + 1], points[3 * j + 2]) = (p.X, p.Y, p.Z);
                    size = Math.Max(size, Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z));
                }
                else
                {
                    CurveAt(t, out points[3 * j], out points[3 * j + 1], out points[3 * j + 2]);
                }
                if (_poles2 is null)
                {
                    Point2D c = _on.Value(Math.Clamp(t, _low, _high));
                    (us[j], vs[j]) = (c.X, c.Y);
                }
                else
                {
                    OnAt(t, out us[j], out vs[j]);
                }
            }
            if (!double.IsFinite(us[0] + us[1] + us[2] + vs[0] + vs[1] + vs[2]))
            {
                return null;
            }
            double third = _poles3 is null ? 0.0 : _third3;
            Cell? cell = null;
            double shiftU = 0.0, shiftV = 0.0;
            if (_net is null)
            {
                third += _planeU * _u3 + _planeV * _v3;
            }
            else
            {
                cell = CellAt(us[1], vs[1], out shiftU, out shiftV);
                if (cell is null
                    || !Stays(cell.ULow, cell.UHigh, us[0] - shiftU, us[1] - shiftU, us[2] - shiftU, _uOneWay, _u1, half)
                    || !Stays(cell.VLow, cell.VHigh, vs[0] - shiftV, vs[1] - shiftV, vs[2] - shiftV, _vOneWay, _v1, half))
                {
                    return null;
                }
                size = Math.Max(size, cell.Size);
                third += cell.UUU * _u1 * _u1 * _u1 + 3.0 * cell.UUV * _u1 * _u1 * _v1 + 3.0 * cell.UVV * _u1 * _v1 * _v1 + cell.VVV * _v1 * _v1 * _v1
                         + 3.0 * (cell.UU * _u1 * _u2 + cell.UV * (_u1 * _v2 + _u2 * _v1) + cell.VV * _v1 * _v2) + cell.U * _u3 + cell.V * _v3;
            }
            // (Points too far to be points at all are the curves' own to refuse: Settles)
            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(size))
            {
                return null;
            }
            (_cell, _shiftU, _shiftV, _size) = (cell, shiftU, shiftV, size);
            run.Locals += 3;
            for (int j = 0; j < 3; j++)
            {
                double x, y, z;
                if (cell is null)
                {
                    Point3D q = _surface.Value(us[j], vs[j]);
                    (x, y, z) = (q.X, q.Y, q.Z);
                    if (global::Kerf.Engine.Foundation.Precision.IsInfinite(x) || global::Kerf.Engine.Foundation.Precision.IsInfinite(y)
                        || global::Kerf.Engine.Foundation.Precision.IsInfinite(z))
                    {
                        return null;
                    }
                }
                else
                {
                    SurfaceAt(cell, us[j] - shiftU, vs[j] - shiftV, out x, out y, out z);
                }
                d[3 * j] = points[3 * j] - x;
                d[3 * j + 1] = points[3 * j + 1] - y;
                d[3 * j + 2] = points[3 * j + 2] - z;
                length[j] = Math.Sqrt(d[3 * j] * d[3 * j] + d[3 * j + 1] * d[3 * j + 1] + d[3 * j + 2] * d[3 * j + 2]);
                if (!double.IsFinite(length[j]))
                {
                    return null;
                }
            }
            // The poles are the curves' own: at an end that is a sample, or at a sample inside, they give the sample's
            // distance
            double near = 2.0 * Check * size;
            bool known = false;
            int k = from, inner = -1;
            double sampled = 0.0;
            if (k < samples.Count && samples[k] == start)
            {
                if (!(Math.Abs(length[0] - distances[k]) <= near))
                {
                    run.Refused++;
                    return null;
                }
                known = true;
                k++;
            }
            for (; k < samples.Count && samples[k] < end; k++)
            {
                inner = inner < 0 && samples[k] > start ? k : inner;
                sampled = Math.Max(sampled, distances[k]);
            }
            if (k < samples.Count && samples[k] == end)
            {
                if (!(Math.Abs(length[2] - distances[k]) <= near))
                {
                    run.Refused++;
                    return null;
                }
                known = true;
            }
            if (!known)
            {
                if (inner < 0 || !Local(run, samples[inner], out double x, out double y, out double z, out _, out _)
                    || !(Math.Abs(Math.Sqrt(x * x + y * y + z * z) - distances[inner]) <= near))
                {
                    run.Refused += inner < 0 ? 0 : 1;
                    return null;
                }
            }
            (_ready, _known, _readyStart, _readyEnd) = (true, true, start, end);
            _keptMiddle = middle;
            d[..9].CopyTo(_kept);
            run.Arithmetic += 64;
            third *= 1.0 + 1.0e-9;
            double noise = 16.0 * RoundingSteps * (size + Math.Max(length[1], Math.Max(length[0], length[2])));
            double rest = third * half * half * half * Remainder;
            if (!double.IsFinite(rest))
            {
                return null;
            }
            // (A piece with a point as far as the largest found, but for what three halvings leave of the rest, can't be
            // bounded under it: its polynomial's, without the halvings)
            if (!(Math.Max(sampled, Math.Max(length[1], Math.Max(length[0], length[2]))) + rest / 512.0 + noise <= best))
            {
                return Outcome.Unsettled;
            }
            return Within(run, d[..9], start, end, rest, noise, best, Halvings) ? Outcome.Proved : Outcome.Unsettled;
        }

        // Whether no point of the parabola through the three vectors (at the two ends and the middle of [start, end], read
        // from the poles) is longer than best less the rest (what the piece's third derivative may add) and the noise; or,
        // where that isn't so and it looks to be enough, the same of its two halves, each through its own middle and its
        // rest an eighth
        private const int Halvings = 3;

        private bool Within(Run run, ReadOnlySpan<double> d, double start, double end, double rest, double noise, double best, int halvings)
        {
            Span<double> lengths = stackalloc double[3];
            for (int j = 0; j < 3; j++)
            {
                lengths[j] = Math.Sqrt(d[3 * j] * d[3 * j] + d[3 * j + 1] * d[3 * j + 1] + d[3 * j + 2] * d[3 * j + 2]);
            }
            // (The parabola is no shorter than its three vectors: where they don't fit under, it isn't asked)
            double ends = Math.Max(lengths[1], Math.Max(lengths[0], lengths[2])), whole = ends;
            if (ends + rest + noise <= best)
            {
                whole = Parabola(d, 0, 1, 2, best - rest - noise);
                if (whole + rest + noise <= best)
                {
                    return true;
                }
            }
            if (halvings == 0 || !(ends + 0.25 * (whole - ends) + 0.125 * rest + noise <= best))
            {
                return false;
            }
            double middle = 0.5 * (start + end);
            Span<double> half = stackalloc double[9];
            d[..3].CopyTo(half);
            d.Slice(3, 3).CopyTo(half[6..]);
            if (!Local(run, 0.5 * (start + middle), out half[3], out half[4], out half[5], out _, out _)
                || !Within(run, half, start, middle, 0.125 * rest, noise, best, halvings - 1))
            {
                return false;
            }
            d.Slice(3, 3).CopyTo(half);
            d.Slice(6, 3).CopyTo(half[6..]);
            return Local(run, 0.5 * (middle + end), out half[3], out half[4], out half[5], out _, out _)
                   && Within(run, half, middle, end, 0.125 * rest, noise, best, halvings - 1);
        }

        /// <summary>
        /// Whether no point of the piece [start, end] lies further than the larger of best and largest (the distance at the
        /// piece's middle, the curves' own), but for the rounding of the points.
        /// </summary>
        public Outcome Settles(Run run, double start, double end, double best, out double largest, out double where)
        {
            _ready = _known = false;
            largest = 0.0;
            double middle = 0.5 * (start + end), half = 0.5 * (end - start);
            where = middle;
            if (!(half > 0.0 && middle > start && middle < end))
            {
                return Outcome.Unsettled;
            }
            Span<double> d = stackalloc double[15], length = stackalloc double[5], us = stackalloc double[3], vs = stackalloc double[3];
            // The middle from the curves themselves
            run.Distances++;
            Point3D curveMiddle = _curve.Value(middle);
            Point2D onMiddle = _on.Value(Math.Clamp(middle, _low, _high));
            Point3D surfaceMiddle = _surface.Value(onMiddle.X, onMiddle.Y);
            d[3] = curveMiddle.X - surfaceMiddle.X;
            d[4] = curveMiddle.Y - surfaceMiddle.Y;
            d[5] = curveMiddle.Z - surfaceMiddle.Z;
            length[1] = Math.Sqrt(d[3] * d[3] + d[4] * d[4] + d[5] * d[5]);
            if (!double.IsFinite(length[1]) || global::Kerf.Engine.Foundation.Precision.IsInfinite(surfaceMiddle.X)
                || global::Kerf.Engine.Foundation.Precision.IsInfinite(surfaceMiddle.Y) || global::Kerf.Engine.Foundation.Precision.IsInfinite(surfaceMiddle.Z))
            {
                return Outcome.NotFinite;
            }
            largest = length[1];
            (us[1], vs[1]) = (onMiddle.X, onMiddle.Y);
            if (!Curve(start, middle, end, curveMiddle) || !On(start, middle, end, onMiddle))
            {
                return Outcome.Unsettled;
            }
            double size = Math.Abs(curveMiddle.X) + Math.Abs(curveMiddle.Y) + Math.Abs(curveMiddle.Z);
            size = Math.Max(size, _poles3 is null ? 0.0 : _size3);
            double third = _poles3 is null ? 0.0 : _third3;
            Cell? cell = null;
            double shiftU = 0.0, shiftV = 0.0;
            if (_net is null)
            {
                third += _planeU * _u3 + _planeV * _v3;
            }
            else
            {
                cell = CellAt(us[1], vs[1], out shiftU, out shiftV);
                if (cell is null)
                {
                    return Outcome.Unsettled;
                }
                SurfaceAt(cell, us[1] - shiftU, vs[1] - shiftV, out double x, out double y, out double z);
                if (!(Math.Abs(x - surfaceMiddle.X) + Math.Abs(y - surfaceMiddle.Y) + Math.Abs(z - surfaceMiddle.Z) <= Check * cell.Size))
                {
                    return Outcome.Unsettled;
                }
                size = Math.Max(size, cell.Size);
                third += cell.UUU * _u1 * _u1 * _u1 + 3.0 * cell.UUV * _u1 * _u1 * _v1 + 3.0 * cell.UVV * _u1 * _v1 * _v1 + cell.VVV * _v1 * _v1 * _v1
                         + 3.0 * (cell.UU * _u1 * _u2 + cell.UV * (_u1 * _v2 + _u2 * _v1) + cell.VV * _v1 * _v2) + cell.U * _u3 + cell.V * _v3;
            }
            (_cell, _shiftU, _shiftV, _size) = (cell, shiftU, shiftV, size);
            // The two ends from the poles
            for (int j = 0; j < 3; j += 2)
            {
                if (!Local(run, j == 0 ? start : end, out d[3 * j], out d[3 * j + 1], out d[3 * j + 2], out us[j], out vs[j]))
                {
                    return Outcome.Unsettled;
                }
                length[j] = Math.Sqrt(d[3 * j] * d[3 * j] + d[3 * j + 1] * d[3 * j + 1] + d[3 * j + 2] * d[3 * j + 2]);
            }
            if (cell is not null
                && (!Stays(cell.ULow, cell.UHigh, us[0] - shiftU, us[1] - shiftU, us[2] - shiftU, _uOneWay, _u1, half)
                    || !Stays(cell.VLow, cell.VHigh, vs[0] - shiftV, vs[1] - shiftV, vs[2] - shiftV, _vOneWay, _v1, half)))
            {
                return Outcome.Unsettled;
            }
            (_ready, _readyStart, _readyEnd) = (true, start, end);
            run.Arithmetic += 64;
            // Rounding: the points' own (the ends', read from poles of that size), and the bound's arithmetic
            third *= 1.0 + 1.0e-9;
            double noise = 16.0 * RoundingSteps * (size + Math.Max(largest, Math.Max(length[0], length[2])));
            double rest = third * half * half * half * Remainder;
            if (!double.IsFinite(rest))
            {
                return Outcome.Unsettled;
            }
            double reach = Math.Max(best, largest);
            double whole = Parabola(d, 0, 1, 2, reach - rest - noise);
            if (whole + rest + noise <= reach)
            {
                return Outcome.Proved;
            }
            // Its two halves, each from its own middle, where that looks to be enough
            if (!(Math.Max(largest, Math.Max(length[0], length[2])) + 0.25 * (whole - Math.Max(length[0], length[2])) + 0.125 * rest + noise <= reach))
            {
                return Outcome.Unsettled;
            }
            for (int j = 3; j < 5; j++)
            {
                if (!Local(run, j == 3 ? 0.5 * (start + middle) : 0.5 * (middle + end), out d[3 * j], out d[3 * j + 1], out d[3 * j + 2], out _, out _))
                {
                    return Outcome.Unsettled;
                }
            }
            return Parabola(d, 0, 3, 1, reach - 0.125 * rest - noise) + 0.125 * rest + noise <= reach
                   && Parabola(d, 1, 4, 2, reach - 0.125 * rest - noise) + 0.125 * rest + noise <= reach
                ? Outcome.Proved : Outcome.Unsettled;
        }

        // No point of the parabola through three vectors (at -1, 0 and 1: the vectors numbered low, middle and high of d)
        // is longer than this. Its squared length is a polynomial of degree 4, which is no larger on an interval than the
        // largest of its five Bernstein coefficients there: those of [-1, 0] and of [0, 1], each halved up to three times
        // (the coefficients close on the polynomial with every halving) while they stand above the length that is enough
        private static double Parabola(ReadOnlySpan<double> d, int low, int middle, int high, double enough)
        {
            double c0 = 0.0, c1 = 0.0, c2 = 0.0, c3 = 0.0, c4 = 0.0;
            for (int c = 0; c < 3; c++)
            {
                double m = d[3 * middle + c], b = 0.5 * (d[3 * high + c] - d[3 * low + c]), a = 0.5 * (d[3 * high + c] + d[3 * low + c]) - m;
                c0 += m * m;
                c1 += 2.0 * m * b;
                c2 += b * b + 2.0 * m * a;
                c3 += 2.0 * b * a;
                c4 += a * a;
            }
            // (Enough, squared and a little under: the rounding of the root and the factor below)
            double under = enough > 0.0 && enough < double.MaxValue ? enough * enough * (1.0 - 1.0e-11) : 0.0;
            double largest = c0;
            for (int side = 0; side < 2; side++)
            {
                largest = Math.Max(largest, Over(c0, c0 + 0.25 * c1, c0 + 0.5 * c1 + c2 / 6.0, c0 + 0.75 * c1 + 0.5 * c2 + 0.25 * c3, c0 + c1 + c2 + c3 + c4,
                                                 3, under));
                c1 = -c1;
                c3 = -c3;
            }
            // The coefficients' own rounding: a few steps of the largest
            return Math.Sqrt(largest) * (1.0 + 1.0e-12);
        }

        // The largest Bernstein coefficient of a polynomial of degree 4 over an interval, or over its halves (de
        // Casteljau's) where that is above what is enough and halvings are left
        private static double Over(double b0, double b1, double b2, double b3, double b4, int halvings, double enough)
        {
            double top = Math.Max(Math.Max(Math.Max(b0, b1), Math.Max(b2, b3)), b4);
            if (halvings == 0 || top <= enough || !double.IsFinite(top))
            {
                return top;
            }
            double l1 = 0.5 * (b0 + b1), m1 = 0.5 * (b1 + b2), r1 = 0.5 * (b2 + b3), s1 = 0.5 * (b3 + b4);
            double l2 = 0.5 * (l1 + m1), m2 = 0.5 * (m1 + r1), r2 = 0.5 * (r1 + s1);
            double l3 = 0.5 * (l2 + m2), r3 = 0.5 * (m2 + r2);
            double middle = 0.5 * (l3 + r3);
            return Math.Max(Over(b0, l1, l2, l3, middle, halvings - 1, enough), Over(middle, r3, r2, s1, b4, halvings - 1, enough));
        }

    }

    private sealed class Polynomial
    {
        public enum Outcome { Proved, NotPolynomial, NotFinite }

        // The largest degree taken: past it a piece is sampled as before
        private const int MaxDegree = 128;

        private readonly int _n;
        private double[] _node = [], _cos = [], _x = [], _y = [], _z = [], _ax = [], _ay = [], _az = [], _weight = [];
        private readonly double _lebesgue;
        private readonly List<(double Low, double LowValue, double High, double HighValue)> _stack = [];

        private Polynomial(int degree)
        {
            _n = degree;
            // The Lebesgue constant of the Chebyshev extrema: under (2 / pi) ln(n) + 1
            _lebesgue = 2.0 / Math.PI * Math.Log(degree) + 1.0;
        }

        // The points and cosines of the degree, made when the first piece needs them
        private void Tables()
        {
            int degree = _n;
            _node = new double[degree + 1];
            _cos = new double[(degree + 1) * (degree + 1)];
            _weight = new double[degree + 1];
            for (int j = 0; j <= degree; j++)
            {
                _node[j] = Math.Cos(Math.PI * j / degree);
                _weight[j] = ((j & 1) == 0 ? 1.0 : -1.0) * (j == 0 || j == degree ? 0.5 : 1.0);
                for (int k = 0; k <= degree; k++)
                {
                    _cos[j * (degree + 1) + k] = Math.Cos(Math.PI * ((long)j * k % (2 * degree)) / degree);
                }
            }
            _node[0] = 1.0;
            _node[degree] = -1.0;
            _x = new double[degree + 1];
            _y = new double[degree + 1];
            _z = new double[degree + 1];
            _ax = new double[degree + 1];
            _ay = new double[degree + 1];
            _az = new double[degree + 1];
        }

        /// <summary>The points a piece takes: its degree and one.</summary>
        public int Points => _n + 1;

        // The polynomial pieces of this measure, or null where the distance isn't polynomial between the breaks and lines
        public static Polynomial? For(CurveAdaptorBase curve, Curve2DAdaptorBase onSurface, SurfaceAdaptorBase surface, double first, double last,
                                      List<double> breaks, in KnotLines uLines, in KnotLines vLines)
        {
            try
            {
                int curveDegree;
                switch (curve.GetType())
                {
                    case CurveKind.Line:
                        curveDegree = 1;
                        break;
                    case CurveKind.BezierCurve when !curve.IsRational:
                        curveDegree = curve.Degree();
                        break;
                    case CurveKind.BSplineCurve when !curve.IsRational && !curve.IsPeriodic && Among(curve.BSpline().Knots, first, last, breaks):
                        curveDegree = curve.Degree();
                        break;
                    default:
                        return null;
                }
                // The curve on the surface is read at t itself only inside its own range
                if (!(Math.Min(onSurface.FirstParameter(), onSurface.LastParameter()) <= first && Math.Max(onSurface.FirstParameter(), onSurface.LastParameter()) >= last))
                {
                    return null;
                }
                int onDegree;
                switch (onSurface.GetType())
                {
                    case CurveKind.Line:
                        onDegree = 1;
                        break;
                    case CurveKind.BezierCurve when !onSurface.IsRational:
                        onDegree = onSurface.Degree();
                        break;
                    case CurveKind.BSplineCurve when !onSurface.IsRational && !onSurface.IsPeriodic && Among(onSurface.BSpline().Knots, first, last, breaks):
                        onDegree = onSurface.Degree();
                        break;
                    default:
                        return null;
                }
                int surfaceDegree;
                switch (surface.GetType())
                {
                    case SurfaceKind.Plane:
                        surfaceDegree = 1;
                        break;
                    case SurfaceKind.BezierSurface when !surface.IsURational && !surface.IsVRational:
                        surfaceDegree = surface.UDegree() + surface.VDegree();
                        break;
                    case SurfaceKind.BSplineSurface when !surface.IsURational && !surface.IsVRational:
                        BSplineSurface spline = surface.BSpline();
                        if (!Lines(spline.UKnots, surface.IsUPeriodic, surface.FirstUParameter(), surface.LastUParameter(), uLines)
                            || !Lines(spline.VKnots, surface.IsVPeriodic, surface.FirstVParameter(), surface.LastVParameter(), vLines))
                        {
                            return null;
                        }
                        surfaceDegree = surface.UDegree() + surface.VDegree();
                        break;
                    default:
                        return null;
                }
                long degree = Math.Max(curveDegree, (long)onDegree * surfaceDegree);
                return degree >= 1 && degree <= MaxDegree ? new Polynomial((int)degree) : null;
            }
            catch (Exception caught) when (Refusal.IsFailure(caught))
            {
                return null;
            }
        }

        // Whether every knot strictly inside the range is among the breaks
        private static bool Among(IReadOnlyList<double> knots, double first, double last, List<double> breaks)
        {
            foreach (double knot in knots)
            {
                if (knot > first && knot < last && breaks.BinarySearch(knot) < 0)
                {
                    return false;
                }
            }
            return true;
        }

        // Whether every knot of the surface strictly inside its range in one direction is among the lines, and the lines
        // recur where the surface does
        private static bool Lines(IReadOnlyList<double> knots, bool periodic, double first, double last, in KnotLines lines)
        {
            if (periodic && !(lines.Period > 0))
            {
                return false;
            }
            double[] inside = lines.Inside ?? [];
            foreach (double knot in knots)
            {
                if (knot > first && knot < last && Array.BinarySearch(inside, knot) < 0)
                {
                    return false;
                }
            }
            return true;
        }

        /// <summary>Whether the last piece proved was stated over what was found already, and a distance that the curves' own
        /// points reach on it.</summary>
        public bool Near { get; private set; }

        public double Sure { get; private set; }

        // The largest distance on the piece [start, end], where, and whether it is proved: no point of the piece lies
        // further than the larger of it and best, but for 1e-12 of it and the rounding of the points
        public Outcome Largest(Run run, double start, double end, double best, Bounded? local, bool known, out double largest, out double where)
        {
            Near = false;
            int n = _n;
            if (_node.Length == 0)
            {
                Tables();
            }
            double middle = 0.5 * (start + end), half = 0.5 * (end - start);
            largest = 0.0;
            where = start;
            double size = 0.0;
            bool allLocal = true;
            for (int j = 0; j <= n; j++)
            {
                run.Tick();
                double t = j == 0 ? end : j == n ? start : middle + half * _node[j];
                // From the poles of the piece's spans where they are known (the check below is the curves' own)
                if (local is not null && (local.Kept(t, out _x[j], out _y[j], out _z[j]) || local.Local(run, t, out _x[j], out _y[j], out _z[j], out _, out _)))
                {
                    size = Math.Max(size, local.Size);
                }
                else
                {
                    allLocal = false;
                    if (!run.Difference(t, out _x[j], out _y[j], out _z[j], out double pointSize))
                    {
                        where = t;
                        return Outcome.NotFinite;
                    }
                    size = Math.Max(size, pointSize);
                }
                double d = Math.Sqrt(_x[j] * _x[j] + _y[j] * _y[j] + _z[j] * _z[j]);
                if (d > largest)
                {
                    largest = d;
                    where = t;
                }
            }
            // The rounding of the polynomial: the points' own (a difference of points of that size), carried by the
            // interpolation
            double noise = _lebesgue * RoundingSteps * (size + largest);

            // The check: a point off the Chebyshev ones, by the barycentric formula (not where every point was read from
            // poles known to be the curves' own: the polynomial is then the poles')
            if (!known || !allLocal)
            {
                const double at = 0.3141592653589793;
                double sum = 0.0, sx = 0.0, sy = 0.0, sz = 0.0;
                for (int j = 0; j <= n; j++)
                {
                    double w = _weight[j] / (at - _node[j]);
                    sum += w;
                    sx += w * _x[j];
                    sy += w * _y[j];
                    sz += w * _z[j];
                }
                run.Arithmetic += n + 1;
                double t = middle + half * at;
                if (!run.Difference(t, out double cx, out double cy, out double cz, out _))
                {
                    where = t;
                    return Outcome.NotFinite;
                }
                double ex = sx / sum - cx, ey = sy / sum - cy, ez = sz / sum - cz;
                double off = Math.Sqrt(ex * ex + ey * ey + ez * ez), d = Math.Sqrt(cx * cx + cy * cy + cz * cz);
                if (!(off <= 8.0 * noise + 1.0e-11 * largest))
                {
                    return Outcome.NotPolynomial;
                }
                if (d > largest)
                {
                    largest = d;
                    where = t;
                }
            }

            // Within the Lebesgue constant of the points' largest: nothing of the piece passes what is found already
            if (_lebesgue * largest + noise <= best)
            {
                return Outcome.Proved;
            }

            // The Chebyshev coefficients (the first and last halved), and the bounds they give
            double all = 0.0, second = 0.0;
            for (int k = 0; k <= n; k++)
            {
                double x = 0.5 * (_x[0] + ((k & 1) == 0 ? _x[n] : -_x[n])), y = 0.5 * (_y[0] + ((k & 1) == 0 ? _y[n] : -_y[n])),
                       z = 0.5 * (_z[0] + ((k & 1) == 0 ? _z[n] : -_z[n]));
                int row = k * (n + 1);
                for (int j = 1; j < n; j++)
                {
                    double c = _cos[row + j];
                    x += c * _x[j];
                    y += c * _y[j];
                    z += c * _z[j];
                }
                double scale = (k == 0 || k == n ? 1.0 : 2.0) / n;
                _ax[k] = x * scale;
                _ay[k] = y * scale;
                _az[k] = z * scale;
                double length = Math.Sqrt(_ax[k] * _ax[k] + _ay[k] * _ay[k] + _az[k] * _az[k]);
                all += length;
                // |T_k''| is at most k^2 (k^2 - 1) / 3 on [-1, 1]
                second += length * ((double)k * k * ((double)k * k - 1.0) / 3.0);
            }
            run.Arithmetic += (long)(n + 1) * (n + 1);
            if (all + noise <= best)
            {
                return Outcome.Proved;
            }

            // Halving: an interval is settled where its bound (the larger end and the second derivative's share) is within
            // the largest met; the polynomial's own values stand for the points'
            _stack.Clear();
            double previous = 1.0, previousValue = Math.Sqrt(_x[0] * _x[0] + _y[0] * _y[0] + _z[0] * _z[0]);
            for (int j = 1; j <= n; j++)
            {
                double value = Math.Sqrt(_x[j] * _x[j] + _y[j] * _y[j] + _z[j] * _z[j]);
                _stack.Add((_node[j], value, previous, previousValue));
                previous = _node[j];
                previousValue = value;
            }
            int steps = 0;
            // The largest bound an interval was settled by: no point of the polynomial passes it
            double ceiling = 0.0;
            while (_stack.Count > 0)
            {
                (double low, double lowValue, double high, double highValue) = _stack[^1];
                _stack.RemoveAt(_stack.Count - 1);
                double width = high - low;
                double reach = Math.Max(Math.Max(largest, best), 0.0);
                double bound = Math.Max(lowValue, highValue) + second * width * width / 8.0;
                if (bound <= reach * (1.0 + 1.0e-12) + noise)
                {
                    ceiling = Math.Max(ceiling, bound);
                    continue;
                }
                double at = 0.5 * (low + high);
                if (!(at > low && at < high) || ++steps > 100_000)
                {
                    // Not settled within the steps given (a polynomial no bound of this kind closes on): not proved
                    return Outcome.NotPolynomial;
                }
                run.Tick();
                // Clenshaw's sum
                double bx1 = 0.0, bx2 = 0.0, by1 = 0.0, by2 = 0.0, bz1 = 0.0, bz2 = 0.0, twice = 2.0 * at;
                for (int k = n; k >= 1; k--)
                {
                    double bx = _ax[k] + twice * bx1 - bx2, by = _ay[k] + twice * by1 - by2, bz = _az[k] + twice * bz1 - bz2;
                    bx2 = bx1;
                    bx1 = bx;
                    by2 = by1;
                    by1 = by;
                    bz2 = bz1;
                    bz1 = bz;
                }
                double vx = _ax[0] + at * bx1 - bx2, vy = _ay[0] + at * by1 - by2, vz = _az[0] + at * bz1 - bz2;
                run.Arithmetic += n;
                double here = Math.Sqrt(vx * vx + vy * vy + vz * vz);
                if (here > largest)
                {
                    largest = here;
                    where = middle + half * at;
                }
                _stack.Add((low, lowValue, at, here));
                _stack.Add((at, here, high, highValue));
            }
            // What is stated of the piece, where it passes what is found already, is its bound: what the halving settled
            // it by (within 1e-12 of the largest met, and the rounding) and the rounding of the polynomial against the
            // curves' own points. So no point of the piece, evaluated however, reads over the measure
            double stated = Math.Max(ceiling, largest) + 2.0 * noise;
            if (stated > best)
            {
                // (Near: the piece may hold the largest distance of all. A distance of the curves' own no smaller than
                // Sure lies on it)
                Near = true;
                Sure = largest - 2.0 * noise;
                largest = stated;
            }
            return Outcome.Proved;
        }
    }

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

        // The proved pieces in a row (decision 99803)
        public readonly List<(double Start, double Width, int After, bool Sampled)> Row = [];

        public void Tick()
        {
            if ((++_ticks & 255) == 0)
            {
                Cancellation.ThrowIfRequested();
            }
        }

        // The work done (decision 99801): distances evaluated (a point of each curve and of the surface), points of the
        // curve on the surface alone (the searches for crossings), and steps of arithmetic on a piece's polynomial
        public long Distances, Locations, Arithmetic, Locals, Pieces, Proved, Refused;

        public Point2D On(double t)
        {
            Locations++;
            return onSurface.Value(Math.Clamp(t, _low, _high));
        }

        public double DistanceAt(double t, Point2D uv)
        {
            Distances++;
            return SameParameterDeviation.DistanceAt(curve, surface, t, uv);
        }

        public double Distance(double t)
        {
            Distances++;
            return SameParameterDeviation.DistanceAt(curve, surface, t, onSurface.Value(Math.Clamp(t, _low, _high)));
        }

        // C(t) - S(c(t)) as a vector, and the size of the point (for the rounding of the difference); false where it
        // isn't finite
        public bool Difference(double t, out double x, out double y, out double z, out double size)
        {
            Distances++;
            Point3D p = curve.Value(t);
            Point2D uv = onSurface.Value(Math.Clamp(t, _low, _high));
            Point3D q = surface.Value(uv.X, uv.Y);
            x = p.X - q.X;
            y = p.Y - q.Y;
            z = p.Z - q.Z;
            size = Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z);
            return double.IsFinite(x) && double.IsFinite(y) && double.IsFinite(z) && !global::Kerf.Engine.Foundation.Precision.IsInfinite(q.X)
                   && !global::Kerf.Engine.Foundation.Precision.IsInfinite(q.Y) && !global::Kerf.Engine.Foundation.Precision.IsInfinite(q.Z);
        }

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
                // Kerf (decision 99803): where the curve on the surface is a straight line, the parameter at which it
                // leaves its cell is known but for rounding, and so is which way each middle of the bisection falls that
                // lies further from it than the rounding: those middles aren't evaluated. The bisection is the same,
                // middle for middle, and ends at the same pair, which is evaluated to make sure
                bool straight = Leaves(uLines, vLines, from, fromCell, to, out double leaves, out double band);
                double low = from, high = to;
                bool lowTold = true, highTold = true;
                (long U, long V) highCell = toCell;
                for (int i = 0; i < 60 && high - low > 1.0e-15 * Math.Max(Math.Abs(high), 1.0); i++)
                {
                    double middle = 0.5 * (low + high);
                    if (middle <= low || middle >= high)
                    {
                        break;
                    }
                    if (straight && middle < leaves - band)
                    {
                        low = middle;
                        lowTold = false;
                    }
                    else if (straight && middle > leaves + band)
                    {
                        high = middle;
                        highTold = false;
                    }
                    else
                    {
                        (long U, long V) cell = CellAt(uLines, vLines, middle);
                        if (cell == fromCell)
                        {
                            low = middle;
                            lowTold = true;
                        }
                        else
                        {
                            high = middle;
                            highTold = true;
                            highCell = cell;
                        }
                    }
                }
                if (!highTold)
                {
                    highCell = CellAt(uLines, vLines, high);
                }
                if ((!highTold && highCell == fromCell) || (!lowTold && CellAt(uLines, vLines, low) != fromCell))
                {
                    // Not as foretold: the bisection as it is with every middle evaluated, and no more foretelling
                    _straight = -1;
                    low = from;
                    high = to;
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
                    highCell = CellAt(uLines, vLines, high);
                }
                found.Add((low, high, true));
                from = high;
                fromCell = highCell;
            }
        }

        // Whether the curve on the surface is straight between its knots and read at the parameter itself (0 not yet
        // known, 1 a line, 2 a B-spline of degree 1 that isn't rational, -1 neither); the knots of the second; and, of the
        // span at hand, its ends, a point and the speeds
        private int _straight;
        private NCollection_Array1<double>? _straightKnots;
        private double _lineFrom = double.NaN, _lineTo = double.NaN, _lineAt, _lineU, _lineV, _speedU, _speedV;

        // Where a straight curve on the surface leaves the cell it is in at from, going to to, and how far from there the
        // rounding of its points and of the lines may move it; false where it isn't straight from the one to the other or
        // doesn't leave the cell between the two
        private bool Leaves(in KnotLines uLines, in KnotLines vLines, double from, (long U, long V) fromCell, double to, out double leaves, out double band)
        {
            leaves = band = 0.0;
            if (_straight < 0)
            {
                return false;
            }
            if (!(from >= _lineFrom && to <= _lineTo))
            {
                try
                {
                    if (_straight == 0)
                    {
                        _straight = -1;
                        if (((object)onSurface).GetType() != typeof(CurveAdaptor2D))
                        {
                            return false;
                        }
                        CurveKind kind = onSurface.GetType();
                        if (kind == CurveKind.BSplineCurve && !onSurface.IsRational && !onSurface.IsPeriodic && onSurface.Degree() == 1)
                        {
                            _straightKnots = onSurface.BSpline().InternalKnots();
                            _straight = 2;
                        }
                        else if (kind == CurveKind.Line)
                        {
                            _straight = 1;
                        }
                        else
                        {
                            return false;
                        }
                    }
                    double spanFrom = double.NegativeInfinity, spanTo = double.PositiveInfinity;
                    if (_straight == 2)
                    {
                        // The span of the knots that holds both
                        NCollection_Array1<double> knots = _straightKnots!;
                        int low = knots.Lower(), high = knots.Upper();
                        if (!(high > low && from >= knots.Value(low) && to <= knots.Value(high)))
                        {
                            return false;
                        }
                        while (high - low > 1)
                        {
                            int middle = (low + high) >> 1;
                            if (knots.Value(middle) <= from)
                            {
                                low = middle;
                            }
                            else
                            {
                                high = middle;
                            }
                        }
                        (spanFrom, spanTo) = (knots.Value(low), knots.Value(high));
                        if (!(to <= spanTo && spanTo > spanFrom))
                        {
                            return false;
                        }
                    }
                    double at = 0.5 * (from + to);
                    if (!double.IsFinite(at))
                    {
                        return false;
                    }
                    Locations++;
                    onSurface.D1(at, out Point2D point, out Vector2D speed);
                    if (!double.IsFinite(point.X + point.Y + speed.X + speed.Y))
                    {
                        return false;
                    }
                    (_lineFrom, _lineTo, _lineAt, _lineU, _lineV, _speedU, _speedV) = (spanFrom, spanTo, at, point.X, point.Y, speed.X, speed.Y);
                }
                catch (Exception caught) when (Refusal.IsFailure(caught))
                {
                    _straight = -1;
                    return false;
                }
            }
            if (!(from >= _low && to <= _high) || !uLines.Bounds(fromCell.U, out double lowU, out double highU)
                || !vLines.Bounds(fromCell.V, out double lowV, out double highV))
            {
                return false;
            }
            const double rounding = 8 * 2.220446049250313e-16;
            double span = Math.Max(Math.Max(Math.Abs(from), Math.Abs(to)), Math.Abs(_lineAt));
            leaves = double.PositiveInfinity;
            for (int way = 0; way < 2; way++)
            {
                double speed = way == 0 ? _speedU : _speedV, here = way == 0 ? _lineU : _lineV;
                double bound = speed > 0.0 ? (way == 0 ? highU : highV) : (way == 0 ? lowU : lowV);
                if (speed == 0.0 || double.IsInfinity(bound))
                {
                    continue;
                }
                double there = _lineAt + (bound - here) / speed;
                if (!double.IsFinite(there))
                {
                    return false;
                }
                band = Math.Max(band, rounding * (span + Math.Abs(there) + (Math.Abs(bound) + Math.Abs(here) + Math.Abs(_lineAt * speed)) / Math.Abs(speed)));
                leaves = Math.Min(leaves, there);
            }
            return leaves >= from - band && leaves <= to + band;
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

        // The values a cell lies between (the two the same for a line's own cell; infinite where no line bounds it);
        // false for the cell of no number
        public bool Bounds(long cell, out double low, out double high)
        {
            low = double.NegativeInfinity;
            high = double.PositiveInfinity;
            if (lines is null || lines.Length == 0)
            {
                return true;
            }
            if (cell == Nowhere)
            {
                return false;
            }
            long count = 2L * lines.Length, turns = period > 0 ? (cell - 1 >= 0 ? (cell - 1) / count : -((count - cell) / count)) : 0;
            long local = cell - count * turns;
            if (local < 0 || local > count)
            {
                return false;
            }
            double shift = turns * period;
            if ((local & 1) == 1)
            {
                low = high = lines[(local - 1) / 2] + shift;
                return true;
            }
            long j = local / 2;
            if (j >= 1)
            {
                low = lines[j - 1] + shift;
            }
            if (j < lines.Length)
            {
                high = lines[j] + shift;
            }
            else if (period > 0)
            {
                high = lines[0] + period + shift;
            }
            return true;
        }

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

    // The 3D curve's knots inside (first, last): every knot of a B-spline, however smooth the curve is there (decision
    // 83401: its intervals of continuity CN are one interval at degree 5 and up with simple knots), or the breaks of a
    // curve built on one
    private static void AddBreaks(List<double> breaks, CurveAdaptorBase curve, double first, double last)
    {
        int count;
        try
        {
            count = curve.NbIntervals(KnotSpans.EveryKnot);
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
        curve.Intervals(intervals, KnotSpans.EveryKnot);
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
            count = curve.NbIntervals(KnotSpans.EveryKnot);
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
        curve.Intervals(intervals, KnotSpans.EveryKnot);
        for (int i = 1; i <= count + 1; i++)
        {
            double t = intervals[i];
            if (t > first && t < last)
            {
                breaks.Add(t);
            }
        }
    }

    // The surface's interior knot lines in one direction (where it is less smooth than the continuity given, or every one), and the seam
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
