// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// The poles of one direction of a B-spline that act over a range of its parameter, as a run of pole indices that wraps
/// round a periodic direction (K-40, decision 12401). The one way the bounds compute it, so a range across a periodic
/// direction's seam, or past its stored period, is bounded by the hull of its poles like any other range.
/// </summary>
/// <remarks>
/// OCCT's GeomBndLib_BSplineSurface finds the poles only for a range inside the stored period, and samples a grid of points
/// for any other: a face across the seam of a periodic surface (u from −0.5 to 0.5, kept as [7.5, 8.5] on [0, 8]) got a box
/// of samples, which the surface bulges past between them. Here a periodic range is moved by whole periods instead: its
/// start into [first, last), its end into (first, last], each with the number of periods it was moved by. A run of a period
/// or more is every pole.
/// </remarks>
internal readonly struct PoleWindow
{
    private PoleWindow(int first, int last, int poleCount)
    {
        First = first;
        Last = last;
        PoleCount = poleCount;
    }

    /// <summary>The first pole of the run; below 1 or past <see cref="PoleCount"/> in a periodic direction, wrapped.</summary>
    public int First { get; }

    /// <summary>The last pole of the run, wrapped alike.</summary>
    public int Last { get; }

    /// <summary>The direction's number of poles.</summary>
    public int PoleCount { get; }

    /// <summary>The index of the run's pole <paramref name="i"/> (from <see cref="First"/> to <see cref="Last"/>) among the poles.</summary>
    public int Pole(int i) => ((i - 1) % PoleCount + PoleCount) % PoleCount + 1;

    /// <summary>All the poles of a direction.</summary>
    public static PoleWindow All(int poleCount) => new(1, poleCount, poleCount);

    /// <summary>
    /// The poles acting over [<paramref name="from"/>, <paramref name="to"/>] of a direction with these knots; null where a
    /// non-periodic direction's range reaches past its knots by more than <paramref name="pTol"/> (the surface is extended
    /// there, beyond its poles' hull).
    /// </summary>
    /// <remarks>
    /// A range inside the knots gives OCCT's poles exactly: the span of a parameter is found by <c>BSplCLib::Hunt</c>, which
    /// takes the span before a knot the parameter falls on (so a range starting on a knot takes one span more, as OCCT's
    /// does), and the span's poles by <c>BSplCLib::PoleIndex</c>.
    /// </remarks>
    public static PoleWindow? Of(NCollection_Array1<double> knots,
                                 NCollection_Array1<int> mults,
                                 int degree,
                                 int poleCount,
                                 bool periodic,
                                 double from,
                                 double to,
                                 double pTol)
    {
        int lo = knots.Lower(), hi = knots.Upper();
        double first = knots[lo], last = knots[hi];
        if (!periodic)
        {
            if (from < first - pTol || to > last + pTol)
            {
                return null;
            }
            int start = PoleIndex(degree, Span(knots, from), false, mults) + 1;
            int end = PoleIndex(degree, Span(knots, to), false, mults) + degree + 1;
            return new PoleWindow(Math.Max(start, 1), Math.Min(end, poleCount), poleCount);
        }

        double period = last - first;
        if (!(period > 0) || to - from >= period - pTol)
        {
            return All(poleCount);
        }
        double fromPeriods = 0, toPeriods = 0;
        if (from >= first - pTol && to <= last + pTol)
        {
            // Within the stored period (to rounding): read there, as OCCT does, however large the parameters are
            (from, to) = (Math.Max(from, first), Math.Min(to, last));
        }
        else
        {
            // The start moved into [first, last) and the end into (first, last], each by a whole number of periods. Where
            // that can't be done faithfully (moving the range would round by more than the parametric tolerance), every
            // pole: their hull holds the whole surface, so the box still holds the range, if less tightly
            double reach = Math.Max(Math.Abs(from), Math.Abs(to));
            if (!double.IsFinite(reach) || Math.BitIncrement(reach) - reach > pTol)
            {
                return All(poleCount);
            }
            fromPeriods = Math.Floor((from - first) / period);
            toPeriods = Math.Ceiling((to - first) / period) - 1;
        }
        // The end's poles are numbered from the start's period: the run is shorter than a period, so the end lies at most one
        // period on, and the arithmetic stays small however far out the range is
        int periodsOn = (int)(toPeriods - fromPeriods);
        int startAt = PoleIndex(degree, Span(knots, from - fromPeriods * period), true, mults) + 1;
        int endAt = PoleIndex(degree, Span(knots, to - toPeriods * period), true, mults) + degree + 1 + periodsOn * poleCount;
        if (endAt - startAt + 1 >= poleCount)
        {
            return All(poleCount);
        }
        return new PoleWindow(startAt, endAt, poleCount);
    }

    // The span of the knots that holds x, by BSplCLib::Hunt (a knot belongs to the span before it), within the knots' spans
    private static int Span(NCollection_Array1<double> knots, double x)
    {
        global::Kerf.Engine.Geometry.Splines.BSplCLib.Hunt(knots, x, out int span);
        return Math.Clamp(span, knots.Lower(), knots.Upper() - 1);
    }

    private static int PoleIndex(int degree, int span, bool periodic, NCollection_Array1<int> mults)
        => global::Kerf.Engine.Geometry.Splines.BSplCLib.PoleIndex(degree, span, periodic, mults);
}
