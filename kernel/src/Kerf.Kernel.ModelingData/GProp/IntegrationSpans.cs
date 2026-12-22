// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Measurement;

/// <summary>
/// Where the adaptive integrations of a face or an edge break their intervals (decision 2978): at every distinct knot of the
/// B-spline that parametrises the direction, whatever its continuity there, and, in a rational span whose weights differ by a
/// large ratio, at points graded geometrically towards the span's ends.
/// </summary>
/// <remarks>
/// Gauss points have no point inside a span they straddle that is short beside its neighbours, and a rational span whose
/// weights differ by R changes within about 1/R of its ends; two Gauss orders that both miss the change agree with each other,
/// so the adaptive estimate, and the confirmation's finer integrations on the same partition, pass a figure the span is left
/// out of (a prism of a cubic with the span 0.995 to 1, 2.3% out; a revolved polyline with a span of 1e-5, 79%). The adaptor's
/// intervals of continuity aren't enough: a cubic's simple knot is C2, and the adaptor calls a knot where the degree exceeds
/// the multiplicity by four or more CN, so even its intervals of CN are one interval on a quintic. The knots are read from the
/// curve or surface itself, through an extrusion's, a revolution's, an offset's and a trimmed curve's or surface's basis.
/// </remarks>
internal static class IntegrationSpans
{
    // A rational span whose weights differ by more than this ratio is graded towards its ends
    private const double GradedFrom = 10.0;

    // The most graded breaks at each end of a span: 1e-17 of a span is below the parameter's resolution
    private const int MostGrades = 17;

    // Breaks nearer than this to each other or to an end are dropped: the integration drops intervals shorter than 1e-12
    private const double Apart = 1e-12;

    /// <summary>The breaks of <paramref name="curve"/> over [<paramref name="first"/>, <paramref name="last"/>], sorted, with
    /// both ends; just the ends where the curve has no spans.</summary>
    /// <remarks>With <paramref name="everyKnot"/>, every distinct knot is kept, however close to the next (decision 3149): a
    /// length's own Gauss loop integrates any interval, and a span of 1e-20 can hold a pole's worth of the curve.</remarks>
    public static double[] OfCurve(Curve3D? curve, double first, double last, bool everyKnot = false)
    {
        var breaks = new List<double>();
        AddCurve(curve, first, last, breaks);
        return Finish(breaks, first, last, everyKnot ? ApartKeeping(curve) : Apart);
    }

    /// <summary>
    /// How near breaks may be and both stay, every distinct knot of <paramref name="curve"/> kept (decision 3149): the usual
    /// 1e-12, or less than half the least gap between its knots where they crowd closer than that (knots k⁸ from 0 put nine
    /// spans and a tenth of the length in [0, 2e-12]), so such knots aren't merged and the Gauss points don't straddle them.
    /// Curves whose knots are 2e-12 or more apart get 1e-12, as before.
    /// </summary>
    internal static double ApartKeeping(Curve3D? curve) => Math.Min(Apart, LeastKnotGap(curve) / 2);

    /// <summary>The least positive gap between consecutive values of <paramref name="sorted"/> (infinity if none), halved and
    /// capped at the usual 1e-12: how near the breaks of curves already kept by <see cref="ApartKeeping(Curve3D?)"/> may come.</summary>
    internal static double ApartKeeping(ReadOnlySpan<double> sorted)
    {
        double least = double.PositiveInfinity;
        for (int i = 1; i < sorted.Length; i++)
        {
            double gap = sorted[i] - sorted[i - 1];
            if (gap > 0 && gap < least)
            {
                least = gap;
            }
        }

        return Math.Min(Apart, least / 2);
    }

    private static double LeastKnotGap(Curve3D? curve)
    {
        switch (curve)
        {
            case BSplineCurve3D b:
            {
                double least = double.PositiveInfinity;
                // Knots copies the knots each time it is read: read once (decision 89402; a pcurve of very many knots
                // took the square of that here)
                var knots = b.Knots;
                for (int i = 1; i < knots.Count; i++)
                {
                    least = Math.Min(least, knots[i] - knots[i - 1]);
                }

                return least;
            }
            case TrimmedCurve3D t:
                return LeastKnotGap(t.BasisCurve);
            case OffsetCurve3D o:
                return LeastKnotGap(o.BasisCurve);
            default:
                return double.PositiveInfinity;
        }
    }

    /// <summary>
    /// The breaks of the curve an adaptor stands for over its range (decision 2986): of its 3D curve, an edge's included, or
    /// its intervals of CN where it has none (an edge known only by its pcurve), merged with those intervals either way.
    /// </summary>
    /// <remarks>With <paramref name="everyKnot"/>, every distinct knot of the 3D curve is kept, as
    /// <see cref="OfCurve(Curve3D?, double, double, bool)"/>.</remarks>
    public static double[] Of(Kerf.Engine.Geometry.Adaptors.CurveAdaptorBase c, bool everyKnot = false)
    {
        double first = c.FirstParameter(), last = c.LastParameter();
        int n = c.NbIntervals(Continuity.CN);
        var cn = new Kerf.Engine.NCollection_Array1<double>(1, n + 1);
        if (n > 1)
        {
            c.Intervals(cn, Continuity.CN);
        }
        else
        {
            cn[1] = first;
            cn[2] = last;
        }

        Curve3D? curve = c switch
        {
            Kerf.Engine.Geometry.Adaptors.TransformedCurve t when t.Is3DCurve() => t.GeomCurve(),
            Kerf.Engine.Geometry.Adaptors.CurveAdaptor a => a.Curve(),
            _ => null,
        };
        if (curve is null)
        {
            return cn.AsSpan().ToArray();
        }

        double apart = everyKnot ? ApartKeeping(curve) : Apart;
        return Merge(cn.AsSpan(), OfCurve(curve, first, last, everyKnot), apart);
    }

    /// <summary>The breaks of a 2D <paramref name="curve"/> (a pcurve) over [<paramref name="first"/>, <paramref name="last"/>].</summary>
    /// <remarks>With <paramref name="everyKnot"/>, every distinct knot is kept, as the 3D curve's (decision 3156).</remarks>
    public static double[] OfCurve(Curve2D? curve, double first, double last, bool everyKnot = false)
    {
        var breaks = new List<double>();
        AddCurve(curve, first, last, breaks);
        return Finish(breaks, first, last, everyKnot ? ApartKeeping(curve) : Apart);
    }

    /// <summary>As <see cref="ApartKeeping(Curve3D?)"/>, for a pcurve (decision 3156).</summary>
    internal static double ApartKeeping(Curve2D? curve) => Math.Min(Apart, LeastKnotGap(curve) / 2);

    private static double LeastKnotGap(Curve2D? curve)
    {
        switch (curve)
        {
            case BSplineCurve2D b:
            {
                double least = double.PositiveInfinity;
                // Knots copies the knots each time it is read: read once (decision 89402; a pcurve of very many knots
                // took the square of that here)
                var knots = b.Knots;
                for (int i = 1; i < knots.Count; i++)
                {
                    least = Math.Min(least, knots[i] - knots[i - 1]);
                }

                return least;
            }
            case TrimmedCurve2D t:
                return LeastKnotGap(t.BasisCurve);
            case OffsetCurve2D o:
                return LeastKnotGap(o.BasisCurve);
            default:
                return double.PositiveInfinity;
        }
    }

    /// <summary>The breaks of <paramref name="surface"/> in U (<paramref name="isU"/>) or V over [<paramref name="first"/>,
    /// <paramref name="last"/>].</summary>
    /// <remarks>With <paramref name="everyKnot"/>, every distinct knot is kept, however close to the next (decision 3152):
    /// the gap below which breaks merge is <see cref="ApartKeeping(Surface?, bool)"/>.</remarks>
    public static double[] OfSurface(Surface? surface, bool isU, double first, double last, bool everyKnot = false)
    {
        var breaks = new List<double>();
        AddSurface(surface, isU, first, last, breaks);
        return Finish(breaks, first, last, everyKnot ? ApartKeeping(surface, isU) : Apart);
    }

    /// <summary>
    /// How near a surface's breaks in U (<paramref name="isU"/>) or V may come and both stay (decision 3152): as
    /// <see cref="ApartKeeping(Curve3D?)"/>, the usual 1e-12, or less than half the least gap between the knots of the
    /// surface (or of the basis surface or curve its parametrization in that direction comes from) where they crowd closer.
    /// </summary>
    internal static double ApartKeeping(Surface? surface, bool isU) => Math.Min(Apart, LeastKnotGap(surface, isU) / 2);

    private static double LeastKnotGap(Surface? surface, bool isU)
    {
        switch (surface)
        {
            case BSplineSurface b:
            {
                var knots = isU ? b.UKnots : b.VKnots;
                double least = double.PositiveInfinity;
                for (int i = 1; i < knots.Count; i++)
                {
                    least = Math.Min(least, knots[i] - knots[i - 1]);
                }

                return least;
            }
            case ExtrusionSurface e when isU:
                return LeastKnotGap(e.BasisCurve);
            case RevolutionSurface r when !isU:
                return LeastKnotGap(r.BasisCurve);
            case OffsetSurface o:
                return LeastKnotGap(o.BasisSurface, isU);
            case TrimmedSurface t:
                return LeastKnotGap(t.BasisSurface, isU);
            default:
                return double.PositiveInfinity;
        }
    }

    /// <summary>
    /// The degrees in U and V of a swept or offset surface's parametrisation, from its basis (decision 2979): an extrusion's
    /// curve's in U and 1 in V, a revolution's 2 (its circle) in U and its curve's in V, an offset's or a trimmed surface's
    /// basis's; null for any other surface, whose order OCCT chooses.
    /// </summary>
    public static (int U, int V)? Degrees(Surface? surface) => surface switch
    {
        ExtrusionSurface e => (CurveDegree(e.BasisCurve), 1),
        RevolutionSurface r => (2, CurveDegree(r.BasisCurve)),
        OffsetSurface o => Degrees(o.BasisSurface) ?? OwnDegrees(o.BasisSurface),
        TrimmedSurface t => Degrees(t.BasisSurface) ?? OwnDegrees(t.BasisSurface),
        _ => null,
    };

    private static (int U, int V)? OwnDegrees(Surface surface) => surface switch
    {
        BSplineSurface b => (b.UDegree, b.VDegree),
        BezierSurface z => (z.UDegree, z.VDegree),
        _ => null,
    };

    private static int CurveDegree(Curve3D curve) => curve switch
    {
        BSplineCurve3D b => b.Degree,
        BezierCurve3D z => z.Degree,
        TrimmedCurve3D t => CurveDegree(t.BasisCurve),
        OffsetCurve3D o => CurveDegree(o.BasisCurve) + 1,
        _ => 2,
    };

    /// <summary>The sorted union of <paramref name="a"/> and <paramref name="b"/>, each sorted, without repeats closer than
    /// the integration's least interval (or <paramref name="apart"/>, decision 3149).</summary>
    public static double[] Merge(ReadOnlySpan<double> a, ReadOnlySpan<double> b, double apart = Apart)
    {
        var all = new List<double>(a.Length + b.Length);
        foreach (double x in a)
        {
            all.Add(x);
        }

        foreach (double x in b)
        {
            all.Add(x);
        }

        all.Sort();
        var merged = new List<double>(all.Count);
        foreach (double x in all)
        {
            if (merged.Count == 0 || x - merged[^1] > apart)
            {
                merged.Add(x);
            }
        }

        return [.. merged];
    }

    private static void AddCurve(Curve3D? curve, double first, double last, List<double> breaks)
    {
        switch (curve)
        {
            case BSplineCurve3D b:
                AddSpline(b.KnotSequence, b.Knots, b.Degree, b.IsPeriodic, b.IsRational ? ListRatio(b.Weights) : null, first, last, breaks);
                break;
            case BezierCurve3D z when z.IsRational:
                AddGraded(z.FirstParameter, z.LastParameter, ListRatio(z.Weights)(0, z.Weights.Count - 1), z.Degree, first, last, breaks);
                break;
            case TrimmedCurve3D t:
                AddCurve(t.BasisCurve, first, last, breaks);
                break;
            case OffsetCurve3D o:
                AddCurve(o.BasisCurve, first, last, breaks);
                break;
        }
    }

    private static void AddCurve(Curve2D? curve, double first, double last, List<double> breaks)
    {
        switch (curve)
        {
            case BSplineCurve2D b:
                AddSpline(b.KnotSequence, b.Knots, b.Degree, b.IsPeriodic, b.IsRational ? ListRatio(b.Weights) : null, first, last, breaks);
                break;
            case BezierCurve2D z when z.IsRational:
                AddGraded(z.FirstParameter, z.LastParameter, ListRatio(z.Weights)(0, z.Weights.Count - 1), z.Degree, first, last, breaks);
                break;
            case TrimmedCurve2D t:
                AddCurve(t.BasisCurve, first, last, breaks);
                break;
            case OffsetCurve2D o:
                AddCurve(o.BasisCurve, first, last, breaks);
                break;
        }
    }

    private static void AddSurface(Surface? surface, bool isU, double first, double last, List<double> breaks)
    {
        switch (surface)
        {
            case BSplineSurface b:
            {
                bool rational = b.IsURational || b.IsVRational;
                AddSpline(isU ? b.UKnotSequence : b.VKnotSequence, isU ? b.UKnots : b.VKnots, isU ? b.UDegree : b.VDegree,
                          isU ? b.IsUPeriodic : b.IsVPeriodic, rational ? GridRatio(b.Weights, isU) : null, first, last, breaks);
                break;
            }
            case BezierSurface z when z.IsURational || z.IsVRational:
            {
                int n = isU ? z.Weights.RowCount : z.Weights.ColumnCount;
                AddGraded(0, 1, GridRatio(z.Weights, isU)(0, n - 1), isU ? z.UDegree : z.VDegree, first, last, breaks);
                break;
            }
            case ExtrusionSurface e when isU:
                AddCurve(e.BasisCurve, first, last, breaks);
                break;
            case RevolutionSurface r when !isU:
                AddCurve(r.BasisCurve, first, last, breaks);
                break;
            case OffsetSurface o:
                AddSurface(o.BasisSurface, isU, first, last, breaks);
                break;
            case TrimmedSurface t:
                AddSurface(t.BasisSurface, isU, first, last, breaks);
                break;
        }
    }

    // Every distinct knot (each period's, for a periodic spline), and the graded breaks of each rational span. ratio, where
    // rational, is the ratio of the greatest to the least weight of the poles from to to (inclusive, as the flat knots number
    // them: the span [flat[i], flat[i + 1]] depends on the poles i - degree to i)
    private static void AddSpline(IReadOnlyList<double> flat, IReadOnlyList<double> knots, int degree, bool periodic,
                                  Func<int, int, double>? ratio, double first, double last, List<double> breaks)
    {
        if (knots.Count < 2)
        {
            return;
        }

        if (periodic)
        {
            // One period's knots, shifted over the range; a rational periodic spline is graded by all its weights
            double k0 = knots[0], period = knots[^1] - k0;
            if (!(period > 0))
            {
                return;
            }

            double whole = ratio is null ? 1 : ratio(0, int.MaxValue);
            long from = (long)Math.Floor((Math.Min(first, last) - k0) / period) - 1, to = (long)Math.Ceiling((Math.Max(first, last) - k0) / period) + 1;
            if (to - from > 1000)
            {
                return;
            }

            for (long p = from; p <= to; p++)
            {
                for (int i = 0; i + 1 < knots.Count; i++)
                {
                    double a = knots[i] + p * period, b = knots[i + 1] + p * period;
                    breaks.Add(a);
                    AddGraded(a, b, whole, degree, first, last, breaks);
                }
            }

            return;
        }

        foreach (double k in knots)
        {
            breaks.Add(k);
        }

        if (ratio is null)
        {
            return;
        }

        for (int i = degree; i < flat.Count - degree - 1; i++)
        {
            if (flat[i + 1] > flat[i])
            {
                AddGraded(flat[i], flat[i + 1], ratio(i - degree, i), degree, first, last, breaks);
            }
        }
    }

    // At h 10^-k from each end of [a, b], k = 1 to log10(ratio x degree) + 1 (decision 2978): a rational span's change is
    // within about 1 / (ratio x degree) of an end
    private static void AddGraded(double a, double b, double ratio, int degree, double first, double last, List<double> breaks)
    {
        if (!(ratio > GradedFrom) || !(b > a) || b <= Math.Min(first, last) || a >= Math.Max(first, last))
        {
            return;
        }

        int grades = Math.Min(MostGrades, (int)Math.Ceiling(Math.Log10(ratio * Math.Max(1, degree))) + 1);
        double h = b - a, step = 1;
        for (int k = 1; k <= grades; k++)
        {
            step *= 0.1;
            breaks.Add(a + h * step);
            breaks.Add(b - h * step);
        }
    }

    // The ratio of a curve's poles' weights, from to to
    private static Func<int, int, double> ListRatio(IReadOnlyList<double> weights) => (from, to) =>
    {
        double min = double.PositiveInfinity, max = 0;
        for (int i = Math.Max(0, from); i <= to && i < weights.Count; i++)
        {
            double w = Math.Abs(weights[i]);
            min = Math.Min(min, w);
            max = Math.Max(max, w);
        }

        return min > 0 ? max / min : double.PositiveInfinity;
    };

    // The ratio of a surface's poles' weights over the rows (U) or columns (V) from to to, each whole
    private static Func<int, int, double> GridRatio(Grid<double> weights, bool isU) => (from, to) =>
    {
        int n = isU ? weights.RowCount : weights.ColumnCount, m = isU ? weights.ColumnCount : weights.RowCount;
        double min = double.PositiveInfinity, max = 0;
        for (int i = Math.Max(0, from); i <= to && i < n; i++)
        {
            for (int j = 0; j < m; j++)
            {
                double w = Math.Abs(isU ? weights[i, j] : weights[j, i]);
                min = Math.Min(min, w);
                max = Math.Max(max, w);
            }
        }

        return min > 0 ? max / min : double.PositiveInfinity;
    };

    private static double[] Finish(List<double> breaks, double first, double last, double apart = Apart)
    {
        double lo = Math.Min(first, last), hi = Math.Max(first, last);
        var inside = new List<double>(breaks.Count + 2) { lo };
        breaks.Sort();
        foreach (double x in breaks)
        {
            if (x - inside[^1] > apart && hi - x > apart)
            {
                inside.Add(x);
            }
        }

        inside.Add(hi);
        return [.. inside];
    }
}
