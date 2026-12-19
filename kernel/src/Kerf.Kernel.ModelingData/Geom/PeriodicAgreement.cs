// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Geometry;

/// <summary>
/// Kerf (decision 95701): where a B-spline and its periodic form (SetPeriodic, SetUPeriodic, SetVPeriodic) are compared,
/// and at which parameters. The periodic form keeps the knots inside the range and the poles up to the periodic count,
/// so it can differ only on the spans whose basis reaches the dropped poles or the wrapped knots: the last p + 1 and the
/// first p + 1 spans of the range. The middle span is checked too, so that a periodic form whose poles were numbered
/// from another place (every interior span different) can't pass. Each span is sampled at 2p + 1 Chebyshev points of
/// its interval, the fewest that settle a polynomial of degree 2p: the difference of two rational spans of degree p,
/// N1·D2 − N2·D1, is one, whose largest value on the span is at most Λ times its largest at those points,
/// Λ ≤ (2/π)·ln(2p + 1) + 1 (2.0 at degree 2, 2.9 at degree 9). So where every point agrees within ε, the spans agree
/// everywhere within Λ·(wmax/wmin)²·ε, wmax/wmin the ratio of the largest weight to the smallest (the denominators
/// lie between them); for a surface, Λ is the product of the two directions'.
/// </summary>
internal static class PeriodicAgreement
{
    /// <summary>The span indices (knot index k for the span [k, k + 1]) in [first, last) to check.</summary>
    internal static IEnumerable<int> Spans(int first, int last, int degree)
    {
        int count = last - first;
        int reach = degree + 1;
        for (int k = first; k < last; k++)
        {
            int fromStart = k - first, fromEnd = last - 1 - k;
            if (fromStart < reach || fromEnd < reach || fromStart == count / 2)
            {
                yield return k;
            }
        }
    }

    /// <summary>The number of points a span of this degree is sampled at.</summary>
    internal static int Count(int degree) => 2 * degree + 1;

    /// <summary>The <paramref name="i"/>th of <paramref name="n"/> Chebyshev points of [u0, u1].</summary>
    internal static double Point(double u0, double u1, int i, int n) =>
        0.5 * (u0 + u1) + 0.5 * (u1 - u0) * Math.Cos(Math.PI * (2 * i + 1) / (2 * n));
}
