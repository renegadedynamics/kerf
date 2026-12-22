// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

namespace Kerf.Engine.Extrema;

/// <summary>The knots of a periodic B-spline over a parameter range that leaves its first period (decision 83101).</summary>
internal static class KnotsOfRange
{
    private static readonly AsyncLocal<bool> Native = new();

    /// <summary>
    /// For tests: while the scope is open, this execution flow searches such a range as OCCT 8.0.1 does, so that the native
    /// recordings of random ranges can be compared extremum by extremum (as <c>NativeSampledRoots</c>, decision 2423).
    /// Never opened outside a test.
    /// </summary>
    internal static IDisposable NativeScope()
    {
        Native.Value = true;
        return new Closing();
    }

    private sealed class Closing : IDisposable
    {
        public void Dispose() => Native.Value = false;
    }

    /// <summary>Whether the range leaves the first period, whose knots it is moved from by the jump.</summary>
    public static bool Leaves(double jump, bool unrolled) => (unrolled || jump != 0) && !Native.Value;

    /// <summary>
    /// If the range runs past the period of <paramref name="knots"/> that <paramref name="jump"/> moves to it, or starts at
    /// that period's last knot, replaces the knots by those of three periods from there, already moved (so the jump is 0).
    /// Otherwise changes nothing.
    /// </summary>
    /// <remarks>
    /// Three are always enough: the range starts in the first or at the start of the second (the jump of a range that starts
    /// on a whole number of periods below the first knot is one too low), and a curve has no more points than one period's.
    /// </remarks>
    public static bool Unroll(ref NCollection_Array1<double> knots, ref int firstIdx, ref int lastIdx, ref double jump,
        double period, double uinf, double usup, double tol)
    {
        double end = knots[lastIdx] + jump;
        if ((usup <= end + tol && uinf < end - tol) || Precision.IsInfinite(uinf) || Precision.IsInfinite(usup)
            || Native.Value)
        {
            return false;
        }

        const int periods = 3;
        int spans = lastIdx - firstIdx;
        NCollection_Array1<double> all = new(1, (periods * spans) + 1);
        for (int i = 0; i < periods; i++)
        {
            for (int j = 0; j < spans; j++)
            {
                all[(i * spans) + j + 1] = knots[firstIdx + j] + jump + (i * period);
            }
        }

        all[all.Upper()] = knots[lastIdx] + jump + ((periods - 1) * period);
        knots = all;
        firstIdx = all.Lower();
        lastIdx = all.Upper();
        jump = 0.0;
        return true;
    }

    /// <summary>
    /// The parameter of the nearest dip between two neighbouring samples of a range (<paramref name="samples"/> a
    /// span, as the search takes them) whose square distance is under <paramref name="least"/>; null if there is none. The
    /// search looks only round a sample that is nearer than its neighbours, and takes a sharp knot's slope from one side.
    /// </summary>
    public static double? Missed(NCollection_Array1<double> knots, double jump, int firstUsed, int lastUsed, double uinf, double usup,
        int samples, double least, Func<double, double> slope, Func<double, double> square)
    {
        double? found = null;
        for (int idx = firstUsed; idx < lastUsed; idx++)
        {
            double f = idx == firstUsed ? uinf : knots[idx] + jump, l = idx == lastUsed - 1 ? usup : knots[idx + 1] + jump;
            double step = (l - f) / samples, inset = 1e-9 * step;
            for (int i = 0; i < samples; i++)
            {
                double a = f + (step * i) + inset, b = f + (step * (i + 1)) - inset;
                if (!(slope(a) < 0 && slope(b) > 0))
                {
                    continue;
                }

                for (int k = 0; k < 50; k++)
                {
                    double mid = 0.5 * (a + b);
                    (a, b) = slope(mid) < 0 ? (mid, b) : (a, mid);
                }

                double at = 0.5 * (a + b), d = square(at);
                if (d < least)
                {
                    (found, least) = (at, d);
                }
            }
        }

        return found;
    }
}
