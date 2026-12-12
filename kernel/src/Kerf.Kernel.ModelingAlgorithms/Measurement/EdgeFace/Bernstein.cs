// Kerf: polynomials in Bernstein form with a bound on their rounding, for the edge–face intersection (decision 89601).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>
/// A polynomial on [0, 1] in Bernstein form, with a twin of magnitudes: each coefficient's rounding is at most
/// <see cref="Gamma"/> times its magnitude, so a sign is taken only where the coefficient exceeds that (decision 89602).
/// Magnitudes are carried to first order (a product's is each factor's magnitude times the other's size, plus its own
/// size), so a small quantity made of small coordinates has a small bound, whatever the size of the coordinates' origin.
/// </summary>
internal sealed class Bernstein
{
    private static readonly double[,] Binomials = MakeBinomials(128);

    /// <summary>Unit round-off of a double.</summary>
    internal const double Unit = 1.1102230246251565e-16;

    internal Bernstein(double[] coefficients, double[] magnitudes)
    {
        Coefficients = coefficients;
        Magnitudes = magnitudes;
    }

    internal double[] Coefficients { get; }

    internal double[] Magnitudes { get; }

    internal int Degree => Coefficients.Length - 1;

    /// <summary>
    /// The factor on a coefficient's magnitude that bounds its rounding: each product's sums gather up to degree + 1 terms,
    /// the piece's poles are one cut (two de Casteljau passes) from the whole piece's, whatever the depth (review 1's N1:
    /// the passes once grew with each halving), and the coordinates' own differences a few more; counted at twice that,
    /// as decision 89602 records.
    /// </summary>
    internal static double Gamma(int degree) => ((6.0 * degree) + 40) * Unit;

    /// <summary>The least and greatest coefficient ratio p_k / q_k, q positive: bounds of the rational function p/q over
    /// the piece, widened by the rounding.</summary>
    internal static (double Min, double Max) RatioBounds(Bernstein p, Bernstein q)
    {
        double gamma = Gamma(Math.Max(p.Degree, q.Degree)), min = double.MaxValue, max = double.MinValue;
        for (int k = 0; k < p.Coefficients.Length; k++)
        {
            double e = gamma * (p.Magnitudes[k] + (Math.Abs(p.Coefficients[k] / q.Coefficients[k]) * q.Magnitudes[k]));
            double qk = q.Coefficients[k] - (gamma * q.Magnitudes[k]);
            if (!(qk > 0))
            {
                return (double.NegativeInfinity, double.PositiveInfinity);
            }

            min = Math.Min(min, (p.Coefficients[k] - e) / (p.Coefficients[k] - e < 0 ? qk : q.Coefficients[k] + (gamma * q.Magnitudes[k])));
            max = Math.Max(max, (p.Coefficients[k] + e) / (p.Coefficients[k] + e > 0 ? qk : q.Coefficients[k] + (gamma * q.Magnitudes[k])));
        }

        return (min, max);
    }

    internal static Bernstein Constant(double value, int degree)
    {
        var c = new double[degree + 1];
        var m = new double[degree + 1];
        Array.Fill(c, value);
        Array.Fill(m, Math.Abs(value));
        return new Bernstein(c, m);
    }

    /// <summary>a·p + b·q, the two of one degree.</summary>
    internal static Bernstein Combine(double a, Bernstein p, double b, Bernstein q)
    {
        int n = p.Coefficients.Length;
        var c = new double[n];
        var m = new double[n];
        double aa = Math.Abs(a), ab = Math.Abs(b);
        for (int k = 0; k < n; k++)
        {
            double x = a * p.Coefficients[k], y = b * q.Coefficients[k];
            c[k] = x + y;
            // The terms' own errors, and the rounding of the products and the sum
            m[k] = (aa * p.Magnitudes[k]) + (ab * q.Magnitudes[k]) + Math.Abs(x) + Math.Abs(y);
        }

        return new Bernstein(c, m);
    }

    internal static Bernstein Sum(params Bernstein[] terms)
    {
        int n = terms[0].Coefficients.Length;
        var c = new double[n];
        var m = new double[n];
        foreach (Bernstein t in terms)
        {
            for (int k = 0; k < n; k++)
            {
                c[k] += t.Coefficients[k];
                m[k] += t.Magnitudes[k] + Math.Abs(t.Coefficients[k]);
            }
        }

        return new Bernstein(c, m);
    }

    /// <summary>The product, of degree the sum of the two.</summary>
    internal static Bernstein Multiply(Bernstein p, Bernstein q)
    {
        int a = p.Degree, b = q.Degree;
        var c = new double[a + b + 1];
        var m = new double[a + b + 1];
        for (int i = 0; i <= a; i++)
        {
            for (int j = 0; j <= b; j++)
            {
                double f = Binomials[a, i] * Binomials[b, j] / Binomials[a + b, i + j];
                double pi = p.Coefficients[i], qj = q.Coefficients[j];
                c[i + j] += f * pi * qj;
                // First order: each factor's error times the other's size, and the product's own rounding
                m[i + j] += f * ((Math.Abs(pi) * q.Magnitudes[j]) + (Math.Abs(qj) * p.Magnitudes[i]) + Math.Abs(pi * qj));
            }
        }

        return new Bernstein(c, m);
    }

    /// <summary>The same polynomial raised to degree <paramref name="degree"/>.</summary>
    internal Bernstein Elevated(int degree)
    {
        Bernstein one = Constant(1, degree - Degree);
        return degree == Degree ? this : Multiply(this, one);
    }

    /// <summary>The value at <paramref name="s"/> (de Casteljau).</summary>
    internal double ValueAt(double s) => Casteljau(Coefficients, s);

    internal double MagnitudeAt(double s) => Casteljau(Magnitudes, s);

    private static double Casteljau(double[] c, double s)
    {
        Span<double> b = c.Length <= 64 ? stackalloc double[c.Length] : new double[c.Length];
        c.CopyTo(b);
        for (int r = 1; r < b.Length; r++)
        {
            for (int k = 0; k < b.Length - r; k++)
            {
                b[k] = ((1 - s) * b[k]) + (s * b[k + 1]);
            }
        }

        return b[0];
    }

    /// <summary>The two halves, on [0, s] and [s, 1], each again on [0, 1].</summary>
    internal (Bernstein Left, Bernstein Right) Split(double s)
    {
        var (lc, rc) = Split(Coefficients, s);
        var (lm, rm) = Split(Magnitudes, s);
        return (new Bernstein(lc, lm), new Bernstein(rc, rm));
    }

    private static (double[] Left, double[] Right) Split(double[] c, double s)
    {
        int n = c.Length - 1;
        var b = (double[])c.Clone();
        var left = new double[n + 1];
        var right = new double[n + 1];
        left[0] = b[0];
        right[n] = b[n];
        for (int r = 1; r <= n; r++)
        {
            for (int k = 0; k <= n - r; k++)
            {
                b[k] = ((1 - s) * b[k]) + (s * b[k + 1]);
            }

            left[r] = b[0];
            right[n - r] = b[n - r];
        }

        return (left, right);
    }

    /// <summary>The polynomial on [a, b] of [0, 1], again on [0, 1].</summary>
    internal Bernstein Restricted(double a, double b)
    {
        Bernstein p = b < 1 ? Split(b).Left : this;
        return a > 0 ? p.Split(a / b).Right : p;
    }

    /// <summary>
    /// +1 where every coefficient is certainly positive (so the polynomial is, everywhere on its interval), −1 where every one
    /// is certainly negative, 0 otherwise.
    /// </summary>
    internal int Sign()
    {
        double gamma = Gamma(Degree);
        bool positive = true, negative = true;
        for (int k = 0; k < Coefficients.Length; k++)
        {
            double v = Coefficients[k], e = gamma * Magnitudes[k];
            if (!(v > e))
            {
                positive = false;
            }

            if (!(v < -e))
            {
                negative = false;
            }

            if (!positive && !negative)
            {
                return 0;
            }
        }

        return positive ? 1 : -1;
    }

    /// <summary>The certain sign of coefficient <paramref name="k"/> (0 where rounding could change it).</summary>
    internal int SignOf(int k)
    {
        double e = Gamma(Degree) * Magnitudes[k];
        double v = Coefficients[k];
        return v > e ? 1 : v < -e ? -1 : 0;
    }

    /// <summary>
    /// The sub-range of [0, 1] outside which the polynomial is certainly below nought (<paramref name="sign"/> +1) or
    /// certainly above it (−1); empty (Lo &gt; Hi) where it is so everywhere. The graph lies in the convex hull of the
    /// control points (k/n, c_k), each moved by its rounding towards nought's side, so the range is where the hull's upper
    /// chain reaches nought: Bézier clipping (review 1's cost item 2), certified as the coefficients' signs are.
    /// </summary>
    internal (double Lo, double Hi) MayReach(int sign)
    {
        double gamma = Gamma(Degree);
        int n = Coefficients.Length;
        Span<double> y = n <= 128 ? stackalloc double[n] : new double[n];
        bool any = false;
        for (int k = 0; k < n; k++)
        {
            y[k] = (sign * Coefficients[k]) + (gamma * Magnitudes[k]);
            any |= y[k] >= 0;
        }

        if (!any)
        {
            return (1, 0);
        }

        if (n == 1)
        {
            return (0, 1);
        }

        // The upper hull by the monotone chain (the abscissae k/(n − 1) are in order)
        Span<int> hull = n <= 128 ? stackalloc int[n] : new int[n];
        int h = 0;
        double step = 1.0 / (n - 1);
        for (int k = 0; k < n; k++)
        {
            while (h >= 2)
            {
                int i = hull[h - 2], j = hull[h - 1];
                // Drop j where it lies on or below the chord from i to k
                if (((y[j] - y[i]) * (k - i)) <= ((y[k] - y[i]) * (j - i)))
                {
                    h--;
                }
                else
                {
                    break;
                }
            }

            hull[h++] = k;
        }

        double lo = 0, hi = 1;
        for (int v = 0; v < h; v++)
        {
            int k = hull[v];
            if (y[k] >= 0)
            {
                // The vertex before (if any) is below nought: the chain crosses between them
                lo = v == 0 ? 0 : (hull[v - 1] + ((k - hull[v - 1]) * (-y[hull[v - 1]] / (y[k] - y[hull[v - 1]])))) * step;
                break;
            }
        }

        for (int v = h - 1; v >= 0; v--)
        {
            int k = hull[v];
            if (y[k] >= 0)
            {
                hi = v == h - 1 ? 1 : (k + ((hull[v + 1] - k) * (y[k] / (y[k] - y[hull[v + 1]])))) * step;
                break;
            }
        }

        // Widened a little for the rounding of the crossings themselves
        return (Math.Max(0, lo - 1e-12), Math.Min(1, hi + 1e-12));
    }

    private static double[,] MakeBinomials(int size)
    {
        var c = new double[size, size];
        for (int n = 0; n < size; n++)
        {
            c[n, 0] = 1;
            for (int k = 1; k <= n; k++)
            {
                c[n, k] = c[n - 1, k - 1] + (k < n ? c[n - 1, k] : 0);
            }
        }

        return c;
    }
}
