// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling.Tests.Topology;

using System.Numerics;
using Kerf.Geometry;

/// <summary>
/// A clamped B-spline's spans as Bézier arcs, extracted exactly: each Bézier pole is the spline's blossom at the span's two
/// knots, computed in rationals (every double knot, pole and weight is an exact rational), and only then rounded to a double.
/// An arc's own parameter runs over [0, 1] however narrow its span, so its length and points are resolved to the double's
/// precision where the spline's parameter has only a few representable values (decision 92101). Independent of the kernel:
/// no kernel evaluation, knot search or integration is used.
/// </summary>
internal sealed class ExactSpans
{
    private readonly record struct Q(BigInteger N, BigInteger D)
    {
        public static Q Of(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int exp = (int)((bits >> 52) & 0x7FF);
            long mant = bits & 0xFFFFFFFFFFFFFL;
            if (exp == 0) exp++; else mant |= 1L << 52;
            exp -= 1075;
            BigInteger n = x < 0 ? -mant : mant;
            return exp >= 0 ? new Q(n << exp, 1) : Norm(n, BigInteger.One << -exp);
        }

        private static Q Norm(BigInteger n, BigInteger d)
        {
            if (d.Sign < 0) { n = -n; d = -d; }
            var g = BigInteger.GreatestCommonDivisor(n, d);
            return g.IsOne || g.IsZero ? new Q(n, d) : new Q(n / g, d / g);
        }

        public static Q operator +(Q a, Q b) => Norm(a.N * b.D + b.N * a.D, a.D * b.D);
        public static Q operator -(Q a, Q b) => Norm(a.N * b.D - b.N * a.D, a.D * b.D);
        public static Q operator *(Q a, Q b) => Norm(a.N * b.N, a.D * b.D);
        public static Q operator /(Q a, Q b) => Norm(a.N * b.D, a.D * b.N);

        public double ToDouble()
        {
            // Scaled so the quotient keeps 64 significant bits before the one rounding to a double
            int shift = (int)(a(D) - a(N)) + 64;
            BigInteger q = shift >= 0 ? (N << shift) / D : N / (D << -shift);
            return (double)q * Math.Pow(2, -shift);
            static long a(BigInteger v) => v.IsZero ? 0 : (long)BigInteger.Log(BigInteger.Abs(v), 2);
        }
    }

    // Each span's Bézier poles in homogeneous form (w x, w y, w z, w), rounded from the exact values
    private readonly double[][][] _arcs;

    /// <summary>The distinct knots of the spline, from its start to its end.</summary>
    public double[] Knots { get; }

    /// <summary>The spans' lengths, each to about 1e-14 of itself.</summary>
    public double[] Lengths { get; }

    public double Length => Lengths.Sum();

    /// <param name="poles">The poles.</param>
    /// <param name="flat">The full knot vector, clamped: the first and last knots degree + 1 times.</param>
    /// <param name="degree">The degree.</param>
    /// <param name="weights">The weights, or null.</param>
    public ExactSpans(Point3D[] poles, double[] flat, int degree, double[]? weights = null)
    {
        int p = degree;
        var u = flat.Select(Q.Of).ToArray();
        var h = poles.Select((pt, i) =>
        {
            Q w = Q.Of(weights?[i] ?? 1);
            return new[] { Q.Of(pt.X) * w, Q.Of(pt.Y) * w, Q.Of(pt.Z) * w, w };
        }).ToArray();
        var arcs = new List<double[][]>();
        var knots = new List<double> { flat[p] };
        for (int k = p; k < poles.Length; k++)
        {
            if (flat[k + 1] == flat[k]) continue;
            // Bézier pole j: the blossom at u[k] taken p - j times and u[k+1] j times (de Boor with a different argument each step)
            var arc = new double[p + 1][];
            for (int j = 0; j <= p; j++)
            {
                var d = new Q[p + 1][];
                for (int i = 0; i <= p; i++) d[i] = (Q[])h[k - p + i].Clone();
                for (int r = 1; r <= p; r++)
                {
                    Q x = r <= p - j ? u[k] : u[k + 1];
                    for (int i = p; i >= r; i--)
                    {
                        int g = k - p + i;
                        Q a = (x - u[g]) / (u[g + p + 1 - r] - u[g]);
                        for (int c = 0; c < 4; c++) d[i][c] = d[i - 1][c] + a * (d[i][c] - d[i - 1][c]);
                    }
                }
                arc[j] = d[p].Select(q => q.ToDouble()).ToArray();
            }
            arcs.Add(arc);
            knots.Add(flat[k + 1]);
        }
        _arcs = [.. arcs];
        Knots = [.. knots];
        Lengths = _arcs.Select((_, s) => ArcLength(s, 0, 1)).ToArray();
    }

    // The point and its derivative by s on arc s at its own parameter t in [0, 1] (de Casteljau, rational by the quotient rule)
    private (Vector3D P, Vector3D D) Eval(int s, double t)
    {
        var b = _arcs[s].Select(x => (double[])x.Clone()).ToArray();
        int n = b.Length - 1;
        double[] dh = new double[4];
        for (int r = 1; r <= n; r++)
        {
            if (r == n)
                for (int c = 0; c < 4; c++) dh[c] = n * (b[1][c] - b[0][c]);
            for (int i = 0; i + r <= n; i++)
                for (int c = 0; c < 4; c++) b[i][c] = (1 - t) * b[i][c] + t * b[i + 1][c];
        }
        double w = b[0][3];
        var pt = new Vector3D(b[0][0] / w, b[0][1] / w, b[0][2] / w);
        var dv = new Vector3D((dh[0] - dh[3] * pt.X) / w, (dh[1] - dh[3] * pt.Y) / w, (dh[2] - dh[3] * pt.Z) / w);
        return (pt, dv);
    }

    private static readonly double[] GaussX = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498,
                                               0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
    private static readonly double[] GaussW = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620,
                                               0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];

    // 8-point Gauss over 32 pieces of [a, b] of the arc's own parameter
    private double ArcLength(int s, double a, double b)
    {
        double sum = 0, piece = (b - a) / 32;
        for (int k = 0; k < 32; k++)
            for (int g = 0; g < 8; g++)
                sum += GaussW[g] * Eval(s, a + (k + 0.5 + 0.5 * GaussX[g]) * piece).D.Magnitude;
        return sum * piece / 2;
    }

    /// <summary>The length from the start to the spline's parameter <paramref name="u"/>: the spans before it, and the arc of
    /// its span to (u - its knot) / its width, both differences exact (Sterbenz) and the quotient rounded once.</summary>
    public double LengthTo(double u)
    {
        int s = Math.Clamp(Array.FindLastIndex(Knots, k => k <= u), 0, Knots.Length - 2);
        double t = Math.Clamp((u - Knots[s]) / (Knots[s + 1] - Knots[s]), 0, 1);
        return Lengths.Take(s).Sum() + ArcLength(s, 0, t);
    }

    /// <summary>The point on the arc of span s at its own parameter t.</summary>
    public Point3D At(int s, double t) => Eval(s, t).P.ToPoint();

    /// <summary>The point at a length from the start: the span by the spans' lengths, then bisection in its own parameter.</summary>
    public Point3D AtLength(double length)
    {
        int s = 0;
        while (s < Lengths.Length - 1 && length > Lengths[s]) length -= Lengths[s++];
        double lo = 0, hi = 1;
        for (int i = 0; i < 60; i++)
        {
            double mid = 0.5 * (lo + hi);
            if (ArcLength(s, 0, mid) < length) lo = mid; else hi = mid;
        }
        return At(s, 0.5 * (lo + hi));
    }
}
