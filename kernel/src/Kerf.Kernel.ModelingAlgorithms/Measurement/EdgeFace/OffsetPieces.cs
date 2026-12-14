// Kerf: an offset curve as rational Bézier approximations with certified bounds, for the edge–face intersection
// (decision 89609).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>
/// An offset curve C + d·n, n = (C′ × V) / |C′ × V|, has no exact rational form: each piece of its basis C is matched by
/// C + d·((1 − s)n₀ + s·n₁), n₀ and n₁ the normals at its ends (again a rational Bézier, one degree up), which lies within
/// |d|·sup|n″| / 8 of the offset curve (linear interpolation's bound). With m = (H′w − Hw′) × V (n's direction, H and w the
/// basis's homogeneous polynomials), |n″| ≤ |m″| / |m| + 3|m′|² / |m|², taken twice for safety; and never past 2|d|, the
/// distance between two unit vectors' offsets. Each part is made again from its own range, so the bound falls fourfold
/// with each halving.
/// </summary>
internal static class OffsetPieces
{
    private const double U = Bernstein.Unit;

    /// <summary>The pieces over [first, last], or null where the basis has no exact pieces or the offset's direction is
    /// undefined somewhere (the basis's tangent along V, or nought).</summary>
    internal static List<Piece>? Of(OffsetCurve3D curve, double first, double last)
    {
        Curve3D basis = curve.BasisCurve;
        if (basis is OffsetCurve3D || CurvePieces.Of(basis, first, last) is not { Count: > 0 } pieces || pieces.Any(p => p.Approx > 0))
        {
            return null;
        }

        Vec v = Vec.Of(curve.Direction);
        double d = curve.Offset;
        var result = new List<Piece>();
        foreach (Piece p in pieces)
        {
            var source = new Source(p, v, d);
            if (!Split(source, 0, 1, 0, result))
            {
                return null;
            }
        }

        return result;
    }

    // Halves the range until the direction is certainly defined and the bound is small beside the piece and the offset (the
    // bands halve further where they need); false where the direction can't be told defined
    private static bool Split(Source source, double lo, double hi, int depth, List<Piece> into)
    {
        Piece made = source.Make(lo, hi, out bool defined);
        if (defined && (made.Approx <= 1e-3 * (Math.Abs(source.Offset) + made.Scale) || depth >= 12))
        {
            into.Add(made);
            return true;
        }

        if (depth >= 30)
        {
            return false;
        }

        double middle = (lo + hi) / 2;
        return Split(source, lo, middle, depth + 1, into) && Split(source, middle, hi, depth + 1, into);
    }

    /// <summary>The approximations of one basis piece's parts.</summary>
    private sealed class Source(Piece root, Vec v, double d) : Piece.ISource
    {
        internal double Offset => d;

        public Piece Make(double lo, double hi) => Make(lo, hi, out _);

        public Vec ExactAt(double t)
        {
            Vec m = root.DerivativeAt(t).Cross(v);
            double length = m.Length;
            return length > 0 ? root.At(t) + (m * (d / length)) : root.At(t);
        }

        // The end normals from the whole basis piece (a short part's poles share most of their digits, so its own
        // derivative would turn the normal by their rounding over its length, times d), and how far each may be turned
        // by the whole piece's rounding: a unit vector moved by e turns by at most 2e / |m|
        private (Vec N, double Turn) NormalAt(double t)
        {
            Vec c = root.DerivativeAt(t);
            Vec m = c.Cross(v);
            double length = m.Length;
            int n = root.Degree;
            double e = 64 * (n + 2) * (n + 1) * U * root.Scale * (root.Weights.Max() / root.Weights.Min());
            return length > 0 ? (m * (1 / length), 2 * e / length) : (default, double.PositiveInfinity);
        }

        internal Piece Make(double lo, double hi, out bool defined)
        {
            Piece b = lo <= 0 && hi >= 1 ? root : root.Restricted(lo, hi);
            int n = b.Degree;
            var (n0, turn0) = NormalAt(lo);
            var (n1, turn1) = NormalAt(hi);

            // C + d·L, L = (1 − s)n₀ + s·n₁: homogeneous H + d·w·L, the basis raised a degree
            int count = n + 2;
            var poles = new Vec[count];
            var weights = new double[count];
            for (int k = 0; k < count; k++)
            {
                double a = (double)k / (n + 1), c = 1 - a;
                Vec h = default, wl = default;
                double w = 0;
                if (k > 0)
                {
                    double wk = b.Weights[k - 1];
                    h += b.Poles[k - 1] * (wk * a);
                    w += wk * a;
                    wl += n1 * (wk * a);
                }

                if (k <= n)
                {
                    double wk = b.Weights[k];
                    h += b.Poles[k] * (wk * c);
                    w += wk * c;
                    wl += n0 * (wk * c);
                }

                weights[k] = w;
                poles[k] = (h + (wl * d)) * (1 / w);
            }

            double approx = Bound(b, out defined) + (Math.Abs(d) * Math.Max(turn0, turn1));
            approx = Math.Min(approx, 2 * Math.Abs(d));
            // The poles' rounding, in the anchor's small coordinates
            double blur = b.Blur + (32 * (n + 4) * U * (b.Scale + Math.Abs(d)));
            return new Piece(b.Anchor, poles, weights, b, this, lo, hi, approx, blur);
        }

        // |d|·sup|n″| / 8, from the coefficients of m = (H′w − Hw′) × V; +∞ where |m| can't be bounded below
        private double Bound(Piece b, out bool defined)
        {
            int n = b.Degree;
            defined = false;
            if (n < 1)
            {
                return double.PositiveInfinity;
            }

            // H from the first pole (the derivative's direction doesn't depend on where H is taken from)
            Vec p0 = b.Poles[0];
            var h = new Vec[n + 1];
            for (int k = 0; k <= n; k++)
            {
                h[k] = (b.Poles[k] - p0) * b.Weights[k];
            }

            // g = H′w − Hw′, degree 2n − 1 (its top term is nought), by Bernstein products
            int r = (2 * n) - 1;
            var g = new Vec[r + 1];
            var mag = new double[r + 1];
            for (int i = 0; i < n; i++)
            {
                Vec dh = (h[i + 1] - h[i]) * n;
                double dw = n * (b.Weights[i + 1] - b.Weights[i]);
                for (int j = 0; j <= n; j++)
                {
                    double f = Binomial(n - 1, i) * Binomial(n, j) / Binomial(r, i + j);
                    g[i + j] += ((dh * b.Weights[j]) - (h[j] * dw)) * f;
                    mag[i + j] += ((dh.Length * b.Weights[j]) + (h[j].Length * Math.Abs(dw))) * f;
                }
            }

            var m = new Vec[r + 1];
            Vec sum = default;
            for (int k = 0; k <= r; k++)
            {
                m[k] = g[k].Cross(v);
                sum += m[k];
            }

            // An axis for this part's m (its coefficients' sum): |m| is at least the least coefficient along it
            double length = sum.Length;
            if (!(length > 0))
            {
                return double.PositiveInfinity;
            }

            Vec axis = sum * (1 / length);

            double gamma = 16 * (r + 8) * U, low = double.MaxValue;
            for (int k = 0; k <= r; k++)
            {
                low = Math.Min(low, axis.Dot(m[k]) - (gamma * (mag[k] + (b.Scale * b.Weights.Max()))));
            }

            if (!(low > 0))
            {
                return double.PositiveInfinity;
            }

            double m1 = 0, m2 = 0;
            for (int k = 0; k < r; k++)
            {
                m1 = Math.Max(m1, (m[k + 1] - m[k]).Length);
            }

            for (int k = 0; k + 1 < r; k++)
            {
                m2 = Math.Max(m2, (m[k + 2] - (m[k + 1] * 2) + m[k]).Length);
            }

            m1 *= r;
            m2 *= r * (r - 1);
            defined = true;
            double bend = 2 * ((m2 / low) + (3 * (m1 / low) * (m1 / low)));
            return (1 + 1e-9) * Math.Abs(d) * bend / 8;
        }

        private static double Binomial(int n, int k)
        {
            double c = 1;
            for (int i = 1; i <= k; i++)
            {
                c = c * (n - k + i) / i;
            }

            return c;
        }
    }
}
