// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Geometry.Conversion;

/// <summary>
/// A polynomial patch in Bernstein form over the unit square, of degree <see cref="Nu"/> by <see cref="Nv"/>, each
/// coefficient <see cref="Stride"/> numbers (a point's coordinates, then its weight where it has one); a curve is a patch
/// of degree 0 in v. What the proved fit deviation (decision 2797) works on: a polynomial lies within the convex hull of
/// its Bernstein coefficients, so their largest size bounds it, and halving it (de Casteljau) gives coefficients closer
/// to it, which is what makes the bound converge.
/// </summary>
internal sealed class BernsteinPatch
{
    public BernsteinPatch(int nu, int nv, int stride, double[] coefficients)
    {
        if (coefficients.Length != (nu + 1) * (nv + 1) * stride)
        {
            throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("The coefficients don't fill the patch.", nameof(coefficients)));
        }

        Nu = nu;
        Nv = nv;
        Stride = stride;
        C = coefficients;
    }

    /// <summary>The degree in u.</summary>
    public int Nu { get; }

    /// <summary>The degree in v, 0 for a curve.</summary>
    public int Nv { get; }

    /// <summary>The numbers in each coefficient.</summary>
    public int Stride { get; }

    /// <summary>The coefficients, row by row in u, each row its v coefficients in order.</summary>
    public double[] C { get; }

    private int Row => (Nv + 1) * Stride;

    /// <summary>The index of coefficient (i, j)'s first number.</summary>
    public int At(int i, int j) => (i * (Nv + 1) + j) * Stride;

    /// <summary>The patch with its u and v swapped.</summary>
    public BernsteinPatch Transposed()
    {
        var t = new double[C.Length];
        for (int i = 0; i <= Nu; i++)
        {
            for (int j = 0; j <= Nv; j++)
            {
                Array.Copy(C, At(i, j), t, (j * (Nu + 1) + i) * Stride, Stride);
            }
        }
        return new BernsteinPatch(Nv, Nu, Stride, t);
    }

    /// <summary>The two halves of the patch either side of u = <paramref name="s"/> (de Casteljau), each over the unit square.</summary>
    public (BernsteinPatch Left, BernsteinPatch Right) SplitU(double s)
    {
        int row = Row, n = Nu;
        var work = (double[])C.Clone();
        var left = new double[C.Length];
        var right = new double[C.Length];
        Array.Copy(work, 0, left, 0, row);
        Array.Copy(work, n * row, right, n * row, row);
        double r = 1 - s;
        for (int level = 1; level <= n; level++)
        {
            for (int i = 0; i <= n - level; i++)
            {
                int a = i * row, b = a + row;
                for (int k = 0; k < row; k++)
                {
                    work[a + k] = r * work[a + k] + s * work[b + k];
                }
            }
            Array.Copy(work, 0, left, level * row, row);
            Array.Copy(work, (n - level) * row, right, (n - level) * row, row);
        }
        return (new BernsteinPatch(Nu, Nv, Stride, left), new BernsteinPatch(Nu, Nv, Stride, right));
    }

    /// <summary>The two halves either side of v = <paramref name="s"/>.</summary>
    public (BernsteinPatch Left, BernsteinPatch Right) SplitV(double s)
    {
        var (l, r) = Transposed().SplitU(s);
        return (l.Transposed(), r.Transposed());
    }

    /// <summary>The patch over u in [<paramref name="s0"/>, <paramref name="s1"/>] of its unit interval, as a patch over the unit square.</summary>
    public BernsteinPatch RestrictU(double s0, double s1)
    {
        if (s0 <= 0 && s1 >= 1)
        {
            return this;
        }

        // de Casteljau in place on one copy: the part before s1 (its left half, each level kept from the top), then of that
        // the part after s0 / s1 (its right half, each level kept from the bottom)
        int row = Row, n = Nu;
        var c = (double[])C.Clone();
        if (s1 < 1)
        {
            double r = 1 - s1;
            for (int level = 1; level <= n; level++)
            {
                for (int i = n; i >= level; i--)
                {
                    int a = i * row, b = a - row;
                    for (int k = 0; k < row; k++)
                    {
                        c[a + k] = r * c[b + k] + s1 * c[a + k];
                    }
                }
            }
            s0 = s1 > 0 ? s0 / s1 : 0;
        }
        if (s0 > 0)
        {
            double r = 1 - s0;
            for (int level = 1; level <= n; level++)
            {
                for (int i = 0; i <= n - level; i++)
                {
                    int a = i * row, b = a + row;
                    for (int k = 0; k < row; k++)
                    {
                        c[a + k] = r * c[a + k] + s0 * c[b + k];
                    }
                }
            }
        }
        return new BernsteinPatch(Nu, Nv, Stride, c);
    }

    /// <summary>The patch over v in [<paramref name="s0"/>, <paramref name="s1"/>].</summary>
    public BernsteinPatch RestrictV(double s0, double s1) =>
        s0 <= 0 && s1 >= 1 ? this : Transposed().RestrictU(s0, s1).Transposed();

    /// <summary>The same patch written with its u degree raised by <paramref name="by"/>.</summary>
    public BernsteinPatch ElevatedU(int by)
    {
        BernsteinPatch p = this;
        int row = Row;
        for (int step = 0; step < by; step++)
        {
            int n = p.Nu;
            var q = new double[(n + 2) * row];
            Array.Copy(p.C, 0, q, 0, row);
            Array.Copy(p.C, n * row, q, (n + 1) * row, row);
            for (int i = 1; i <= n; i++)
            {
                double a = (double)i / (n + 1);
                for (int k = 0; k < row; k++)
                {
                    q[i * row + k] = a * p.C[(i - 1) * row + k] + (1 - a) * p.C[i * row + k];
                }
            }
            p = new BernsteinPatch(n + 1, Nv, Stride, q);
        }
        return p;
    }

    /// <summary>The same patch with its v degree raised by <paramref name="by"/>.</summary>
    public BernsteinPatch ElevatedV(int by) => by == 0 ? this : Transposed().ElevatedU(by).Transposed();

    /// <summary>
    /// The u derivative's Bernstein coefficients over the unit square (degree one lower, each <see cref="Nu"/> times a
    /// difference of neighbours); zero for a patch constant in u.
    /// </summary>
    public BernsteinPatch DerivativeU()
    {
        int row = Row;
        if (Nu == 0)
        {
            return new BernsteinPatch(0, Nv, Stride, new double[row]);
        }

        var d = new double[Nu * row];
        for (int i = 0; i < Nu; i++)
        {
            for (int k = 0; k < row; k++)
            {
                d[i * row + k] = Nu * (C[(i + 1) * row + k] - C[i * row + k]);
            }
        }
        return new BernsteinPatch(Nu - 1, Nv, Stride, d);
    }

    /// <summary>The v derivative's Bernstein coefficients.</summary>
    public BernsteinPatch DerivativeV() => Transposed().DerivativeU().Transposed();

    /// <summary>
    /// The product of this patch (each number of each coefficient) and a scalar patch <paramref name="g"/> (stride 1),
    /// in Bernstein form of the summed degrees.
    /// </summary>
    public BernsteinPatch Times(BernsteinPatch g)
    {
        if (g.Stride != 1)
        {
            throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("The factor must be scalar.", nameof(g)));
        }

        int nu = Nu + g.Nu, nv = Nv + g.Nv, s = Stride;
        var r = new double[(nu + 1) * (nv + 1) * s];
        var product = new BernsteinPatch(nu, nv, s, r);
        for (int i = 0; i <= Nu; i++)
        {
            for (int k = 0; k <= g.Nu; k++)
            {
                double cu = Binomial(Nu, i) * Binomial(g.Nu, k) / Binomial(nu, i + k);
                for (int j = 0; j <= Nv; j++)
                {
                    for (int l = 0; l <= g.Nv; l++)
                    {
                        double c = cu * Binomial(Nv, j) * Binomial(g.Nv, l) / Binomial(nv, j + l) * g.C[g.At(k, l)];
                        int to = product.At(i + k, j + l), from = At(i, j);
                        for (int m = 0; m < s; m++)
                        {
                            r[to + m] += c * C[from + m];
                        }
                    }
                }
            }
        }
        return product;
    }

    /// <summary>The patch made of numbers <paramref name="first"/> to <paramref name="first"/> + <paramref name="count"/> of each coefficient.</summary>
    public BernsteinPatch Part(int first, int count)
    {
        int cells = (Nu + 1) * (Nv + 1);
        var r = new double[cells * count];
        for (int c = 0; c < cells; c++)
        {
            Array.Copy(C, c * Stride + first, r, c * count, count);
        }
        return new BernsteinPatch(Nu, Nv, count, r);
    }

    /// <summary>The largest length of the first <paramref name="count"/> numbers of any coefficient: a bound on the patch's.</summary>
    public double MaxNorm(int count)
    {
        double largest = 0;
        for (int c = 0; c < C.Length; c += Stride)
        {
            double sq = 0;
            for (int m = 0; m < count; m++)
            {
                sq += C[c + m] * C[c + m];
            }
            largest = Math.Max(largest, sq);
        }
        return Math.Sqrt(largest);
    }

    /// <summary>The least of number <paramref name="index"/> over the coefficients: a lower bound on that component.</summary>
    public double Min(int index)
    {
        double least = double.PositiveInfinity;
        for (int c = index; c < C.Length; c += Stride)
        {
            least = Math.Min(least, C[c]);
        }
        return least;
    }

    /// <summary>The largest size of number <paramref name="index"/> over the coefficients.</summary>
    public double MaxAbs(int index)
    {
        double largest = 0;
        for (int c = index; c < C.Length; c += Stride)
        {
            largest = Math.Max(largest, Math.Abs(C[c]));
        }
        return largest;
    }

    /// <summary>The patch's value at (<paramref name="s"/>, <paramref name="t"/>) of the unit square, into <paramref name="into"/>.</summary>
    public void Evaluate(double s, double t, Span<double> into)
    {
        int row = Row;
        var work = (double[])C.Clone();
        for (int level = 1; level <= Nu; level++)
        {
            for (int i = 0; i <= Nu - level; i++)
            {
                for (int k = 0; k < row; k++)
                {
                    work[i * row + k] = (1 - s) * work[i * row + k] + s * work[(i + 1) * row + k];
                }
            }
        }
        for (int level = 1; level <= Nv; level++)
        {
            for (int j = 0; j <= Nv - level; j++)
            {
                for (int k = 0; k < Stride; k++)
                {
                    work[j * Stride + k] = (1 - t) * work[j * Stride + k] + t * work[(j + 1) * Stride + k];
                }
            }
        }
        for (int k = 0; k < Stride; k++)
        {
            into[k] = work[k];
        }
    }

    /// <summary>The largest variation between neighbouring coefficients along u, and along v: which way splitting helps most.</summary>
    public (double U, double V) Variation(int count)
    {
        double u = 0, v = 0;
        for (int i = 0; i <= Nu; i++)
        {
            for (int j = 0; j <= Nv; j++)
            {
                int a = At(i, j);
                if (i < Nu)
                {
                    u = Math.Max(u, Distance(a, At(i + 1, j), count));
                }
                if (j < Nv)
                {
                    v = Math.Max(v, Distance(a, At(i, j + 1), count));
                }
            }
        }
        return (u, v);
    }

    private double Distance(int a, int b, int count)
    {
        double sq = 0;
        for (int m = 0; m < count; m++)
        {
            double d = C[a + m] - C[b + m];
            sq += d * d;
        }
        return Math.Sqrt(sq);
    }

    private static readonly double[][] Binomials = MakeBinomials(64);

    private static double[][] MakeBinomials(int n)
    {
        var rows = new double[n + 1][];
        for (int i = 0; i <= n; i++)
        {
            rows[i] = new double[i + 1];
            rows[i][0] = rows[i][i] = 1;
            for (int k = 1; k < i; k++)
            {
                rows[i][k] = rows[i - 1][k - 1] + rows[i - 1][k];
            }
        }
        return rows;
    }

    private static double Binomial(int n, int k)
    {
        if (n < Binomials.Length)
        {
            return Binomials[n][k];
        }

        double r = 1;
        for (int i = 1; i <= k; i++)
        {
            r = r * (n - k + i) / i;
        }
        return r;
    }
}
