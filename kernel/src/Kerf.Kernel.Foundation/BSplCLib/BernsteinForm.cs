// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;

namespace Kerf.Engine.Geometry.Splines;

/// <summary>
/// Kerf (decision 90221): a span's Bezier (Bernstein) form, for the curve and surface caches on the stable path
/// (<see cref="BSplCLib.StableDegreeGate"/>, decision 90224). The span's de Boor poles are converted once per span by
/// inserting both span ends to multiplicity degree (convex combinations only), and evaluated in the Bernstein basis,
/// C(m, i) t^i (1 - t)^(m - i), whose terms are all nonnegative on the span: no power basis, whose conditioning at
/// high degree is about 3^degree. <see cref="Evaluate"/> (Horner's rule in t / (1 - t), at Horner's cost) for long
/// rows; <see cref="Basis"/> and <see cref="Combine"/> (the basis by products) for short ones.
/// </summary>
internal static class BernsteinForm
{
    private const int MaxDegree = 25;

    // C(m, i) at m * (MaxDegree + 1) + i, exact in doubles to degree 25
    private static readonly double[] s_binomial = BuildBinomials();

    private static double[] BuildBinomials()
    {
        var table = new double[(MaxDegree + 1) * (MaxDegree + 1)];
        for (int m = 0; m <= MaxDegree; m++)
        {
            table[m * (MaxDegree + 1)] = 1.0;
            for (int i = 1; i <= m; i++)
            {
                table[m * (MaxDegree + 1) + i] = table[(m - 1) * (MaxDegree + 1) + i - 1]
                                                 + (i < m ? table[(m - 1) * (MaxDegree + 1) + i] : 0.0);
            }
        }
        return table;
    }

    /// <summary>
    /// Converts in place the local de Boor poles of one span (degree <paramref name="degree"/>, its 2 · degree local
    /// knots <paramref name="knots"/>, the span being [knots[degree − 1], knots[degree]]) to the span's Bezier poles:
    /// pole k is <paramref name="dimension"/> values at k · <paramref name="stride"/>. The left end is inserted
    /// degree times (de Boor's scheme at it, whose last entries are the new poles), then the right end (the same at
    /// it, whose first entries are the Bezier poles); every step is a convex combination.
    /// </summary>
    public static void FromDeBoor(int degree, ReadOnlySpan<double> knots, int dimension, int stride, Span<double> poles)
    {
        int p = degree;
        if (p < 1)
        {
            return;
        }
        double a = knots[p - 1];
        double b = knots[p];
        // left end: level r, entry i = blossom(a^r, knots[i + r] .. knots[i + p - 1]); entry p - r of level r is
        // untouched afterwards and is the pole p - r of the curve with a inserted p times
        for (int r = 1; r <= p; r++)
        {
            for (int i = 0; i <= p - r; i++)
            {
                double lo = knots[i + r - 1];
                double den = knots[i + p] - lo;
                double alpha = den == 0.0 ? 0.0 : (a - lo) / den;
                if (alpha == 0.0)
                {
                    continue;
                }
                double beta = 1.0 - alpha;
                int at = i * stride;
                for (int c = 0; c < dimension; c++)
                {
                    poles[at + c] = beta * poles[at + c] + alpha * poles[at + stride + c];
                }
            }
        }
        // right end, on the knots a (p times), knots[p] .. knots[2p - 1]: level r, entry i (i = r .. p) holds
        // blossom(b^r, ...) right-aligned, so entry r - 1 keeps level r - 1's first entry, the Bezier pole r - 1
        for (int r = 1; r <= p; r++)
        {
            for (int i = p; i >= r; i--)
            {
                double lo = i - 1 < p ? a : knots[i - 1];
                int hiAt = i - r + p;
                double hi = hiAt < p ? a : knots[hiAt];
                double den = hi - lo;
                double alpha = den == 0.0 ? 1.0 : (b - lo) / den;
                if (alpha == 1.0)
                {
                    continue;
                }
                double beta = 1.0 - alpha;
                int at = i * stride;
                for (int c = 0; c < dimension; c++)
                {
                    poles[at + c] = beta * poles[at - stride + c] + alpha * poles[at + c];
                }
            }
        }
    }

    /// <summary>
    /// The powers t^i and q^i, i = 0 .. <paramref name="degree"/>, by products, q being 1 − t on the span (given,
    /// so that a caller with a better-rounded 1 − t can pass it).
    /// </summary>
    public static void Powers(double t, double q, int degree, Span<double> tPowers, Span<double> qPowers)
    {
        tPowers[0] = 1.0;
        qPowers[0] = 1.0;
        for (int i = 1; i <= degree; i++)
        {
            tPowers[i] = tPowers[i - 1] * t;
            qPowers[i] = qPowers[i - 1] * q;
        }
    }

    /// <summary>The Bernstein basis of degree <paramref name="m"/> from <see cref="Powers"/>' powers.</summary>
    public static void Basis(int m, ReadOnlySpan<double> tPowers, ReadOnlySpan<double> qPowers, Span<double> basis)
    {
        int row = m * (MaxDegree + 1);
        for (int i = 0; i <= m; i++)
        {
            basis[i] = s_binomial[row + i] * tPowers[i] * qPowers[m - i];
        }
    }

    /// <summary>
    /// <paramref name="result"/>[0 .. width) = Σ basis[i] · poles[i · width .. (i + 1) · width), i &lt;
    /// <paramref name="count"/>.
    /// </summary>
    public static void Combine(ReadOnlySpan<double> basis, int count, ReadOnlySpan<double> poles, int width,
                               Span<double> result)
    {
        int c = 0;
        if (Vector.IsHardwareAccelerated && width >= Vector<double>.Count)
        {
            int vw = Vector<double>.Count;
            for (; c <= width - vw; c += vw)
            {
                var sum = new Vector<double>(poles.Slice(c, vw)) * basis[0];
                for (int i = 1; i < count; i++)
                {
                    sum += new Vector<double>(poles.Slice(i * width + c, vw)) * basis[i];
                }
                sum.CopyTo(result.Slice(c, vw));
            }
        }
        for (; c < width; c++)
        {
            double sum = poles[c] * basis[0];
            for (int i = 1; i < count; i++)
            {
                sum += poles[i * width + c] * basis[i];
            }
            result[c] = sum;
        }
    }

    /// <summary>
    /// Multiplies, in place, pole i of <paramref name="count"/> poles (degree count − 1) of <paramref name="width"/>
    /// values by the binomial C(count − 1, i), for <see cref="Evaluate"/>.
    /// </summary>
    public static void ScaleByBinomials(Span<double> poles, int count, int width)
    {
        int row = (count - 1) * (MaxDegree + 1);
        for (int i = 0; i < count; i++)
        {
            double c = s_binomial[row + i];
            Span<double> pole = poles.Slice(i * width, width);
            for (int k = 0; k < width; k++)
            {
                pole[k] *= c;
            }
        }
    }

    /// <summary>
    /// <paramref name="result"/>[0 .. width) = Σ C(m, i) t^i q^(m − i) · pole i, i = 0 .. m, from poles already
    /// multiplied by their binomials (<see cref="ScaleByBinomials"/>), q being 1 − t: by Horner's rule in r = t / q
    /// times q^m where |t| ≤ |q|, else in r = q / t times t^m (the scheme of Schumaker and Volk). On the span r lies in
    /// [0, 1] and every term is of the sign of its pole, so the rounding is bounded by the degree times the sum of the
    /// terms' sizes, as the basis by products and de Casteljau's scheme: the Bernstein form's own conditioning, at
    /// Horner's cost.
    /// </summary>
    public static void Evaluate(double t, double q, int m, ReadOnlySpan<double> scaledPoles, int width, Span<double> result)
    {
        bool fromTop = Math.Abs(t) <= Math.Abs(q);
        double r, scale;
        if (m == 0)
        {
            r = 0.0;
            scale = 1.0;
        }
        else if (fromTop)
        {
            r = t / q;
            scale = IntPower(q, m);
        }
        else
        {
            r = q / t;
            scale = IntPower(t, m);
        }
        // fromTop: rows m, m - 1, .. 0; else rows 0, 1, .. m
        int first = fromTop ? m * width : 0;
        int step = fromTop ? -width : width;
        int c = 0;
        if (Vector.IsHardwareAccelerated && width >= Vector<double>.Count)
        {
            int vw = Vector<double>.Count;
            var vr = new Vector<double>(r);
            for (; c <= width - vw; c += vw)
            {
                int at = first + c;
                var sum = new Vector<double>(scaledPoles.Slice(at, vw));
                for (int i = 1; i <= m; i++)
                {
                    at += step;
                    sum = sum * vr + new Vector<double>(scaledPoles.Slice(at, vw));
                }
                (sum * scale).CopyTo(result.Slice(c, vw));
            }
        }
        if (width - c == 3)
        {
            int at = first + c;
            double s0 = scaledPoles[at], s1 = scaledPoles[at + 1], s2 = scaledPoles[at + 2];
            for (int i = 1; i <= m; i++)
            {
                at += step;
                s0 = s0 * r + scaledPoles[at];
                s1 = s1 * r + scaledPoles[at + 1];
                s2 = s2 * r + scaledPoles[at + 2];
            }
            result[c] = s0 * scale;
            result[c + 1] = s1 * scale;
            result[c + 2] = s2 * scale;
            return;
        }
        for (; c < width; c++)
        {
            int at = first + c;
            double sum = scaledPoles[at];
            for (int i = 1; i <= m; i++)
            {
                at += step;
                sum = sum * r + scaledPoles[at];
            }
            result[c] = sum * scale;
        }
    }

    /// <summary>
    /// Kerf (decision 90226): as <see cref="Evaluate"/>, on poles not scaled by their binomials (each term takes its
    /// C(m, i) as it goes, so no copy is needed), times <paramref name="factor"/>: for the direct path's Bezier spans
    /// (<see cref="BSplCLib.BohmStable"/>), whose poles change at every call.
    /// </summary>
    public static void EvaluateWithBinomials(double t, double q, int m, ReadOnlySpan<double> poles, int width,
                                             double factor, Span<double> result)
    {
        bool fromTop = Math.Abs(t) <= Math.Abs(q);
        double r, scale;
        if (m == 0)
        {
            r = 0.0;
            scale = factor;
        }
        else if (fromTop)
        {
            r = t / q;
            scale = IntPower(q, m) * factor;
        }
        else
        {
            r = q / t;
            scale = IntPower(t, m) * factor;
        }
        ReadOnlySpan<double> binomials = s_binomial.AsSpan(m * (MaxDegree + 1), m + 1);
        // fromTop: poles m, m - 1, .. 0; else 0, 1, .. m (C(m, i) is symmetric, so either way the i-th binomial)
        int first = fromTop ? m * width : 0;
        int step = fromTop ? -width : width;
        int c = 0;
        if (Vector.IsHardwareAccelerated && width >= Vector<double>.Count)
        {
            int vw = Vector<double>.Count;
            var vr = new Vector<double>(r);
            for (; c <= width - vw; c += vw)
            {
                int at = first + c;
                var sum = new Vector<double>(poles.Slice(at, vw));
                for (int i = 1; i <= m; i++)
                {
                    at += step;
                    sum = sum * vr + new Vector<double>(poles.Slice(at, vw)) * binomials[i];
                }
                (sum * scale).CopyTo(result.Slice(c, vw));
            }
        }
        if (width - c == 3)
        {
            int at = first + c;
            double s0 = poles[at], s1 = poles[at + 1], s2 = poles[at + 2];
            for (int i = 1; i <= m; i++)
            {
                at += step;
                double b = binomials[i];
                s0 = s0 * r + poles[at] * b;
                s1 = s1 * r + poles[at + 1] * b;
                s2 = s2 * r + poles[at + 2] * b;
            }
            result[c] = s0 * scale;
            result[c + 1] = s1 * scale;
            result[c + 2] = s2 * scale;
            return;
        }
        for (; c < width; c++)
        {
            int at = first + c;
            double sum = poles[at];
            for (int i = 1; i <= m; i++)
            {
                at += step;
                sum = sum * r + poles[at] * binomials[i];
            }
            result[c] = sum * scale;
        }
    }

    private static double IntPower(double x, int n)
    {
        double result = 1.0;
        while (n > 0)
        {
            if ((n & 1) != 0)
            {
                result *= x;
            }
            x *= x;
            n >>= 1;
        }
        return result;
    }

    /// <summary>
    /// The poles of the derivative of a Bernstein polynomial with <paramref name="count"/> poles of
    /// <paramref name="width"/> values: <paramref name="factor"/> · (pole[i + 1] − pole[i]), i &lt; count − 1
    /// (factor is the degree, times the parameter's scale).
    /// </summary>
    public static void Differences(ReadOnlySpan<double> poles, int count, int width, double factor, Span<double> result)
    {
        int n = (count - 1) * width;
        for (int k = 0; k < n; k++)
        {
            result[k] = factor * (poles[k + width] - poles[k]);
        }
    }

    /// <summary>
    /// Kerf (decision 90225): the Bezier poles of the piece [<paramref name="u1"/>, <paramref name="u2"/>] of a Bezier
    /// polynomial on [0, 1] (u1 &gt; u2 reverses it; either may lie outside [0, 1]), in place: pole i is the blossom
    /// at (u1 × (degree − i), u2 × i), by de Casteljau's scheme with those parameters, O(degree³) once; pole k is
    /// <paramref name="dimension"/> values at k · <paramref name="stride"/> (homogeneous for a rational one). Inside
    /// [0, 1] every step is a convex combination, where OCCT's Segment goes through a power basis.
    /// </summary>
    public static void Segment(int degree, double u1, double u2, int dimension, int stride, Span<double> poles)
    {
        int size = (degree + 1) * dimension;
        double[]? rented = null;
        Span<double> buffer = 2 * size <= 512
            ? stackalloc double[2 * size]
            : (rented = System.Buffers.ArrayPool<double>.Shared.Rent(2 * size));
        Span<double> source = buffer[..size];
        Span<double> work = buffer.Slice(size, size);
        for (int k = 0; k <= degree; k++)
        {
            poles.Slice(k * stride, dimension).CopyTo(source[(k * dimension)..]);
        }
        for (int i = 0; i <= degree; i++)
        {
            source.CopyTo(work);
            for (int r = 1; r <= degree; r++)
            {
                double x = r <= degree - i ? u1 : u2;
                double y = 1.0 - x;
                for (int k = 0; k < (degree - r + 1) * dimension; k++)
                {
                    work[k] = y * work[k] + x * work[k + dimension];
                }
            }
            work[..dimension].CopyTo(poles[(i * stride)..]);
        }
        if (rented is not null)
        {
            System.Buffers.ArrayPool<double>.Shared.Return(rented);
        }
    }
}
