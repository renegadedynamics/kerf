// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;

namespace Kerf.Engine.Geometry.Splines;

/// <summary>
/// Kerf (decision 3159): a span's Bezier (Bernstein) form, for the curve and surface caches on the stable path
/// (<see cref="BSplCLib.StableDegreeGate"/>, decision 3162). The span's de Boor poles are converted once per span by
/// inserting both span ends to multiplicity degree (convex combinations only), and evaluated in the Bernstein basis,
/// C(m, i) t^i (1 - t)^(m - i), whose terms are all nonnegative on the span: no power basis, whose conditioning at
/// high degree is about 3^degree. <see cref="Evaluate"/> (Horner's rule in t / (1 - t), at Horner's cost) on poles
/// scaled once by their binomials; <see cref="EvaluateWithBinomials"/> on poles that change at every call (the surface
/// cache's cross direction, the direct path's Bezier spans; decision 3164).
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
    /// Kerf (decision 3169): the number of <see cref="ConversionCoefficients"/> of a span of degree
    /// <paramref name="degree"/>.
    /// </summary>
    public static int ConversionCoefficientCount(int degree) => degree * (degree + 1) / 2 + degree;

    /// <summary>
    /// Kerf (decision 3169): the coefficients of <see cref="FromDeBoor(int, ReadOnlySpan{double}, int, int, Span{double})"/>
    /// on the span's 2 · <paramref name="degree"/> local <paramref name="knots"/>, computed once and shared by the span's
    /// derivatives (<see cref="DerivativeFromDeBoor"/>): the left end's level r entry i (the same expression as there,
    /// (a − knots[i + r − 1]) / (knots[i + degree] − knots[i + r − 1])) at (r − 1)(2 degree − r + 2) / 2 + i, then the
    /// right end's degree values (b − a) / (knots[degree + j] − a). The derivative of order s, of degree degree − s on
    /// knots[s ..], uses the left end's levels s + 1 .. degree and the same right-end values (its knots differences are
    /// the span's), so its conversion divides nothing.
    /// </summary>
    public static void ConversionCoefficients(int degree, ReadOnlySpan<double> knots, Span<double> coefficients)
    {
        int p = degree;
        double a = knots[p - 1];
        double b = knots[p];
        int at = 0;
        for (int r = 1; r <= p; r++)
        {
            for (int i = 0; i <= p - r; i++)
            {
                double lo = knots[i + r - 1];
                double den = knots[i + p] - lo;
                coefficients[at++] = den == 0.0 ? 0.0 : (a - lo) / den;
            }
        }
        for (int j = 0; j < p; j++)
        {
            double den = knots[p + j] - a;
            coefficients[at++] = den == 0.0 ? 1.0 : (b - a) / den;
        }
    }

    /// <summary>
    /// Kerf (decision 3169): the Bezier poles of the <paramref name="order"/>-th derivative of one span, in place, from
    /// its exact local de Boor poles (<paramref name="degree"/> + 1 rows of <paramref name="width"/> values, row k at
    /// k · width; the first degree + 1 − order rows on return), its 2 · degree local <paramref name="knots"/> and their
    /// <see cref="ConversionCoefficients"/>: the divided differences of the poles over the knot differences of their
    /// support (as <see cref="BSplCLib.BohmStableByOrders"/> and OCCT's Bohm take them), each order times its degree
    /// and <paramref name="scale"/> (the span's length in the caller's local parameter), then the conversion to Bezier
    /// form on the derivative's own knots (convex combinations only). Differencing the span's Bezier poles instead
    /// (rounded at the size of the de Boor poles, but close together on a span much shorter than its neighbors)
    /// amplifies their rounding by about (degree / the span's length relative to its neighbors)^order; here the
    /// conversion's rounding stays at the size of each order's own poles. On a Bezier span the conversion is the
    /// identity and the factor is degree · scale / span, exactly the degree where scale is the span (and exactly half
    /// of it where scale is its half), so the poles are the plain differences' to the bit.
    /// </summary>
    public static void DerivativeFromDeBoor(int degree, int order, ReadOnlySpan<double> knots,
                                            ReadOnlySpan<double> coefficients, double scale, int width, Span<double> poles)
    {
        int p = degree;
        for (int j = 1; j <= order; j++)
        {
            int m = p - j + 1;
            for (int i = 0; i < m; i++)
            {
                double span = knots[i + p] - knots[j - 1 + i];
                // as Bohm: a difference over an empty span is 0 (never on a span's own support, whose knots straddle
                // the span)
                System.Diagnostics.Debug.Assert(span > 0.0, "a local knot interval of the span's support is empty");
                double f = span == 0.0 ? 0.0 : m * (scale / span);
                Difference(poles, i * width, width, f);
            }
        }
        int degreeOut = p - order;
        if (width <= 4)
        {
            ConvertNarrow(p, order, coefficients, width, poles);
            return;
        }
        // left end: the derivative's level rr is the span's level order + rr, entries 0 .. degreeOut - rr
        for (int rr = 1; rr <= degreeOut; rr++)
        {
            int r = order + rr;
            ReadOnlySpan<double> level = coefficients.Slice((r - 1) * (2 * p - r + 2) / 2, p - r + 1);
            for (int i = 0; i <= p - r; i++)
            {
                double alpha = level[i];
                if (alpha == 0.0)
                {
                    continue;
                }
                Blend(poles, i * width, i * width, (i + 1) * width, width, 1.0 - alpha, alpha);
            }
        }
        // right end: entry i of level rr takes the right-end value i - rr
        ReadOnlySpan<double> right = coefficients.Slice(p * (p + 1) / 2, p);
        for (int rr = 1; rr <= degreeOut; rr++)
        {
            for (int i = degreeOut; i >= rr; i--)
            {
                double alpha = right[i - rr];
                if (alpha == 1.0)
                {
                    continue;
                }
                Blend(poles, i * width, (i - 1) * width, i * width, width, 1.0 - alpha, alpha);
            }
        }
    }

    // DerivativeFromDeBoor's conversion for a curve's rows (2 to 4 values: x y [z] [w]), unrolled: the same arithmetic
    // as Blend, without a call per combination
    private static void ConvertNarrow(int p, int order, ReadOnlySpan<double> coefficients, int width, Span<double> poles)
    {
        int degreeOut = p - order;
        for (int rr = 1; rr <= degreeOut; rr++)
        {
            int r = order + rr;
            ReadOnlySpan<double> level = coefficients.Slice((r - 1) * (2 * p - r + 2) / 2, p - r + 1);
            for (int i = 0; i <= p - r; i++)
            {
                double alpha = level[i];
                if (alpha == 0.0)
                {
                    continue;
                }
                double beta = 1.0 - alpha;
                Span<double> pole = poles.Slice(i * width, 2 * width);
                for (int c = 0; c < width; c++)
                {
                    pole[c] = beta * pole[c] + alpha * pole[width + c];
                }
            }
        }
        ReadOnlySpan<double> right = coefficients.Slice(p * (p + 1) / 2, p);
        for (int rr = 1; rr <= degreeOut; rr++)
        {
            for (int i = degreeOut; i >= rr; i--)
            {
                double alpha = right[i - rr];
                if (alpha == 1.0)
                {
                    continue;
                }
                double beta = 1.0 - alpha;
                Span<double> pole = poles.Slice((i - 1) * width, 2 * width);
                for (int c = 0; c < width; c++)
                {
                    pole[width + c] = beta * pole[c] + alpha * pole[width + c];
                }
            }
        }
    }

    // poles[to ..] = beta * poles[left ..] + alpha * poles[right ..], width values (FromDeBoor's arithmetic), vectorized
    private static void Blend(Span<double> poles, int to, int left, int right, int width, double beta, double alpha)
    {
        int c = 0;
        if (Vector.IsHardwareAccelerated && width >= Vector<double>.Count)
        {
            int vw = Vector<double>.Count;
            for (; c <= width - vw; c += vw)
            {
                var l = new Vector<double>(poles.Slice(left + c, vw));
                var r = new Vector<double>(poles.Slice(right + c, vw));
                (l * beta + r * alpha).CopyTo(poles.Slice(to + c, vw));
            }
        }
        for (; c < width; c++)
        {
            poles[to + c] = beta * poles[left + c] + alpha * poles[right + c];
        }
    }

    // poles[at ..] = factor * (poles[at + width ..] - poles[at ..]), width values, vectorized
    private static void Difference(Span<double> poles, int at, int width, double factor)
    {
        int c = 0;
        if (Vector.IsHardwareAccelerated && width >= Vector<double>.Count)
        {
            int vw = Vector<double>.Count;
            for (; c <= width - vw; c += vw)
            {
                var l = new Vector<double>(poles.Slice(at + c, vw));
                var r = new Vector<double>(poles.Slice(at + width + c, vw));
                ((r - l) * factor).CopyTo(poles.Slice(at + c, vw));
            }
        }
        for (; c < width; c++)
        {
            poles[at + c] = factor * (poles[at + width + c] - poles[at + c]);
        }
    }

    /// <summary>
    /// Kerf (decision 3169): the ratio of a local knot interval to the span past which the caches take the span's
    /// derivative poles from the exact de Boor poles (<see cref="DerivativeFromDeBoor"/>): at or under it, differencing
    /// the span's Bezier poles (round 5's cheaper way) measured within twice OCCT's error.
    /// </summary>
    public const double ExactSpanRatio = 3.0;

    /// <summary>
    /// Kerf (decision 3169): true if some local knot interval of the span (its 2 · <paramref name="degree"/> local
    /// <paramref name="knots"/>) is more than <see cref="ExactSpanRatio"/> times the span: a span much shorter than its
    /// neighbors, whose Bezier poles lie close together at the size of the longer spans' geometry, so differencing them
    /// amplifies the conversion's rounding by about (degree / h)^order.
    /// </summary>
    public static bool NeedsExactDerivatives(int degree, ReadOnlySpan<double> knots)
    {
        double limit = ExactSpanRatio * (knots[degree] - knots[degree - 1]);
        for (int i = 0; i < 2 * degree - 1; i++)
        {
            if (knots[i + 1] - knots[i] > limit)
            {
                return true;
            }
        }
        return false;
    }

    /// <summary>
    /// Kerf (decision 3169): true if the span's <paramref name="degree"/> local knots on each side are equal (a Bezier
    /// span): its de Boor poles are its Bezier poles, and differencing them loses nothing more than the direct path.
    /// </summary>
    public static bool IsBezierSpan(int degree, ReadOnlySpan<double> knots)
    {
        double a = knots[degree - 1], b = knots[degree];
        for (int i = 0; i < degree - 1; i++)
        {
            if (knots[i] != a || knots[degree + 1 + i] != b)
            {
                return false;
            }
        }
        return true;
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
    /// terms' sizes, as de Casteljau's scheme: the Bernstein form's own conditioning, at
    /// Horner's cost. t and q are never both 0 (q = 1 − t). Off the span (extrapolation) the terms alternate in sign,
    /// and past |t| of about 1e12 at high degree the power overflows, as OCCT's power form did.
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
            // Four vectors side by side (decision 84207): each waits on its own last step alone, so the four take little
            // longer than one, and each value's arithmetic is the same as by itself, so its bits are
            for (; c <= width - 4 * vw; c += 4 * vw)
            {
                int at = first + c;
                ReadOnlySpan<double> pole = scaledPoles.Slice(at, 4 * vw);
                Vector<double> s0 = new(pole), s1 = new(pole[vw..]), s2 = new(pole[(2 * vw)..]), s3 = new(pole[(3 * vw)..]);
                for (int i = 1; i <= m; i++)
                {
                    at += step;
                    pole = scaledPoles.Slice(at, 4 * vw);
                    s0 = s0 * vr + new Vector<double>(pole);
                    s1 = s1 * vr + new Vector<double>(pole[vw..]);
                    s2 = s2 * vr + new Vector<double>(pole[(2 * vw)..]);
                    s3 = s3 * vr + new Vector<double>(pole[(3 * vw)..]);
                }
                (s0 * scale).CopyTo(result.Slice(c, vw));
                (s1 * scale).CopyTo(result.Slice(c + vw, vw));
                (s2 * scale).CopyTo(result.Slice(c + 2 * vw, vw));
                (s3 * scale).CopyTo(result.Slice(c + 3 * vw, vw));
            }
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
    /// Kerf (decision 3164): as <see cref="Evaluate"/>, on poles not scaled by their binomials (each term takes its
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
    /// Kerf (decision 3163): the Bezier poles of the piece [<paramref name="u1"/>, <paramref name="u2"/>] of a Bezier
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
