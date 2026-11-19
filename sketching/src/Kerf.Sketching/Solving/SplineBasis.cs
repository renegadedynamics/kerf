namespace Kerf.Sketching.Solving;

/// <summary>
/// The B-spline basis of a <see cref="SketchSpline"/> (unit 19D2; sketching/docs/equations.md, "Splines"): clamped and
/// uniform, its knots whole numbers, the degree's first and last repeated degree + 1 times (0, …, 0, 1, 2, …, spans − 1,
/// spans, …, spans), so the parameter runs from 0 at the start to the number of spans at the end. The basis functions and
/// their first two derivatives by the Cox–de Boor recursion, with only + − × ÷ and each sum in a fixed order (decision
/// 2482). Written fresh from the recursion's definition.
/// </summary>
internal static class SplineBasis
{
    /// <summary>The highest degree a sketch's spline may have.</summary>
    public const int MaxDegree = 9;

    /// <summary>The knot uᵢ of <paramref name="count"/> control points of degree <paramref name="degree"/>.</summary>
    public static double Knot(int i, int degree, int count) => Math.Min(Math.Max(i - degree, 0), count - degree);

    /// <summary>
    /// The index k of the span <paramref name="t"/> is in, uₖ ≤ t &lt; uₖ₊₁ with k from <paramref name="degree"/> to
    /// <paramref name="count"/> − 1; before the start the first span, from the end on the last (each span's polynomial
    /// carried on), and the first for a NaN.
    /// </summary>
    public static int Span(double t, int degree, int count)
    {
        int last = count - degree - 1;
        double whole = Math.Floor(t);
        int span = !(whole >= 0) ? 0 : whole >= last ? last : (int)whole;
        return span + degree;
    }

    /// <summary>
    /// The basis functions that may be non-zero in span <paramref name="span"/>, N_{span − degree} to N_{span}, at
    /// <paramref name="t"/>, into <paramref name="values"/>; their first derivatives into <paramref name="first"/> and their
    /// second into <paramref name="second"/>, each if not empty (degree + 1 elements each).
    /// </summary>
    public static void Evaluate(double t, int span, int degree, int count, Span<double> values, Span<double> first, Span<double> second)
    {
        int p = degree, w = p + 1;
        Span<double> table = stackalloc double[w * w];   // table[d·w + j] = N_{span − d + j, d}(t)
        table[0] = 1;
        for (int d = 1; d <= p; d++)
        {
            for (int j = 0; j <= d; j++)
            {
                int i = span - d + j;
                double value = 0;
                if (j > 0)
                {
                    // (t − uᵢ)/(u_{i+d} − uᵢ)·N_{i, d−1}
                    double a = Knot(i, p, count), b = Knot(i + d, p, count);
                    if (b != a)
                        value = (t - a) / (b - a) * table[(d - 1) * w + j - 1];
                }

                if (j < d)
                {
                    // (u_{i+d+1} − t)/(u_{i+d+1} − u_{i+1})·N_{i+1, d−1}
                    double a = Knot(i + 1, p, count), b = Knot(i + d + 1, p, count);
                    if (b != a)
                        value += (b - t) / (b - a) * table[(d - 1) * w + j];
                }

                table[d * w + j] = value;
            }
        }

        for (int j = 0; j <= p; j++)
            values[j] = table[p * w + j];
        if (!first.IsEmpty)
        {
            for (int j = 0; j <= p; j++)
                first[j] = Derivative(table.Slice((p - 1) * w, p), span - p + j, j, p, count);
        }

        if (second.IsEmpty)
            return;
        if (p < 2)
        {
            second[..w].Clear();
            return;
        }

        // The first derivatives of degree p − 1's functions N_{span − p + 1 + j}, then theirs
        Span<double> lower = stackalloc double[p];
        for (int j = 0; j < p; j++)
            lower[j] = Derivative(table.Slice((p - 2) * w, p - 1), span - p + 1 + j, j, p - 1, count, p);
        for (int j = 0; j <= p; j++)
            second[j] = Derivative(lower, span - p + j, j, p, count);
    }

    // N′_{i, d} = d·(N_{i, d−1}/(u_{i+d} − uᵢ) − N_{i+1, d−1}/(u_{i+d+1} − u_{i+1})), from degree d − 1's functions (or
    // their derivatives) 'below', N_{i−j+k, d−1} at k; the knots are those of degree 'degree' (d by default)
    private static double Derivative(ReadOnlySpan<double> below, int i, int j, int d, int count, int degree = -1)
    {
        int p = degree < 0 ? d : degree;
        double left = 0, right = 0;
        if (j > 0)
        {
            double a = Knot(i, p, count), b = Knot(i + d, p, count);
            if (b != a)
                left = below[j - 1] / (b - a);
        }

        if (j < d)
        {
            double a = Knot(i + 1, p, count), b = Knot(i + d + 1, p, count);
            if (b != a)
                right = below[j] / (b - a);
        }

        return d * (left - right);
    }

    /// <summary>
    /// The point at <paramref name="t"/> of the spline whose control points' x (or y) coordinates are
    /// <paramref name="x"/>[<paramref name="first"/> + 2k], and if asked its first and second derivatives by t.
    /// </summary>
    public static (double Value, double First, double Second) Curve(ReadOnlySpan<double> x, int first, int count, int degree, double t)
    {
        int span = Span(t, degree, count);
        Span<double> n0 = stackalloc double[degree + 1], n1 = stackalloc double[degree + 1], n2 = stackalloc double[degree + 1];
        Evaluate(t, span, degree, count, n0, n1, n2);
        double v = 0, d1 = 0, d2 = 0;
        for (int j = 0; j <= degree; j++)
        {
            double c = x[first + 2 * (span - degree + j)];
            v += n0[j] * c;
            d1 += n1[j] * c;
            d2 += n2[j] * c;
        }

        return (v, d1, d2);
    }

    /// <summary>
    /// The parameter of the point of a spline (control points' coordinates in <paramref name="x"/> from
    /// <paramref name="offset"/>, x then y) nearest <paramref name="px"/>, <paramref name="py"/>, as a solve's start for a
    /// point on it: the nearest of 16 samples in each span and the end, the first of equals, then up to 8 of Newton's
    /// steps on (C(t) − P)·C′(t) = 0 within [0, spans], each taken only where the curve bends towards the point no more
    /// than it runs. Deterministic: the same + − × ÷ in the same order.
    /// </summary>
    public static double Nearest(ReadOnlySpan<double> x, int offset, int count, int degree, double px, double py)
    {
        int spans = count - degree;
        double best = 0, bestDistance = double.PositiveInfinity;
        for (int k = 0; k <= 16 * spans; k++)
        {
            double t = k / 16.0;
            var (cx, _, _) = Curve(x, offset, count, degree, t);
            var (cy, _, _) = Curve(x, offset + 1, count, degree, t);
            double dx = cx - px, dy = cy - py, distance = dx * dx + dy * dy;
            if (distance < bestDistance)
            {
                bestDistance = distance;
                best = t;
            }
        }

        for (int step = 0; step < 8; step++)
        {
            var (cx, x1, x2) = Curve(x, offset, count, degree, best);
            var (cy, y1, y2) = Curve(x, offset + 1, count, degree, best);
            double ex = cx - px, ey = cy - py;
            double f = ex * x1 + ey * y1, slope = ex * x2 + ey * y2 + (x1 * x1 + y1 * y1);
            if (!(slope > 0))
                break;
            double next = best - f / slope;
            next = next < 0 ? 0 : next > spans ? spans : next;
            if (next == best)
                break;
            best = next;
        }

        return best;
    }
}
