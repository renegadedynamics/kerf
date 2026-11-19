namespace Kerf.Sketching.Solving;

/// <summary>
/// The spline's term (unit 19D2; sketching/docs/equations.md, "Splines"): c times one coordinate of a spline's point at a
/// parameter that is itself a variable, Σₖ Nₖ(t)·xₖ, with its derivatives by the control points and by t. Only + − × ÷,
/// each sum in the order written (decision 2482).
/// </summary>
internal static partial class Equations
{
    // c·Σₖ Nₖ(t)·x[I0 + 2k], t = x[I3]; ∂/∂x[I0 + 2k] = c·Nₖ(t), ∂/∂t = c·Σₖ N′ₖ(t)·x[I0 + 2k]
    private static double SplineTerm(in Term t, ReadOnlySpan<double> x, Span<double> g)
    {
        int count = t.I1, p = t.I2;
        double u = x[t.I3];
        int span = SplineBasis.Span(u, p, count);
        Span<double> n0 = stackalloc double[p + 1];
        Span<double> n1 = g.IsEmpty ? default : stackalloc double[p + 1];
        SplineBasis.Evaluate(u, span, p, count, n0, n1, []);
        int first = t.I0 + 2 * (span - p);
        double c = t.D0, value = 0, slope = 0;
        for (int j = 0; j <= p; j++)
            value += n0[j] * x[first + 2 * j];
        if (!g.IsEmpty)
        {
            for (int j = 0; j <= p; j++)
            {
                g[first + 2 * j] += c * n0[j];
                slope += n1[j] * x[first + 2 * j];
            }

            g[t.I3] += c * slope;
        }

        return c * value;
    }

    // Its second derivatives: ∂²/∂t² = c·Σₖ N″ₖ(t)·xₖ, ∂²/∂xₖ∂t = c·N′ₖ(t), none between control points. The parameter's
    // index is above every coordinate's (SketchSystem puts parameters last), so each pair is (coordinate, parameter).
    private static void SplineHessian<TSink>(in Term t, double weight, ReadOnlySpan<double> x, ref TSink sink) where TSink : struct, IHessianSink
    {
        int count = t.I1, p = t.I2;
        double u = x[t.I3];
        int span = SplineBasis.Span(u, p, count);
        Span<double> n0 = stackalloc double[p + 1], n1 = stackalloc double[p + 1], n2 = stackalloc double[p + 1];
        SplineBasis.Evaluate(u, span, p, count, n0, n1, n2);
        int first = t.I0 + 2 * (span - p);
        double c = t.D0, bend = 0;
        for (int j = 0; j <= p; j++)
        {
            sink.Add(first + 2 * j, t.I3, weight * (c * n1[j]));
            bend += n2[j] * x[first + 2 * j];
        }

        sink.Add(t.I3, t.I3, weight * (c * bend));
    }

    private static void CollectSpline(in Term t, Span<int> into, ref int count)
    {
        for (int k = 0; k < t.I1; k++)
            into[count++] = t.I0 + 2 * k;
        into[count++] = t.I3;
    }

    // How many variables a row's terms may name, with repeats: what Variables needs room for
    private static int Width(in Row row) => Width(row.T1) + Width(row.T2) + Width(row.T3);

    private static int Width(in Term t) => t.Kind switch
    {
        TermKind.SplinePoint => t.I1 + 1,
        >= TermKind.EllipseOn => Numerics.Jet.Capacity,   // two ellipses and a point on each, at most
        _ => 8,
    };
}
