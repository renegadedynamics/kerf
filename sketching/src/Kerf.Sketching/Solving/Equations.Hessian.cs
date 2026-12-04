namespace Kerf.Sketching.Solving;

/// <summary>
/// The rows' second derivatives and the variables each reads (unit 17C): what the nearest-point and dragging phases need
/// for Newton's method on the Lagrangian (sketching/docs/dragging.md). Only + − × ÷ and √, each sum in the order written
/// (decision 2482).
/// </summary>
internal static partial class Equations
{
    /// <summary>The variables <paramref name="row"/> reads, sorted and distinct.</summary>
    public static int[] Variables(in Row row)
    {
        // Room on the stack for any row of three terms but a long spline's (Width)
        int width = Width(row);
        Span<int> buffer = width <= 3 * Numerics.Jet.Capacity ? stackalloc int[3 * Numerics.Jet.Capacity] : new int[width];
        int count = 0;
        Collect(row.T1, buffer, ref count);
        Collect(row.T2, buffer, ref count);
        Collect(row.T3, buffer, ref count);
        var span = buffer[..count];
        span.Sort();
        int distinct = 0;
        for (int i = 0; i < count; i++)
        {
            if (distinct == 0 || span[i] != span[distinct - 1])
                span[distinct++] = span[i];
        }

        return span[..distinct].ToArray();
    }

    internal static void Collect(in Term t, Span<int> into, ref int count)
    {
        switch (t.Kind)
        {
            case TermKind.Linear:
                into[count++] = t.I0;
                if (t.I1 >= 0)
                    into[count++] = t.I1;
                if (t.I2 >= 0)
                    into[count++] = t.I2;
                break;
            case TermKind.Distance:
                Point(t.I0, into, ref count);
                Point(t.I1, into, ref count);
                break;
            case TermKind.PointLine:
                Point(t.I0, into, ref count);
                if (t.I1 >= 0)
                    Point(t.I1, into, ref count);
                Point(t.I2, into, ref count);
                Point(t.I3, into, ref count);
                break;
            case TermKind.Angle:
                Point(t.I0, into, ref count);
                Point(t.I1, into, ref count);
                Point(t.I2, into, ref count);
                Point(t.I3, into, ref count);
                break;
            case TermKind.Unit:
                Point(t.I0, into, ref count);
                Point(t.I1, into, ref count);
                break;
            case TermKind.Bisector:
                Point(t.I0, into, ref count);
                Point(t.I1, into, ref count);
                Point(t.I2, into, ref count);
                break;
            case TermKind.SplinePoint:
                CollectSpline(t, into, ref count);
                break;
            case >= TermKind.EllipseOn:
                CollectEllipse(t, into, ref count);
                break;
        }

        static void Point(int i, Span<int> into, ref int count)
        {
            into[count++] = i;
            into[count++] = i + 1;
        }
    }

    /// <summary>
    /// Adds <paramref name="weight"/> times the row's Hessian at <paramref name="x"/> to <paramref name="sink"/>: each
    /// element (a, b) of the upper triangle, a ≤ b by variable index, once, as the sum of its contributions in a fixed order.
    /// </summary>
    public static void AddHessian<TSink>(in Row row, double weight, ReadOnlySpan<double> x, ref TSink sink) where TSink : struct, IHessianSink
    {
        if (weight == 0)
            return;
        TermHessian(row.T1, weight, x, ref sink);
        if (row.T2.Kind != TermKind.None)
            TermHessian(row.T2, weight, x, ref sink);
        if (row.T3.Kind != TermKind.None)
            TermHessian(row.T3, weight, x, ref sink);
    }

    // Each term is a function of two derived vectors u and v, each a combination of points: u = Σ cₖ·Pₖ over up to three
    // points, and so v. Its Hessian in (uₓ, u_y, vₓ, v_y), h, maps to the variables as Σ cₐ·c_b·h over the pairs.
    private static void TermHessian<TSink>(in Term t, double weight, ReadOnlySpan<double> x, ref TSink sink) where TSink : struct, IHessianSink
    {
        if (t.Kind == TermKind.SplinePoint)
        {
            SplineHessian(t, weight, x, ref sink);
            return;
        }

        Span<double> h = stackalloc double[16];
        var u = default(Combination);
        var v = default(Combination);
        switch (t.Kind)
        {
            case TermKind.Distance:
            {
                // c·|v|, v = Q − P: h_vv = c·(I − v̂v̂ᵀ)/|v|
                v = new Combination(t.I1, 1, t.I0, -1);
                double vx = x[t.I1] - x[t.I0], vy = x[t.I1 + 1] - x[t.I0 + 1];
                double length = Math.Sqrt(vx * vx + vy * vy);
                if (length == 0)
                    return;
                double c = t.D0 / (length * length * length);
                h[10] = c * (vy * vy);
                h[11] = c * -(vx * vy);
                h[14] = h[11];
                h[15] = c * (vx * vx);
                break;
            }

            case TermKind.PointLine:
            {
                // s·cross(d, e)/|d| = uᵀMv/|v| with u = e = X − A, v = d = B − A, M = [[0, −s], [s, 0]]
                u = t.I1 >= 0 ? new Combination(t.I0, 0.5, t.I1, 0.5, t.I2, -1) : new Combination(t.I0, 1, t.I2, -1);
                v = new Combination(t.I3, 1, t.I2, -1);
                if (!BilinearOverNorm(u, v, x, 0, -t.D0, t.D0, 0, h))
                    return;
                break;
            }

            case TermKind.Angle:
            {
                // (c·cross(u, v) − s·dot(u, v))/|v| = uᵀMv/|v|, M = [[−s, c], [−c, −s]]
                u = new Combination(t.I1, 1, t.I0, -1);
                v = new Combination(t.I3, 1, t.I2, -1);
                if (!BilinearOverNorm(u, v, x, -t.D1, t.D0, -t.D0, -t.D1, h))
                    return;
                break;
            }

            case >= TermKind.EllipseOn:
                EllipseHessian(t, weight, x, ref sink);
                return;

            case TermKind.Unit:
            {
                // c·dot(w, v)/|v|, w fixed: only h_vv, c·(−(w vᵀ + v wᵀ)/|v|³ − N·(I/|v|³ − 3vvᵀ/|v|⁵)), N = dot(w, v)
                v = new Combination(t.I1, 1, t.I0, -1);
                double vx = v.Value(x, 0), vy = v.Value(x, 1);
                double length = Math.Sqrt(vx * vx + vy * vy);
                if (length == 0)
                    return;
                double c = t.D0, wx = t.D1, wy = t.D2;
                double l3 = length * length * length, l5 = l3 * length * length;
                double n = wx * vx + wy * vy;
                h[10] = c * (-(2 * wx * vx) / l3 - n * (1 / l3 - 3 * vx * vx / l5));
                h[11] = c * (-(wx * vy + vx * wy) / l3 - n * (-3 * vx * vy / l5));
                h[14] = h[11];
                h[15] = c * (-(2 * wy * vy) / l3 - n * (1 / l3 - 3 * vy * vy / l5));
                break;
            }

            case TermKind.Bisector:
            {
                // dot(q, w)/|w|, q = P − (S + E)/2, w = S − E: M = I
                u = new Combination(t.I0, 1, t.I1, -0.5, t.I2, -0.5);
                v = new Combination(t.I1, 1, t.I2, -1);
                if (!BilinearOverNorm(u, v, x, 1, 0, 0, 1, h))
                    return;
                break;
            }

            default:
                return;   // linear: no second derivatives
        }

        // h in the derived coordinates (0, 1: u; 2, 3: v) to the variables
        for (int p = 0; p < 4; p++)
        {
            var cp = p < 2 ? u : v;
            int ap = p & 1;
            for (int q = 0; q < 4; q++)
            {
                double hpq = h[4 * p + q];
                if (hpq == 0)
                    continue;
                var cq = q < 2 ? u : v;
                int aq = q & 1;
                for (int i = 0; i < cp.Count; i++)
                {
                    int a = cp.Index(i) + ap;
                    double ca = cp.Coefficient(i);
                    for (int j = 0; j < cq.Count; j++)
                    {
                        int b = cq.Index(j) + aq;
                        if (a <= b)
                            sink.Add(a, b, weight * (ca * cq.Coefficient(j) * hpq));
                    }
                }
            }
        }
    }

    // f = uᵀMv/|v|: h_uu = 0; h_uv = M/|v| − (Mv)vᵀ/|v|³; h_vv = −((Mᵀu)vᵀ + v(Mᵀu)ᵀ)/|v|³ − N·(I/|v|³ − 3vvᵀ/|v|⁵)
    private static bool BilinearOverNorm(in Combination u, in Combination v, ReadOnlySpan<double> x, double m00, double m01, double m10, double m11, Span<double> h)
    {
        double ux = u.Value(x, 0), uy = u.Value(x, 1), vx = v.Value(x, 0), vy = v.Value(x, 1);
        double length = Math.Sqrt(vx * vx + vy * vy);
        if (length == 0)
            return false;
        double l2 = length * length;
        double l3 = l2 * length;
        double mvx = m00 * vx + m01 * vy, mvy = m10 * vx + m11 * vy;     // M·v
        double mux = m00 * ux + m10 * uy, muy = m01 * ux + m11 * uy;     // Mᵀ·u
        double n = ux * mvx + uy * mvy;
        // h_uv and h_vu
        h[2] = m00 / length - mvx * vx / l3;
        h[3] = m01 / length - mvx * vy / l3;
        h[6] = m10 / length - mvy * vx / l3;
        h[7] = m11 / length - mvy * vy / l3;
        h[8] = h[2];
        h[9] = h[6];
        h[12] = h[3];
        h[13] = h[7];
        // h_vv
        double l5 = l3 * l2;
        h[10] = -(mux * vx + vx * mux) / l3 - n * (1 / l3 - 3 * vx * vx / l5);
        h[11] = -(mux * vy + vx * muy) / l3 - n * (-3 * vx * vy / l5);
        h[14] = h[11];
        h[15] = -(muy * vy + vy * muy) / l3 - n * (1 / l3 - 3 * vy * vy / l5);
        return true;
    }

    // Σ cₖ·Pₖ over up to three points (each by its x index)
    private readonly struct Combination
    {
        private readonly int _i0, _i1, _i2;
        private readonly double _c0, _c1, _c2;

        public Combination(int i0, double c0, int i1, double c1, int i2 = -1, double c2 = 0)
        {
            _i0 = i0;
            _c0 = c0;
            _i1 = i1;
            _c1 = c1;
            _i2 = i2;
            _c2 = c2;
            Count = i2 >= 0 ? 3 : 2;
        }

        public int Count { get; }

        public int Index(int k) => k == 0 ? _i0 : k == 1 ? _i1 : _i2;

        public double Coefficient(int k) => k == 0 ? _c0 : k == 1 ? _c1 : _c2;

        public double Value(ReadOnlySpan<double> x, int axis)
        {
            double value = _c0 * x[_i0 + axis] + _c1 * x[_i1 + axis];
            if (Count == 3)
                value += _c2 * x[_i2 + axis];
            return value;
        }
    }
}

/// <summary>Where <see cref="Equations.AddHessian"/> puts each element of a Hessian's upper triangle.</summary>
internal interface IHessianSink
{
    void Add(int a, int b, double value);
}
