using Kerf.Engine.Numerics;

namespace Kerf.Modeling;

// The loft's arithmetic (decision 2711): homogeneous points, B-spline bases, a dense solver, and curves held
// as homogeneous poles, so a rational section stays exact through knot insertion and interpolation along the loft.

/// <summary>A homogeneous point: (w·P, w), or a vector (v, 0).</summary>
internal readonly record struct H4(double X, double Y, double Z, double W)
{
    public static H4 Zero => default;
    public static H4 Of(Point3D p, double w) => new(w * p.X, w * p.Y, w * p.Z, w);
    public static H4 OfVector(Vector3D v) => new(v.X, v.Y, v.Z, 0);
    public static H4 operator +(H4 a, H4 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.W + b.W);
    public static H4 operator -(H4 a, H4 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z, a.W - b.W);
    public static H4 operator *(double s, H4 a) => new(s * a.X, s * a.Y, s * a.Z, s * a.W);
    public Point3D Point => new(X / W, Y / W, Z / W);
    public Vector3D Spatial => new(X, Y, Z);
}

/// <summary>
/// A clamped B-spline basis: its knot sequence, the basis functions and their derivatives (The NURBS Book, A2.1 and A2.3),
/// and the averaged knots for interpolation (eq. 9.8).
/// </summary>
internal sealed class LoftBasis
{
    public int Degree { get; }
    public double[] Knots { get; }
    public int PoleCount => Knots.Length - Degree - 1;

    public LoftBasis(int degree, double[] knots) => (Degree, Knots) = (degree, knots);

    /// <summary>
    /// The basis for interpolating at the given parameters (one per condition, sorted, repeated where a point carries a
    /// derivative too): degree at most 3, the inner knots each the mean of `degree` consecutive parameters, so every
    /// basis function has a condition inside its support (Schoenberg–Whitney) and the system isn't singular.
    /// </summary>
    public static LoftBasis Interpolating(IReadOnlyList<double> parameters, int maxDegree = 3)
    {
        var n = parameters.Count;
        var p = Math.Min(maxDegree, n - 1);
        var knots = new double[n + p + 1];
        for (int i = 0; i <= p; i++)
            (knots[i], knots[n + i]) = (parameters[0], parameters[^1]);
        for (int j = 1; j < n - p; j++)
        {
            double sum = 0;
            for (int i = j; i < j + p; i++)
                sum += parameters[i];
            knots[j + p] = sum / p;
        }
        return new LoftBasis(p, knots);
    }

    public int Span(double u)
    {
        var n = PoleCount - 1;
        if (u >= Knots[n + 1])
            return n;
        if (u <= Knots[Degree])
            return Degree;
        int low = Degree, high = n + 1, mid = (low + high) / 2;
        while (u < Knots[mid] || u >= Knots[mid + 1])
        {
            if (u < Knots[mid])
                high = mid;
            else
                low = mid;
            mid = (low + high) / 2;
        }
        return mid;
    }

    /// <summary>A row of the whole basis: the k-th derivative of every basis function at u.</summary>
    public double[] Row(double u, int derivative)
    {
        var row = new double[PoleCount];
        var span = Span(u);
        var ders = Derivatives(span, u, derivative);
        for (int j = 0; j <= Degree; j++)
            row[span - Degree + j] = derivative <= Degree ? ders[derivative, j] : 0;
        return row;
    }

    /// <summary>
    /// <see cref="Derivatives(int, double, int)"/>'s rows 0 to <paramref name="n"/> (n at most the degree) into
    /// <paramref name="into"/>, row k at k·(p + 1), the same arithmetic in the same order (so the same values), without
    /// allocating: for the proof's many feet and points. False where the degree is too high for its scratch on the stack.
    /// </summary>
    public bool DerivativesInto(int span, double u, int n, Span<double> into)
    {
        int p = Degree;
        if (p > 32 || n > p || into.Length < (n + 1) * (p + 1))
            return false;
        int w = p + 1;
        Span<double> ndu = stackalloc double[w * w];
        Span<double> left = stackalloc double[w];
        Span<double> right = stackalloc double[w];
        ndu.Clear();
        left.Clear();
        right.Clear();
        ndu[0] = 1;
        for (int j = 1; j <= p; j++)
        {
            left[j] = u - Knots[span + 1 - j];
            right[j] = Knots[span + j] - u;
            double saved = 0;
            for (int r = 0; r < j; r++)
            {
                ndu[j * w + r] = right[r + 1] + left[j - r];
                var temp = ndu[r * w + j - 1] / ndu[j * w + r];
                ndu[r * w + j] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            ndu[j * w + j] = saved;
        }
        into[..((n + 1) * w)].Clear();
        for (int j = 0; j <= p; j++)
            into[j] = ndu[j * w + p];
        Span<double> a = stackalloc double[2 * w];
        a.Clear();
        for (int r = 0; r <= p; r++)
        {
            int s1 = 0, s2 = 1;
            a[0] = 1;
            for (int k = 1; k <= n; k++)
            {
                double d = 0;
                int rk = r - k, pk = p - k;
                if (r >= k)
                {
                    a[s2 * w] = a[s1 * w] / ndu[(pk + 1) * w + rk];
                    d = a[s2 * w] * ndu[rk * w + pk];
                }
                int j1 = rk >= -1 ? 1 : -rk;
                int j2 = r - 1 <= pk ? k - 1 : p - r;
                for (int j = j1; j <= j2; j++)
                {
                    a[s2 * w + j] = (a[s1 * w + j] - a[s1 * w + j - 1]) / ndu[(pk + 1) * w + rk + j];
                    d += a[s2 * w + j] * ndu[(rk + j) * w + pk];
                }
                if (r <= pk)
                {
                    a[s2 * w + k] = -a[s1 * w + k - 1] / ndu[(pk + 1) * w + r];
                    d += a[s2 * w + k] * ndu[r * w + pk];
                }
                into[k * w + r] = d;
                (s1, s2) = (s2, s1);
            }
        }
        double factor = p;
        for (int k = 1; k <= n; k++)
        {
            for (int j = 0; j <= p; j++)
                into[k * w + j] *= factor;
            factor *= p - k;
        }
        return true;
    }

    public double[,] Derivatives(int span, double u, int n)
    {
        int p = Degree;
        var ndu = new double[p + 1, p + 1];
        var left = new double[p + 1];
        var right = new double[p + 1];
        ndu[0, 0] = 1;
        for (int j = 1; j <= p; j++)
        {
            left[j] = u - Knots[span + 1 - j];
            right[j] = Knots[span + j] - u;
            double saved = 0;
            for (int r = 0; r < j; r++)
            {
                ndu[j, r] = right[r + 1] + left[j - r];
                var temp = ndu[r, j - 1] / ndu[j, r];
                ndu[r, j] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            ndu[j, j] = saved;
        }
        var ders = new double[Math.Max(n, p) + 1, p + 1];
        for (int j = 0; j <= p; j++)
            ders[0, j] = ndu[j, p];
        var a = new double[2, p + 1];
        for (int r = 0; r <= p; r++)
        {
            int s1 = 0, s2 = 1;
            a[0, 0] = 1;
            for (int k = 1; k <= Math.Min(n, p); k++)
            {
                double d = 0;
                int rk = r - k, pk = p - k;
                if (r >= k)
                {
                    a[s2, 0] = a[s1, 0] / ndu[pk + 1, rk];
                    d = a[s2, 0] * ndu[rk, pk];
                }
                int j1 = rk >= -1 ? 1 : -rk;
                int j2 = r - 1 <= pk ? k - 1 : p - r;
                for (int j = j1; j <= j2; j++)
                {
                    a[s2, j] = (a[s1, j] - a[s1, j - 1]) / ndu[pk + 1, rk + j];
                    d += a[s2, j] * ndu[rk + j, pk];
                }
                if (r <= pk)
                {
                    a[s2, k] = -a[s1, k - 1] / ndu[pk + 1, r];
                    d += a[s2, k] * ndu[r, pk];
                }
                ders[k, r] = d;
                (s1, s2) = (s2, s1);
            }
        }
        // p!/(p − k)! overflows an int past degree 12 (20!/12! at k = 8): a double (rounded only past 2^53)
        double factor = p;
        for (int k = 1; k <= Math.Min(n, p); k++)
        {
            for (int j = 0; j <= p; j++)
                ders[k, j] *= factor;
            factor *= p - k;
        }
        return ders;
    }

    /// <summary>The value (or a derivative) at u of the curve with these homogeneous poles.</summary>
    public H4 Evaluate(ReadOnlySpan<H4> poles, double u, int derivative = 0)
    {
        if (derivative > Degree)
            return H4.Zero;
        if (derivative == 0)
        {
            // The value alone, with nothing allocated (The NURBS Book, A2.2): the pairing's measure asks for many
            var at = Span(u);
            var p = Degree;
            Span<double> n = stackalloc double[p + 1];
            Span<double> left = stackalloc double[p + 1];
            Span<double> right = stackalloc double[p + 1];
            n[0] = 1;
            for (int j = 1; j <= p; j++)
            {
                left[j] = u - Knots[at + 1 - j];
                right[j] = Knots[at + j] - u;
                double saved = 0;
                for (int r = 0; r < j; r++)
                {
                    var temp = n[r] / (right[r + 1] + left[j - r]);
                    n[r] = saved + right[r + 1] * temp;
                    saved = left[j - r] * temp;
                }
                n[j] = saved;
            }
            var value = H4.Zero;
            for (int j = 0; j <= p; j++)
                value += n[j] * poles[at - p + j];
            return value;
        }
        var span = Span(u);
        var ders = Derivatives(span, u, derivative);
        var sum = H4.Zero;
        for (int j = 0; j <= Degree; j++)
            sum += ders[derivative, j] * poles[span - Degree + j];
        return sum;
    }

    /// <summary>Greville's abscissae: each pole's mean of its degree's knots, where interpolating at them is well posed.</summary>
    public double[] Greville()
    {
        var points = new double[PoleCount];
        for (int i = 0; i < PoleCount; i++)
        {
            double sum = 0;
            for (int k = 1; k <= Degree; k++)
                sum += Knots[i + k];
            points[i] = Degree == 0 ? Knots[i] : sum / Degree;
        }
        return points;
    }

    /// <summary>The knots as the kernel takes them: distinct values and their multiplicities.</summary>
    public (double[] Values, int[] Multiplicities) Distinct() => DistinctKnots(Knots);

    public static (double[] Values, int[] Multiplicities) DistinctKnots(IReadOnlyList<double> knots)
    {
        var values = new List<double>();
        var multiplicities = new List<int>();
        foreach (var k in knots)
        {
            if (values.Count > 0 && k == values[^1])
                multiplicities[^1]++;
            else
            {
                values.Add(k);
                multiplicities.Add(1);
            }
        }
        return ([.. values], [.. multiplicities]);
    }
}

/// <summary>
/// A dense LU factorization with partial pivoting, solved for many right-hand sides. Each row's work runs only over its
/// entries that can be other than zero (decision 3244; review 1, M3): a B-spline's interpolation is banded, and the
/// entries past a row's last that isn't zero are exactly zero, so skipping them changes no entry that isn't zero, and no
/// solution, to the bit (a zero entry is never used but as zero: it is skipped where it would multiply, and is never a
/// pivot), while the work on a band of width b falls from n³ to n²b and each solve's from n² to nb.
/// </summary>
internal sealed class LoftLu
{
    private readonly double[,] _a;
    private readonly double[][] _rows;
    private readonly int[] _pivot;
    private readonly int _n;
    // Each factored row's first entry below its diagonal and last above it that isn't zero (its own index where none is),
    // and each given row's first and last
    private readonly int[] _first, _last, _rowFirst, _rowLast;

    /// <summary>Null where the system is singular.</summary>
    public static LoftLu? Of(double[][] rows)
    {
        var lu = new LoftLu(rows, out var singular);
        return singular ? null : lu;
    }

    private LoftLu(double[][] rows, out bool singular)
    {
        _n = rows.Length;
        _rows = rows;
        _a = new double[_n, _n];
        _pivot = new int[_n];
        (_first, _last, _rowFirst, _rowLast) = (new int[_n], new int[_n], new int[_n], new int[_n]);
        singular = rows.Any(r => r.Length != _n);
        if (singular)
            return;
        // Each row's last entry that isn't zero, as the factorization goes (a row less a multiple of another reaches no
        // further than the further of the two)
        var reach = new int[_n];
        for (int i = 0; i < _n; i++)
        {
            (_rowFirst[i], _rowLast[i]) = (_n, -1);
            for (int j = 0; j < _n; j++)
            {
                _a[i, j] = rows[i][j];
                if (rows[i][j] != 0)
                    (_rowFirst[i], _rowLast[i]) = (Math.Min(_rowFirst[i], j), j);
            }
            reach[i] = _rowLast[i];
        }
        for (int k = 0; k < _n; k++)
        {
            int best = k;
            for (int i = k + 1; i < _n; i++)
                if (Math.Abs(_a[i, k]) > Math.Abs(_a[best, k]))
                    best = i;
            _pivot[k] = best;
            if (!(Math.Abs(_a[best, k]) >= 1e-14))
            {
                singular = true;
                return;
            }
            if (best != k)
            {
                for (int j = 0; j < _n; j++)
                    (_a[k, j], _a[best, j]) = (_a[best, j], _a[k, j]);
                (reach[k], reach[best]) = (reach[best], reach[k]);
            }
            for (int i = k + 1; i < _n; i++)
            {
                // A zero multiplier leaves the row as it was, so a row with nothing below the pivot (a clamped end) is exact
                if (_a[i, k] == 0)
                    continue;
                _a[i, k] /= _a[k, k];
                for (int j = k + 1; j <= reach[k]; j++)
                    _a[i, j] -= _a[i, k] * _a[k, j];
                reach[i] = Math.Max(reach[i], reach[k]);
            }
        }
        for (int i = 0; i < _n; i++)
        {
            (_first[i], _last[i]) = (i, i);
            for (int j = 0; j < i; j++)
                if (_a[i, j] != 0)
                {
                    _first[i] = j;
                    break;
                }
            for (int j = _n - 1; j > i; j--)
                if (_a[i, j] != 0)
                {
                    _last[i] = j;
                    break;
                }
        }
    }

    /// <summary>
    /// The solution, with one step of iterative refinement: the residual against the system as given is solved for and
    /// added, which recovers the digits a ring's closing rows (differences of derivatives) cost the factorization.
    /// </summary>
    public H4[] Solve(ReadOnlySpan<H4> rhs)
    {
        var x = SolveOnce(rhs);
        var residual = new H4[_n];
        for (int i = 0; i < _n; i++)
        {
            var r = rhs[i];
            for (int j = _rowFirst[i]; j <= _rowLast[i]; j++)
                if (_rows[i][j] != 0)
                    r -= _rows[i][j] * x[j];
            residual[i] = r;
        }
        var correction = SolveOnce(residual);
        for (int i = 0; i < _n; i++)
            x[i] += correction[i];
        return x;
    }

    private H4[] SolveOnce(ReadOnlySpan<H4> rhs)
    {
        var x = rhs.ToArray();
        for (int k = 0; k < _n; k++)
            if (_pivot[k] != k)
                (x[k], x[_pivot[k]]) = (x[_pivot[k]], x[k]);
        for (int i = 1; i < _n; i++)
            for (int j = _first[i]; j < i; j++)
                if (_a[i, j] != 0)
                    x[i] -= _a[i, j] * x[j];
        for (int i = _n - 1; i >= 0; i--)
        {
            for (int j = i + 1; j <= _last[i]; j++)
                if (_a[i, j] != 0)
                    x[i] -= _a[i, j] * x[j];
            x[i] = (1 / _a[i, i]) * x[i];
        }
        return x;
    }
}

/// <summary>
/// A clamped B-spline curve on [0, 1] held as homogeneous poles (w·P, w): rational or not, it is changed only by exact
/// steps (knot insertion, reversal, a weight's scale), so a section's curve stays the section's.
/// </summary>
internal sealed class HCurve
{
    public int Degree { get; }
    public double[] Knots { get; private set; }
    public H4[] Poles { get; private set; }

    public HCurve(int degree, double[] knots, H4[] poles) => (Degree, Knots, Poles) = (degree, knots, poles);

    public LoftBasis Basis => new(Degree, Knots);

    /// <summary>The kernel's B-spline, its parameter mapped linearly onto [0, 1], run backwards if asked.</summary>
    public static HCurve Of(BSplineCurve3D curve, bool backwards)
    {
        var sequence = curve.KnotSequence;
        var (t0, t1) = (curve.FirstParameter, curve.LastParameter);
        var degree = curve.Degree;
        var count = curve.ControlPointCount;
        var knots = new double[count + degree + 1];
        // The clamped sequence's ends, then the inner knots mapped
        for (int i = 0; i < knots.Length; i++)
            knots[i] = Math.Clamp((sequence[i] - t0) / (t1 - t0), 0, 1);
        var poles = new H4[count];
        for (int i = 0; i < count; i++)
            poles[i] = H4.Of(curve.ControlPoints[i], curve.IsRational ? curve.Weights[i] : 1);
        if (backwards)
        {
            Array.Reverse(poles);
            var reversed = new double[knots.Length];
            for (int i = 0; i < knots.Length; i++)
                reversed[i] = 1 - knots[knots.Length - 1 - i];
            knots = reversed;
        }
        return new HCurve(degree, knots, poles);
    }

    public H4 Evaluate(double u, int derivative = 0) => Basis.Evaluate(Poles, u, derivative);

    public Point3D PointAt(double u) => Evaluate(u).Point;

    /// <summary>The unit tangent at u, from S' = (A' − S w') / w.</summary>
    public Vector3D TangentAt(double u)
    {
        var h = Evaluate(u);
        var d = Evaluate(u, 1);
        var s = h.Point;
        return new Vector3D(d.X - s.X * d.W, d.Y - s.Y * d.W, d.Z - s.Z * d.W).Normalized();
    }

    public bool IsRational => Poles.Any(p => p.W != Poles[0].W);

    /// <summary>The weights scaled so the first is 1: the same curve.</summary>
    public void ScaleWeights(double factor)
    {
        for (int i = 0; i < Poles.Length; i++)
            Poles[i] = factor * Poles[i];
    }

    /// <summary>
    /// A rational Bézier (one span) reparametrized by a Möbius map so both its end weights are 1: the same curve
    /// (w_i·λ^i, λ^n = w_0 / w_n), so neighboring faces' shared edges meet whatever the section's weights.
    /// </summary>
    public bool TryUnitEndWeights()
    {
        var (w0, wn) = (Poles[0].W, Poles[^1].W);
        if (!(w0 > 0 && wn > 0))
            return false;
        ScaleWeights(1 / w0);
        wn = Poles[^1].W;
        if (Math.Abs(wn - 1) <= 1e-13)
            return true;
        if (Poles.Length != Degree + 1)
            return false;
        var lambda = Math.Pow(1 / wn, 1.0 / Degree);
        for (int i = 0; i < Poles.Length; i++)
            Poles[i] = Math.Pow(lambda, i) * Poles[i];
        return Math.Abs(Poles[^1].W - 1) <= 1e-12;
    }

    /// <summary>Inserts the knot u once (Boehm's algorithm, exact).</summary>
    public void InsertKnot(double u)
    {
        var p = Degree;
        var n = Poles.Length;
        var basis = Basis;
        var k = basis.Span(u);
        if (u >= Knots[^1])
            k = n - 1;
        var poles = new H4[n + 1];
        for (int i = 0; i <= k - p; i++)
            poles[i] = Poles[i];
        for (int i = k - p + 1; i <= k; i++)
        {
            var alpha = (u - Knots[i]) / (Knots[i + p] - Knots[i]);
            poles[i] = alpha * Poles[i] + (1 - alpha) * Poles[i - 1];
        }
        for (int i = k; i < n; i++)
            poles[i + 1] = Poles[i];
        var knots = new double[Knots.Length + 1];
        for (int i = 0; i <= k; i++)
            knots[i] = Knots[i];
        knots[k + 1] = u;
        for (int i = k + 1; i < Knots.Length; i++)
            knots[i + 1] = Knots[i];
        (Poles, Knots) = (poles, knots);
    }

    /// <summary>
    /// Inserts the knots in turn, each once: the same arithmetic as <see cref="InsertKnot"/> called for each (so the same
    /// poles to the bit), into arrays made once rather than at every insertion.
    /// </summary>
    public void InsertKnots(IReadOnlyList<double> us)
    {
        double[]? none = null;
        InsertKnots(us, ref none);
    }

    /// <summary>
    /// As <see cref="InsertKnots(IReadOnlyList{double})"/>, the same arithmetic to the bit, carrying each pole's rounding
    /// bound through it (decision 98205): <paramref name="bounds"/>[i] is ρ_i, pole i within ρ_i·S·W_i (each
    /// coordinate) and ρ_i·W_i (its weight) of the exact pole, W_i the exact weight and S bounding the exact poles' points'
    /// coordinates (every pole inserted lies in the hull of the curve's, so one S holds throughout). Each blend's ρ is
    /// <see cref="BlendBound"/> of its two poles'; a pole only moved keeps its own, so a pole is charged only for the
    /// insertions that reached it, not for every knot inserted. Null bounds: none carried.
    /// </summary>
    public void InsertKnots(IReadOnlyList<double> us, ref double[]? bounds)
    {
        if (us.Count == 0)
            return;
        var p = Degree;
        var (n, m) = (Poles.Length, Knots.Length);
        var poles = new H4[n + us.Count];
        var knots = new double[m + us.Count];
        Poles.CopyTo(poles, 0);
        Knots.CopyTo(knots, 0);
        double[]? rho = null;
        if (bounds is not null)
        {
            rho = new double[n + us.Count];
            bounds.CopyTo(rho, 0);
        }
        foreach (var u in us)
        {
            var k = Span(knots, n, p, u);
            if (u >= knots[m - 1])
                k = n - 1;
            // The tail moved up one, then the poles k − p + 1 to k blended downwards, so each blend reads its two poles
            // before either is written
            for (int i = n - 1; i >= k; i--)
                poles[i + 1] = poles[i];
            if (rho is not null)
                for (int i = n - 1; i >= k; i--)
                    rho[i + 1] = rho[i];
            for (int i = k; i >= k - p + 1; i--)
            {
                var alpha = (u - knots[i]) / (knots[i + p] - knots[i]);
                if (rho is not null)
                    rho[i] = BlendBound(alpha, poles[i], poles[i - 1], rho[i], rho[i - 1]);
                poles[i] = alpha * poles[i] + (1 - alpha) * poles[i - 1];
            }
            for (int i = m - 1; i >= k + 1; i--)
                knots[i + 1] = knots[i];
            knots[k + 1] = u;
            (n, m) = (n + 1, m + 1);
        }
        (Poles, Knots) = (poles, knots);
        if (rho is not null)
            bounds = rho;
    }

    /// <summary>
    /// The bound ρ on a Boehm blend α̃·a + fl(1 − α̃)·c of two computed poles, each within its ρ (in the sense of
    /// <see cref="InsertKnots(IReadOnlyList{double}, ref double[])"/>) of the exact a and c, against the exact blend
    /// α·a + (1 − α)·c (decision 98205). α = (t − k_i)/(k_{i+p} − k_i) is in [0, 1], the knots stored doubles: α̃ is
    /// within γ_3·α of it and fl(1 − α̃) within γ_3·α + u·(1 + γ_3) ≤ 4.001u of 1 − α. The computed blend's error, a
    /// coordinate, is at most |α̃ − α|·|ã| + |β̃ − β|·|c̃| + α·|ã − a| + β·|c̃ − c| + γ_2·(α̃·|ã| + β̃·|c̃|) ≤
    /// ρ_max·S·(α·W_a + β·W_c) + 6.002u·(1 + ρ_max)·S·(W_a + W_c), the exact blend's weight W = α·W_a + β·W_c, and
    /// W_a + W_c ≤ (1 + σ)·min(W_a, W_c) ≤ (1 + σ)·W, σ the exact weights' ratio, at most the computed ratio times
    /// (1 + ρ_max)/(1 − ρ_max). So, for ρ_max under a quarter, ρ = ρ_max + 8u·(1 + σ): no growth factor (the exact α
    /// carries the inputs' bounds), and only the two poles' own weights' spread, not the curve's. Infinite where ρ_max
    /// isn't under a quarter, α̃ isn't in [0, 1] or a weight isn't positive and finite.
    /// </summary>
    internal static double BlendBound(double alpha, H4 a, H4 c, double rhoA, double rhoC)
    {
        var most = Math.Max(rhoA, rhoC);
        if (!(most < 0.25) || !(alpha >= 0 && alpha <= 1) || !(a.W > 0 && c.W > 0) || !double.IsFinite(a.W) || !double.IsFinite(c.W))
            return double.PositiveInfinity;
        var ratio = ProofRounding.DivUp(Math.Max(a.W, c.W), Math.Min(a.W, c.W));
        var sigma = ProofRounding.MulUp(ratio, ProofRounding.DivUp(ProofRounding.AddUp(1, most), ProofRounding.Down(1 - most)));
        return ProofRounding.AddUp(most, ProofRounding.MulUp(8 * ProofRounding.U, ProofRounding.AddUp(1, sigma)));
    }

    // LoftBasis.Span over a curve's first `count` poles' knots
    private static int Span(double[] knots, int count, int degree, double u)
    {
        var n = count - 1;
        if (u >= knots[n + 1])
            return n;
        if (u <= knots[degree])
            return degree;
        int low = degree, high = n + 1, mid = (low + high) / 2;
        while (u < knots[mid] || u >= knots[mid + 1])
        {
            if (u < knots[mid])
                high = mid;
            else
                low = mid;
            mid = (low + high) / 2;
        }
        return mid;
    }

    /// <summary>How many times u is among the knots.</summary>
    public int Multiplicity(double u) => Knots.Count(k => k == u);

    /// <summary>The inner knots and their multiplicities.</summary>
    public IEnumerable<(double U, int Times)> InnerKnots()
    {
        var (values, multiplicities) = LoftBasis.DistinctKnots(Knots);
        for (int i = 1; i + 1 < values.Length; i++)
            yield return (values[i], multiplicities[i]);
    }

    /// <summary>The kernel's B-spline of this curve, rational only where its weights differ.</summary>
    public BSplineCurve3D ToBSpline()
    {
        var (values, multiplicities) = LoftBasis.DistinctKnots(Knots);
        var points = Poles.Select(p => p.Point).ToArray();
        return IsRational
            ? new BSplineCurve3D(points, values, multiplicities, Degree, weights: [.. Poles.Select(p => p.W)])
            : new BSplineCurve3D(points, values, multiplicities, Degree);
    }
}
