namespace Kerf.Modeling;

// Reparametrizing a curve (decisions 3075 and 90101): C(φ(u)) for a strictly increasing cubic φ on [0, 1], so a set of
// curves can be brought to one common fraction (arc length or any other) without moving them. The controlled loft pairs
// its sections by it. Decision 3075 made C∘φ exactly, a B-spline of three times C's degree; decision 90101 fits it at the
// column's degree instead, within a tolerance proved span by span against that exact composition.

/// <summary>
/// A strictly increasing cubic B-spline map of [0, 1] onto itself, interpolating given values at given nodes (not-a-knot:
/// its inner knots are the nodes but the second and the second last), so it is C2 and a curve composed with it keeps
/// its own continuity up to C2.
/// </summary>
internal sealed class LoftMap
{
    private readonly LoftBasis _basis;
    private readonly H4[] _poles;

    private LoftMap(LoftBasis basis, H4[] poles) => (_basis, _poles) = (basis, poles);

    public double[] Knots => _basis.Knots;

    /// <summary>
    /// The map through (nodes[i], values[i]), nodes from 0 to 1 and values from 0 to 1, both increasing; null where the
    /// system is singular or there are fewer than four nodes.
    /// </summary>
    public static LoftMap? Interpolating(IReadOnlyList<double> nodes, IReadOnlyList<double> values)
    {
        var n = nodes.Count - 1;
        if (n < 3 || values.Count != nodes.Count)
            return null;
        var knots = new double[n + 5];
        for (int i = 0; i < 4; i++)
            (knots[i], knots[n + 1 + i]) = (0, 1);
        for (int j = 2; j <= n - 2; j++)
            knots[j + 2] = nodes[j];
        var basis = new LoftBasis(3, knots);
        var lu = LoftLu.Of([.. nodes.Select(x => basis.Row(x, 0))]);
        if (lu is null)
            return null;
        var poles = lu.Solve([.. values.Select(v => new H4(v, 0, 0, 0))]);
        // A clamped spline's ends are its end values, exactly
        poles[0] = new H4(values[0], 0, 0, 0);
        poles[n] = new H4(values[n], 0, 0, 0);
        return new LoftMap(basis, poles);
    }

    /// <summary>
    /// Whether the map is proved strictly increasing: its derivative is a quadratic B-spline whose coefficients are
    /// 3(P[i+1] − P[i]) / (t[i+4] − t[i+1]), all positive where the poles increase, and its values are their weighted
    /// means with positive weights, so φ′ ≥ the least of them > 0 everywhere.
    /// </summary>
    public bool Increasing
    {
        get
        {
            for (int i = 0; i + 1 < _poles.Length; i++)
                if (!(_poles[i + 1].X > _poles[i].X))
                    return false;
            return _poles[0].X == 0 && _poles[^1].X == 1;
        }
    }

    public double At(double u) => _basis.Evaluate(_poles, u).X;

    public double Slope(double u) => _basis.Evaluate(_poles, u, 1).X;

    /// <summary>The u where the map takes the value y, by Newton's method kept within a bracket that bisection narrows.</summary>
    public double Inverse(double y)
    {
        if (y <= 0)
            return 0;
        if (y >= 1)
            return 1;
        double lo = 0, hi = 1, u = y;
        for (int i = 0; i < 100; i++)
        {
            var f = At(u) - y;
            if (f == 0)
                return u;
            if (f < 0)
                lo = u;
            else
                hi = u;
            var next = u - f / Slope(u);
            if (!(next > lo && next < hi))
                next = (lo + hi) / 2;
            if (Math.Abs(next - u) <= 1e-16 || hi - lo <= 1e-16)
                return next;
            u = next;
        }
        return u;
    }

    /// <summary>The map's cubic on [a, b] (within one of its spans) in Bernstein form: exact from its ends' values and slopes.</summary>
    public (double, double, double, double) Bezier(double a, double b)
    {
        var h = b - a;
        // A C2 cubic spline's slope is the same from either side of a knot, so a span ending on one is read alike
        var (fa, fb) = (At(a), At(b));
        var (sa, sb) = (Slope(a), Slope(b));
        return (fa, fa + h * sa / 3, fb - h * sb / 3, fb);
    }
}


/// <summary>
/// A curve composed with a <see cref="LoftMap"/>, C(φ(u)), read span by span exactly (decision 90101): on any span of u
/// within one span of the map and one of the curve's preimages, the curve's Bézier piece of degree p, composed with the
/// map's cubic, is a Bézier of degree 3p, found by de Casteljau's algorithm over polynomials (products of Bernstein
/// polynomials, convex combinations of the poles). It is no longer the loft's curve (decision 3075 made it so, at degree
/// 3p): it is what a fit at the curve's own degree is measured against, coefficient by coefficient, so the fit's distance
/// from C(φ(u)) is bounded, not sampled. Held about the curve's start, so the rounding goes with the curve's size and not
/// its distance from the origin.
/// </summary>
internal sealed class LoftComposition
{
    private readonly HCurve _bezier;
    private readonly double[] _values;
    private readonly int[] _multiplicities;

    public LoftComposition(HCurve curve, LoftMap map)
    {
        Curve = curve;
        Map = map;
        Origin = curve.Poles[0].Point - new Point3D(0, 0, 0);
        (_values, _multiplicities) = LoftBasis.DistinctKnots(curve.Knots);
        // The curve as Bézier pieces, every inner knot raised to the degree
        _bezier = new HCurve(curve.Degree, [.. curve.Knots], [.. curve.Poles.Select(h => Shifted(h, -1))]);
        var inner = new List<double>();
        for (int i = 1; i + 1 < _values.Length; i++)
            for (int m = _multiplicities[i]; m < curve.Degree; m++)
                inner.Add(_values[i]);
        _bezier.InsertKnots(inner);
    }

    public HCurve Curve { get; }

    public LoftMap Map { get; }

    /// <summary>The curve's start, about which it is composed.</summary>
    public Vector3D Origin { get; }

    public H4 Shifted(H4 h, double sign) => new(h.X + sign * h.W * Origin.X, h.Y + sign * h.W * Origin.Y, h.Z + sign * h.W * Origin.Z, h.W);

    /// <summary>
    /// Where C(φ(u)) may be less smooth than the map: the u where the map reaches each of the curve's inner knots, and the
    /// continuity there (C^(p − m) at a knot of multiplicity m).
    /// </summary>
    public IEnumerable<(double U, int Continuity)> Breaks()
    {
        for (int i = 1; i + 1 < _values.Length; i++)
            yield return (Map.Inverse(_values[i]), Curve.Degree - _multiplicities[i]);
    }

    /// <summary>C(φ(u)) about the curve's start, homogeneous.</summary>
    public H4 At(double u) => _bezier.Evaluate(Map.At(u));

    /// <summary>C(φ(u)) on [a, b], about the curve's start, as a Bézier of degree 3p: exact where [a, b] lies within one span of the map and one piece of the curve.</summary>
    public H4[] Span(double a, double b)
    {
        var p = Curve.Degree;
        var middle = Map.At((a + b) / 2);
        var k = 0;
        while (k + 2 < _values.Length && middle >= _values[k + 1])
            k++;
        var (k0, k1) = (_values[k], _values[k + 1]);
        var (f0, f1, f2, f3) = Map.Bezier(a, b);
        double[] sigma = [(f0 - k0) / (k1 - k0), (f1 - k0) / (k1 - k0), (f2 - k0) / (k1 - k0), (f3 - k0) / (k1 - k0)];
        return Composed(_bezier.Poles.AsSpan(k * p, p + 1), sigma);
    }

    /// <summary>The Bézier of degree 3p of a Bézier of degree p (its poles) at a cubic σ (its Bernstein coefficients).</summary>
    private static H4[] Composed(ReadOnlySpan<H4> poles, double[] sigma)
    {
        var p = poles.Length - 1;
        double[] rest = [1 - sigma[0], 1 - sigma[1], 1 - sigma[2], 1 - sigma[3]];
        var level = new H4[p + 1][];
        for (int i = 0; i <= p; i++)
            level[i] = [poles[i]];
        for (int l = 1; l <= p; l++)
            for (int i = 0; i <= p - l; i++)
                level[i] = Add(Times(rest, level[i]), Times(sigma, level[i + 1]));
        return level[0];
    }

    // The product of a cubic (Bernstein coefficients) and a Bézier of degree d: degree d + 3, each coefficient a convex
    // combination
    private static H4[] Times(double[] cubic, H4[] b)
    {
        var d = b.Length - 1;
        var result = new H4[d + 4];
        for (int k = 0; k <= d + 3; k++)
        {
            var sum = H4.Zero;
            for (int i = Math.Max(0, k - d); i <= Math.Min(3, k); i++)
                sum += (Binomial(3, i) * Binomial(d, k - i) / Binomial(d + 3, k) * cubic[i]) * b[k - i];
            result[k] = sum;
        }
        return result;
    }

    private static H4[] Add(H4[] a, H4[] b)
    {
        var result = new H4[a.Length];
        for (int i = 0; i < a.Length; i++)
            result[i] = a[i] + b[i];
        return result;
    }

    internal static double Binomial(int n, int k)
    {
        double r = 1;
        for (int i = 1; i <= k; i++)
            r = r * (n - k + i) / i;
        return r;
    }

    /// <summary>A Bézier raised to a degree, exactly (each step's poles convex combinations of the last's).</summary>
    public static H4[] Raised(H4[] poles, int degree)
    {
        var current = poles;
        for (int d = poles.Length - 1; d < degree; d++)
        {
            var next = new H4[d + 2];
            next[0] = current[0];
            next[d + 1] = current[d];
            for (int i = 1; i <= d; i++)
            {
                var a = (double)i / (d + 1);
                next[i] = a * current[i - 1] + (1 - a) * current[i];
            }
            current = next;
        }
        return current;
    }
}

/// <summary>
/// The fitted reparametrization (decision 90101, replacing 3075's exact composition): curves C_s(φ_s(u)) fitted, on one
/// knot vector for them all, by B-splines of a given degree (the column's, which the curves are raised to anyway),
/// interpolating at Greville's abscissae, and, where asked, refined, each span halved where any curve's fit isn't proved
/// within its tolerance. The proof is the composition's (<see cref="LoftComposition"/>): on each span of the fit both it and C(φ(u))
/// are polynomials, so the difference of their Bézier coefficients, both raised to one degree, bounds the distance
/// between the curves there. The fit's knots start from the map's (where φ is C2) and from where the map reaches each
/// curve's knots (where C(φ(u)) is only as smooth as the curve there), each as many times as that continuity asks, so a
/// corner stays a corner; the halvings add single knots. Its ends are the curves' ends exactly, and a polynomial curve's
/// fit is polynomial (weights exactly 1).
/// </summary>
internal static class LoftFit
{
    /// <summary>
    /// The fitted curves, each within its tolerance of C(φ(u)) (proved), and the largest bound of each; null where the fit
    /// would need more than <paramref name="mostPoles"/> poles, or is singular, or a curve's weights can't be bounded
    /// positive, or, unless <paramref name="finer"/>, where it would need any span cut finer than the breaks of the
    /// curves and maps.
    /// </summary>
    public static (HCurve[] Curves, double[] Bounds)? Fit(IReadOnlyList<LoftComposition> targets, int degree, IReadOnlyList<double> tolerances, int mostPoles, bool finer)
    {
        var q = degree;
        // The breaks, each with the continuity C(φ(u)) has there; within 1e-12 of another, that one, with the lesser
        var breaks = new List<(double U, int Continuity)>();
        void Add(double u, int continuity)
        {
            if (!(u > 1e-12 && u < 1 - 1e-12))
                return;
            var at = breaks.FindIndex(x => Math.Abs(x.U - u) <= 1e-12);
            if (at >= 0)
                breaks[at] = (breaks[at].U, Math.Min(breaks[at].Continuity, continuity));
            else
                breaks.Add((u, continuity));
        }
        foreach (var target in targets)
        {
            var (mapValues, _) = LoftBasis.DistinctKnots(target.Map.Knots);
            for (int i = 1; i + 1 < mapValues.Length; i++)
                Add(mapValues[i], 2);
            foreach (var (u, continuity) in target.Breaks())
                Add(u, continuity);
        }
        breaks.Sort((x, y) => x.U.CompareTo(y.U));

        int Poles() => q + 1 + breaks.Sum(x => Math.Clamp(q - x.Continuity, 1, q));
        if (Poles() > mostPoles)
            return null;
        for (int round = 0; ; round++)
        {
            var knots = new List<double>();
            for (int i = 0; i <= q; i++)
                knots.Add(0);
            foreach (var (u, continuity) in breaks)
                for (int m = Math.Clamp(q - continuity, 1, q); m > 0; m--)
                    knots.Add(u);
            for (int i = 0; i <= q; i++)
                knots.Add(1);
            var basis = new LoftBasis(q, [.. knots]);
            var nodes = basis.Greville();
            if (Band.Of(basis, nodes) is not { } band)
                return null;
            var ends = new List<double> { 0 };
            ends.AddRange(breaks.Select(x => x.U));
            ends.Add(1);
            var spans = ends.Count - 1;

            var curves = new HCurve[targets.Count];
            var bounds = new double[targets.Count];
            var marked = new bool[spans];
            for (int t = 0; t < targets.Count; t++)
            {
                var target = targets[t];
                var poles = band.Solve([.. nodes.Select(target.At)]);
                // The ends are the curve's, exactly (about its start)
                (poles[0], poles[^1]) = (target.Shifted(target.Curve.Poles[0], -1), target.Shifted(target.Curve.Poles[^1], -1));
                // A polynomial curve's fit stays one: its weights are 1, not 1 to roundoff
                var polynomial = target.Curve.Poles.All(h => h.W == 1);
                if (polynomial)
                    for (int i = 0; i < poles.Length; i++)
                        poles[i] = H4.Of(poles[i].Point, 1);
                var fitted = new HCurve(q, [.. knots], poles);
                // Its Bézier pieces, every inner knot raised to the degree
                var pieces = new HCurve(q, [.. knots], [.. poles]);
                var raise = new List<double>();
                foreach (var (u, continuity) in breaks)
                    for (int m = Math.Clamp(q - continuity, 1, q); m < q; m++)
                        raise.Add(u);
                pieces.InsertKnots(raise);
                double largest = 0;
                for (int j = 0; j < spans; j++)
                {
                    var bound = Apart(pieces.Poles.AsSpan(j * q, q + 1), target.Span(ends[j], ends[j + 1]), target.Curve.Degree);
                    if (bound is not { } b)
                        return null;
                    largest = Math.Max(largest, b);
                    if (!(b <= tolerances[t]))
                        marked[j] = true;
                }
                // Moving back rounds each coordinate once, by its size's last bit
                bounds[t] = largest + 2.3e-16 * (target.Origin.Magnitude + 1);
                var placed = fitted.Poles.Select(h => target.Shifted(h, 1)).ToArray();
                (placed[0], placed[^1]) = (target.Curve.Poles[0], target.Curve.Poles[^1]);
                if (polynomial)
                    for (int i = 1; i + 1 < placed.Length; i++)
                        placed[i] = H4.Of(placed[i].Point, 1);
                curves[t] = new HCurve(q, [.. knots], placed);
            }
            if (!marked.Any(x => x))
                return (curves, bounds);
            if (!finer)
                return null;
            for (int j = spans - 1; j >= 0; j--)
                if (marked[j])
                    breaks.Insert(j, ((ends[j] + ends[j + 1]) / 2, q - 1));
            if (Poles() > mostPoles)
                return null;
        }
    }

    /// <summary>
    /// A bound on the distance between two rational Bézier pieces on one span, the fit's and the target's (of degree 3p),
    /// from their coefficients raised to one degree: where the weights' difference is under the target's least weight,
    /// |P − Q| ≤ (largest point difference + reach · largest weight difference) / (least weight − largest weight
    /// difference), with each coefficient's rounding added; null where the weights can't be bounded positive.
    /// </summary>
    private static double? Apart(ReadOnlySpan<H4> fit, H4[] target, int p)
    {
        var n = Math.Max(fit.Length - 1, target.Length - 1);
        var made = LoftComposition.Raised(fit.ToArray(), n);
        var direct = LoftComposition.Raised(target, n);
        double dPoint = 0, dWeight = 0, reach = 0, least = double.PositiveInfinity, size = 0, heaviest = 0;
        for (int i = 0; i <= n; i++)
        {
            var d = made[i] - direct[i];
            dPoint = Math.Max(dPoint, d.Spatial.Magnitude);
            dWeight = Math.Max(dWeight, Math.Abs(d.W));
            least = Math.Min(least, direct[i].W);
            if (direct[i].W > 0)
                reach = Math.Max(reach, (direct[i].Point - new Point3D(0, 0, 0)).Magnitude);
            size = Math.Max(size, Math.Max(direct[i].Spatial.Magnitude, made[i].Spatial.Magnitude));
            heaviest = Math.Max(heaviest, Math.Max(Math.Abs(direct[i].W), Math.Abs(made[i].W)));
        }
        // Each coefficient's own rounding: the direct one is a sum of convex combinations, p levels of products, and the
        // raised ones a few more, so each part rounds by a few units of its own size's last bit
        dPoint += 4 * (n + 1) * (p + 1) * 1.2e-16 * size;
        dWeight += 4 * (n + 1) * (p + 1) * 1.2e-16 * heaviest;
        if (!(least - dWeight > 0))
            return null;
        return (dPoint + reach * dWeight) / (least - dWeight);
    }

    /// <summary>
    /// The interpolation's matrix at Greville's abscissae, banded (each row's q + 1 values lie within q of its diagonal) and
    /// factored without pivoting: a B-spline collocation matrix at its Greville abscissae is totally positive, for which
    /// Gaussian elimination without pivoting is stable (de Boor). Solved with one step of iterative refinement, as
    /// <see cref="LoftLu"/> is: at a high degree the collocation matrix's condition costs digits a fit within 1e-8 mm of
    /// a curve far from the origin needs.
    /// </summary>
    private sealed class Band
    {
        private readonly double[,] _a;
        private readonly double[,] _given;
        private readonly int _n;
        private readonly int _q;

        private Band(double[,] a, double[,] given, int n, int q) => (_a, _given, _n, _q) = (a, given, n, q);

        public static Band? Of(LoftBasis basis, double[] nodes)
        {
            var (n, q) = (basis.PoleCount, basis.Degree);
            if (nodes.Length != n)
                return null;
            // a[i, j − i + q], |j − i| ≤ q
            var a = new double[n, 2 * q + 1];
            for (int i = 0; i < n; i++)
            {
                var span = basis.Span(nodes[i]);
                var values = basis.Derivatives(span, nodes[i], 0);
                for (int j = 0; j <= q; j++)
                {
                    var column = span - q + j;
                    if (values[0, j] == 0)
                        continue;
                    if (Math.Abs(column - i) > q)
                        return null;
                    a[i, column - i + q] = values[0, j];
                }
            }
            var given = (double[,])a.Clone();
            for (int k = 0; k < n; k++)
            {
                var pivot = a[k, q];
                if (!(Math.Abs(pivot) >= 1e-14))
                    return null;
                for (int i = k + 1; i <= Math.Min(n - 1, k + q); i++)
                {
                    var below = a[i, k - i + q];
                    if (below == 0)
                        continue;
                    var factor = below / pivot;
                    a[i, k - i + q] = factor;
                    for (int j = k + 1; j <= Math.Min(n - 1, k + q); j++)
                        a[i, j - i + q] -= factor * a[k, j - k + q];
                }
            }
            return new Band(a, given, n, q);
        }

        public H4[] Solve(H4[] rhs)
        {
            var x = SolveOnce(rhs);
            var residual = new H4[_n];
            for (int i = 0; i < _n; i++)
            {
                var r = rhs[i];
                for (int j = Math.Max(0, i - _q); j <= Math.Min(_n - 1, i + _q); j++)
                    if (_given[i, j - i + _q] != 0)
                        r -= _given[i, j - i + _q] * x[j];
                residual[i] = r;
            }
            var correction = SolveOnce(residual);
            for (int i = 0; i < _n; i++)
                x[i] += correction[i];
            return x;
        }

        private H4[] SolveOnce(H4[] rhs)
        {
            var x = (H4[])rhs.Clone();
            for (int i = 0; i < _n; i++)
                for (int j = Math.Max(0, i - _q); j < i; j++)
                    if (_a[i, j - i + _q] != 0)
                        x[i] -= _a[i, j - i + _q] * x[j];
            for (int i = _n - 1; i >= 0; i--)
            {
                for (int j = i + 1; j <= Math.Min(_n - 1, i + _q); j++)
                    if (_a[i, j - i + _q] != 0)
                        x[i] -= _a[i, j - i + _q] * x[j];
                x[i] = (1 / _a[i, _q]) * x[i];
            }
            return x;
        }
    }
}
