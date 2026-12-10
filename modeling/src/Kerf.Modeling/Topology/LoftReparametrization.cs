namespace Kerf.Modeling;

// Reparametrizing a curve by composition (decision 62001): C(φ(u)) for a strictly increasing cubic φ on [0, 1], made
// exactly as a B-spline of three times C's degree, so a set of curves can be brought to one common fraction (arc length
// or any other) without moving them. The controlled loft pairs its sections by it; a loft's rails can use it alike.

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
/// A curve composed with a <see cref="LoftMap"/>, exactly: on each span (the map's knots and the preimages of the curve's)
/// the curve's Bézier piece of degree p, composed with the map's cubic, is a Bézier of degree 3p, found by de Casteljau's
/// algorithm over polynomials (products of Bernstein polynomials, convex combinations of the poles); the B-spline's
/// poles are their blossoms at the knots, each inner knot as many times as the continuity it carries asks: 3p − 2 at
/// the map's (C2), 3p − (p − m) at a knot of the curve of multiplicity m. With the map's ends 0 and 1 it keeps the
/// curve's ends exactly.
/// </summary>
internal static class LoftComposition
{
    /// <summary>
    /// The composed curve and a bound on how far it may lie from C(φ(u)) (its Bézier pieces compared coefficient by
    /// coefficient with those composed directly); null where a piece's weights aren't all positive, so no bound holds.
    /// </summary>
    public static (HCurve Curve, double Bound)? Compose(HCurve curve, LoftMap map)
    {
        var p = curve.Degree;
        var n = 3 * p;
        // Composed about the curve's start, so the rounding goes with the curve's size and not its distance from the
        // origin, and moved back after
        var origin = curve.Poles[0].Point - new Point3D(0, 0, 0);
        H4 Shift(H4 h, double sign) => new(h.X + sign * h.W * origin.X, h.Y + sign * h.W * origin.Y, h.Z + sign * h.W * origin.Z, h.W);
        // The curve as Bézier pieces, every inner knot raised to the degree
        var (values, multiplicities) = LoftBasis.DistinctKnots(curve.Knots);
        var bezier = new HCurve(p, [.. curve.Knots], [.. curve.Poles.Select(h => Shift(h, -1))]);
        var inner = new List<double>();
        for (int i = 1; i + 1 < values.Length; i++)
            for (int m = multiplicities[i]; m < p; m++)
                inner.Add(values[i]);
        bezier.InsertKnots(inner);

        // The breaks in u: the map's inner knots (C2), and where the map reaches each of the curve's inner knots (C^(p−m));
        // one within 1e-12 of another is that one, carrying the lesser continuity
        var breaks = new List<(double U, int Continuity)>();
        var (mapValues, _) = LoftBasis.DistinctKnots(map.Knots);
        for (int i = 1; i + 1 < mapValues.Length; i++)
            breaks.Add((mapValues[i], 2));
        for (int i = 1; i + 1 < values.Length; i++)
        {
            var u = map.Inverse(values[i]);
            var continuity = p - multiplicities[i];
            var at = breaks.FindIndex(x => Math.Abs(x.U - u) <= 1e-12);
            if (at >= 0)
                breaks[at] = (breaks[at].U, Math.Min(breaks[at].Continuity, continuity));
            else if (u > 1e-12 && u < 1 - 1e-12)
                breaks.Add((u, continuity));
        }
        breaks.Sort((x, y) => x.U.CompareTo(y.U));
        var ends = new List<double> { 0 };
        ends.AddRange(breaks.Select(x => x.U));
        ends.Add(1);

        // Each span's composed Bézier
        var pieces = new H4[ends.Count - 1][];
        for (int j = 0; j + 1 < ends.Count; j++)
        {
            var (a, b) = (ends[j], ends[j + 1]);
            var middle = map.At((a + b) / 2);
            var k = 0;
            while (k + 2 < values.Length && middle >= values[k + 1])
                k++;
            var (k0, k1) = (values[k], values[k + 1]);
            var (f0, f1, f2, f3) = map.Bezier(a, b);
            double[] sigma = [(f0 - k0) / (k1 - k0), (f1 - k0) / (k1 - k0), (f2 - k0) / (k1 - k0), (f3 - k0) / (k1 - k0)];
            pieces[j] = Composed(bezier.Poles.AsSpan(k * p, p + 1), sigma);
        }

        // The knots, and the poles as blossoms
        var knots = new List<double>();
        for (int i = 0; i <= n; i++)
            knots.Add(0);
        foreach (var (u, continuity) in breaks)
            for (int m = Math.Clamp(n - continuity, 1, n); m > 0; m--)
                knots.Add(u);
        for (int i = 0; i <= n; i++)
            knots.Add(1);
        var count = knots.Count - n - 1;
        var poles = new H4[count];
        Span<double> args = stackalloc double[n];
        for (int i = 0; i < count; i++)
        {
            for (int a = 0; a < n; a++)
                args[a] = knots[i + 1 + a];
            // Of the spans the pole bears on, the one its knots lie least outside, so the blossom extrapolates least
            int best = -1;
            double least = double.PositiveInfinity;
            for (int j = 0; j + 1 < ends.Count; j++)
            {
                var (a, b) = (ends[j], ends[j + 1]);
                if (a < knots[i] || b > knots[i + n + 1])
                    continue;
                double outside = 0;
                foreach (var x in args)
                    outside = Math.Max(outside, Math.Max(a - x, x - b) / (b - a));
                if (outside < least)
                    (least, best) = (outside, j);
            }
            poles[i] = Blossom(pieces[best], ends[best], ends[best + 1], args);
        }
        // A polynomial curve stays one: its weights are 1, not 1 to roundoff
        if (!curve.IsRational && curve.Poles[0].W == 1)
            for (int i = 0; i < count; i++)
                poles[i] = H4.Of(poles[i].Point, 1);
        // The bound is on the curve about its start: the check below
        var check = new HCurve(n, [.. knots], [.. poles]);
        var placed = poles.Select(h => Shift(h, 1)).ToArray();
        // The ends are the curve's, exactly
        placed[0] = curve.Poles[0];
        placed[^1] = curve.Poles[^1];
        var composed = new HCurve(n, [.. knots], placed);

        // The bound: the composed B-spline's own Bézier pieces against those composed directly
        var raised = new List<double>();
        foreach (var (u, continuity) in breaks)
            for (int m = Math.Clamp(n - continuity, 1, n); m < n; m++)
                raised.Add(u);
        check.InsertKnots(raised);
        double bound = 0;
        for (int j = 0; j < pieces.Length; j++)
        {
            double dPoint = 0, dWeight = 0, reach = 0, least = double.PositiveInfinity, size = 0, heaviest = 0;
            for (int i = 0; i <= n; i++)
            {
                var (made, direct) = (check.Poles[j * n + i], pieces[j][i]);
                var d = made - direct;
                dPoint = Math.Max(dPoint, d.Spatial.Magnitude);
                dWeight = Math.Max(dWeight, Math.Abs(d.W));
                least = Math.Min(least, direct.W);
                if (direct.W > 0)
                    reach = Math.Max(reach, (direct.Point - new Point3D(0, 0, 0)).Magnitude);
                size = Math.Max(size, direct.Spatial.Magnitude);
                heaviest = Math.Max(heaviest, Math.Abs(direct.W));
            }
            // The direct pieces' own rounding: each coefficient is a sum of convex combinations, p levels of products, so
            // each part rounds by a few units of its own size's last bit
            dPoint += 4 * n * p * 1.2e-16 * size;
            dWeight += 4 * n * p * 1.2e-16 * heaviest;
            if (!(least - dWeight > 0))
                return null;
            bound = Math.Max(bound, (dPoint + reach * dWeight) / (least - dWeight));
        }
        // Moving back rounds each coordinate once, by its size's last bit
        bound += 2.3e-16 * (origin.Magnitude + 1);
        return (composed, bound);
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

    // The blossom of a Bézier on [a, b] at the given arguments: de Casteljau's algorithm, a different argument at each level
    private static H4 Blossom(H4[] piece, double a, double b, ReadOnlySpan<double> args)
    {
        var work = (H4[])piece.Clone();
        var n = piece.Length - 1;
        for (int level = 0; level < n; level++)
        {
            var t = (args[level] - a) / (b - a);
            for (int i = 0; i < n - level; i++)
                work[i] = (1 - t) * work[i] + t * work[i + 1];
        }
        return work[0];
    }

    private static double Binomial(int n, int k)
    {
        double r = 1;
        for (int i = 1; i <= k; i++)
            r = r * (n - k + i) / i;
        return r;
    }
}
