namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    /// <summary>
    /// A rational Bézier patch of a loft's surface, in homogeneous form, with where it lies round the loft: U is its face's
    /// column (from 0) plus its own u, V its v along the loft.
    /// </summary>
    private sealed class Patch
    {
        public required int P { get; init; }
        public required int Q { get; init; }
        public required H4[,] Poles { get; init; }
        public required double U0 { get; init; }
        public required double U1 { get; init; }
        public required double V0 { get; init; }
        public required double V1 { get; init; }
        public int Depth => DepthU + DepthV;
        public int DepthU { get; init; }
        public int DepthV { get; init; }

        // The box of the patch's poles: its points are weighted means of them, with positive weights
        public (Point3D Min, Point3D Max) Box()
        {
            double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue;
            double x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
            foreach (var h in Poles)
            {
                var p = h.Point;
                (x0, y0, z0) = (Math.Min(x0, p.X), Math.Min(y0, p.Y), Math.Min(z0, p.Z));
                (x1, y1, z1) = (Math.Max(x1, p.X), Math.Max(y1, p.Y), Math.Max(z1, p.Z));
            }
            return (new Point3D(x0, y0, z0), new Point3D(x1, y1, z1));
        }

        public (Patch Low, Patch High) Split(bool inU)
        {
            var (low, high) = (new H4[P + 1, Q + 1], new H4[P + 1, Q + 1]);
            var degree = inU ? P : Q;
            Span<H4> line = stackalloc H4[degree + 1];
            for (int r = 0; r <= (inU ? Q : P); r++)
            {
                for (int i = 0; i <= degree; i++)
                    line[i] = inU ? Poles[i, r] : Poles[r, i];
                // de Casteljau at a half: the triangle's left edge is the low half's poles, its right edge the high's
                if (inU)
                    (low[0, r], high[degree, r]) = (line[0], line[degree]);
                else
                    (low[r, 0], high[r, degree]) = (line[0], line[degree]);
                for (int level = 1; level <= degree; level++)
                {
                    for (int i = 0; i <= degree - level; i++)
                        line[i] = 0.5 * (line[i] + line[i + 1]);
                    if (inU)
                        (low[level, r], high[degree - level, r]) = (line[0], line[degree - level]);
                    else
                        (low[r, level], high[r, degree - level]) = (line[0], line[degree - level]);
                }
            }
            var (um, vm) = ((U0 + U1) / 2, (V0 + V1) / 2);
            return inU
                ? (new Patch { P = P, Q = Q, Poles = low, U0 = U0, U1 = um, V0 = V0, V1 = V1, DepthU = DepthU + 1, DepthV = DepthV },
                   new Patch { P = P, Q = Q, Poles = high, U0 = um, U1 = U1, V0 = V0, V1 = V1, DepthU = DepthU + 1, DepthV = DepthV })
                : (new Patch { P = P, Q = Q, Poles = low, U0 = U0, U1 = U1, V0 = V0, V1 = vm, DepthU = DepthU, DepthV = DepthV + 1 },
                   new Patch { P = P, Q = Q, Poles = high, U0 = U0, U1 = U1, V0 = vm, V1 = V1, DepthU = DepthU, DepthV = DepthV + 1 });
        }

        // The point and first derivatives at (s, t) of the patch's own [0, 1]²
        public (Point3D S, Vector3D Su, Vector3D Sv) Derivatives(double s, double t)
        {
            Span<double> bu = stackalloc double[P + 1], du = stackalloc double[P + 1];
            Span<double> bv = stackalloc double[Q + 1], dv = stackalloc double[Q + 1];
            Bernstein(P, s, bu, du);
            Bernstein(Q, t, bv, dv);
            H4 h = default, hu = default, hv = default;
            for (int i = 0; i <= P; i++)
                for (int j = 0; j <= Q; j++)
                {
                    var pole = Poles[i, j];
                    h += (bu[i] * bv[j]) * pole;
                    hu += (du[i] * bv[j]) * pole;
                    hv += (bu[i] * dv[j]) * pole;
                }
            var point = h.Point;
            Vector3D Of(H4 d) => new((d.X - point.X * d.W) / h.W, (d.Y - point.Y * d.W) / h.W, (d.Z - point.Z * d.W) / h.W);
            return (point, Of(hu), Of(hv));
        }

        /// <summary>
        /// Proves the surface's normal never vanishes over the patch (decision 11204). S_u = (A_u·w − A·w_u) / w², and the
        /// numerator is a Bézier patch whose control vectors are found exactly (a product of Béziers is one); its values
        /// are their weighted means, so every S_u lies in the cone they span, and likewise S_v. Where both cones are
        /// narrower than a right angle and neither holds a direction parallel to one the other holds, S_u × S_v can't
        /// vanish anywhere in the patch. As the patch shrinks, its control vectors close on its derivatives.
        /// </summary>
        public bool Proved()
        {
            foreach (var h in Poles)
                if (!(h.W > 0))
                    return false;
            var rational = false;
            foreach (var h in Poles)
                rational |= h.W != Poles[0, 0].W;
            var (au, wu) = (Difference(true), DifferenceWeights(true));
            var (av, wv) = (Difference(false), DifferenceWeights(false));
            var cu = rational ? Numerator(au, wu, P - 1, Q) : au;
            var cv = rational ? Numerator(av, wv, P, Q - 1) : av;
            if (Cone(cu) is not { } u || Cone(cv) is not { } v)
                return false;
            var between = Angle(u.Axis, v.Axis);
            return between - u.Spread - v.Spread > 1e-9 && between + u.Spread + v.Spread < Math.PI - 1e-9;
        }

        // A_u's or A_v's control vectors: the poles' differences, times the degree
        private Vector3D[,] Difference(bool inU)
        {
            var (m, n) = inU ? (P, Q + 1) : (P + 1, Q);
            var result = new Vector3D[m, n];
            for (int i = 0; i < m; i++)
                for (int j = 0; j < n; j++)
                {
                    var d = inU ? Poles[i + 1, j] - Poles[i, j] : Poles[i, j + 1] - Poles[i, j];
                    result[i, j] = (inU ? P : Q) * d.Spatial;
                }
            return result;
        }

        private double[,] DifferenceWeights(bool inU)
        {
            var (m, n) = inU ? (P, Q + 1) : (P + 1, Q);
            var result = new double[m, n];
            for (int i = 0; i < m; i++)
                for (int j = 0; j < n; j++)
                    result[i, j] = (inU ? P : Q) * (inU ? Poles[i + 1, j].W - Poles[i, j].W : Poles[i, j + 1].W - Poles[i, j].W);
            return result;
        }

        // A_d·w − A·w_d as a Bézier patch: each product's control points by the product rule for Bernstein bases
        private Vector3D[,] Numerator(Vector3D[,] ad, double[,] wd, int dp, int dq)
        {
            var (degreeU, degreeV) = (dp + P, dq + Q);
            var result = new Vector3D[degreeU + 1, degreeV + 1];
            for (int i1 = 0; i1 <= dp; i1++)
                for (int j1 = 0; j1 <= dq; j1++)
                    for (int i2 = 0; i2 <= P; i2++)
                        for (int j2 = 0; j2 <= Q; j2++)
                        {
                            var scale = Binomial(dp, i1) * Binomial(P, i2) / Binomial(degreeU, i1 + i2)
                                        * Binomial(dq, j1) * Binomial(Q, j2) / Binomial(degreeV, j1 + j2);
                            var h = Poles[i2, j2];
                            // A_d at (i1, j1) times w at (i2, j2), less A at (i2, j2) times w_d at (i1, j1)
                            result[i1 + i2, j1 + j2] += scale * (h.W * ad[i1, j1] - wd[i1, j1] * h.Spatial);
                        }
            return result;
        }

        // The cone the control vectors span, as an axis and the largest angle from it, or null where it reaches a right
        // angle (or a corner's vector, the derivative itself there, vanishes)
        private static (Vector3D Axis, double Spread)? Cone(Vector3D[,] vectors)
        {
            var (m, n) = (vectors.GetLength(0), vectors.GetLength(1));
            double largest = 0;
            foreach (var x in vectors)
                largest = Math.Max(largest, x.Magnitude);
            if (!(largest > 0))
                return null;
            var floor = 1e-12 * largest;
            foreach (var corner in (ReadOnlySpan<Vector3D>)[vectors[0, 0], vectors[m - 1, 0], vectors[0, n - 1], vectors[m - 1, n - 1]])
                if (!(corner.Magnitude > floor))
                    return null;
            var sum = new Vector3D(0, 0, 0);
            foreach (var x in vectors)
                if (x.Magnitude > floor)
                    sum += x / x.Magnitude;
            if (!(sum.Magnitude > 0))
                return null;
            var axis = sum / sum.Magnitude;
            double spread = 0;
            foreach (var x in vectors)
                if (x.Magnitude > floor)
                    spread = Math.Max(spread, Angle(axis, x));
            return spread < Math.PI / 2 - 1e-9 ? (axis, spread) : null;
        }

        private static double Binomial(int n, int k)
        {
            double result = 1;
            for (int i = 1; i <= k; i++)
                result = result * (n - k + i) / i;
            return result;
        }

        /// <summary>A fold or a pinch seen in the patch: its normal turned over between its corners and middle, or vanishing.</summary>
        public Point3D? Folds()
        {
            ReadOnlySpan<(double, double)> at = [(0.5, 0.5), (0, 0), (1, 0), (0, 1), (1, 1), (0.5, 0), (0.5, 1), (0, 0.5), (1, 0.5)];
            Span<Vector3D> normals = stackalloc Vector3D[at.Length];
            Span<Point3D> points = stackalloc Point3D[at.Length];
            double scale = 0;
            for (int i = 0; i < at.Length; i++)
            {
                var (s, su, sv) = Derivatives(at[i].Item1, at[i].Item2);
                (points[i], normals[i]) = (s, su.Crossed(sv));
                scale = Math.Max(scale, su.Magnitude + sv.Magnitude);
            }
            // A normal that vanishes beside the patch's derivatives is a pinch (both derivatives in line, or one gone)
            for (int i = 0; i < at.Length; i++)
                if (!(normals[i].Magnitude > 1e-9 * scale * scale))
                    return points[i];
            for (int i = 0; i < at.Length; i++)
                for (int j = i + 1; j < at.Length; j++)
                    if (normals[i].Dot(normals[j]) < 0)
                        return Derivatives((at[i].Item1 + at[j].Item1) / 2, (at[i].Item2 + at[j].Item2) / 2).S;
            return null;
        }
    }

    // The Bernstein polynomials of a degree at t and their derivatives
    private static void Bernstein(int degree, double t, Span<double> values, Span<double> derivatives)
    {
        Span<double> lower = stackalloc double[degree + 1];
        lower[0] = 1;
        for (int d = 1; d < degree; d++)
        {
            for (int i = d; i >= 0; i--)
                lower[i] = (i < d ? (1 - t) * lower[i] : 0) + (i > 0 ? t * lower[i - 1] : 0);
        }
        // values from the degree below
        if (degree == 0)
        {
            values[0] = 1;
            derivatives[0] = 0;
            return;
        }
        for (int i = 0; i <= degree; i++)
        {
            values[i] = (i < degree ? (1 - t) * lower[i] : 0) + (i > 0 ? t * lower[i - 1] : 0);
            derivatives[i] = degree * ((i > 0 ? lower[i - 1] : 0) - (i < degree ? lower[i] : 0));
        }
    }

    /// <summary>
    /// What the fold check found: where, and whether a fold or pinch (local) or a crossing; for a crossing, how near the
    /// two parts came (the size of the boxes it couldn't part).
    /// </summary>
    private sealed record FoldFinding(Point3D At, bool Crossing, bool Unproved, double Within = 0);

    // How deep a patch is halved to prove its normal never vanishes, how many patches (or pairs) may be tried, and how deep
    // two patches whose boxes meet are halved to part them (the boxes then a 4000th of their first size each way)
    private const int MostDepth = 18;
    private const int MostPatches = 40000;
    private const int MostPartDepth = 24;

    /// <summary>
    /// Whether the loft's lateral surfaces fold, pinch or cross themselves (decision 11204). Each surface is cut into its
    /// Bézier patches, each halved until its normal is proved never to vanish within it (a fold or a pinch is a place where
    /// it does), and the patches' pole boxes are kept apart from those of every patch that doesn't touch them, halved
    /// until they part, and from the end caps' planes.
    /// </summary>
    private static FoldFinding? Folds(List<Patch> patches, bool[] sliver, bool ring, IReadOnlyList<(Point3D Origin, Vector3D Normal, Point3D Min, Point3D Max, double V)> caps, double size)
    {
        var leaves = new List<(Patch Patch, Point3D Min, Point3D Max)>();
        var stack = new Stack<Patch>(patches);
        int tried = 0;
        while (stack.Count > 0)
        {
            var patch = stack.Pop();
            if (++tried > MostPatches)
                return new FoldFinding(patch.Derivatives(0.5, 0.5).S, false, true);
            if (patch.Proved())
            {
                var (min, max) = patch.Box();
                leaves.Add((patch, min, max));
                continue;
            }
            // Only a small patch's normals can be compared for a fold: a large one bends legitimately by more than a right
            // angle across it (a twisted ruled face, half a turn of an arc), while a sixteenth of a span each way bends
            // little and a fold flips
            if (Math.Min(patch.DepthU, patch.DepthV) >= 4 && patch.Folds() is { } at)
                return new FoldFinding(at, false, false);
            if (patch.Depth >= MostDepth)
                return new FoldFinding(patch.Derivatives(0.5, 0.5).S, false, true);
            // Halved each way in turn: the bound's cross term (S_uv) shrinks only as both sides do
            var (low, high) = patch.Split(patch.DepthU <= patch.DepthV);
            stack.Push(high);
            stack.Push(low);
        }

        var margin = 1e-9 * Math.Max(1, size);
        // Patches that don't touch round the loft must lie apart
        leaves.Sort((a, b) => a.Min.X.CompareTo(b.Min.X));
        for (int a = 0; a < leaves.Count; a++)
            for (int b = a + 1; b < leaves.Count; b++)
            {
                if (leaves[b].Min.X > leaves[a].Max.X + margin)
                    break;
                if (!Overlap(leaves[a].Min, leaves[a].Max, leaves[b].Min, leaves[b].Max, margin)
                    || Touch(leaves[a].Patch, leaves[b].Patch, sliver, ring))
                    continue;
                if (Apart(leaves[a].Patch, leaves[b].Patch, margin) is { } meet)
                    return meet;
            }
        // And the caps: no patch away from a cap's own section passes through its plane within the section's box
        foreach (var (origin, normal, min, max, v) in caps)
            foreach (var (patch, pmin, pmax) in leaves)
            {
                if ((v == 0 && patch.V0 <= 1e-12) || (v == 1 && patch.V1 >= 1 - 1e-12) || !Overlap(pmin, pmax, min, max, margin))
                    continue;
                if (Crosses(patch, origin, normal, min, max, margin) is { } meet)
                    return meet;
            }
        return null;
    }

    private static bool Overlap(Point3D a0, Point3D a1, Point3D b0, Point3D b1, double margin) =>
        a0.X <= b1.X + margin && b0.X <= a1.X + margin && a0.Y <= b1.Y + margin && b0.Y <= a1.Y + margin
        && a0.Z <= b1.Z + margin && b0.Z <= a1.Z + margin;

    // Whether two patches touch round the loft: their places meet, round the columns (a section is closed) and, for a ring,
    // round the loft too
    // round the loft too. Columns narrower than a thousandth of the loft (where two sections' vertices nearly meet) are
    // passed over: the patches either side meet across them, nearer than any test could part
    private static bool Touch(Patch a, Patch b, bool[] sliver, bool ring)
    {
        const double slack = 1e-12;
        var columns = sliver.Length;
        // Whether the stretch round the columns from `from` to `to` (each a column's edge) is all slivers
        bool Slivers(double from, double to)
        {
            if (Math.Abs(from - Math.Round(from)) > slack || Math.Abs(to - Math.Round(to)) > slack)
                return false;
            var (j, end) = ((int)Math.Round(from), (int)Math.Round(to));
            if (end < j)
                end += columns;
            for (; j < end; j++)
                if (!sliver[j % columns])
                    return false;
            return true;
        }
        bool MeetU()
        {
            if (a.U0 <= b.U1 + slack && b.U0 <= a.U1 + slack)
                return true;
            // Round the section, either way, the gap all slivers
            return Slivers(a.U1, b.U0 < a.U1 ? b.U0 + columns : b.U0) || Slivers(b.U1, a.U0 < b.U1 ? a.U0 + columns : a.U0);
        }
        bool MeetV() =>
            a.V0 <= b.V1 + slack && b.V0 <= a.V1 + slack
            || ring && (a.V0 + 1 <= b.V1 + slack && b.V0 <= a.V1 + 1 + slack || b.V0 + 1 <= a.V1 + slack && a.V0 <= b.V1 + 1 + slack);
        return MeetU() && MeetV();
    }

    // Two patches that don't touch, halved until their pole boxes part; null if they do, else where they meet
    private static FoldFinding? Apart(Patch a, Patch b, double margin)
    {
        var pairs = new Stack<(Patch A, Patch B, int Depth)>();
        pairs.Push((a, b, 0));
        int tried = 0;
        while (pairs.Count > 0)
        {
            var (x, y, depth) = pairs.Pop();
            // Two surfaces that run along each other closely, but apart, can take many halvings to part: past this many,
            // the loft is refused as not shown free of crossings, rather than taking minutes
            if (++tried > MostPatches)
                return new FoldFinding(x.Derivatives(0.5, 0.5).S, false, true);
            var (x0, x1) = x.Box();
            var (y0, y1) = y.Box();
            if (!Overlap(x0, x1, y0, y1, margin) || Parted(x, y, margin))
                continue;
            if (depth >= MostPartDepth)
                return new FoldFinding(x.Derivatives(0.5, 0.5).S, true, false, Math.Max(x0.DistanceTo(x1), y0.DistanceTo(y1)));
            // The larger box is halved, across its patch's longer side
            var bigger = x0.DistanceTo(x1) >= y0.DistanceTo(y1);
            var split = bigger ? x : y;
            var (_, su, sv) = split.Derivatives(0.5, 0.5);
            var (low, high) = split.Split(su.Magnitude >= sv.Magnitude);
            if (bigger)
            {
                pairs.Push((low, y, depth + 1));
                pairs.Push((high, y, depth + 1));
            }
            else
            {
                pairs.Push((x, low, depth + 1));
                pairs.Push((x, high, depth + 1));
            }
        }
        return null;
    }

    // Whether the plane square to the line between two patches' middles parts their poles: a tighter test than their
    // boxes for curved patches side by side
    private static bool Parted(Patch a, Patch b, double margin)
    {
        var (ca, cb) = (a.Poles[a.P / 2, a.Q / 2].Point, b.Poles[b.P / 2, b.Q / 2].Point);
        var d = cb - ca;
        if (!(d.Magnitude > 0))
            return false;
        d /= d.Magnitude;
        double highest = double.MinValue, lowest = double.MaxValue;
        foreach (var h in a.Poles)
            highest = Math.Max(highest, (h.Point - ca).Dot(d));
        foreach (var h in b.Poles)
            lowest = Math.Min(lowest, (h.Point - ca).Dot(d));
        return highest + margin < lowest;
    }

    // A patch away from a cap, halved until its poles lie on one side of the cap's plane or outside the cap's box
    private static FoldFinding? Crosses(Patch patch, Point3D origin, Vector3D normal, Point3D min, Point3D max, double margin)
    {
        var stack = new Stack<(Patch Patch, int Depth)>();
        stack.Push((patch, 0));
        while (stack.Count > 0)
        {
            var (p, depth) = stack.Pop();
            var (p0, p1) = p.Box();
            if (!Overlap(p0, p1, min, max, margin))
                continue;
            double low = double.MaxValue, high = double.MinValue;
            foreach (var h in p.Poles)
            {
                var d = (h.Point - origin).Dot(normal);
                (low, high) = (Math.Min(low, d), Math.Max(high, d));
            }
            if (low > margin || high < -margin)
                continue;
            if (depth >= MostPartDepth)
                return new FoldFinding(p.Derivatives(0.5, 0.5).S, true, false, p0.DistanceTo(p1));
            var (_, su, sv) = p.Derivatives(0.5, 0.5);
            var (a, b) = p.Split(su.Magnitude >= sv.Magnitude);
            stack.Push((a, depth + 1));
            stack.Push((b, depth + 1));
        }
        return null;
    }

    /// <summary>A column's surface cut into its Bézier patches (knots inserted until each inner one is as many as the degree).</summary>
    private static IEnumerable<Patch> BezierPatches(H4[,] grid, LoftBasis u, LoftBasis v, int column)
    {
        var (nu, nv) = (grid.GetLength(0), grid.GetLength(1));
        // Along u: every column of poles is a curve in u, given the same knots
        var uCurves = new HCurve[nv];
        for (int m = 0; m < nv; m++)
        {
            var poles = new H4[nu];
            for (int i = 0; i < nu; i++)
                poles[i] = grid[i, m];
            uCurves[m] = new HCurve(u.Degree, [.. u.Knots], poles);
            Saturate(uCurves[m]);
        }
        var mu = uCurves[0].Poles.Length;
        var vCurves = new HCurve[mu];
        for (int i = 0; i < mu; i++)
        {
            var poles = new H4[nv];
            for (int m = 0; m < nv; m++)
                poles[m] = uCurves[m].Poles[i];
            vCurves[i] = new HCurve(v.Degree, [.. v.Knots], poles);
            Saturate(vCurves[i]);
        }
        var (uValues, _) = LoftBasis.DistinctKnots(uCurves[0].Knots);
        var (vValues, _) = LoftBasis.DistinctKnots(vCurves[0].Knots);
        var (p, q) = (u.Degree, v.Degree);
        for (int a = 0; a + 1 < uValues.Length; a++)
            for (int b = 0; b + 1 < vValues.Length; b++)
            {
                var poles = new H4[p + 1, q + 1];
                for (int i = 0; i <= p; i++)
                    for (int j = 0; j <= q; j++)
                        poles[i, j] = vCurves[a * p + i].Poles[b * q + j];
                yield return new Patch
                {
                    P = p, Q = q, Poles = poles, U0 = column + uValues[a], U1 = column + uValues[a + 1], V0 = vValues[b], V1 = vValues[b + 1],
                };
            }
    }

    // Every inner knot inserted until it is as many as the degree: the curve as Bézier spans, each degree + 1 poles sharing ends
    private static void Saturate(HCurve curve)
    {
        foreach (var (knot, times) in curve.InnerKnots().ToList())
            for (int n = times; n < curve.Degree; n++)
                curve.InsertKnot(knot);
    }
}
