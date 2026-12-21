using System.Globalization;
using Kerf.Engine.Numerics;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    /// <summary>
    /// A rational Bézier patch of a loft's surface, in homogeneous form, with where it lies round the loft: its loop (0 the
    /// outer, then each hole's), U its face's column in the loop (from 0) plus its own u, V its v along the loft.
    /// </summary>
    private sealed partial class Patch
    {
        public required int P { get; init; }
        public required int Q { get; init; }
        public required H4[,] Poles { get; init; }
        public required double U0 { get; init; }
        public required double U1 { get; init; }
        public required double V0 { get; init; }
        public required double V1 { get; init; }
        public int Loop { get; init; }
        public int Depth => DepthU + DepthV;
        public int DepthU { get; init; }
        public int DepthV { get; init; }

        // Worked out once each: a patch is boxed and halved for every other patch it is kept apart from, and the halves
        // are the same each time, so they are kept (a high-degree face's patches meet hundreds of others; decision 3048).
        // Each is one object, published by one reference write, so no reader could see one half written
        private sealed record PoleBounds(Point3D Min, Point3D Max);
        private sealed record Halved(Patch Low, Patch High);
        private PoleBounds? _box;
        private Halved? _halves;

        // The box of the patch's poles: its points are weighted means of them, with positive weights
        public (Point3D Min, Point3D Max) Box()
        {
            var box = _box ??= PoleBox();
            return (box.Min, box.Max);
        }

        /// <summary>The patch halved across its longer side (the larger first derivative at its middle), made once.</summary>
        public (Patch Low, Patch High) Halves()
        {
            if (_halves is not { } made)
            {
                var (_, su, sv) = Derivatives(0.5, 0.5);
                var (low, high) = Split(su.Magnitude >= sv.Magnitude);
                _halves = made = new Halved(low, high);
            }
            return (made.Low, made.High);
        }

        private PoleBounds PoleBox()
        {
            double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue;
            double x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
            foreach (var h in Poles)
            {
                var p = h.Point;
                (x0, y0, z0) = (Math.Min(x0, p.X), Math.Min(y0, p.Y), Math.Min(z0, p.Z));
                (x1, y1, z1) = (Math.Max(x1, p.X), Math.Max(y1, p.Y), Math.Max(z1, p.Z));
            }
            return new PoleBounds(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1));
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
            // Kerf (decision 98202): the pieces' bound, de Casteljau's levels
            var error = CutError(degree);
            return inU
                ? (new Patch { P = P, Q = Q, Poles = low, U0 = U0, U1 = um, V0 = V0, V1 = V1, DepthU = DepthU + 1, DepthV = DepthV, Loop = Loop, StartTip = StartTip, EndTip = EndTip, Corner = Corner, Error = error, Scale = Scale },
                   new Patch { P = P, Q = Q, Poles = high, U0 = um, U1 = U1, V0 = V0, V1 = V1, DepthU = DepthU + 1, DepthV = DepthV, Loop = Loop, StartTip = StartTip, EndTip = EndTip, Corner = Corner, Error = error, Scale = Scale })
                // Halved along the loft, only the half that keeps a tip's row reaches the tip
                : (new Patch { P = P, Q = Q, Poles = low, U0 = U0, U1 = U1, V0 = V0, V1 = vm, DepthU = DepthU, DepthV = DepthV + 1, Loop = Loop, StartTip = StartTip, Corner = Corner, Error = error, Scale = Scale },
                   new Patch { P = P, Q = Q, Poles = high, U0 = U0, U1 = U1, V0 = vm, V1 = V1, DepthU = DepthU, DepthV = DepthV + 1, Loop = Loop, EndTip = EndTip, Corner = Corner, Error = error, Scale = Scale });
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
        /// Proves the surface's normal never vanishes over the patch (decision 2714). S_u = (A_u·w − A·w_u) / w², and the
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
            // A patch that reaches a point end: its S_u vanishes along the tip's row, so the tip's factor is taken out
            if (StartTip is not null || EndTip is not null)
                return ProvedAtTip();
            var rational = false;
            foreach (var h in Poles)
                rational |= h.W != Poles[0, 0].W;
            // On the stack: a patch is proved, or halved, tens of thousands of times near a sharp bend
            Span<Vector3D> au = stackalloc Vector3D[P * (Q + 1)];
            Span<double> wu = stackalloc double[P * (Q + 1)];
            Span<Vector3D> av = stackalloc Vector3D[(P + 1) * Q];
            Span<double> wv = stackalloc double[(P + 1) * Q];
            Difference(true, au, wu);
            Difference(false, av, wv);
            (Vector3D Axis, double Spread)? u, v;
            // Kerf (decision 98202): each control vector widened by its rigorous bound's angle, the cones' test bounded
            var (boundU, boundV) = (VectorBound(true, rational), VectorBound(false, rational));
            if (rational)
            {
                Span<Vector3D> cu = stackalloc Vector3D[2 * P * (2 * Q + 1)];
                Span<Vector3D> cv = stackalloc Vector3D[(2 * P + 1) * 2 * Q];
                Numerator(au, wu, P - 1, Q, cu);
                Numerator(av, wv, P, Q - 1, cv);
                (u, v) = (Cone(cu, 2 * P, 2 * Q + 1, boundU.Fixed, boundU.PerLength), Cone(cv, 2 * P + 1, 2 * Q, boundV.Fixed, boundV.PerLength));
            }
            else
                (u, v) = (Cone(au, P, Q + 1, boundU.Fixed, boundU.PerLength), Cone(av, P + 1, Q, boundV.Fixed, boundV.PerLength));
            if (u is not { } cu1 || v is not { } cv1)
                return false;
            return Transverse(cu1, cv1);
        }

        /// <summary>
        /// For tests: the value at (s, t) of the Bézier the proof bounds S_u's (or S_v's) direction by, in a rational patch
        /// A_d·w − A·w_d from its control vectors, which must be that function exactly.
        /// </summary>
        internal Vector3D NumeratorAt(bool inU, double s, double t)
        {
            var (m, n) = inU ? (P, Q + 1) : (P + 1, Q);
            var (spatial, weight) = (new Vector3D[m * n], new double[m * n]);
            Difference(inU, spatial, weight);
            var (du, dv) = inU ? (2 * P, 2 * Q + 1) : (2 * P + 1, 2 * Q);
            var control = new Vector3D[du * dv];
            Numerator(spatial, weight, inU ? P - 1 : P, inU ? Q : Q - 1, control);
            Span<double> bu = stackalloc double[du], bv = stackalloc double[dv], unused = stackalloc double[Math.Max(du, dv)];
            Bernstein(du - 1, s, bu, unused);
            Bernstein(dv - 1, t, bv, unused);
            var sum = new Vector3D(0, 0, 0);
            for (int i = 0; i < du; i++)
                for (int j = 0; j < dv; j++)
                    sum += (bu[i] * bv[j]) * control[i * dv + j];
            return sum;
        }

        // A_u's or A_v's control vectors (the poles' differences, times the degree) and w_u's or w_v's, row by row
        private void Difference(bool inU, Span<Vector3D> spatial, Span<double> weight)
        {
            var (m, n) = inU ? (P, Q + 1) : (P + 1, Q);
            for (int i = 0; i < m; i++)
                for (int j = 0; j < n; j++)
                {
                    var d = inU ? Poles[i + 1, j] - Poles[i, j] : Poles[i, j + 1] - Poles[i, j];
                    var scale = inU ? P : Q;
                    spatial[i * n + j] = scale * d.Spatial;
                    weight[i * n + j] = scale * d.W;
                }
        }

        // A_d·w − A·w_d as a Bézier patch: each product's control points by the product rule for Bernstein bases
        private void Numerator(ReadOnlySpan<Vector3D> ad, ReadOnlySpan<double> wd, int dp, int dq, Span<Vector3D> result)
        {
            var (degreeU, degreeV) = (dp + P, dq + Q);
            result.Clear();
            // The binomials from a table: the same values (whole numbers, exact), and the scale's product taken in the same
            // order, so the same bits as computing each where it is used
            for (int i1 = 0; i1 <= dp; i1++)
                for (int j1 = 0; j1 <= dq; j1++)
                    for (int i2 = 0; i2 <= P; i2++)
                    {
                        var across = Binomials.Of(dp, i1) * Binomials.Of(P, i2) / Binomials.Of(degreeU, i1 + i2);
                        for (int j2 = 0; j2 <= Q; j2++)
                        {
                            var scale = across * Binomials.Of(dq, j1) * Binomials.Of(Q, j2) / Binomials.Of(degreeV, j1 + j2);
                            var h = Poles[i2, j2];
                            // A_d at (i1, j1) times w at (i2, j2), less A at (i2, j2) times w_d at (i1, j1)
                            var at = i1 * (dq + 1) + j1;
                            result[(i1 + i2) * (degreeV + 1) + j1 + j2] += scale * (h.W * ad[at] - wd[at] * h.Spatial);
                        }
                    }
        }

        /// <summary>
        /// A pinch seen in the patch (its normal vanishing beside its derivatives), or its normal turning over between its
        /// corners and middle, as at a fold (<c>Pinch</c> false: not shown to be one).
        /// </summary>
        public (Point3D At, bool Pinch)? Folds()
        {
            ReadOnlySpan<(double, double)> at = [(0.5, 0.5), (0, 0), (1, 0), (0, 1), (1, 1), (0.5, 0), (0.5, 1), (0, 0.5), (1, 0.5)];
            Span<Vector3D> normals = stackalloc Vector3D[at.Length];
            Span<Point3D> points = stackalloc Point3D[at.Length];
            double scale = 0;
            for (int i = 0; i < at.Length; i++)
            {
                var (s, su, sv) = Sampled(at[i].Item1, at[i].Item2);
                (points[i], normals[i]) = (s, su.Cross(sv));
                scale = Math.Max(scale, su.Magnitude + sv.Magnitude);
            }
            // A normal that vanishes beside the patch's derivatives is a pinch (both derivatives in line, or one gone)
            for (int i = 0; i < at.Length; i++)
                if (!(normals[i].Magnitude > 1e-9 * scale * scale))
                    return (points[i], true);
            for (int i = 0; i < at.Length; i++)
                for (int j = i + 1; j < at.Length; j++)
                    if (normals[i].Dot(normals[j]) < 0)
                        return (Derivatives((at[i].Item1 + at[j].Item1) / 2, (at[i].Item2 + at[j].Item2) / 2).S, false);
            return null;
        }
    }

    /// <summary>
    /// The binomial coefficients up to 64 (a fold proof's numerator reaches twice the kernel's highest degree, 25: 50), each
    /// worked out by the loop that made them where they were used, so the same values to the bit. They are exact up to
    /// n = 51, where every step of the loop is a whole number under 2^53; past that the loop rounds (C(55, 26) is the first
    /// it gets wrong), as it did where it was used.
    /// </summary>
    private static class Binomials
    {
        private const int Most = 64;
        private static readonly double[] Values = Table();

        public static double Of(int n, int k) => Values[n * (Most + 1) + k];

        private static double[] Table()
        {
            var table = new double[(Most + 1) * (Most + 1)];
            for (int n = 0; n <= Most; n++)
                for (int k = 0; k <= n; k++)
                {
                    double result = 1;
                    for (int i = 1; i <= k; i++)
                        result = result * (n - k + i) / i;
                    table[n * (Most + 1) + k] = result;
                }
            return table;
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
    private sealed record FoldFinding(Point3D At, bool Crossing, bool Unproved, double Within = 0)
    {
        /// <summary>Where it is unproved because one of the proof's budgets was spent: which, and how much it was (decision 97503).</summary>
        public string? Budget { get; init; }
    }

    // How deep a patch is halved to prove its normal never vanishes, how many patches may be tried for that (40,000, or
    // four for each of the loft's patches where that is more: each is tried once at least; decision 95601), and how deep
    // two patches whose boxes meet are halved to part them (the boxes then a 4000th of their first size each way)
    private const int MostDepth = 18;
    private const int MostPatches = 40000;
    private const int PatchTriesEach = 4;
    private const int MostPartDepth = 24;
    // How many halvings, all told, may go to parting patches that come close (decision 95601): a twist of 179° needs tens
    // of thousands, and a face of many spans about a dozen for each of its patches (the road's 8 sections measured 11.9 to
    // 12.7 for 1,092 to 8,925 patches), so 100,000, or 32 for each of the loft's patches where that is more, but never
    // more than 400,000 (and 400,000 pieces for the joined proof, whatever the loft's size: a hairpin of 31,240 patches
    // whose legs can't be parted is refused in about 4 s, Release)
    private const int MostParts = 100000;
    private const int PartsEach = 32;
    private const int MostPartsEver = 400000;

    /// <summary>
    /// The crossing search's budget of halvings for one loft's patches (decision 95601), spent across every pair it
    /// tries to part, the crease proof's too; a budget of the pieces the joined proof cuts, the halvings' ceiling whatever
    /// the loft's size (decision 3422: each
    /// of its tries cuts every patch between the two, so a face of many spans that turns back on itself, a hairpin, would
    /// otherwise spend minutes there); each times <see cref="ModelLoftOptions.WorkLimitScale"/> (decision 97503); and, every
    /// 1024 of either, a check of the cancellation in force and a charge of the work to the loft's budget for all its
    /// proofs (<see cref="ProofBudget"/>, decision 97503), which refuses the loft once spent.
    /// </summary>
    private sealed class Halvings(int patches, ProofBudget? budget = null)
    {
        private readonly long _since = System.Diagnostics.Stopwatch.GetTimestamp();
        private readonly int _most = ProofBudget.Scaled((int)Math.Min(MostPartsEver, Math.Max(MostParts, (long)PartsEach * patches)), budget?.Scale ?? 1);
        private readonly int _mostPieces = ProofBudget.Scaled(MostPartsEver, budget?.Scale ?? 1);
        private int _pieces;
        private long _charged;

        public int Spent { get; private set; }

        /// <summary>The patches the normal proof may try: <see cref="MostPatches"/>, or more for a loft of many, times the scale.</summary>
        public long MostTried => ProofBudget.Scaled(Math.Max(MostPatches, (long)PatchTriesEach * patches), budget?.Scale ?? 1);

        /// <summary>One more piece cut by the joined proof; false once its budget is spent (the proof then fails, proving nothing).</summary>
        public bool Piece()
        {
            if ((++_pieces & 1023) == 0)
                Check(1024 * HalvingWork);
            return _pieces <= _mostPieces;
        }

        /// <summary>
        /// Throws where the cancellation in force is cancelled; charges <paramref name="units"/> of work to the loft's
        /// budget, and refuses the loft as not proved where it is then spent (decision 97503), as a Curvature end's proof is.
        /// </summary>
        public void Check(long units = 0)
        {
            Kerf.Cancellation.ThrowIfRequested();
            _charged += units;
            if (budget is not null && budget.Charge(units))
                throw Refusal(ModelingDiagnostics.LoftNotProved, string.Create(CultureInfo.InvariantCulture,
                    $"The loft couldn't be shown free of folds and crossings: {budget.Said()}, so it is refused. Raise ModelLoftOptions.WorkLimitScale to let them finish."),
                    [("work", budget.Spent), ("work-limit", budget.Limit)]);
        }

        // Whether the normal proof tried more patches than it may
        public bool TriedOver { get; set; }

        /// <summary>Which of the proof's budgets was spent, and how much it was; null for none.</summary>
        public string? SpentSaid()
        {
            var scale = budget?.Scale ?? 1;
            var scaled = string.Create(CultureInfo.InvariantCulture, $"times ModelLoftOptions.WorkLimitScale, {scale:G6}");
            if (Over)
                return string.Create(CultureInfo.InvariantCulture, $"its crossing search spent its budget of {_most} halvings ({Math.Min(MostPartsEver, Math.Max(MostParts, (long)PartsEach * patches))} {scaled})");
            if (_pieces > _mostPieces)
                return string.Create(CultureInfo.InvariantCulture, $"its joined proof spent its budget of {_mostPieces} pieces ({MostPartsEver} {scaled})");
            if (TriedOver)
                return string.Create(CultureInfo.InvariantCulture, $"its normal proof spent its budget of {MostTried} patches ({Math.Max(MostPatches, (long)PatchTriesEach * patches)} {scaled})");
            return null;
        }

        /// <summary>The proof's end, for the trace of what it spent.</summary>
        public void Stop() => s_proofTrace?.Invoke(string.Create(CultureInfo.InvariantCulture,
            $"folds patches {patches} halvings {Spent} pieces {_pieces} units {_charged} ms {System.Diagnostics.Stopwatch.GetElapsedTime(_since).TotalMilliseconds:F1} spent {budget?.Spent ?? 0}"));

        /// <summary>Whether the budget is spent.</summary>
        public bool Over => Spent > _most;

        /// <summary>One more halving; false once the budget is spent.</summary>
        public bool Take()
        {
            if ((++Spent & 1023) == 0)
                Check(1024 * HalvingWork);
            return Spent <= _most;
        }
    }

    /// <summary>
    /// Whether the loft's lateral surfaces fold, pinch or cross themselves (decision 2714). Each surface is cut into its
    /// Bézier patches, each halved until its normal is proved never to vanish within it (a fold or a pinch is a place where
    /// it does), and the patches' pole boxes are kept apart from those of every patch that doesn't touch them, halved
    /// until they part, and from the end caps' planes. Where the loft turns a corner along a section (a Straight loft's
    /// creases), the faces either side are proved to meet only along it (<see cref="Creases"/>).
    /// </summary>
    private static FoldFinding? Folds(List<Patch> patches, bool[][] sliver, bool ring, IReadOnlyList<Cap> caps, double size,
                                     IReadOnlyList<(double V, Vector3D Normal)> creases, bool open = false, ProofBudget? budget = null)
    {
        // The loft's one budget (decision 97503): checked before the proof starts, and charged every 1024 steps of it
        var parted = new Halvings(patches.Count, budget);
        try
        {
            parted.Check();
            var found = Folds(patches, sliver, ring, caps, size, creases, open, parted);
            return found is { Unproved: true } && parted.SpentSaid() is { } said ? found with { Budget = said } : found;
        }
        finally
        {
            parted.Stop();
        }
    }

    private static FoldFinding? Folds(List<Patch> patches, bool[][] sliver, bool ring, IReadOnlyList<Cap> caps, double size,
                                     IReadOnlyList<(double V, Vector3D Normal)> creases, bool open, Halvings parted)
    {
        var leaves = new List<(Patch Patch, Point3D Min, Point3D Max)>();
        var stack = new Stack<Patch>(patches);
        int tried = 0;
        var mostTried = parted.MostTried;
        while (stack.Count > 0)
        {
            var patch = stack.Pop();
            if ((++tried & 1023) == 0)
                parted.Check(1024 * HalvingWork);
            if (tried > mostTried && (parted.TriedOver = true))
                return new FoldFinding(patch.Derivatives(0.5, 0.5).S, false, true);
            if (patch.Proved())
            {
                var (min, max) = patch.Box();
                leaves.Add((patch, min, max));
                continue;
            }
            // Only a small patch's normals can be compared for a fold: a large one bends legitimately by more than a right
            // angle across it (a twisted ruled face, half a turn of an arc), while a 64th of a span each way bends
            // little and a fold flips. A normal that vanishes there is a pinch, found; one that turns over is a fold, or a
            // bend too sharp to tell from one, so not proved either way (the review: squares twisted 179° are valid)
            if (Math.Min(patch.DepthU, patch.DepthV) >= 6 && patch.Folds() is { } seen)
            {
                // A pinch at a middle point two points close to (decision 3286) is where the first-order tip factor can
                // vanish without any fold (review 3: NoOvershoot's limiter takes the slope across to nothing there, and the
                // faces, built anyway, are valid and point out everywhere): not shown free of folds, rather than said to fold
                if (seen.Pinch && patch.MiddlePoint() is { } middle)
                {
                    var (boxLow, boxHigh) = patch.Box();
                    if (middle.DistanceTo(seen.At) <= boxLow.DistanceTo(boxHigh) + 1e-9 * Math.Max(1, size))
                        return new FoldFinding(seen.At, false, true);
                }
                return new FoldFinding(seen.At, false, !seen.Pinch);
            }
            if (patch.Depth >= MostDepth)
                return new FoldFinding(patch.Derivatives(0.5, 0.5).S, false, true);
            // Halved each way in turn: the bound's cross term (S_uv) shrinks only as both sides do
            var (low, high) = patch.Split(patch.DepthU <= patch.DepthV);
            stack.Push(high);
            stack.Push(low);
        }

        var margin = 1e-9 * Math.Max(1, size);
        // Kerf (decision 98202): the sweep stops past the widest margin any pair of leaves can have
        var widest = margin;
        foreach (var leaf in leaves)
            widest = Math.Max(widest, ProofRounding.MulUp(2, leaf.Patch.Reach));
        FoldFinding? unsettled = null;
        // Every pair halved, all told, against one budget (parted): past it the loft is refused as not shown free of crossings
        // Each face's own patches, for the joined proof (decision 3422) of two of them the search can't part
        Dictionary<(int Loop, int Column), PatchColumn>? columns = null;
        bool Joins(Patch x, Patch y)
        {
            var (cx, cy) = (ColumnOf(x), ColumnOf(y));
            if (x.Loop != y.Loop || cx != cy)
                return false;
            columns ??= patches.GroupBy(p => (p.Loop, ColumnOf(p))).ToDictionary(g => g.Key, g => new PatchColumn(g));
            return columns.TryGetValue((x.Loop, cx), out var column) && Joined(x, y, column, parted);
        }
        // Patches that don't touch round the loft must lie apart
        leaves.Sort((a, b) => a.Min.X.CompareTo(b.Min.X));
        var swept = 0;
        for (int a = 0; a < leaves.Count; a++)
            for (int b = a + 1; b < leaves.Count; b++)
            {
                // The sweep's pairs, each boxed and filtered, are checked as the halvings are (decision 95602)
                if ((++swept & 4095) == 0)
                    parted.Check(4096 * HalvingWork / 8);
                if (leaves[b].Min.X > ProofRounding.AddUp(leaves[a].Max.X, widest))
                    break;
                if (!Overlap(leaves[a].Min, leaves[a].Max, leaves[b].Min, leaves[b].Max, PairMargin(leaves[a].Patch, leaves[b].Patch, margin))
                    || Touch(leaves[a].Patch, leaves[b].Patch, sliver, ring, open))
                    continue;
                if (Apart(leaves[a].Patch, leaves[b].Patch, margin, parted, Joins) is { } meet)
                {
                    if (!meet.Unproved)
                        return meet;
                    unsettled ??= meet;
                    if (parted.Over)
                        return unsettled;
                }
            }
        if (unsettled is not null)
            return unsettled;
        // The creases along a Straight loft's sections, whose faces either side the search passed over as touching, each
        // loop's alone
        if (creases.Count > 0)
            foreach (var loop in patches.GroupBy(p => p.Loop))
                if (Creases(loop.ToList(), creases, margin, parted, open) is { } creased)
                    return creased;
        // And the caps: no patch away from a cap's own section passes through its plane within the cap's outline, and the
        // patches on the cap's own row leave it on the solid's side, or else pass through the plane only off the cap
        // (decision 3254)
        foreach (var cap in caps)
        {
            // The cap's outline, from the rows of the surface's own patches on it, made only where a piece needs it
            var outline = new Lazy<CapOutline>(() => CapOutline.Of(patches, cap, size));
            // Decision 99001: the box that holds the cap, from its rows' exact poles (the section's sampled box, 0.12.1's, held it only between its samples)
            var capBox = CapBox(patches, cap);
            foreach (var (patch, pmin, pmax) in leaves)
            {
                // The caps' proof too is checked for cancellation and charged to the loft's budget (decisions 95602, 97503)
                if ((++swept & 63) == 0)
                    parted.Check(64 * 2 * HalvingWork);
                if ((cap.V == 0 && patch.V0 <= 1e-12) || (cap.V == 1 && patch.V1 >= 1 - 1e-12))
                {
                    if (LeavesCap(patch, cap, outline, margin) is { } left)
                    {
                        if (!left.Unproved)
                            return left;
                        unsettled ??= left;
                    }
                    continue;
                }
                if (!Overlap(pmin, pmax, capBox.Min, capBox.Max, Math.Max(margin, patch.Reach)))
                    continue;
                if (Crosses(patch, cap, capBox, outline, margin) is { } meet)
                {
                    if (!meet.Unproved)
                        return meet;
                    unsettled ??= meet;
                }
            }
        }
        return unsettled;
    }

    /// <summary>
    /// An end cap for the fold proof: its plane, through <paramref name="Origin"/> with <paramref name="Normal"/> facing the
    /// solid's side, its section's box, and its row's v (0 or 1).
    /// </summary>
    private sealed record Cap(Point3D Origin, Vector3D Normal, Point3D Min, Point3D Max, double V);

    /// <summary>
    /// A cap's outline in its plane (decision 3254), from the rows on the cap of the surface's own Bézier patches, which
    /// bound the cap face exactly: each row cut by de Casteljau until its poles, seen in the plane, lie within a hundred
    /// thousandth of the loft's size of the chord between its ends (a line, its poles on the chord, is never cut). A
    /// rational Bézier with positive weights lies within the convex hull of its poles, so each piece of the outline lies
    /// within its own stray of its chord: a true bound, not an estimate. Its chords make a polygon (the outer and its holes
    /// alike, by the even-odd rule); a point further from every chord than that chord's stray is inside the cap or outside
    /// it for sure. The chords are kept in a grid of cells, so a point is placed by the few chords near it, and the
    /// crossings of a ray from it along x by one row of cells.
    /// </summary>
    /// <remarks>
    /// Decision 99001: "seen in the plane" is the map L(p) = ((p − O)·e1, (p − O)·e2) with e1 and e2 as stored (linear, so
    /// the hull of a patch's poles maps into the hull of their images, whether or not e1 and e2 are square to rounding); each
    /// pole's image is bounded (<see cref="SeenBounded(Point3D, double)"/>) from its point's bound (the row's ρ through its cuts), each
    /// chord's stray is the most any exact pole's image lies from it (<see cref="ChordDistance"/>, upward) and covers the
    /// rounding of the crossing a ray from a clear point counts; a point is clear only where its distance from every chord,
    /// bounded below, passes the clearance and the stray. The chords must close (each end met by another's, to the bit or
    /// within 1e-12 of the size, the faces' common vertex as the topology has it, a bridge then joining the two): an outline
    /// left open places no point.
    /// </remarks>
    private sealed class CapOutline
    {
        private const int MostCuts = 24;
        private readonly (double AX, double AY, double BX, double BY, double Stray)[] _chords;
        private readonly List<int>[] _cells;
        private readonly int _n;
        private readonly double _x0, _y0, _cell;
        private readonly Vector3D _e1, _e2;
        private readonly Point3D _origin;
        private readonly int[] _seen;
        private readonly bool _closed;
        private int _stamp;

        private CapOutline(List<(double, double, double, double, double)> chords, Point3D origin, Vector3D e1, Vector3D e2, bool closed)
        {
            (_chords, _origin, _e1, _e2, _closed) = ([.. chords], origin, e1, e2, closed);
            double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
            // Each chord's box widened by its stray, which holds its piece of the outline
            foreach (var c in _chords)
                (x0, y0, x1, y1) = (Math.Min(x0, Math.Min(c.AX, c.BX) - c.Stray), Math.Min(y0, Math.Min(c.AY, c.BY) - c.Stray),
                                    Math.Max(x1, Math.Max(c.AX, c.BX) + c.Stray), Math.Max(y1, Math.Max(c.AY, c.BY) + c.Stray));
            _n = Math.Clamp((int)Math.Ceiling(Math.Sqrt(_chords.Length)), 1, 256);
            _cell = Math.Max(Math.Max(x1 - x0, y1 - y0) / _n, double.Epsilon) * (1 + 1e-9);
            (_x0, _y0) = (x0, y0);
            _cells = new List<int>[_n * _n];
            for (int k = 0; k < _chords.Length; k++)
            {
                var c = _chords[k];
                var (i0, j0) = (Cell(Math.Min(c.AX, c.BX) - c.Stray - _x0), Cell(Math.Min(c.AY, c.BY) - c.Stray - _y0));
                var (i1, j1) = (Cell(Math.Max(c.AX, c.BX) + c.Stray - _x0), Cell(Math.Max(c.AY, c.BY) + c.Stray - _y0));
                for (int i = i0; i <= i1; i++)
                    for (int j = j0; j <= j1; j++)
                        (_cells[j * _n + i] ??= []).Add(k);
            }
            _seen = new int[_chords.Length];
        }

        private int Cell(double offset) => Math.Clamp((int)Math.Floor(offset / _cell), 0, _n - 1);

        public static CapOutline Of(IEnumerable<Patch> patches, Cap cap, double size)
        {
            var normal = cap.Normal.Normalized();
            var e1 = (Math.Abs(normal.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Cross(normal).Normalized();
            var e2 = normal.Cross(e1);
            var target = 1e-5 * Math.Max(size, double.Epsilon);
            var chords = new List<(double, double, double, double, double)>();
            (double X, double Y) Seen(Point3D p) { var d = p - cap.Origin; return (d.Dot(e1), d.Dot(e2)); }
            foreach (var patch in patches)
            {
                if (!(cap.V == 0 ? patch.V0 <= 1e-12 : patch.V1 >= 1 - 1e-12))
                    continue;
                int row = cap.V == 0 ? 0 : patch.Q;
                var stack = new Stack<(H4[] Poles, int Cuts, double Error)>();
                stack.Push(([.. Enumerable.Range(0, patch.P + 1).Select(i => patch.Poles[i, row])], 0, patch.Error));
                while (stack.Count > 0)
                {
                    var (poles, cuts, error) = stack.Pop();
                    var (a, b) = (Seen(poles[0].Point), Seen(poles[^1].Point));
                    double stray = 0;
                    for (int i = 1; i < poles.Length - 1; i++)
                        stray = Math.Max(stray, ToChord(Seen(poles[i].Point), a.X, a.Y, b.X, b.Y));
                    if (stray <= target || cuts >= MostCuts)
                    {
                        // Decision 99001: the stray every exact pole's image keeps from the chord, and the crossing's rounding
                        var reach = ProofRounding.PointError(error, patch.Scale, ProofRounding.MulUp(2, patch.Scale));
                        double bounded = 0;
                        foreach (var h in poles)
                        {
                            var (x, y, off) = SeenBounded(h.Point, reach, cap.Origin, e1, e2);
                            bounded = Math.Max(bounded, ProofRounding.AddUp(ChordDistance((x, y), a.X, a.Y, b.X, b.Y).High, ProofRounding.MulUp(Root2, off)));
                        }
                        chords.Add((a.X, a.Y, b.X, b.Y, ProofRounding.AddUp(Math.Max(stray, bounded), CrossingRounding(a.X, b.X))));
                        continue;
                    }
                    // de Casteljau at a half
                    var (low, high) = (new H4[poles.Length], new H4[poles.Length]);
                    var line = (H4[])poles.Clone();
                    int degree = poles.Length - 1;
                    (low[0], high[degree]) = (line[0], line[degree]);
                    for (int level = 1; level <= degree; level++)
                    {
                        for (int i = 0; i <= degree - level; i++)
                            line[i] = 0.5 * (line[i] + line[i + 1]);
                        (low[level], high[degree - level]) = (line[0], line[degree - level]);
                    }
                    var cut = ProofRounding.CutRelative(error, degree);
                    stack.Push((high, cuts + 1, cut));
                    stack.Push((low, cuts + 1, cut));
                }
            }
            var closed = Close(chords, 1e-12 * Math.Max(size, double.Epsilon));
            return new CapOutline(chords, cap.Origin, e1, e2, closed);
        }

        // Decision 99001: whether the chords close, each end met by another chord's, to the bit or, the faces' common
        // vertex as the topology has it, within the tolerance of one (each such pair joined by a bridge chord)
        private static bool Close(List<(double AX, double AY, double BX, double BY, double Stray)> chords, double tolerance)
        {
            var ends = new Dictionary<(double, double), int>();
            foreach (var c in chords)
                foreach (var e in new[] { (c.AX, c.AY), (c.BX, c.BY) })
                    ends[e] = ends.GetValueOrDefault(e) + 1;
            var open = ends.Where(x => x.Value % 2 == 1).Select(x => x.Key).ToList();
            while (open.Count > 0)
            {
                var a = open[^1];
                open.RemoveAt(open.Count - 1);
                int nearest = -1;
                double best = double.PositiveInfinity;
                for (int i = 0; i < open.Count; i++)
                {
                    var d = Math.Sqrt(((open[i].Item1 - a.Item1) * (open[i].Item1 - a.Item1)) + ((open[i].Item2 - a.Item2) * (open[i].Item2 - a.Item2)));
                    if (d < best)
                        (best, nearest) = (d, i);
                }
                if (nearest < 0 || !(best <= tolerance))
                    return false;
                var b = open[nearest];
                open.RemoveAt(nearest);
                chords.Add((a.Item1, a.Item2, b.Item1, b.Item2, CrossingRounding(a.Item1, b.Item1)));
            }
            return true;
        }

        private static double ToChord((double X, double Y) p, double ax, double ay, double bx, double by)
        {
            var (gx, gy) = (bx - ax, by - ay);
            var t = Math.Clamp(((p.X - ax) * gx + (p.Y - ay) * gy) / Math.Max(gx * gx + gy * gy, double.Epsilon), 0, 1);
            var (cx, cy) = (ax + t * gx - p.X, ay + t * gy - p.Y);
            return Math.Sqrt(cx * cx + cy * cy);
        }

        /// <summary>
        /// Decision 99001: bounds below and above on the exact distance from the point p to the segment from a to b (all as
        /// stored), around <see cref="ToChord"/>'s. Its t is clamped to [0, 1], so Q = a + t·(b − a) lies on the segment, and
        /// the computed c is within γ_5·(|a| + |b − a| + |p|) of Q − p each coordinate: above, |c| and that; below, the
        /// computed t within γ_10·|p − a| / |b − a| of the nearest point's (or within 1), so |Q − p| exceeds the distance by
        /// at most |b − a| times that.
        /// </summary>
        internal static (double Low, double High) ChordDistance((double X, double Y) p, double ax, double ay, double bx, double by)
        {
            var (gx, gy) = (bx - ax, by - ay);
            var gg = (gx * gx) + (gy * gy);
            var t = Math.Clamp(((p.X - ax) * gx + (p.Y - ay) * gy) / Math.Max(gg, double.Epsilon), 0, 1);
            var (cx, cy) = (ax + t * gx - p.X, ay + t * gy - p.Y);
            var d = Math.Sqrt(cx * cx + cy * cy);
            var off = ProofRounding.MulUp(ProofRounding.Gamma(5), Math.Max(
                ProofRounding.AddUp(ProofRounding.AddUp(Math.Abs(ax), Math.Abs(gx)), Math.Abs(p.X)),
                ProofRounding.AddUp(ProofRounding.AddUp(Math.Abs(ay), Math.Abs(gy)), Math.Abs(p.Y))));
            var high = ProofRounding.AddUp(ProofRounding.MulUp(d, 1 + ProofRounding.Gamma(3)), ProofRounding.MulUp(Root2, off));
            var length = ProofRounding.MulUp(Math.Sqrt(gg), 1 + ProofRounding.Gamma(3));
            var fromA = ProofRounding.MulUp(Math.Sqrt(((p.X - ax) * (p.X - ax)) + ((p.Y - ay) * (p.Y - ay))), 1 + ProofRounding.Gamma(4));
            var moved = gg > 1e-280 ? Math.Min(length, ProofRounding.MulUp(ProofRounding.MulUp(2, ProofRounding.Gamma(10)), fromA)) : length;
            var low = ProofRounding.Down(ProofRounding.Down(ProofRounding.Down(d * (1 - ProofRounding.Gamma(3))) - ProofRounding.MulUp(Root2, off)) - moved);
            return (Math.Max(0, low), high);
        }

        // Decision 99001: the most a ray's crossing of a chord, a.x + (p.y − a.y)·(b.x − a.x)/(b.y − a.y) with the ratio in
        // [0, 1], can be off as computed: γ_6·(|a.x| + 2·|b.x − a.x|), taken as γ_6·3·(|a.x| + |b.x|)
        private static double CrossingRounding(double ax, double bx) =>
            ProofRounding.MulUp(ProofRounding.Gamma(6), ProofRounding.MulUp(3, ProofRounding.AddUp(Math.Abs(ax), Math.Abs(bx))));

        public (double X, double Y) Seen(Point3D p)
        {
            var d = p - _origin;
            return (d.Dot(_e1), d.Dot(_e2));
        }

        /// <summary>Decision 99001: a point's image and a bound, each coordinate, on every exact point's within <paramref name="reach"/> of it.</summary>
        public (double X, double Y, double Error) SeenBounded(Point3D p, double reach) => SeenBounded(p, reach, _origin, _e1, _e2);

        private static (double X, double Y, double Error) SeenBounded(Point3D p, double reach, Point3D origin, Vector3D e1, Vector3D e2)
        {
            var (x0, x1) = Offset(p, origin, e1, reach);
            var (y0, y1) = Offset(p, origin, e2, reach);
            var d = p - origin;
            var (x, y) = (d.Dot(e1), d.Dot(e2));
            return (x, y, Math.Max(Math.Max(ProofRounding.Up(x1 - x), ProofRounding.Up(x - x0)), Math.Max(ProofRounding.Up(y1 - y), ProofRounding.Up(y - y0))));
        }

        /// <summary>
        /// Whether a point of the plane is clear of the outline by more than <paramref name="clearance"/> (beyond each
        /// chord's own stray), and if so whether it is within the cap. Not thread-safe: one proof's own.
        /// </summary>
        public (bool Clear, bool Inside) Where((double X, double Y) p, double clearance)
        {
            if (!_closed)
                return (false, false);
            // Clear of the chords near it: a chord within the clearance and its stray has its widened box within the
            // clearance, so in the cells the clearance reaches
            _stamp++;
            double reach = clearance;
            int i0 = Cell(p.X - reach - _x0), i1 = Cell(p.X + reach - _x0), j0 = Cell(p.Y - reach - _y0), j1 = Cell(p.Y + reach - _y0);
            bool beyond = p.X + reach < _x0 || p.Y + reach < _y0 || p.X - reach > _x0 + _n * _cell || p.Y - reach > _y0 + _n * _cell;
            if (!beyond)
                for (int i = i0; i <= i1; i++)
                    for (int j = j0; j <= j1; j++)
                        if (_cells[j * _n + i] is { } cell)
                            foreach (var k in cell)
                            {
                                if (_seen[k] == _stamp)
                                    continue;
                                _seen[k] = _stamp;
                                var c = _chords[k];
                                // Decision 99001: the distance bounded below (ToChord's, 0.12.1's test, first: it costs less)
                                if (ToChord(p, c.AX, c.AY, c.BX, c.BY) <= clearance + c.Stray || ChordDistance(p, c.AX, c.AY, c.BX, c.BY).Low <= ProofRounding.AddUp(clearance, c.Stray))
                                    return (false, false);
                            }
            // Within the cap: the crossings of the ray along +x, by the row of cells it runs through
            if (p.Y < _y0 || p.Y > _y0 + _n * _cell || p.X > _x0 + _n * _cell)
                return (true, false);
            _stamp++;
            bool inside = false;
            int row = Cell(p.Y - _y0);
            for (int i = Cell(p.X - _x0); i < _n; i++)
                if (_cells[row * _n + i] is { } cell)
                    foreach (var k in cell)
                    {
                        if (_seen[k] == _stamp)
                            continue;
                        _seen[k] = _stamp;
                        var c = _chords[k];
                        if ((c.AY > p.Y) != (c.BY > p.Y) && p.X < c.AX + (p.Y - c.AY) * (c.BX - c.AX) / (c.BY - c.AY))
                            inside = !inside;
                    }
            return (true, inside);
        }
    }

    // How many pieces of the patches on a cap's row may be tried, and how deep, to prove they leave it on the solid's side
    private const int MostCapPieces = 20000;
    private const int MostCapDepth = 48;

    /// <summary>
    /// A patch on a cap's own row (its row v = 0 at the start cap, v = 1 at the end) proved never to pass through the cap
    /// (decision 3254). Its row lies in the plane, so the plane test that keeps the other patches off the cap can't be put
    /// to it; and its normal doesn't vanish there, so a surface that sets off from the cap's rim to the cap's far side (a
    /// low nose over an off-centre tip) is no fold either, and could come back up through the cap unseen. Halved along the
    /// loft. The piece on the row is accepted once its poles off the row lie no further than the margin (and the row's own
    /// distance from the plane) on the plane's far side: its points are positive means of its poles, so the piece is then
    /// within the margin of the plane or on the solid's side. That is by margin, not by sign: a side that leaves the rim
    /// to the far side keeps its first poles there at every halving, and is accepted only once the strip left on the row,
    /// about thirty halvings on, lies within the margin of the plane; whatever lies above that strip is a piece off the
    /// row, judged as such. So the margin and the depth (<see cref="MostCapDepth"/>) are tied: a smaller margin needs more
    /// halvings. Each piece off the row is done where its poles lie on one side of the plane, or within the margin of it,
    /// or where, seen in the plane, they lie off the cap by more than the outline strays (a surface that dips outward past
    /// the rim and comes back up outside it is sound). A piece seen within the cap that passes through the plane is a
    /// crossing; one that can't be told within the depth, not proved.
    /// </summary>
    private static FoldFinding? LeavesCap(Patch patch, Cap cap, Lazy<CapOutline> outlined, double margin)
    {
        bool atEnd = cap.V == 1;
        FoldFinding? unsettled = null;
        var stack = new Stack<(Patch Patch, int Depth)>();
        stack.Push((patch, 0));
        int tried = 0;
        while (stack.Count > 0)
        {
            var (p, depth) = stack.Pop();
            if (++tried > MostCapPieces)
                return unsettled ?? new FoldFinding(p.Derivatives(0.5, 0.5).S, true, true);
            bool onRow = atEnd ? p.V1 >= 1 - 1e-12 : p.V0 <= 1e-12;
            int row = atEnd ? p.Q : 0;
            // 0.12.1's distances from the plane first; where they accept, decision 99001's, each pole's bounded for the exact
            // pole (Offset, the pole within Reach), must too (computed only there: a refused cap's search tries thousands)
            var (low, high) = CapSides(p, cap, onRow ? row : -1, out var rowOff, false);
            if (onRow)
            {
                if (low >= -(margin + rowOff) && CapSides(p, cap, row, out _, true).Low >= -(margin + rowOff))
                    continue;
                if (depth >= MostCapDepth)
                {
                    unsettled ??= new FoldFinding(p.Derivatives(0.5, atEnd ? 1 : 0).S, true, true);
                    continue;
                }
                var (a, b) = p.Split(false);
                stack.Push((a, depth + 1));
                stack.Push((b, depth + 1));
                continue;
            }
            // Wholly on one side of the plane, or within the margin of it
            bool Beside((double Low, double High) s) => s.Low > 0 || s.High < 0 || (s.Low >= -margin && s.High <= margin);
            if (Beside((low, high)) && Beside(CapSides(p, cap, -1, out _, true)))
                continue;
            // Seen in the plane: the poles' circle, off the cap or within it, by more than the outline strays
            var outline = outlined.Value;
            double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
            foreach (var h in p.Poles)
            {
                var q = outline.Seen(h.Point);
                (x0, y0, x1, y1) = (Math.Min(x0, q.X), Math.Min(y0, q.Y), Math.Max(x1, q.X), Math.Max(y1, q.Y));
            }
            var middle = ((x0 + x1) / 2, (y0 + y1) / 2);
            var radius = 0.5 * Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
            var (clear, inside) = outline.Where(middle, radius + margin);
            // Off the cap: so too where the disk holds every exact pole's image (decision 99001), else not told yet
            if (clear && !inside)
            {
                if (outline.Where(middle, ProofRounding.AddUp(Math.Max(radius, DiskRadius(p, outline, middle)), margin)) is (true, false))
                    continue;
                clear = false;
            }
            if (clear)
            {
                // Within the cap, passing through its plane, or its poles only straddling it: halved until told
                if (depth >= MostPartDepth)
                {
                    var (p0, p1) = p.Box();
                    var extent = p0.DistanceTo(p1);
                    double below = 0, above = 0;
                    for (int i = 0; i <= 4; i++)
                        for (int j = 0; j <= 4; j++)
                        {
                            var d = (p.Derivatives(i / 4.0, j / 4.0).S - cap.Origin).Dot(cap.Normal);
                            (below, above) = (Math.Min(below, d), Math.Max(above, d));
                        }
                    var found = new FoldFinding(p.Derivatives(0.5, 0.5).S, true, !(below < -0.01 * extent && above > 0.01 * extent), extent);
                    if (!found.Unproved)
                        return found;
                    unsettled ??= found;
                    continue;
                }
            }
            else if (depth >= MostCapDepth)
            {
                unsettled ??= new FoldFinding(p.Derivatives(0.5, 0.5).S, true, true);
                continue;
            }
            var (lowHalf, highHalf) = p.Halves();
            stack.Push((lowHalf, depth + 1));
            stack.Push((highHalf, depth + 1));
        }
        return unsettled;
    }

    /// <summary>
    /// Decision 99001: the least and greatest distance from a cap's plane, (P − O)·N, of the exact poles of a patch (the
    /// row <paramref name="row"/> left out, and its largest distance either way, as computed, given), each pole within the
    /// patch's Reach of its computed point (<see cref="Offset"/>) where <paramref name="bounded"/>, else 0.12.1's computed values.
    /// </summary>
    private static (double Low, double High) CapSides(Patch p, Cap cap, int row, out double rowOff, bool bounded)
    {
        double low = double.MaxValue, high = double.MinValue;
        rowOff = 0;
        var reach = p.Reach;
        for (int i = 0; i <= p.P; i++)
            for (int j = 0; j <= p.Q; j++)
            {
                var point = p.Poles[i, j].Point;
                if (j == row)
                {
                    rowOff = Math.Max(rowOff, Math.Abs((point - cap.Origin).Dot(cap.Normal)));
                    continue;
                }
                var d = (point - cap.Origin).Dot(cap.Normal);
                var (l, h) = bounded ? Offset(point, cap.Origin, cap.Normal, reach) : (d, d);
                (low, high) = (Math.Min(low, Math.Min(l, d)), Math.Max(high, Math.Max(h, d)));
            }
        return (low, high);
    }

    /// <summary>
    /// Decision 99001: a box that holds a cap, the points x of its plane, (x − O)·N = 0, seen within its outline
    /// (L(x) = L(q) for q in the hull of its rows' exact poles, L as <see cref="CapOutline"/> sees the plane, its kernel
    /// k = e1 × e2): x = q + s·k with |s|·|k·N| = |(q − O)·N|, so x lies within the rows' poles' box (each within its
    /// patch's Reach) widened by the rows' largest distance from the plane times |k| / (k·N), all bounded upward. 0.12.1's
    /// box (the section sampled 33 times a piece, with 5 % room: a narrow tooth between samples could pass it) is kept
    /// within it, so no patch is passed over that it didn't pass over. Unbounded where the rows can't be read.
    /// </summary>
    private static (Point3D Min, Point3D Max) CapBox(IEnumerable<Patch> patches, Cap cap)
    {
        var unbounded = (new Point3D(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity),
                         new Point3D(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity));
        var normal = cap.Normal.Normalized();
        var e1 = (Math.Abs(normal.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Cross(normal).Normalized();
        var e2 = normal.Cross(e1);
        var k = e1.Cross(e2);
        // k's coordinates each within γ_2 of the sum of their two products' sizes
        var kErr = ProofRounding.MulUp(ProofRounding.Gamma(2), ProofRounding.MulUp(2, ProofRounding.MulUp(
            Math.Max(Math.Abs(e1.X), Math.Max(Math.Abs(e1.Y), Math.Abs(e1.Z))), Math.Max(Math.Abs(e2.X), Math.Max(Math.Abs(e2.Y), Math.Abs(e2.Z))))));
        var across = DotLow(cap.Normal, k, kErr);
        if (!(across > 0))
            return unbounded;
        var kSize = ProofRounding.AddUp(ProofRounding.MulUp(k.Magnitude, 1 + ProofRounding.Gamma(3)), ProofRounding.MulUp(Root3, kErr));
        var factor = ProofRounding.DivUp(kSize, across);
        double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
        double off = 0;
        var any = false;
        foreach (var patch in patches)
        {
            if (!(cap.V == 0 ? patch.V0 <= 1e-12 : patch.V1 >= 1 - 1e-12))
                continue;
            int row = cap.V == 0 ? 0 : patch.Q;
            var reach = patch.Reach;
            if (!double.IsFinite(reach))
                return unbounded;
            for (int i = 0; i <= patch.P; i++)
            {
                var p = patch.Poles[i, row].Point;
                (x0, y0, z0) = (Math.Min(x0, ProofRounding.Down(p.X - reach)), Math.Min(y0, ProofRounding.Down(p.Y - reach)), Math.Min(z0, ProofRounding.Down(p.Z - reach)));
                (x1, y1, z1) = (Math.Max(x1, ProofRounding.AddUp(p.X, reach)), Math.Max(y1, ProofRounding.AddUp(p.Y, reach)), Math.Max(z1, ProofRounding.AddUp(p.Z, reach)));
                var (l, h) = Offset(p, cap.Origin, cap.Normal, reach);
                off = Math.Max(off, Math.Max(-l, h));
                any = true;
            }
        }
        if (!any)
            return unbounded;
        var widen = ProofRounding.MulUp(off, factor);
        return (new Point3D(Math.Min(cap.Min.X, ProofRounding.Down(x0 - widen)), Math.Min(cap.Min.Y, ProofRounding.Down(y0 - widen)), Math.Min(cap.Min.Z, ProofRounding.Down(z0 - widen))),
                new Point3D(Math.Max(cap.Max.X, ProofRounding.AddUp(x1, widen)), Math.Max(cap.Max.Y, ProofRounding.AddUp(y1, widen)), Math.Max(cap.Max.Z, ProofRounding.AddUp(z1, widen))));
    }

    // Decision 99001: the radius about `middle` that holds every exact pole's image in the cap's plane: each computed
    // image's distance (its two differences and root, γ_4 over) and its bound's √2
    private static double DiskRadius(Patch p, CapOutline outline, (double X, double Y) middle)
    {
        double radius = 0;
        var reach = p.Reach;
        foreach (var h in p.Poles)
        {
            var (x, y, off) = outline.SeenBounded(h.Point, reach);
            var d = Math.Sqrt(((x - middle.X) * (x - middle.X)) + ((y - middle.Y) * (y - middle.Y)));
            radius = Math.Max(radius, ProofRounding.AddUp(ProofRounding.MulUp(d, 1 + ProofRounding.Gamma(4)), ProofRounding.MulUp(Root2, off)));
        }
        return radius;
    }

    // How deep a crease's windows are halved to prove its two sides meet only along it, and how many windows may be tried
    private const int MostCreaseDepth = 12;
    private const int MostCreaseWindows = 20000;

    /// <summary>
    /// The crease proof (decision 3302): at a section where a Straight loft turns a corner along the loft, the faces
    /// either side (A behind it, B ahead) meet along the section's curve E, and the search for crossings passes over them
    /// as touching, so they are proved here to meet nowhere else. Each is ruled: a point of A is E(u) + λ(F(u) − E(u)) with
    /// λ in [0, 1], and of B, E(u') + μ(G(u') − E(u')). For a direction m, let α be how far all of A's far poles lie below
    /// the least of E's poles along m, and β how far all of B's lie above the greatest. Where every difference g of E's
    /// consecutive poles has t·g &gt; 0 for a unit t, and |m·g| ≤ κ·t·g (a rational Bézier's chords are positive
    /// combinations of its poles' differences, so E(u) − E(u') lies in their cone), a common point gives
    /// λα + μβ ≤ m·(E(u) − E(u')) ≤ κ·t·(E(u) − E(u')) ≤ κ(λ + μ)M, with M the furthest of A's and B's far poles from E's
    /// poles; so where min(α, β) &gt; κM, λ = μ = 0 and the point is on E (and u = u', E running one way along t). Where
    /// E's poles lie square to m to rounding (a planar section, m its normal), κ is taken as 0, and a common point is
    /// within a 1e-9 share of the rulings of E. The whole crease is tried with m the section's normal; else each two
    /// neighboring pieces as a window, with m the normal or the bisector of the two faces' rulings: a window that fails is
    /// halved along the loft (the far halves, which don't touch E, kept apart from the other side by the crossing search,
    /// where a crossing away from the crease is found) and across (each two neighboring halves a window again), until it
    /// holds or the depth or count runs out (not proved). Where the two faces' rulings leave the crease the same way, the
    /// loft folds back on itself there.
    /// </summary>
    private static FoldFinding? Creases(List<Patch> patches, IReadOnlyList<(double V, Vector3D Normal)> creases, double margin, Halvings parted, bool open = false)
    {
        FoldFinding? unsettled = null;
        foreach (var (v, normal) in creases)
        {
            var behind = patches.Where(p => Math.Abs(p.V1 - v) <= 1e-12 || (v == 0 && p.V1 >= 1 - 1e-12)).OrderBy(p => p.U0).ToList();
            var ahead = patches.Where(p => Math.Abs(p.V0 - v) <= 1e-12).OrderBy(p => p.U0).ToList();
            if (behind.Count != ahead.Count || behind.Count == 0 || behind.Zip(ahead).Any(x => Math.Abs(x.First.U0 - x.Second.U0) > 1e-12))
                return new FoldFinding((behind.FirstOrDefault() ?? patches[0]).Derivatives(0.5, 1).S, true, true);
            // A column closed to a point at the crease (decision 3286) meets it only there: its patches are proved as a tip's
            var items = behind.Zip(ahead, (a, b) => (A: a, B: b)).Where(x => x.A.EndTip is null || Math.Abs(x.A.V1 - v) > 1e-12).ToList();
            if (items.Count == 0)
                continue;
            // At least three pieces round, so each two neighbors are a window that doesn't close on itself; pieces so made
            // that aren't neighbors are kept apart here, as the search passed over their patches as touching
            var split = false;
            while (items.Count < 3)
            {
                items = [.. items.SelectMany(x =>
                {
                    var (al, ah) = x.A.Split(true);
                    var (bl, bh) = x.B.Split(true);
                    return new[] { (A: al, B: bl), (A: ah, B: bh) };
                })];
                split = true;
            }
            // Where the faces leave the crease the same way, the loft folds back on itself there
            foreach (var (a, b) in items)
                for (int i = 1; i <= 3; i++)
                {
                    var s = i / 4.0;
                    var (e, t, along) = a.Derivatives(s, 1);
                    var into = b.Derivatives(s, 0).Sv;
                    var (x, y) = (Square(-along, t), Square(into, t));
                    if (x is { } xa && y is { } ya && xa.Dot(ya) >= 1 - 5e-13)
                        return new FoldFinding(e, false, false);
                }
            if (Lemma(items, normal))
                continue;
            var n = items.Count;
            if (split)
                for (int i = 0; i < n; i++)
                    for (int j = 0; j < n; j++)
                    {
                        // Round an open loop nothing wraps (decision 3251)
                        var apart = open ? Math.Abs(i - j) : Math.Min((i - j + n) % n, (j - i + n) % n);
                        if (apart >= 2 && Apart(items[i].A, items[j].B, margin, parted) is { } meet)
                        {
                            if (!meet.Unproved)
                                return meet;
                            unsettled ??= meet;
                        }
                    }
            var windows = 0;
            for (int i = 0; i < (open ? n - 1 : n); i++)
                if (Window([items[i], items[(i + 1) % n]], normal, 0, margin, parted, ref windows) is { } found)
                {
                    if (!found.Unproved)
                        return found;
                    unsettled ??= found;
                }
        }
        return unsettled;
    }

    // A direction square to a unit tangent, made unit; null where there is none
    private static Vector3D? Square(Vector3D d, Vector3D tangent)
    {
        var t = tangent.Normalized();
        var x = d - t * d.Dot(t);
        return x.Magnitude > 1e-12 * d.Magnitude ? x.Normalized() : null;
    }

    // One window of a crease (see Creases): proved, or halved along the loft and across until it is
    private static FoldFinding? Window(List<(Patch A, Patch B)> window, Vector3D normal, int depth, double margin, Halvings parted, ref int windows)
    {
        if (Lemma(window, normal))
            return null;
        if (++windows > MostCreaseWindows || depth >= MostCreaseDepth || parted.Over)
        {
            var (a0, a1) = (window[0].A.Derivatives(0, 1).S, window[^1].A.Derivatives(1, 1).S);
            return new FoldFinding(window[window.Count / 2].A.Derivatives(0.5, 1).S, true, true, a0.DistanceTo(a1));
        }
        FoldFinding? unsettled = null;
        var near = new List<(Patch A, Patch B)>();
        var (farA, farB) = (new List<Patch>(), new List<Patch>());
        foreach (var (a, b) in window)
        {
            var (af, an) = a.Split(false);
            var (bn, bf) = b.Split(false);
            near.Add((an, bn));
            farA.Add(af);
            farB.Add(bf);
        }
        // The far halves don't touch the crease: kept apart from the other side's pieces in the window
        foreach (var af in farA)
            foreach (var b in near.Select(x => x.B).Concat(farB))
                if (Apart(af, b, margin, parted) is { } meet)
                {
                    if (!meet.Unproved)
                        return meet;
                    unsettled ??= meet;
                }
        foreach (var bf in farB)
            foreach (var (an, _) in near)
                if (Apart(an, bf, margin, parted) is { } meet)
                {
                    if (!meet.Unproved)
                        return meet;
                    unsettled ??= meet;
                }
        // The near halves halved across: halves that aren't neighbors don't touch, and each two neighbors are a window
        var halves = new List<(Patch A, Patch B)>();
        foreach (var (an, bn) in near)
        {
            var (al, ah) = an.Split(true);
            var (bl, bh) = bn.Split(true);
            halves.Add((al, bl));
            halves.Add((ah, bh));
        }
        for (int i = 0; i < halves.Count; i++)
            for (int j = i + 2; j < halves.Count; j++)
                foreach (var (x, y) in new[] { (halves[i].A, halves[j].B), (halves[j].A, halves[i].B) })
                    if (Apart(x, y, margin, parted) is { } meet)
                    {
                        if (!meet.Unproved)
                            return meet;
                        unsettled ??= meet;
                    }
        for (int i = 0; i + 1 < halves.Count; i++)
            if (Window([halves[i], halves[i + 1]], normal, depth + 1, margin, parted, ref windows) is { } found)
            {
                if (!found.Unproved)
                    return found;
                unsettled ??= found;
            }
        return unsettled;
    }
    /// <summary>Whether the lemma (see <see cref="Creases"/>) holds for a run of a crease's pieces, with m the section's normal or the faces' bisector.</summary>
    /// <remarks>
    /// Decision 99001: 0.12.1's test, reasoned (E "square to m to rounding" within a 1e-9 share, the differences under
    /// 1e-15 of the scale left out), is kept as a floor, and the lemma is then put again with every pole within its
    /// patch's Reach of the exact (<see cref="LemmaBounded"/>).
    /// </remarks>
    private static bool Lemma(List<(Patch A, Patch B)> window, Vector3D normal)
    {
        var edge = new List<Point3D>();
        var (farA, farB) = (new List<Point3D>(), new List<Point3D>());
        var joins = new HashSet<int>();
        var (edgeReach, farAReach, farBReach) = (new List<double>(), new List<double>(), new List<double>());
        foreach (var (a, b) in window)
        {
            if (edge.Count > 0)
                joins.Add(edge.Count - 1);
            for (int i = 0; i <= a.P; i++)
            {
                edge.Add(a.Poles[i, a.Q].Point);
                edgeReach.Add(a.Reach);
                for (int j = 0; j < a.Q; j++)
                {
                    farA.Add(a.Poles[i, j].Point);
                    farAReach.Add(a.Reach);
                }
            }
            for (int i = 0; i <= b.P; i++)
                for (int j = 1; j <= b.Q; j++)
                {
                    farB.Add(b.Poles[i, j].Point);
                    farBReach.Add(b.Reach);
                }
        }
        var differences = new List<Vector3D>();
        double scale = 0;
        foreach (var p in edge)
            foreach (var x in farA.Concat(farB))
                scale = Math.Max(scale, p.DistanceTo(x));
        for (int i = 0; i + 1 < edge.Count; i++)
        {
            var g = edge[i + 1] - edge[i];
            if (g.Magnitude > 1e-15 * scale)
                differences.Add(g);
        }
        // The faces' rulings leaving the crease, square to it, averaged over the window: their bisector
        var (intoA, intoB) = (new Vector3D(0, 0, 0), new Vector3D(0, 0, 0));
        foreach (var (a, b) in window)
        {
            var (_, t, along) = a.Derivatives(0.5, 1);
            if (Square(-along, t) is { } x)
                intoA += x;
            if (Square(b.Derivatives(0.5, 0).Sv, b.Derivatives(0.5, 0).Su) is { } y)
                intoB += y;
        }
        var bisector = intoB - intoA;
        foreach (var m in new[] { normal, bisector.Magnitude > 1e-12 ? bisector.Normalized() : normal })
            if (Holds(m) && LemmaBounded(m, edge, edgeReach, farA, farAReach, farB, farBReach, differences, joins) <= 1e-9)
                return true;
        return false;

        bool Holds(Vector3D m)
        {
            double edgeLow = double.MaxValue, edgeHigh = double.MinValue, aHigh = double.MinValue, bLow = double.MaxValue;
            foreach (var p in edge)
                (edgeLow, edgeHigh) = (Math.Min(edgeLow, Dot(m, p)), Math.Max(edgeHigh, Dot(m, p)));
            foreach (var p in farA)
                aHigh = Math.Max(aHigh, Dot(m, p));
            foreach (var p in farB)
                bLow = Math.Min(bLow, Dot(m, p));
            var (alpha, beta) = (edgeLow - aHigh, bLow - edgeHigh);
            if (!(alpha > 0 && beta > 0))
                return false;
            var least = Math.Min(alpha, beta);
            // E square to m to rounding: a common point lies within a 1e-9 share of the rulings of E
            double off = 0;
            foreach (var g in differences)
                off += Math.Abs(m.Dot(g));
            if (off <= 1e-9 * least)
                return true;
            var direction = new Vector3D(0, 0, 0);
            foreach (var g in differences)
                direction += g / g.Magnitude;
            if (!(direction.Magnitude > 0))
                return false;
            direction /= direction.Magnitude;
            double kappa = 0;
            foreach (var g in differences)
            {
                var along = direction.Dot(g);
                if (!(along > 1e-12 * g.Magnitude))
                    return false;
                kappa = Math.Max(kappa, Math.Abs(m.Dot(g)) / along);
            }
            return least > kappa * scale * (1 + 1e-9);
        }
    }

    /// <summary>
    /// Decision 99001: the lemma of <see cref="Creases"/> with its rounding bounded: the share of the rulings within which
    /// a common point of the two sides must lie (λ + μ, at most), or infinity where it isn't shown. Every pole is taken
    /// within its patch's Reach of the exact, each m·p bounded (<see cref="Offset"/>), so α and β downward and M, the
    /// furthest far pole from an edge pole, upward. E(u) − E(u′) is Σ c_i·g_i over the edge poles' differences g_i, all c_i
    /// of one sign and at most 1 (a rational Bézier's tail sums rise with u, and the pieces' run telescopes, a gap
    /// between two faces' poles a difference too); with t the differences' mean direction, as stored, each g_i whose exact
    /// t·g is shown positive is "big" (κ bounds |m·g|/t·g over them), the rest "small" (σ bounds Σ|g|, τ Σ|m·g|).
    /// Two pieces' poles where they join, equal to the bit, are one point (one pole of the two, or two faces' poles their
    /// common vertex joins: stated). Then λα + μβ ≤ |m·d| ≤ κ·|t|·(λ + μ)·M + κ·|t|·σ + τ, so λ + μ ≤ (κ·|t|·σ + τ) / (min(α, β) − κ·|t|·M).
    /// 0.12.1's two cases are its two ends: no small difference (a share of 0: the point is on E), or none big (τ over
    /// the least, its "square to rounding").
    /// </summary>
    private static double LemmaBounded(Vector3D m, List<Point3D> edge, List<double> edgeReach, List<Point3D> farA, List<double> farAReach,
                                       List<Point3D> farB, List<double> farBReach, List<Vector3D> directions, HashSet<int> joins)
    {
        var origin = new Point3D(0, 0, 0);
        double edgeLow = double.MaxValue, edgeHigh = double.MinValue, aHigh = double.MinValue, bLow = double.MaxValue;
        for (int i = 0; i < edge.Count; i++)
        {
            var (l, h) = Offset(edge[i], origin, m, edgeReach[i]);
            (edgeLow, edgeHigh) = (Math.Min(edgeLow, l), Math.Max(edgeHigh, h));
        }
        for (int i = 0; i < farA.Count; i++)
            aHigh = Math.Max(aHigh, Offset(farA[i], origin, m, farAReach[i]).High);
        for (int i = 0; i < farB.Count; i++)
            bLow = Math.Min(bLow, Offset(farB[i], origin, m, farBReach[i]).Low);
        var (alpha, beta) = (ProofRounding.Down(edgeLow - aHigh), ProofRounding.Down(bLow - edgeHigh));
        if (!(alpha > 0 && beta > 0))
            return double.PositiveInfinity;
        var least = Math.Min(alpha, beta);
        // M: each computed distance (three differences, squares, sums and root: γ_4 over) and the two poles' bounds (√3 each)
        double scale = 0;
        for (int i = 0; i < edge.Count; i++)
            foreach (var (x, r) in farA.Zip(farAReach).Concat(farB.Zip(farBReach)))
                scale = Math.Max(scale, ProofRounding.AddUp(ProofRounding.MulUp(edge[i].DistanceTo(x), 1 + ProofRounding.Gamma(4)),
                                                            ProofRounding.MulUp(Root3, ProofRounding.AddUp(edgeReach[i], r))));
        // t: the mean of the differences' directions 0.12.1 took (any vector serves; m where there is none)
        var t = new Vector3D(0, 0, 0);
        foreach (var g in directions)
            t += g / g.Magnitude;
        if (!(t.Magnitude > 0))
            t = m;
        t /= t.Magnitude;
        // Each difference's ratio |m·g|/t·g (infinite where t·g isn't shown positive), its size |g| and |m·g|, bounded
        var ratio = new List<(double Ratio, double Size, double Across)>();
        for (int i = 0; i + 1 < edge.Count; i++)
        {
            var g = edge[i + 1] - edge[i];
            // Two pieces' poles where they join, the same to the bit, are one point: one pole of the two (halves of one
            // patch, or two patches of one face), or two faces' poles their common vertex joins as the topology has it (stated)
            if (joins.Contains(i) && g.X == 0 && g.Y == 0 && g.Z == 0)
                continue;
            var each = ProofRounding.AddUp(ProofRounding.AddUp(edgeReach[i], edgeReach[i + 1]),
                                           ProofRounding.MulUp(ProofRounding.U, Math.Max(Math.Abs(g.X), Math.Max(Math.Abs(g.Y), Math.Abs(g.Z)))));
            var along = DotLow(t, g, each);
            var across = Math.Max(Math.Abs(DotLow(m, g, each)), Math.Abs(DotHigh(m, g, each)));
            var size = ProofRounding.AddUp(ProofRounding.MulUp(g.Magnitude, 1 + ProofRounding.Gamma(3)), ProofRounding.MulUp(Root3, each));
            ratio.Add((along > 0 ? ProofRounding.DivUp(across, along) : double.PositiveInfinity, size, across));
        }
        // Any split serves: the differences of the least ratios big (κ their largest), the rest small; each split by the
        // ratios in turn tried, the least share kept (a difference nearly square to t is better small than big)
        ratio.Sort((a, b) => a.Ratio.CompareTo(b.Ratio));
        var tLength = ProofRounding.MulUp(t.Magnitude, 1 + ProofRounding.Gamma(3));
        // The small ones' sums from each k on (σ and τ when the k least ratios are big), upward
        var (suffixSigma, suffixTau) = (new double[ratio.Count + 1], new double[ratio.Count + 1]);
        for (int k = ratio.Count - 1; k >= 0; k--)
            (suffixSigma[k], suffixTau[k]) = (ProofRounding.AddUp(suffixSigma[k + 1], ratio[k].Size), ProofRounding.AddUp(suffixTau[k + 1], ratio[k].Across));
        // None big: τ over the least
        var best = ProofRounding.DivUp(suffixTau[0], least);
        for (int k = 0; k < ratio.Count && double.IsFinite(ratio[k].Ratio); k++)
        {
            var kt = ProofRounding.MulUp(ratio[k].Ratio, tLength);
            var room = ProofRounding.Down(least - ProofRounding.MulUp(kt, scale));
            if (!(room > 0))
                break;
            best = Math.Min(best, ProofRounding.DivUp(ProofRounding.AddUp(ProofRounding.MulUp(kt, suffixSigma[k + 1]), suffixTau[k + 1]), room));
        }
        return best;
    }

    private static double Dot(Vector3D m, Point3D p) => m.X * p.X + m.Y * p.Y + m.Z * p.Z;

    // Kerf (decision 98202): the sums rounded upward, so boxes that don't meet are apart by the margin exactly
    private static bool Overlap(Point3D a0, Point3D a1, Point3D b0, Point3D b1, double margin) =>
        a0.X <= ProofRounding.AddUp(b1.X, margin) && b0.X <= ProofRounding.AddUp(a1.X, margin)
        && a0.Y <= ProofRounding.AddUp(b1.Y, margin) && b0.Y <= ProofRounding.AddUp(a1.Y, margin)
        && a0.Z <= ProofRounding.AddUp(b1.Z, margin) && b0.Z <= ProofRounding.AddUp(a1.Z, margin);

    // Kerf (decision 98202): two patches' pole boxes part their exact poles' hulls where they lie apart by the two poles'
    // points' bounds (Reach); 0.12.1's margin kept as a floor
    private static double PairMargin(Patch a, Patch b, double margin) => Math.Max(margin, ProofRounding.AddUp(a.Reach, b.Reach));

    // Kerf (decision 98202): the margin by which two patches' poles' projections on a computed unit direction must lie
    // apart: each projection within (Reach + γ_4·R)·‖d‖₁ of the exact pole's (R the two boxes' hull's largest side, the
    // poles' distance from the origin taken), ‖d‖₁ ≤ √3·(1 + 16u); the old margin a floor
    private static double Separation(Patch a, Patch b, double margin)
    {
        var (a0, a1) = a.Box();
        var (b0, b1) = b.Box();
        var hull = Math.Max(Math.Max(Math.Max(a1.X, b1.X) - Math.Min(a0.X, b0.X), Math.Max(a1.Y, b1.Y) - Math.Min(a0.Y, b0.Y)),
                            Math.Max(a1.Z, b1.Z) - Math.Min(a0.Z, b0.Z));
        var spread = ProofRounding.MulUp(ProofRounding.Up(hull), ProofRounding.Gamma(4));
        var each = ProofRounding.AddUp(ProofRounding.AddUp(a.Reach, b.Reach), ProofRounding.MulUp(2, spread));
        return Math.Max(margin, ProofRounding.MulUp(each, ProofRounding.MulUp(Root3, UnitLength)));
    }

    // Whether two patches touch round the loft: of one loop (patches of a hole and of the outer, or of two holes, never
    // touch, so they are kept apart), their places meet, round the columns (a section is closed) and, for a ring, round
    // the loft too. Columns narrower than a thousandth of the loft (where two sections' vertices nearly meet) are
    // passed over: the patches either side meet across them, nearer than any test could part
    private static bool Touch(Patch a, Patch b, bool[][] slivers, bool ring, bool open = false)
    {
        const double slack = 1e-12;
        if (a.Loop != b.Loop)
            return false;
        var sliver = slivers[a.Loop];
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
            // Round an open section nothing wraps, so its first and last columns don't meet (decision 3251); the gap
            // between two columns all slivers
            if (open)
                return Slivers(Math.Min(a.U1, b.U1), Math.Max(a.U0, b.U0));
            // Round the section, either way, the gap all slivers
            return Slivers(a.U1, b.U0 < a.U1 ? b.U0 + columns : b.U0) || Slivers(b.U1, a.U0 < b.U1 ? a.U0 + columns : a.U0);
        }
        bool MeetV() =>
            a.V0 <= b.V1 + slack && b.V0 <= a.V1 + slack
            || ring && (a.V0 + 1 <= b.V1 + slack && b.V0 <= a.V1 + 1 + slack || b.V0 + 1 <= a.V1 + slack && a.V0 <= b.V1 + 1 + slack);
        return MeetU() && MeetV();
    }

    // How deep a pair is halved without parting before the face is tried for one-to-one over the two (decision 3422)
    private const int JoinedDepth = 8;

    // A patch's column in its loop: the face it is of
    private static int ColumnOf(Patch patch) => (int)Math.Floor((patch.U0 + patch.U1) / 2);

    // Two patches that don't touch, halved until their pole boxes part; null if they do, else where they meet. Where
    // <paramref name="joined"/> is given (decision 3422), a pair not parted after JoinedDepth halvings has the face tried
    // for one-to-one over the two whole patches, once, and a pair halved as far as it goes and still too near to tell,
    // over that pair: where it is, they share no point
    private static FoldFinding? Apart(Patch a, Patch b, double margin, Halvings tried, Func<Patch, Patch, bool>? joined = null)
    {
        var joinedTried = false;
        var pairs = new Stack<(Patch A, Patch B, int Depth)>();
        pairs.Push((a, b, 0));
        FoldFinding? unproved = null;
        while (pairs.Count > 0)
        {
            var (x, y, depth) = pairs.Pop();
            // Two surfaces that run along each other closely, but apart, can take many halvings to part: past this many,
            // the loft is refused as not shown free of crossings, rather than taking minutes
            if (!tried.Take())
                return unproved ?? new FoldFinding(x.Derivatives(0.5, 0.5).S, true, true, Math.Max(x.Box().Min.DistanceTo(x.Box().Max), 0));
            var (x0, x1) = x.Box();
            var (y0, y1) = y.Box();
            if (!Overlap(x0, x1, y0, y1, PairMargin(x, y, margin)) || Parted(x, y, margin))
                continue;
            // Still not parted this deep: the whole pair is tried at once, once (a pair the boxes part sooner costs nothing more)
            if (joined is not null && !joinedTried && depth >= JoinedDepth)
            {
                joinedTried = true;
                if (joined(a, b))
                    return null;
            }
            // Near a point end every patch meets the tip, so boxes can't part them: their directions from it do (decision 3252)
            // So too beside a column closed to a point (decision 3286): the patches either side meet only there
            if ((x.EndTip ?? y.EndTip ?? x.StartTip ?? y.StartTip ?? x.Corner ?? y.Corner) is { } tip)
            {
                var (parted, halve, inU) = ApartFromTip(x, y, tip);
                if (parted)
                    continue;
                if (depth < 2 * MostPartDepth)
                {
                    var (tl, th) = halve.Split(inU);
                    if (ReferenceEquals(halve, x))
                    {
                        pairs.Push((tl, y, depth + 1));
                        pairs.Push((th, y, depth + 1));
                    }
                    else
                    {
                        pairs.Push((x, tl, depth + 1));
                        pairs.Push((x, th, depth + 1));
                    }
                    continue;
                }
            }
            // Halved as far as it goes, the two are tiny and nearly flat: a crossing of their sampled triangles is the
            // surfaces' own; without one they only come too near to tell apart, which isn't proved either way
            if (depth >= MostPartDepth)
            {
                var within = Math.Max(x0.DistanceTo(x1), y0.DistanceTo(y1));
                if ((SampledCrossing(x, y) ?? SampledCrossing(y, x)) is { } crossed)
                    return new FoldFinding(crossed, true, false, within);
                // This pair alone, its rectangle smaller and its cones narrower than the whole pair's
                if (joined is not null && joined(x, y))
                    continue;
                // Only too near to tell here: kept, and the other pairs still searched for a crossing
                unproved ??= new FoldFinding(x.Derivatives(0.5, 0.5).S, true, true, within);
                continue;
            }
            // The larger box is halved, across its patch's longer side
            var bigger = x0.DistanceTo(x1) >= y0.DistanceTo(y1);
            var (low, high) = (bigger ? x : y).Halves();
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
        return unproved;
    }

    // Where a segment of one patch's 4 x 4 sampled grid passes through a triangle of the other's, well inside both
    private static Point3D? SampledCrossing(Patch a, Patch b)
    {
        const int n = 4;
        var (pa, pb) = (new Point3D[n + 1, n + 1], new Point3D[n + 1, n + 1]);
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
                (pa[i, j], pb[i, j]) = (a.Derivatives((double)i / n, (double)j / n).S, b.Derivatives((double)i / n, (double)j / n).S);
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
                for (int along = 0; along < 2; along++)
                {
                    var (i1, j1) = along == 0 ? (i + 1, j) : (i, j + 1);
                    if (i1 > n || j1 > n)
                        continue;
                    var (p, q) = (pa[i, j], pa[i1, j1]);
                    for (int k = 0; k < n; k++)
                        for (int m = 0; m < n; m++)
                            if ((SegmentCrosses(p, q, pb[k, m], pb[k + 1, m], pb[k + 1, m + 1]) ?? SegmentCrosses(p, q, pb[k, m], pb[k + 1, m + 1], pb[k, m + 1])) is { } at)
                                return at;
                }
        return null;
    }

    // Möller and Trumbore's test, counting a crossing strictly inside the triangle and the segment
    private static Point3D? SegmentCrosses(Point3D p, Point3D q, Point3D a, Point3D b, Point3D c)
    {
        var direction = q - p;
        var (e1, e2) = (b - a, c - a);
        var h = direction.Cross(e2);
        var det = e1.Dot(h);
        if (!(Math.Abs(det) > 1e-14 * e1.Magnitude * e2.Magnitude * direction.Magnitude))
            return null;
        var f = 1 / det;
        var sv = p - a;
        var u = f * sv.Dot(h);
        if (u <= 1e-6 || u >= 1 - 1e-6)
            return null;
        var w = sv.Cross(e1);
        var v = f * direction.Dot(w);
        if (v <= 1e-6 || u + v >= 1 - 1e-6)
            return null;
        var t = f * e2.Dot(w);
        return t > 1e-6 && t < 1 - 1e-6 ? p + direction * t : null;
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
        return ProofRounding.AddUp(highest, Separation(a, b, margin)) < lowest;
    }

    /// <summary>
    /// A patch away from a cap, halved until its poles lie on one side of the cap's plane, or outside the cap's box, or, seen
    /// in the plane, within a disk clear of the cap's outline (review 1 of decision 3236: outside the cap, but within its
    /// box, as the next coil of a spring passes a cap). The patch's points are positive means of its poles, so seen in the
    /// plane it lies within the disk about their mean that holds them all. At the depth, a patch well either side of the
    /// plane within a disk clear inside the cap crosses it; one not so placed is not proved.
    /// </summary>
    private static FoldFinding? Crosses(Patch patch, Cap cap, (Point3D Min, Point3D Max) capBox, Lazy<CapOutline> outline, double margin)
    {
        var (origin, normal, min, max) = (cap.Origin, cap.Normal, capBox.Min, capBox.Max);
        var stack = new Stack<(Patch Patch, int Depth)>();
        stack.Push((patch, 0));
        while (stack.Count > 0)
        {
            var (p, depth) = stack.Pop();
            var (p0, p1) = p.Box();
            if (!Overlap(p0, p1, min, max, Math.Max(margin, p.Reach)))
                continue;
            // Off the plane by 0.12.1's computed distances, and then by decision 99001's, the exact poles' bounded
            var (low, high) = CapSides(p, cap, -1, out _, false);
            if ((low > margin || high < -margin) && CapSides(p, cap, -1, out _, true) is var (bl, bh) && (bl > margin || bh < -margin))
                continue;
            // Seen in the plane, the disk that holds the poles: clear of the outline and outside it, the patch misses the cap
            var seen = outline.Value;
            double cx = 0, cy = 0;
            foreach (var h in p.Poles)
            {
                var (x, y) = seen.Seen(h.Point);
                (cx, cy) = (cx + x, cy + y);
            }
            (cx, cy) = (cx / p.Poles.Length, cy / p.Poles.Length);
            double radius = 0;
            foreach (var h in p.Poles)
            {
                var (x, y) = seen.Seen(h.Point);
                radius = Math.Max(radius, Math.Sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy)));
            }
            var (clear, inside) = seen.Where((cx, cy), radius + margin);
            // Off the cap: so too where the disk holds every exact pole's image (decision 99001), else not told yet
            if (clear && !inside)
            {
                if (seen.Where((cx, cy), ProofRounding.AddUp(Math.Max(radius, DiskRadius(p, seen, (cx, cy))), margin)) is (true, false))
                    continue;
                clear = false;
            }
            // Points of the patch well either side of the cap's plane, within the cap: it passes through it
            if (depth >= MostPartDepth)
            {
                var size = p0.DistanceTo(p1);
                double below = 0, above = 0;
                for (int i = 0; i <= 4; i++)
                    for (int j = 0; j <= 4; j++)
                    {
                        var d = (p.Derivatives(i / 4.0, j / 4.0).S - origin).Dot(normal);
                        (below, above) = (Math.Min(below, d), Math.Max(above, d));
                    }
                return new FoldFinding(p.Derivatives(0.5, 0.5).S, true, !(clear && inside && below < -0.01 * size && above > 0.01 * size), size);
            }
            var (a, b) = p.Halves();
            stack.Push((a, depth + 1));
            stack.Push((b, depth + 1));
        }
        return null;
    }

    /// <summary>
    /// The fold check (decision 2714) on one face alone, for tests: its surface's poles and bases, round a closed section
    /// (its u ends meet), with no caps. Null where the face is proved free of folds, pinches and crossings; else where the
    /// check stopped, whether at a crossing, and whether only not proved.
    /// </summary>
    internal static (Point3D At, bool Crossing, bool Unproved)? FoldsOf(H4[,] grid, LoftBasis u, LoftBasis v) => FoldsOf(grid, u, v, null);

    /// <summary>
    /// As <see cref="FoldsOf(H4[,], LoftBasis, LoftBasis)"/>, its row v = 1 a point end at <paramref name="endTip"/> where one
    /// is given, so its patches there are proved with the tip's factor taken out (decision 3252); null proves them as
    /// any patch, as the proof did before.
    /// </summary>
    internal static (Point3D At, bool Crossing, bool Unproved)? FoldsOf(H4[,] grid, LoftBasis u, LoftBasis v, Point3D? endTip) =>
        FoldsOf(grid, u, v, endTip, null);

    /// <summary>For tests: <see cref="FoldsOf(H4[,], LoftBasis, LoftBasis, Point3D?)"/> under a loft's work budget at <paramref name="scale"/> (decision 97503).</summary>
    internal static (Point3D At, bool Crossing, bool Unproved)? FoldsOf(H4[,] grid, LoftBasis u, LoftBasis v, Point3D? endTip, double? scale)
    {
        var patches = BezierPatches(grid, u, v, 0, 0, null, endTip).ToList();
        var (min, max) = (new Point3D(double.MaxValue, double.MaxValue, double.MaxValue), new Point3D(double.MinValue, double.MinValue, double.MinValue));
        foreach (var patch in patches)
        {
            var (p0, p1) = patch.Box();
            (min, max) = (new Point3D(Math.Min(min.X, p0.X), Math.Min(min.Y, p0.Y), Math.Min(min.Z, p0.Z)),
                          new Point3D(Math.Max(max.X, p1.X), Math.Max(max.Y, p1.Y), Math.Max(max.Z, p1.Z)));
        }
        return Folds(patches, [[false]], false, [], min.DistanceTo(max), [], false, scale is { } k ? new ProofBudget(k) : null) is { } found
            ? (found.At, found.Crossing, found.Unproved) : null;
    }

    /// <summary>For tests: <see cref="Patch.NumeratorAt"/> of the Bézier patch with these homogeneous poles.</summary>
    internal static Vector3D NumeratorOf(H4[,] poles, bool inU, double s, double t) =>
        new Patch { P = poles.GetLength(0) - 1, Q = poles.GetLength(1) - 1, Poles = poles, U0 = 0, U1 = 1, V0 = 0, V1 = 1 }.NumeratorAt(inU, s, t);

    /// <summary>A column's surface cut into its Bézier patches (knots inserted until each inner one is as many as the degree).</summary>
    private static IEnumerable<Patch> BezierPatches(H4[,] grid, LoftBasis u, LoftBasis v, int column, int loop = 0, Point3D? startTip = null, Point3D? endTip = null,
                                                    IReadOnlyList<(double V, Point3D Tip)>? middle = null, IReadOnlyList<(double V, Point3D At)>? corners = null)
    {
        var (nu, nv) = (grid.GetLength(0), grid.GetLength(1));
        // Along u: every column of poles is a curve in u, given the same knots
        var uCurves = new HCurve[nv];
        // Kerf (decision 98205): each pole's rounding bound carried through the insertions that reach it, from the
        // grid's (its poles as the face stores them, within 4u)
        var uBounds = new double[]?[nv];
        for (int m = 0; m < nv; m++)
        {
            var poles = new H4[nu];
            for (int i = 0; i < nu; i++)
                poles[i] = grid[i, m];
            uCurves[m] = new HCurve(u.Degree, [.. u.Knots], poles);
            uBounds[m] = Enumerable.Repeat(4 * ProofRounding.U, nu).ToArray();
            Saturate(uCurves[m], ref uBounds[m]);
        }
        var mu = uCurves[0].Poles.Length;
        var vCurves = new HCurve[mu];
        var vBounds = new double[]?[mu];
        for (int i = 0; i < mu; i++)
        {
            var poles = new H4[nv];
            var bounds = new double[nv];
            for (int m = 0; m < nv; m++)
                (poles[m], bounds[m]) = (uCurves[m].Poles[i], uBounds[m]![i]);
            vCurves[i] = new HCurve(v.Degree, [.. v.Knots], poles);
            vBounds[i] = bounds;
            // Cut where the column closes to a point at a middle section (decision 3286): the patches either side end on it
            // (and beside it, so the patches either side have the point at a corner)
            if (middle is not null || corners is not null)
                vCurves[i].InsertKnots([.. (middle ?? []).Select(x => x.V).Concat((corners ?? []).Select(x => x.V))
                    .Where(x => x > 0 && x < 1 && !v.Knots.Any(knot => Math.Abs(knot - x) < 1e-15)).Distinct()], ref vBounds[i]);
            Saturate(vCurves[i], ref vBounds[i]);
        }
        var (uValues, _) = LoftBasis.DistinctKnots(uCurves[0].Knots);
        var (vValues, _) = LoftBasis.DistinctKnots(vCurves[0].Knots);
        var (p, q) = (u.Degree, v.Degree);
        // Kerf (decision 98205): the scale S, bounding the exact poles' points (the grid's and the tips': the tips' rows are
        // the tips to the bit, identified so, as the faces' topology has them); each patch's own bound is its poles' (LocalError)
        var tips = new List<Point3D>();
        foreach (var t in (ReadOnlySpan<Point3D?>)[startTip, endTip])
            if (t is { } tip)
                tips.Add(tip);
        tips.AddRange((middle ?? []).Select(x => x.Tip));
        tips.AddRange((corners ?? []).Select(x => x.At));
        var scale = PatchScale(grid, tips);
        // Kerf (decision 98205): a patch's bound, its own poles' largest, 8u over (as the count it replaces carried)
        double LocalError(int a, int b)
        {
            double most = 0;
            for (int i = 0; i <= p; i++)
                for (int j = 0; j <= q; j++)
                    most = Math.Max(most, vBounds[a * p + i]![b * q + j]);
            return ProofRounding.AddUp(most, 8 * ProofRounding.U);
        }
        Point3D? CornerAt(double v0, double v1)
        {
            foreach (var (place, at) in corners ?? [])
                if (Math.Abs(place - v0) < 1e-12 || Math.Abs(place - v1) < 1e-12)
                    return at;
            return null;
        }
        Point3D? MiddleAt(double at)
        {
            foreach (var (place, tip) in middle ?? [])
                if (Math.Abs(place - at) < 1e-12)
                    return tip;
            return null;
        }
        for (int a = 0; a + 1 < uValues.Length; a++)
            for (int b = 0; b + 1 < vValues.Length; b++)
            {
                var poles = new H4[p + 1, q + 1];
                for (int i = 0; i <= p; i++)
                    for (int j = 0; j <= q; j++)
                        poles[i, j] = vCurves[a * p + i].Poles[b * q + j];
                var (start, end) = (b == 0 ? startTip : MiddleAt(vValues[b]), b + 2 == vValues.Length ? endTip : MiddleAt(vValues[b + 1]));
                // A middle point's row is the point to the bit, as the tip's factor takes it, with the weights it has
                for (int i = 0; i <= p; i++)
                {
                    if (start is { } s0 && b > 0)
                        poles[i, 0] = H4.Of(s0, poles[i, 0].W);
                    if (end is { } s1 && b + 2 < vValues.Length)
                        poles[i, q] = H4.Of(s1, poles[i, q].W);
                }
                yield return new Patch
                {
                    P = p, Q = q, Poles = poles, U0 = column + uValues[a], U1 = column + uValues[a + 1], V0 = vValues[b], V1 = vValues[b + 1], Loop = loop,
                    StartTip = start, EndTip = end, Corner = CornerAt(vValues[b], vValues[b + 1]), Error = LocalError(a, b), Scale = scale,
                };
            }
    }

    // Every inner knot inserted until it is as many as the degree: the curve as Bézier spans, each degree + 1 poles sharing ends
    private static void Saturate(HCurve curve, ref double[]? bounds)
    {
        var inserted = new List<double>();
        foreach (var (knot, times) in curve.InnerKnots())
            for (int n = times; n < curve.Degree; n++)
                inserted.Add(knot);
        curve.InsertKnots(inserted, ref bounds);
    }
}
