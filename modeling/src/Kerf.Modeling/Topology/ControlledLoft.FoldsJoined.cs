using Kerf.Engine.Numerics;

namespace Kerf.Modeling;

// The joined proof (decision 3422): two patches of one face that the crossing search can't part, as they lie closer than
// its boxes can halve to (a sliver of a span between them, where two sections' knots nearly coincide), proved never to
// meet because the face is one-to-one over a rectangle of its parameters that holds them both.
internal static partial class ControlledLoft
{
    /// <summary>
    /// Whether the surface of one face is proved one-to-one over the smallest rectangle of its parameters that holds both
    /// patches (decision 3422), so that the two share no point. The patches must be of one loop and one column (one
    /// face, one parametrization); <paramref name="column"/> is that column's Bézier patches, which tile its parameters.
    /// <para>
    /// <b>Why it holds.</b> Let R be the rectangle, p and q two of its points and h = q − p = (Δu, Δv). R is convex, so the
    /// segment from p to q lies in it, and the surface S, a rational B-spline with positive weights, is Lipschitz along it:
    /// S(q) − S(p) = Δu·A + Δv·B, with A the mean of S_u and B the mean of S_v along the segment. Where every S_u in R lies
    /// in one cone C_u narrower than a right angle about its axis, A lies in it too (a cone of half-angle under a right
    /// angle is convex), and is not nothing: S_u's control vectors at the corners of each piece don't vanish and its values
    /// are positive combinations of them, so S_u vanishes nowhere along an open segment. Likewise B in C_v. Where no
    /// direction of C_u is along or against a direction of C_v (the angle between their axes, less both spreads, above
    /// nothing, and with both spreads below a straight angle), Δu·A + Δv·B vanishes only where Δu = Δv = 0. So S(p) = S(q)
    /// only where p = q. This is <see cref="Patch.Proved"/>'s own test, put to every piece of R together.
    /// </para>
    /// <para>
    /// The cones are those of the control vectors of S_u's and S_v's numerators over each piece of the column's patches
    /// within R (each patch cut to R by de Casteljau; a cut thinner than a millionth of its patch is widened to that, as a
    /// larger piece's cone holds the smaller's). Each control vector's direction is widened by the angle its rounding can
    /// turn it through (a bound a thousand times the rounding of the poles, their differences and products), and one too
    /// short to point anywhere for sure fails the proof. A failed proof proves nothing either way: the pair stays not proved.
    /// Each piece is charged to <paramref name="budget"/>, and the proof fails once it is spent (decision 95601).
    /// </para>
    /// </summary>
    private static bool Joined(Patch a, Patch b, PatchColumn column, Halvings budget)
    {
        var (u0, u1) = (Math.Min(a.U0, b.U0), Math.Max(a.U1, b.U1));
        var (v0, v1) = (Math.Min(a.V0, b.V0), Math.Max(a.V1, b.V1));
        // Kerf (decision 98202): the rectangle widened by the most a piece's labelled range (its halvings' and cuts' rounded
        // parameters, 64 levels at most) may lie from its exact range, so the pieces cut hold the whole of it. Decision
        // 98205: never past the boundary of the column's patch a side lies in (a leaf's exact range lies within its patch:
        // a halving copies its parent's ends and puts its middle inside), so a side on a patch's boundary isn't widened
        // into the next patch, whose sliver of a cut points nowhere for sure (the joined proof failed for want of it)
        var (su, sv) = (128 * ProofRounding.U * (Math.Abs(u0) + Math.Abs(u1) + 1), 128 * ProofRounding.U * (Math.Abs(v0) + Math.Abs(v1) + 1));
        (u0, u1, v0, v1) = column.Widened(u0, u1, v0, v1, su, sv);
        var pieces = new List<Patch>();
        foreach (var patch in column.Within(u0, u1, v0, v1))
        {
            var (cu0, cu1) = (Math.Max(u0, patch.U0), Math.Min(u1, patch.U1));
            var (cv0, cv1) = (Math.Max(v0, patch.V0), Math.Min(v1, patch.V1));
            if (!(cu1 > cu0 && cv1 > cv0))
                continue;
            // Each piece cut is charged to the joined proof's budget (decision 95601): past it, the proof fails
            if (!budget.Piece())
                return false;
            pieces.Add(patch.Cut(cu0, cu1, cv0, cv1));
        }
        // S_u's cone first, and S_v's only where it holds (decision 95603, from the review of decision 3422: a face that
        // turns back along u, a hairpin, fails there): the proof fails where either fails, so the order changes nothing
        // it decides
        var (along, across) = (new List<(Vector3D Unit, double Slack)>(), new List<(Vector3D Unit, double Slack)>());
        foreach (var piece in pieces)
            if (!piece.Directions(true, along))
                return false;
        if (along.Count == 0 || Spanned(along) is not { } cu)
            return false;
        foreach (var piece in pieces)
            if (!piece.Directions(false, across))
                return false;
        if (across.Count == 0 || Spanned(across) is not { } cv)
            return false;
        // Kerf (decision 98202): the cones' test bounded (atan2 and its rounding, sums upward)
        return Transverse(cu, cv);
    }

    /// <summary>
    /// One face's Bézier patches, which tile its parameters: in runs of one u range each, the runs in order of u and each
    /// run in order of v, so the patches within a rectangle are found by halving.
    /// </summary>
    private sealed class PatchColumn
    {
        private readonly Patch[][] _runs;
        private readonly double[] _ends;

        public PatchColumn(IEnumerable<Patch> patches)
        {
            _runs = [.. patches.GroupBy(p => (p.U0, p.U1)).OrderBy(g => g.Key.U0).Select(g => g.OrderBy(p => p.V0).ToArray())];
            _ends = [.. _runs.Select(r => r[0].U1)];
            // The v boundaries every run has (the runs' patches tile the column along v alike, as a rule)
            IEnumerable<double>? common = null;
            foreach (var run in _runs)
            {
                var ends = run.SelectMany(p => new[] { p.V0, p.V1 });
                common = common is null ? ends.Distinct().ToList() : common.Intersect(ends).ToList();
            }
            _vEnds = [.. (common ?? []).Order()];
        }

        private readonly double[] _vEnds;

        /// <summary>
        /// Kerf (decision 98205): [u0, u1] × [v0, v1] widened by su and sv, each side stopped at the boundary of the patches
        /// it lies on or inside (the runs' ends along u; along v, a boundary every run has), where one is within the widening.
        /// </summary>
        public (double U0, double U1, double V0, double V1) Widened(double u0, double u1, double v0, double v1, double su, double sv)
        {
            static double Low(IEnumerable<double> ends, double at, double by)
            {
                var low = at - by;
                foreach (var e in ends)
                    if (e <= at && e > low)
                        low = e;
                return low;
            }
            static double High(IEnumerable<double> ends, double at, double by)
            {
                var high = at + by;
                foreach (var e in ends)
                    if (e >= at && e < high)
                        high = e;
                return high;
            }
            var uEnds = _runs.Select(r => r[0].U0).Concat(_ends);
            return (Low(uEnds, u0, su), High(uEnds, u1, su), Low(_vEnds, v0, sv), High(_vEnds, v1, sv));
        }

        /// <summary>Every patch that meets the open rectangle (u0, u1) × (v0, v1), and perhaps some that only touch it.</summary>
        public IEnumerable<Patch> Within(double u0, double u1, double v0, double v1)
        {
            // The first run that ends past u0 (the runs' ends rise with them, as they tile)
            for (int i = First(_ends, u0); i < _runs.Length && _runs[i][0].U0 < u1; i++)
            {
                var run = _runs[i];
                int lo = 0, hi = run.Length;
                while (lo < hi)
                {
                    var middle = (lo + hi) / 2;
                    if (run[middle].V1 > v0)
                        hi = middle;
                    else
                        lo = middle + 1;
                }
                for (int j = lo; j < run.Length && run[j].V0 < v1; j++)
                    yield return run[j];
            }
        }

        private static int First(double[] ends, double after)
        {
            int lo = 0, hi = ends.Length;
            while (lo < hi)
            {
                var middle = (lo + hi) / 2;
                if (ends[middle] > after)
                    hi = middle;
                else
                    lo = middle + 1;
            }
            return lo;
        }
    }

    // The cone that holds unit directions each widened by its own slack: their mean's direction and the largest angle from
    // it; null where that reaches a right angle
    private static (Vector3D Axis, double Spread)? Spanned(List<(Vector3D Unit, double Slack)> directions)
    {
        var sum = new Vector3D(0, 0, 0);
        foreach (var (unit, _) in directions)
            sum += unit;
        if (!(sum.Magnitude > 0))
            return null;
        var axis = sum / sum.Magnitude;
        double spread = 0;
        // Kerf (decision 98202): each angle bounded above, the slack added upward
        foreach (var (unit, slack) in directions)
            spread = Math.Max(spread, ProofRounding.AddUp(AngleUp(axis, unit), slack));
        return spread < Math.PI / 2 - 1e-9 ? (axis, spread) : null;
    }

    private sealed partial class Patch
    {
        /// <summary>
        /// The patch cut to [u0, u1] × [v0, v1] (in its U and V, within its own), by de Casteljau at those places; a cut
        /// thinner than a millionth of the patch is widened to that within it, so its poles are never differences of
        /// rounding alone.
        /// </summary>
        public Patch Cut(double u0, double u1, double v0, double v1)
        {
            (u0, u1) = Widened(u0, u1, U0, U1);
            (v0, v1) = Widened(v0, v1, V0, V1);
            var piece = this;
            if (u1 < piece.U1)
                piece = piece.SplitAt(true, (u1 - piece.U0) / (piece.U1 - piece.U0)).Low;
            if (u0 > piece.U0)
                piece = piece.SplitAt(true, (u0 - piece.U0) / (piece.U1 - piece.U0)).High;
            if (v1 < piece.V1)
                piece = piece.SplitAt(false, (v1 - piece.V0) / (piece.V1 - piece.V0)).Low;
            if (v0 > piece.V0)
                piece = piece.SplitAt(false, (v0 - piece.V0) / (piece.V1 - piece.V0)).High;
            return piece;

            static (double, double) Widened(double from, double to, double low, double high)
            {
                var least = 1e-6 * (high - low);
                if (to - from >= least)
                    return (from, to);
                var middle = Math.Clamp((from + to) / 2, low + least / 2, high - least / 2);
                return (middle - least / 2, middle + least / 2);
            }
        }

        // The patch split at t of its own [0, 1] along u or v, by de Casteljau
        private (Patch Low, Patch High) SplitAt(bool inU, double t)
        {
            var (low, high) = (new H4[P + 1, Q + 1], new H4[P + 1, Q + 1]);
            var degree = inU ? P : Q;
            var line = new H4[degree + 1];
            for (int r = 0; r <= (inU ? Q : P); r++)
            {
                for (int i = 0; i <= degree; i++)
                    line[i] = inU ? Poles[i, r] : Poles[r, i];
                if (inU)
                    (low[0, r], high[degree, r]) = (line[0], line[degree]);
                else
                    (low[r, 0], high[r, degree]) = (line[0], line[degree]);
                for (int level = 1; level <= degree; level++)
                {
                    for (int i = 0; i <= degree - level; i++)
                        line[i] = (1 - t) * line[i] + t * line[i + 1];
                    if (inU)
                        (low[level, r], high[degree - level, r]) = (line[0], line[degree - level]);
                    else
                        (low[r, level], high[r, degree - level]) = (line[0], line[degree - level]);
                }
            }
            var (um, vm) = (U0 + t * (U1 - U0), V0 + t * (V1 - V0));
            // Kerf (decision 98202): the pieces' bound, de Casteljau's levels
            var error = CutError(degree);
            return inU
                ? (new Patch { P = P, Q = Q, Poles = low, U0 = U0, U1 = um, V0 = V0, V1 = V1, Loop = Loop, Error = error, Scale = Scale },
                   new Patch { P = P, Q = Q, Poles = high, U0 = um, U1 = U1, V0 = V0, V1 = V1, Loop = Loop, Error = error, Scale = Scale })
                : (new Patch { P = P, Q = Q, Poles = low, U0 = U0, U1 = U1, V0 = V0, V1 = vm, Loop = Loop, Error = error, Scale = Scale },
                   new Patch { P = P, Q = Q, Poles = high, U0 = U0, U1 = U1, V0 = vm, V1 = V1, Loop = Loop, Error = error, Scale = Scale });
        }

        /// <summary>
        /// The unit directions of the control vectors of S_u's (or S_v's) numerator over the patch, each with the angle its
        /// rounding may turn it through, added to <paramref name="into"/>; false where a weight isn't positive or any vector
        /// is too short for its direction to be known (so none vanishes, and their positive combinations don't either).
        /// </summary>
        public bool Directions(bool inU, List<(Vector3D Unit, double Slack)> into)
        {
            double size = 0, heaviest = 0;
            var rational = false;
            foreach (var h in Poles)
            {
                if (!(h.W > 0))
                    return false;
                rational |= h.W != Poles[0, 0].W;
                (size, heaviest) = (Math.Max(size, h.Spatial.Magnitude), Math.Max(heaviest, h.W));
            }
            var (m, n) = inU ? (P, Q + 1) : (P + 1, Q);
            var spatial = new Vector3D[m * n];
            var weight = new double[m * n];
            Difference(inU, spatial, weight);
            Vector3D[] vectors;
            double error;
            // The cut's de Casteljau steps, the differences and the numerator's sums each round by a few ulps of the
            // largest pole: bounded here by about 450 of them for each level of the degrees
            var reach = P + Q + 1;
            if (rational)
            {
                vectors = new Vector3D[(inU ? 2 * P : 2 * P + 1) * (inU ? 2 * Q + 1 : 2 * Q)];
                Numerator(spatial, weight, inU ? P - 1 : P, inU ? Q : Q - 1, vectors);
                // Each term w·A_d − w_d·A is at most 4·degree·(heaviest weight)·(largest pole) in size
                error = 1e-13 * reach * 4 * (inU ? P : Q) * heaviest * size;
            }
            else
            {
                vectors = spatial;
                error = 1e-13 * reach * (inU ? P : Q) * size;
            }
            // Kerf (decision 98202): the rigorous bound (VectorBound), the reasoned one above kept as a floor
            var (fixedError, perLength) = VectorBound(inU, rational);
            if (!double.IsFinite(fixedError))
                return false;
            foreach (var x in vectors)
            {
                var length = x.Magnitude;
                // Too short to point anywhere for sure: a direction known to within a sixth of a right angle at least
                var slack = Slack(Math.Max(error, ProofRounding.AddUp(fixedError, ProofRounding.MulUp(perLength, length))), length);
                if (!(slack >= 0))
                    return false;
                into.Add((x / length, slack));
            }
            return true;
        }
    }
}
