// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Classification;
using Kerf.Engine.Numerics;
using Kerf.Geometry;

namespace Kerf.Construction;

/// <summary>
/// Kerf: a proof that one B-spline surface, over a rectangle of its parameters, neither folds nor crosses itself (decision
/// 3624), or a loud refusal to say so. It replaces sampling: a fold or a crossing anywhere, however small and however near
/// the boundary, keeps the surface from being proved.
/// <para>
/// <b>The proof.</b> The surface is cut into its rational Bézier patches, each halved until its cones hold: the control
/// vectors of S_u's and S_v's numerators (A_d·w − A·w_d, exact Bézier products), each widened by the angle its rounding can
/// turn it through, span cones narrower than a right angle with no direction of one along or against one of the other.
/// Then S_u × S_v never vanishes on the patch, and over any convex rectangle whose pieces' cones together so hold,
/// S(q) − S(p) = Δu·Ā + Δv·B̄ with Ā and B̄ nonzero and not parallel, so S is one-to-one there (0.12.1's joined proof,
/// decision 3422). Every two of these leaves whose pole boxes meet are then shown to share no point: those next to each
/// other (their rectangles touching, round a closed side, or both on a pole) by the joined proof over the rectangle that
/// holds both, or at a pole by their directions from it, halving where neither holds; the others by their boxes, a plane
/// between them or a slab along a normal, halving to a depth, and by the joined proof where they are near in parameters.
/// </para>
/// <para>
/// <b>Seams and poles.</b> A side whose first and last rows of poles are equal, their weights in one ratio (to 1e-13 of
/// the size; snapped so) is closed: pieces either side of it touch, and the joined proof runs across it on the unwrapped parameters. A boundary row
/// all of whose poles are one point (to 1e-13 of the size; snapped) is a pole: there S_u is v·(Hh_u·w − Hh·w_u)/w², the
/// tip's factor taken out (decision 3252), so the cones bound its direction off the pole and its limit on it, and every
/// point off the pole's row lies away from the pole (S − T is the integral of S_v from the row). The pole's row is one
/// point. A collapsed row inside the rectangle is never a pole: it is a pinch, and refused.
/// </para>
/// <para>
/// <b>Outcomes.</b> Proved only where every step held. A pinch seen (a sampled normal vanishing on a leaf halved six times
/// each way, and turning back across that point) is a fold; a crossing is said only where two tiny pieces' sampled triangles cross and Newton's method then
/// finds a common point of the two pieces to 5e-14 of the size (under the 1e-13 to which seams and poles are identified),
/// at two parameters that are two points of the face (see Distinct). Anything else unsettled (a normal turning over without
/// vanishing, two pieces too near to tell apart, the work limit) is not proved, naming where.
/// </para>
/// </summary>
internal sealed partial class FaceFoldProof
{
    /// <summary>What the proof found.</summary>
    internal enum Outcome { Proved, Folds, CrossesItself, NotProved }

    /// <summary>The outcome, where (null for Proved), and why, in words.</summary>
    internal readonly record struct Finding(Outcome Outcome, Point3D? At, string Reason);

    // How deep a patch is halved to prove its normal never vanishes, and how many halvings that may take
    private const int MostDepth = 18;
    private const int MostLeafWork = 40000;
    // How deep two pieces are halved to part them, how many halvings all pairs may take, and at what depth a pair not yet
    // parted is tried by the joined proof over the whole pair
    private const int MostPartDepth = 24;
    private const int MostPairWork = 200000;
    private const int JoinedDepth = 8;

    private readonly List<Piece> _roots = [];
    private readonly Piece[,] _rootGrid;
    private readonly List<Piece>[,] _leavesOf;
    private readonly double[] _ku, _kv;
    private readonly bool _closedU, _closedV, _poleLow, _poleHigh;
    private readonly double _periodU, _periodV;
    private readonly double _margin, _scale;
    // Kerf (decision 3587): the most a piece's range as labelled (its halvings' and cuts' rounded parameters) may lie from
    // its exact range, each way: 64 levels of a rounding of the largest parameter, doubled
    private readonly double _slackU, _slackV;
    private readonly CancellationToken _cancellation;
    private int _pairWork;
    private int _pairBudget = MostPairWork;
    private int _crossingTries;
    // The work left for a crossing once something isn't proved, and the most crossings tried for (each samples both pieces
    // and runs Newton's method from many guesses)
    private const int AfterNotProved = 20000;
    private const int MostCrossingTries = 4096;
    private Finding? _unproved;
    // The pieces the leaves' proof gave up on: no rectangle that meets one is proved one-to-one
    private readonly List<Piece> _refused = [];
    // The most patches a joined proof may span: each way of trying it, whole leaves' cones and cut pieces
    private const int MostJoinedCells = 64;
    private const int MostCutCells = 16;

    private FaceFoldProof(H[,] grid, int p, int q, double[] ku, double[] kv, bool closedU, bool closedV, bool tipLow, bool tipHigh, V lowTip, V highTip,
                          double size, double error, double poleScale, CancellationToken cancellation)
    {
        (_ku, _kv, _closedU, _closedV, _cancellation) = (ku, kv, closedU, closedV, cancellation);
        (_poleLow, _poleHigh) = (tipLow, tipHigh);
        (_periodU, _periodV) = (ku[^1] - ku[0], kv[^1] - kv[0]);
        _slackU = 128 * ProofRounding.U * (Math.Max(Math.Abs(ku[0]), Math.Abs(ku[^1])) + _periodU);
        _slackV = 128 * ProofRounding.U * (Math.Max(Math.Abs(kv[0]), Math.Abs(kv[^1])) + _periodV);
        _scale = Math.Max(1, size);
        _margin = 1e-9 * _scale;
        _rootGrid = new Piece[ku.Length - 1, kv.Length - 1];
        _leavesOf = new List<Piece>[ku.Length - 1, kv.Length - 1];
        for (int a = 0; a + 1 < ku.Length; a++)
            for (int b = 0; b + 1 < kv.Length; b++)
            {
                var poles = new H[p + 1, q + 1];
                for (int i = 0; i <= p; i++)
                    for (int j = 0; j <= q; j++)
                        poles[i, j] = grid[a * p + i, b * q + j];
                var (low, high) = (tipLow && b == 0, tipHigh && b + 2 == kv.Length);
                var piece = new Piece
                {
                    P = p, Q = q, Poles = poles, U0 = ku[a], U1 = ku[a + 1], V0 = kv[b], V1 = kv[b + 1],
                    TipLow = low, TipHigh = high, LowTip = lowTip, HighTip = highTip, Error = error, Scale = poleScale,
                };
                _rootGrid[a, b] = piece;
                _leavesOf[a, b] = [];
                _roots.Add(piece);
            }
    }

    // The proofs this thread has started, for the tests that hold their number down (decision 95452)
    [ThreadStatic]
    internal static int s_proofs;

    /// <summary>
    /// Proves <paramref name="surface"/> over [u0, u1] × [v0, v1] free of folds and self-crossings, or says where it
    /// couldn't. An engine failure is not proved; a cancellation is thrown, never read as not proved (decision 3694), so a
    /// host never keeps a proof a cancel or a time limit cut short.
    /// </summary>
    public static Finding Prove(BSplineSurface surface, double u0, double u1, double v0, double v1, CancellationToken cancellation = default)
    {
        s_proofs++;
        try
        {
            return Run(surface, u0, u1, v0, v1, cancellation);
        }
        catch (OperationCanceledException canceled)
        {
            Cancellation.Rethrow(canceled);
            throw;
        }
        catch (Exception caught) when (caught is not OutOfMemoryException)
        {
            return new Finding(Outcome.NotProved, null, "the proof couldn't be carried out: " + caught.Message);
        }
    }

    private static Finding Run(BSplineSurface given, double u0, double u1, double v0, double v1, CancellationToken cancellation)
    {
        // A span wider than a period, or a range outside the surface, is refused, not cut back (the rectangle asked about
        // is not the one proved)
        if (Fit(given, ref u0, ref u1, ref v0, ref v1) is { } refused)
            return new Finding(Outcome.NotProved, null, refused);
        if (Patches(given, u0, u1, v0, v1, cancellation, out var why) is not { } bezier)
            return new Finding(Outcome.NotProved, null, why!);
        var (grid, p, q, ku, kv, error, poleScale) = bezier;
        var (nu, nv) = (grid.GetLength(0), grid.GetLength(1));
        double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
            {
                var pt = grid[i, j].Point;
                (x0, y0, z0) = (Math.Min(x0, pt.X), Math.Min(y0, pt.Y), Math.Min(z0, pt.Z));
                (x1, y1, z1) = (Math.Max(x1, pt.X), Math.Max(y1, pt.Y), Math.Max(z1, pt.Z));
            }
        var size = new V(x1 - x0, y1 - y0, z1 - z0).Length;
        var near = 1e-13 * Math.Max(1, size);

        // Poles: boundary rows all one point. Along v (rows v = v0, v1) as they are; along u by exchanging u and v
        bool Collapsed(bool alongU, int index, out V at)
        {
            var count = alongU ? nv : nu;
            at = Pole(alongU, index, 0).Point;
            for (int k = 1; k < count; k++)
                if ((Pole(alongU, index, k).Point - at).Length > near)
                    return false;
            return true;
        }
        H Pole(bool alongU, int index, int k) => alongU ? grid[index, k] : grid[k, index];
        var (uLow, uHigh) = (Collapsed(true, 0, out var uLowAt), Collapsed(true, nu - 1, out var uHighAt));
        var (vLow, vHigh) = (Collapsed(false, 0, out var vLowAt), Collapsed(false, nv - 1, out var vHighAt));
        if ((uLow || uHigh) && (vLow || vHigh))
            return new Finding(Outcome.NotProved, null, "the surface has poles along both of its directions, which the proof doesn't handle");
        if (uLow || uHigh)
        {
            // Exchanged: the poles on rows of v. Exchanging u and v keeps every fold and crossing, and every point
            var swapped = new H[nv, nu];
            for (int i = 0; i < nu; i++)
                for (int j = 0; j < nv; j++)
                    swapped[j, i] = grid[i, j];
            (grid, nu, nv, p, q, ku, kv) = (swapped, nv, nu, q, p, kv, ku);
            (vLow, vHigh, vLowAt, vHighAt) = (uLow, uHigh, uLowAt, uHighAt);
        }
        // A pole's row the point to the bit, its weights kept
        for (int i = 0; i < nu; i++)
        {
            if (vLow)
                grid[i, 0] = H.Of(vLowAt, grid[i, 0].W);
            if (vHigh)
                grid[i, nv - 1] = H.Of(vHighAt, grid[i, nv - 1].W);
        }
        // Closed sides: the first and last rows of poles equal, their weights in one ratio (a row's weights scaled together
        // leave its curve as it is, so the boundary curves are one); the ratio of the first poles' weights
        bool Equal(bool alongU, out double ratio)
        {
            var count = alongU ? nv : nu;
            var (first, last) = alongU ? (grid[0, 0], grid[nu - 1, 0]) : (grid[0, 0], grid[0, nv - 1]);
            ratio = last.W / first.W;
            for (int k = 0; k < count; k++)
            {
                var (a, b) = alongU ? (grid[0, k], grid[nu - 1, k]) : (grid[k, 0], grid[k, nv - 1]);
                if ((a.Point - b.Point).Length > near || Math.Abs(ratio * a.W - b.W) > 1e-13 * Math.Max(ratio * a.W, b.W))
                    return false;
            }
            return true;
        }
        var closedU = Equal(true, out var ratioU);
        // A side closed and its rows poles too (both ends one point) isn't a seam: the two poles are kept apart instead
        double ratioV = 1;
        var closedV = !(vLow || vHigh) && Equal(false, out ratioV);
        // The last row the first, scaled by the ratio (exactly the first where the weights are equal)
        for (int k = 0; k < nv && closedU; k++)
            grid[nu - 1, k] = ratioU == 1 ? grid[0, k] : ratioU * grid[0, k];
        for (int k = 0; k < nu && closedV; k++)
            grid[k, nv - 1] = ratioV == 1 ? grid[k, 0] : ratioV * grid[k, 0];
        // Kerf (decision 3587): the pole's and seam's rows are identified as the face's topology has them (a pole's row
        // one point, a seam's last row its first), a change of the surface of at most 1e-13 of its size, stated, not a
        // rounding; their rows as computed (w̃·T, a ratio times the first row) are within the poles' bound and 4u more of
        // the identified surface's, whose poles' points the tips' coordinates may pass S by their own bound
        error = ProofRounding.AddUp(error, 4 * ProofRounding.U);
        foreach (var tip in (ReadOnlySpan<V>)[vLowAt, vHighAt])
            if (vLow || vHigh)
                poleScale = Math.Max(poleScale, Math.Max(Math.Abs(tip.X), Math.Max(Math.Abs(tip.Y), Math.Abs(tip.Z))));
        if (!(error < 0.5))
            return new Finding(Outcome.NotProved, null, "the rounding of its Bézier patches can't be bounded (its weights spread too far)");
        return new FaceFoldProof(grid, p, q, ku, kv, closedU, closedV, vLow, vHigh, vLowAt, vHighAt, size, error, poleScale, cancellation).Prove();
    }

    /// <summary>
    /// The surface's Bézier patches over the rectangle (Kerf, decision 3587): their homogeneous poles' grid, degrees and
    /// knots (each span one patch, the ends those of the patches cut down to the rectangle, at or outside it exactly), and
    /// the poles' relative bound and scale against the exact patches'. Null, with why, where they can't be made or bounded.
    /// </summary>
    internal static Bezier? Patches(BSplineSurface given, double u0, double u1, double v0, double v1, CancellationToken cancellation, out string? refused)
    {
        refused = null;
        // Kerf (decision 3587): the bound on the conversion's rounding, relative to the poles' weights (as the classifier's
        // patches', decision 3584), and the size of the surface's poles' points, whose hull holds every patch's poles
        var conversion = SplinePatches.ConversionError(given);
        double poleScale = 0;
        var givenPoles = given.ControlPoints;
        for (int i = 0; i < given.UControlPointCount; i++)
            for (int j = 0; j < given.VControlPointCount; j++)
            {
                var pole = givenPoles[i, j];
                poleScale = Math.Max(poleScale, Math.Max(Math.Abs(pole.X), Math.Max(Math.Abs(pole.Y), Math.Abs(pole.Z))));
            }
        if (!(conversion < 0.5) || !(poleScale > 0) || !double.IsFinite(poleScale))
        {
            refused = "the rounding of its Bézier patches can't be bounded (its weights spread too far)";
            return null;
        }
        // The Bézier patches over the rectangle: a copy made non-periodic, cut to it, every inner knot raised to the degree.
        // Segment makes a periodic direction non-periodic, a range across its seam included. Kerf (decision 3587): cut at
        // the knots at or outside the rectangle, their own values (Segment, at a bound within its tolerance of a knot, moved
        // the bound onto the knot, inward, leaving a strip unproved, and could step at the bound while recording the knot,
        // decision 3585), and the end spans then cut down to the rectangle by de Casteljau, outward (CutSpan). A periodic
        // direction whose knots around the range span more than a period is cut at a whole period from the lower: the same
        // points of the surface (all of it, round that direction), proved whole
        var (ka, kb, wholeU) = KnotsAround(given.UKnots, given.IsUPeriodic, u0, u1);
        var (kc, kd, wholeV) = KnotsAround(given.VKnots, given.IsVPeriodic, v0, v1);
        int p, q, nu, nv;
        double[] ku, kv;
        Func<int, int, (Point3D Point, double W)> at;
        double read;
        // Decision 3593: a non-periodic surface is cut by Kerf's own insertion, each pole's bound carried beside it (as
        // the loft's, decision 3591), instead of OCCT's Segment and InsertUKnot bounded by a level for every knot
        if (!wholeU && !wholeV && CarriedPatches(given, ka, kb, kc, kd, cancellation) is { } carried)
        {
            (p, q) = (given.UDegree, given.VDegree);
            (ku, kv) = (carried.Ku, carried.Kv);
            (nu, nv) = (carried.Points.GetLength(0), carried.Points.GetLength(1));
            at = (i, j) => (new Point3D(carried.Points[i, j].X, carried.Points[i, j].Y, carried.Points[i, j].Z), carried.Weights[i, j]);
            read = carried.Error;
        }
        else
        {
            var s = new BSplineSurface(given);
            s.Segment(ka, kb, kc, kd);
            if (s.IsUPeriodic || s.IsVPeriodic)
            {
                refused = "the surface couldn't be cut into its Bézier patches";
                return null;
            }
            (p, q) = (s.UDegree, s.VDegree);
            // Each insertion copies every pole, so a surface of many knots takes seconds here: the caller's cancellation is
            // heard at each (decision 3527)
            Cancellation.ThrowIfRequested(cancellation);
            for (int i = 1; i + 1 < s.UKnots.Count; i++)
                if (s.UMultiplicities[i] < p)
                {
                    Cancellation.ThrowIfRequested(cancellation);
                    s.InsertUKnot(s.UKnots[i], p, 0, false);
                }
            for (int j = 1; j + 1 < s.VKnots.Count; j++)
                if (s.VMultiplicities[j] < q)
                {
                    Cancellation.ThrowIfRequested(cancellation);
                    s.InsertVKnot(s.VKnots[j], q, 0, false);
                }
            (ku, kv) = (s.UKnots.ToArray(), s.VKnots.ToArray());
            if (s.UMultiplicities[0] != p + 1 || s.UMultiplicities[^1] != p + 1 || s.VMultiplicities[0] != q + 1 || s.VMultiplicities[^1] != q + 1)
            {
                refused = "the surface couldn't be cut into its Bézier patches";
                return null;
            }
            var points = s.ControlPoints;
            var weights = s.Weights;
            (nu, nv) = (s.UControlPointCount, s.VControlPointCount);
            at = (i, j) => (points[i, j], weights[i, j]);
            read = conversion;
        }
        if (nu != (ku.Length - 1) * p + 1 || nv != (kv.Length - 1) * q + 1)
        {
            refused = "the surface couldn't be cut into its Bézier patches";
            return null;
        }
        if ((!wholeU && (ku[0] > u0 || ku[^1] < u1)) || (!wholeV && (kv[0] > v0 || kv[^1] < v1)))
        {
            refused = "the surface's Bézier patches don't cover the rectangle";
            return null;
        }
        double largestPoint = 0;
        var grid = new H[nu, nv];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
            {
                var (pt, w) = at(i, j);
                if (!(w > 0) || !double.IsFinite(w) || !double.IsFinite(pt.X) || !double.IsFinite(pt.Y) || !double.IsFinite(pt.Z))
                {
                    refused = "a weight isn't positive or a pole isn't finite";
                    return null;
                }
                grid[i, j] = H.Of(new V(pt.X, pt.Y, pt.Z), w);
                largestPoint = Math.Max(largestPoint, Math.Max(Math.Abs(pt.X), Math.Max(Math.Abs(pt.Y), Math.Abs(pt.Z))));
            }
        // Kerf (decision 3587): the poles' relative bound as read (ReadRelative); then the end spans cut down to the
        // rectangle, each cut's t stepped outward until the exact cut is at or past the bound, its pieces' bound the cut's
        var error = ReadRelative(read, poleScale, largestPoint);
        if (!wholeU && Narrowed(true, p, ku, u0, u1) is { } refusedU)
        {
            refused = refusedU;
            return null;
        }
        if (!wholeV && Narrowed(false, q, kv, v0, v1) is { } refusedV)
        {
            refused = refusedV;
            return null;
        }
        return new Bezier(grid, p, q, ku, kv, error, poleScale);

        string? Narrowed(bool alongU, int degree, double[] knots, double from, double to)
        {
            var (lo, hi) = (Enclosure.Of(knots[0]), Enclosure.Of(knots[1]));
            if (knots[0] < from)
            {
                var (t, cut) = Outward(lo, hi, from, false);
                if (!(t >= 0))
                    return "the surface's Bézier patches couldn't be cut to the rectangle";
                CutSpan(grid, alongU, 0, degree, t, false);
                error = ProofRounding.CutRelative(error, degree);
                (knots[0], lo) = (cut.Low, cut);
            }
            var last = knots.Length - 2;
            (lo, hi) = (last == 0 ? lo : Enclosure.Of(knots[last]), Enclosure.Of(knots[^1]));
            if (knots[^1] > to)
            {
                var (t, cut) = Outward(lo, hi, to, true);
                if (!(t >= 0))
                    return "the surface's Bézier patches couldn't be cut to the rectangle";
                CutSpan(grid, alongU, last, degree, t, true);
                error = ProofRounding.CutRelative(error, degree);
                knots[^1] = cut.High;
            }
            return null;
        }
    }

    /// <summary>A surface's Bézier patches as a grid of homogeneous poles (see <see cref="Patches"/>).</summary>
    internal sealed record Bezier(H[,] Grid, int P, int Q, double[] Ku, double[] Kv, double Error, double Scale);

    /// <summary>
    /// The rectangle to prove, checked against the surface's own (decision 3624): null where it fits, else why not. A span
    /// wider than a period covers the surface more than once, and a range outside a non-periodic surface isn't of it, so
    /// both are refused rather than quietly cut back to what could be proved. Only a face's parameter box's rounding (a
    /// billionth of the period or range) is let through, and brought back to the period or the surface.
    /// </summary>
    internal static string? Fit(Surface surface, ref double u0, ref double u1, ref double v0, ref double v1)
    {
        surface.ParameterBounds(out var su0, out var su1, out var sv0, out var sv1);
        return Side(surface.IsUPeriodic, surface.IsUPeriodic ? surface.UPeriod : 0, su0, su1, ref u0, ref u1, "u")
               ?? Side(surface.IsVPeriodic, surface.IsVPeriodic ? surface.VPeriod : 0, sv0, sv1, ref v0, ref v1, "v");

        static string? Side(bool periodic, double period, double s0, double s1, ref double a, ref double b, string name)
        {
            if (!(b > a) || !double.IsFinite(b - a))
                return "the parameter rectangle is empty or unbounded";
            if (periodic)
            {
                if (!(period > 0) || !double.IsFinite(period))
                    return $"the surface's period in {name} isn't usable";
                if (b - a > period * (1 + 1e-9))
                    return string.Create(CultureInfo.InvariantCulture,
                        $"its span in {name}, {b - a:G6}, is wider than a period ({period:G6}): it would cover the surface more than once");
                if (b - a > period)
                    b = a + period;
                return null;
            }
            var slack = 1e-9 * Math.Max(1, double.IsFinite(s1 - s0) ? s1 - s0 : b - a);
            if (a < s0 - slack || b > s1 + slack)
                return string.Create(CultureInfo.InvariantCulture,
                    $"its range in {name}, [{a:G6}, {b:G6}], runs outside the surface's, [{s0:G6}, {s1:G6}]");
            (a, b) = (Math.Max(a, s0), Math.Min(b, s1));
            return b > a ? null : "the parameter rectangle is empty";
        }
    }

    private static Point3D At(V v) => new(v.X, v.Y, v.Z);

    private static Point3D Middle(Piece piece) => At(piece.Evaluate(0.5, 0.5).S);

    // The first thing not proved settles the outcome but for a crossing still to be found: past it, the search for one goes
    // on a little further only (a face two parts of which run within rounding of each other would otherwise spend the
    // whole budget, confirming nothing)
    private void NotProved(Point3D at, string reason)
    {
        if (_unproved is not null)
            return;
        _unproved = new Finding(Outcome.NotProved, at, reason);
        _pairBudget = Math.Min(_pairBudget, _pairWork + AfterNotProved);
    }

    private Finding Prove()
    {
        Cancellation.ThrowIfRequested(_cancellation);
        // Leaves: each patch halved until proved (no fold, and one-to-one), or until a pinch is seen, or too deep
        var leaves = new List<Piece>();
        var stack = new Stack<Piece>(_roots);
        int work = 0;
        while (stack.Count > 0)
        {
            var piece = stack.Pop();
            if (++work % 256 == 0)
                Cancellation.ThrowIfRequested(_cancellation);
            if (work > MostLeafWork)
                return new Finding(Outcome.NotProved, Middle(piece), "the work limit was reached proving the normal never vanishes");
            if (piece.Proved())
            {
                leaves.Add(piece);
                continue;
            }
            // Only a small patch's normals can be compared for a fold: a large one bends legitimately by more than a right
            // angle across it. A normal that vanishes there is a pinch; one that turns over is a fold, or a bend too sharp
            // to tell from one
            if (Math.Min(piece.DepthU, piece.DepthV) >= 6 && piece.Folds(Inside) is { } seen)
            {
                // A vanishing normal is a fold or a pinch only where the normal turns back across it; where it doesn't (a
                // derivative stalling at a crease, a corner the parameters turn slowly) it is a crease, not proved
                if (seen.Vanishes && TurnsBack(seen.U, seen.V))
                    return new Finding(Outcome.Folds, At(seen.At), "its normal vanishes there and turns back across it: it pinches or folds");
                NotProved(At(seen.At), seen.Vanishes
                    ? "its normal vanishes there without turning back across it: a crease, or a derivative stalling, not proved"
                    : "its normal turns over there, and isn't shown to keep from vanishing");
                _refused.Add(piece);
                continue;
            }
            if (piece.Depth >= MostDepth)
            {
                NotProved(Middle(piece), "its normal isn't shown to keep from vanishing there");
                _refused.Add(piece);
                continue;
            }
            var (low, high) = piece.Split(piece.DepthU <= piece.DepthV, 0.5);
            stack.Push(high);
            stack.Push(low);
        }
        foreach (var leaf in leaves)
            _leavesOf[RootIndex(_ku, (leaf.U0 + leaf.U1) / 2), RootIndex(_kv, (leaf.V0 + leaf.V1) / 2)].Add(leaf);

        // Pairs: every two leaves whose boxes meet shown to share no point. Kerf (decision 3587): the sweep stops past the
        // widest margin any pair of leaves can have (twice the most any leaf's poles' points lie from the exact)
        var sorted = leaves.OrderBy(l => l.Box().Min.X).ToList();
        var widest = _margin;
        foreach (var leaf in leaves)
            widest = Math.Max(widest, ProofRounding.MulUp(2, leaf.Reach));
        for (int a = 0; a < sorted.Count; a++)
        {
            var (_, a1) = sorted[a].Box();
            for (int b = a + 1; b < sorted.Count; b++)
            {
                var (b0, _) = sorted[b].Box();
                if (b0.X > ProofRounding.AddUp(a1.X, widest))
                    break;
                if (!Overlap(sorted[a], sorted[b]))
                    continue;
                if (Pair(sorted[a], sorted[b]) is { } crossing)
                    return crossing;
                if (_pairWork > _pairBudget)
                    return _unproved ?? new Finding(Outcome.NotProved, Middle(sorted[a]), "the work limit was reached keeping its parts apart");
            }
        }
        return _unproved ?? new Finding(Outcome.Proved, null, "proved free of folds and self-crossings");
    }

    // Whether the face's normal turns back across (u, v): its normals a millionth of a side either way, along u, v or a
    // diagonal, both well defined (S_u and S_v each more than rounding, and not parallel) and pointing within a thousandth of a radian of opposite ways. So it does across a fold or
    // a pinch (the normal crosses zero there, so either side it is ±δ·its gradient, to δ²), and doesn't across a crease
    // where a derivative stalls, whose sides' normals keep the crease's angle
    private bool TurnsBack(double u, double v)
    {
        var (du, dv) = (1e-6 * _periodU, 1e-6 * _periodV);
        foreach (var (a, b) in (ReadOnlySpan<(int, int)>)[(1, 0), (0, 1), (1, 1), (1, -1)])
        {
            var (low, high) = ((U: u - a * du, V: v - b * dv), (U: u + a * du, V: v + b * dv));
            if (!OnSurface(low.U, low.V) || !OnSurface(high.U, high.V))
                continue;
            var (na, nb) = (Normal(Within(low.U, low.V)), Normal(Within(high.U, high.V)));
            if (na is { } x && nb is { } y && Angle(x, y) > Math.PI - 1e-3)
                return true;
        }
        return false;

        bool OnSurface(double x, double y) =>
            (_closedU || (x >= _ku[0] && x <= _ku[^1])) && (_closedV || (y >= _kv[0] && y <= _kv[^1]));

        V? Normal((double U, double V) at)
        {
            var (_, su, sv) = OnFace(at.U, at.V);
            var n = su.Cross(sv);
            // Each derivative more than rounding (a billionth of the size over the side), and not parallel
            var known = su.Length > 1e-9 * _scale / _periodU && sv.Length > 1e-9 * _scale / _periodV;
            return known && n.Length > 1e-9 * su.Length * sv.Length && double.IsFinite(n.Length) ? n : null;
        }
    }

    // Whether a parameter pair lies inside the face, off its boundary (a closed side's seam is inside; a pole's row isn't,
    // but there the normal is the tip's limit, which is proved, not sampled to vanish)
    private bool Inside(double u, double v) =>
        (_closedU || (u > _ku[0] && u < _ku[^1])) && (_closedV || (v > _kv[0] && v < _kv[^1]));

    // The patch (by its index along a direction) that holds a parameter
    private static int RootIndex(double[] knots, double x)
    {
        int lo = 0, hi = knots.Length - 2;
        while (lo < hi)
        {
            var middle = (lo + hi + 1) / 2;
            if (knots[middle] <= x)
                lo = middle;
            else
                hi = middle - 1;
        }
        return lo;
    }

    // Whether two pieces' pole boxes meet, within the margin. Kerf (decision 3587): the margin at least the most the two
    // pieces' poles' points lie from the exact (Reach), and the sums rounded upward, so boxes that don't meet hold exact
    // poles' hulls apart
    private bool Overlap(Piece a, Piece b)
    {
        var (a0, a1) = a.Box();
        var (b0, b1) = b.Box();
        var m = Math.Max(_margin, ProofRounding.AddUp(a.Reach, b.Reach));
        return a0.X <= ProofRounding.AddUp(b1.X, m) && b0.X <= ProofRounding.AddUp(a1.X, m)
               && a0.Y <= ProofRounding.AddUp(b1.Y, m) && b0.Y <= ProofRounding.AddUp(a1.Y, m)
               && a0.Z <= ProofRounding.AddUp(b1.Z, m) && b0.Z <= ProofRounding.AddUp(a1.Z, m);
    }

    // Whether two parameter ranges touch, directly or round a closed side; the shift of the second that makes them touch
    private bool Touch(double a0, double a1, double b0, double b1, bool closed, double period, out double shift)
    {
        var eps = 1e-12 * period;
        shift = 0;
        if (a0 <= b1 + eps && b0 <= a1 + eps)
            return true;
        if (!closed)
            return false;
        foreach (var s in (ReadOnlySpan<double>)[period, -period])
            if (a0 <= b1 + s + eps && b0 + s <= a1 + eps)
            {
                shift = s;
                return true;
            }
        return false;
    }

    // Whether two pieces touch in the face's parameters, seams and poles counted; the rectangle that holds both, unwrapped
    private bool Adjacent(Piece x, Piece y, out (double U0, double U1, double V0, double V1)? hull)
    {
        hull = null;
        var touchU = Touch(x.U0, x.U1, y.U0, y.U1, _closedU, _periodU, out var su);
        var touchV = Touch(x.V0, x.V1, y.V0, y.V1, _closedV, _periodV, out var sv);
        if (touchU && touchV)
            hull = (Math.Min(x.U0, y.U0 + su), Math.Max(x.U1, y.U1 + su), Math.Min(x.V0, y.V0 + sv), Math.Max(x.V1, y.V1 + sv));
        return hull is not null || SharePole(x, y);
    }

    private static bool SharePole(Piece x, Piece y) => (x.TipLow && y.TipLow) || (x.TipHigh && y.TipHigh);

    // The smallest rectangle, round closed sides, that holds both pieces
    private (double U0, double U1, double V0, double V1) Hull(Piece x, Piece y)
    {
        double Shift(double a0, double a1, double b0, double b1, bool closed, double period)
        {
            if (!closed)
                return 0;
            double best = 0, width = Math.Max(a1, b1) - Math.Min(a0, b0);
            foreach (var s in (ReadOnlySpan<double>)[period, -period])
            {
                var w = Math.Max(a1, b1 + s) - Math.Min(a0, b0 + s);
                if (w < width)
                    (best, width) = (s, w);
            }
            return best;
        }
        var su = Shift(x.U0, x.U1, y.U0, y.U1, _closedU, _periodU);
        var sv = Shift(x.V0, x.V1, y.V0, y.V1, _closedV, _periodV);
        return (Math.Min(x.U0, y.U0 + su), Math.Max(x.U1, y.U1 + su), Math.Min(x.V0, y.V0 + sv), Math.Max(x.V1, y.V1 + sv));
    }

    // One pair of leaves whose boxes meet: null where shown apart, or only not proved (kept); a confirmed crossing found
    // Once a leaf is refused the face is not proved whatever its neighbors do: only a confirmed crossing could still be
    // said, and neighbors' proofs never give one, so they are passed over
    private Finding? Pair(Piece x, Piece y) =>
        Adjacent(x, y, out _) ? (_refused.Count > 0 ? null : Neighbors(x, y)) : Apart(x, y);

    /// <summary>
    /// Two pieces that touch in the face's parameters: the joined proof over the rectangle that holds both, or, sharing a
    /// pole, their directions from it; else the larger halved, and each half tried again with the other (as neighbors
    /// where they still touch, apart where not), until the depth. Null, or a confirmed crossing.
    /// </summary>
    private Finding? Neighbors(Piece a, Piece b)
    {
        var pairs = new Stack<(Piece X, Piece Y, int Depth)>();
        pairs.Push((a, b, 0));
        while (pairs.Count > 0)
        {
            var (x, y, depth) = pairs.Pop();
            if (++_pairWork % 256 == 0)
                Cancellation.ThrowIfRequested(_cancellation);
            if (_pairWork > _pairBudget)
            {
                NotProved(Middle(x), "the work limit was reached keeping its parts apart");
                return null;
            }
            if (!Overlap(x, y))
                continue;
            if (!Adjacent(x, y, out var hull))
            {
                if (Apart(x, y) is { } crossing)
                    return crossing;
                continue;
            }
            if (hull is { } h && (Joined(h, false) || Joined(h, true)))
                continue;
            if (SharePole(x, y) && PartedAtPole(x, y))
                continue;
            if (depth >= MostPartDepth)
            {
                NotProved(Middle(x), "two neighboring parts of it aren't shown to meet only where they join");
                continue;
            }
            // The larger halved each way in turn, as the leaves were: the rectangle holding both shrinks both ways, and at a
            // pole, where S_u is small and a halving by the longer side would only ever go along v, round it too
            var bigger = x.Diagonal() >= y.Diagonal();
            var halved = bigger ? x : y;
            var (low, high) = halved.Split(halved.DepthU <= halved.DepthV, 0.5);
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

    /// <summary>
    /// Two pieces that don't touch in the face's parameters, halved until their pole boxes part (or a plane between their
    /// middles, or a slab along either's normal, parts their poles); near in parameters, by the joined proof over the
    /// rectangle that holds both. At the depth, a crossing confirmed between them is returned; else not proved, kept.
    /// </summary>
    private Finding? Apart(Piece a, Piece b)
    {
        if (Joined(Hull(a, b), false))
            return null;
        var joinedTried = false;
        var pairs = new Stack<(Piece X, Piece Y, int Depth)>();
        pairs.Push((a, b, 0));
        while (pairs.Count > 0)
        {
            var (x, y, depth) = pairs.Pop();
            if (++_pairWork % 256 == 0)
                Cancellation.ThrowIfRequested(_cancellation);
            if (_pairWork > _pairBudget)
            {
                NotProved(Middle(x), "the work limit was reached keeping its parts apart");
                return null;
            }
            if (!Overlap(x, y) || Parted(x, y) || Slab(x, y))
                continue;
            if (!joinedTried && depth >= JoinedDepth)
            {
                joinedTried = true;
                if (Joined(Hull(a, b), true))
                    return null;
            }
            // A crossing is looked for every few halvings, not only at the depth: one is confirmed whatever the pieces' size,
            // and two sheets crossing along a long curve leave many pairs unparted that the search would otherwise all
            // halve to the depth first
            if (depth % 6 == 0 && depth > 0 && _crossingTries++ < MostCrossingTries && (Crossing(x, y) ?? Crossing(y, x)) is { } crossed)
                return new Finding(Outcome.CrossesItself, At(crossed), "it passes through itself there");
            if (depth >= MostPartDepth)
            {
                if (Joined(Hull(x, y), true))
                    continue;
                NotProved(Middle(x), string.Create(CultureInfo.InvariantCulture,
                    $"two parts of it come within {Math.Max(x.Diagonal(), y.Diagonal()):G3} of each other there, too near to tell apart"));
                continue;
            }
            // Each piece in turn halved across the way it bends more (a ruled piece is flat along its rulings, and halving
            // along them would only multiply the pairs), or, flat both ways, across its longer side. In turn, not the larger
            // first: a piece halved only across keeps its length, and would be halved for ever while the other stays whole
            var bigger = depth % 2 == 0;
            var (low, high) = (bigger ? x : y).Bent();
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

    // Whether the plane square to the line between two pieces' middle poles parts their poles
    private bool Parted(Piece a, Piece b)
    {
        var (ca, cb) = (a.Poles[a.P / 2, a.Q / 2].Point, b.Poles[b.P / 2, b.Q / 2].Point);
        var d = cb - ca;
        if (!(d.Length > 0))
            return false;
        d /= d.Length;
        double highest = double.MinValue, lowest = double.MaxValue;
        foreach (var h in a.Poles)
            highest = Math.Max(highest, (h.Point - ca).Dot(d));
        foreach (var h in b.Poles)
            lowest = Math.Min(lowest, (h.Point - ca).Dot(d));
        return ProofRounding.AddUp(highest, Separation(a, b)) < lowest;
    }

    // Kerf (decision 3587): the margin by which two pieces' poles' projections on a computed unit direction d must lie
    // apart: each projection (p − o)·d is within |x − p|·‖d‖₁ of the exact pole's (the points' bound, Reach) and its own
    // rounding, γ_4·Σ|p_i − o_i|·|d_i| (o a pole of either, so |p − o| within the two boxes' hull R): (Reach + γ_4·R)·‖d‖₁
    // for each piece, ‖d‖₁ ≤ √3·(1 + 16u). The old margin kept as a floor
    private double Separation(Piece a, Piece b)
    {
        var (a0, a1) = a.Box();
        var (b0, b1) = b.Box();
        var hull = Math.Max(Math.Max(Math.Max(a1.X, b1.X) - Math.Min(a0.X, b0.X), Math.Max(a1.Y, b1.Y) - Math.Min(a0.Y, b0.Y)),
                            Math.Max(a1.Z, b1.Z) - Math.Min(a0.Z, b0.Z));
        var spread = ProofRounding.MulUp(ProofRounding.Up(hull), ProofRounding.Gamma(4));
        var each = ProofRounding.AddUp(ProofRounding.AddUp(a.Reach, b.Reach), ProofRounding.MulUp(2, spread));
        return Math.Max(_margin, ProofRounding.MulUp(each, ProofRounding.MulUp(Root3, UnitLength)));
    }

    // Whether a slab parts the two pieces' poles, along either's rough normal (its corners' diagonals crossed: two layers
    // lying close and parallel, which boxes and the plane between middles part only when tiny) or square to a side of
    // each (two long thin pieces skew to each other, as two rulings of a sheet a turn apart). Any direction is a sound
    // test; these are the ones that part such pieces
    private bool Slab(Piece a, Piece b)
    {
        var (au, av) = Sides(a);
        var (bu, bv) = Sides(b);
        foreach (var n in (ReadOnlySpan<V>)[Diagonals(a), Diagonals(b), au.Cross(bu), au.Cross(bv), av.Cross(bu), av.Cross(bv)])
            if (Parts(a, b, n))
                return true;
        return false;
    }

    // A piece's sides, from its corners: along u (the mean of its two rows' ends) and along v
    private static (V U, V V) Sides(Piece a)
    {
        var (p, q) = (a.P, a.Q);
        var (c00, c10, c01, c11) = (a.Poles[0, 0].Point, a.Poles[p, 0].Point, a.Poles[0, q].Point, a.Poles[p, q].Point);
        return (c10 - c00 + (c11 - c01), c01 - c00 + (c11 - c10));
    }

    private static V Diagonals(Piece a)
    {
        var (p, q) = (a.P, a.Q);
        return (a.Poles[p, q].Point - a.Poles[0, 0].Point).Cross(a.Poles[0, q].Point - a.Poles[p, 0].Point);
    }

    // Whether the two pieces' poles lie apart along a direction, by more than the margin. Measured from one of a's poles,
    // not the origin: a face far from the origin would otherwise round its projections by more than the margin
    private bool Parts(Piece a, Piece b, V n)
    {
        var length = n.Length;
        if (!(length > 0) || !double.IsFinite(length))
            return false;
        n /= length;
        var origin = a.Poles[0, 0].Point;
        double aLow = double.MaxValue, aHigh = double.MinValue, bLow = double.MaxValue, bHigh = double.MinValue;
        foreach (var h in a.Poles)
        {
            var x = (h.Point - origin).Dot(n);
            (aLow, aHigh) = (Math.Min(aLow, x), Math.Max(aHigh, x));
        }
        foreach (var h in b.Poles)
        {
            var x = (h.Point - origin).Dot(n);
            (bLow, bHigh) = (Math.Min(bLow, x), Math.Max(bHigh, x));
        }
        var margin = Separation(a, b);
        return ProofRounding.AddUp(aHigh, margin) < bLow || ProofRounding.AddUp(bHigh, margin) < aLow;
    }

    /// <summary>
    /// Two pieces on one pole, parted by their directions from it (decision 3252): every point of each lies along a positive
    /// combination of Hh's control vectors from the pole T, so where the two cones meet only at nothing (their axes further
    /// apart than their spreads, or a plane through T square to the axes' difference with each strictly on its side, the
    /// rounding's angles allowed), no point but T is common, and T is only the pole's row, one point.
    /// </summary>
    private static bool PartedAtPole(Piece x, Piece y)
    {
        var (dx, dy) = (new List<(V Unit, double Slack)>(), new List<(V Unit, double Slack)>());
        if (!x.FromTip(dx) || !y.FromTip(dy) || Spanned(dx) is not { } cx || Spanned(dy) is not { } cy)
            return false;
        // Kerf (decision 3587): the axes' angle bounded below, the sums upward
        if (AngleDown(cx.Axis, cy.Axis) > ProofRounding.AddUp(ProofRounding.AddUp(cx.Spread, cy.Spread), 1e-9))
            return true;
        var n = cx.Axis - cy.Axis;
        if (!(n.Length > 0))
            return false;
        n /= n.Length;
        foreach (var (unit, slack) in dx)
            if (!(Above(unit.Dot(n)) > ProofRounding.AddUp(slack, 1e-12)))
                return false;
        foreach (var (unit, slack) in dy)
            if (!(Above(-unit.Dot(n)) > ProofRounding.AddUp(slack, 1e-12)))
                return false;
        return true;

        // A lower bound on the exact angle of a unit vector above the plane square to n, from their computed dot product:
        // the dot's rounding (UnitProductError) taken off, over the most the two lengths' product can be, asin rounded down
        // by 8 ulps; 0 where that isn't positive
        static double Above(double dot)
        {
            var sine = ProofRounding.Down(ProofRounding.Down(dot - UnitProductError()) / ProofRounding.MulUp(UnitLength, UnitLength));
            return sine > 0 ? ProofRounding.Down(Math.Asin(Math.Min(1, sine)) * (1 - (8 * ProofRounding.U))) : 0;
        }
    }

    /// <summary>
    /// The joined proof (decision 3422) over a rectangle of the unwrapped parameters: the cones of S_u and S_v over every
    /// leaf it meets hold together. Fast: each leaf's own cones, whole (a larger piece's cones hold a smaller one's), held by
    /// one cone each way (<see cref="Union"/>). Cut: each leaf cut to the rectangle and its control vectors' directions
    /// spanned together, as 0.12.1 does. False where a part of the rectangle has no proved leaf, or it is wider than a period.
    /// </summary>
    private bool Joined((double U0, double U1, double V0, double V1) r, bool cut)
    {
        if (r.U1 - r.U0 > _periodU * (1 + 1e-12) || r.V1 - r.V0 > _periodV * (1 + 1e-12))
            return false;
        var (cu, cv) = (new List<Cone>(), new List<Cone>());
        var (along, across) = (new List<(V, double)>(), new List<(V, double)>());
        double covered = 0;
        var uParts = Parts(r.U0, r.U1, _ku, _closedU, _periodU).ToList();
        var vParts = Parts(r.V0, r.V1, _kv, _closedV, _periodV).ToList();
        int cells = 0;
        foreach (var (uLo, uHi, _) in uParts)
            foreach (var (vLo, vHi, _) in vParts)
            {
                cells += (RootIndex(_ku, uHi) - RootIndex(_ku, uLo) + 1) * (RootIndex(_kv, vHi) - RootIndex(_kv, vLo) + 1);
                // Kerf (decision 3587): a refused piece within the labels' slack of the part meets it
                foreach (var refused in _refused)
                    if (refused.U0 < uHi + _slackU && refused.U1 > uLo - _slackU && refused.V0 < vHi + _slackV && refused.V1 > vLo - _slackV)
                        return false;
            }
        if (cells > (cut ? MostCutCells : MostJoinedCells))
            return false;
        foreach (var (uLo, uHi, _) in uParts)
            foreach (var (vLo, vHi, _) in vParts)
                // Kerf (decision 3587): every leaf whose exact range may meet the part, its labels within the slack of it
                for (int a = RootIndex(_ku, uLo - _slackU); a + 1 < _ku.Length && _ku[a] < uHi + _slackU; a++)
                    for (int b = RootIndex(_kv, vLo - _slackV); b + 1 < _kv.Length && _kv[b] < vHi + _slackV; b++)
                        foreach (var leaf in _leavesOf[a, b])
                        {
                            if (!(leaf.U0 < uHi + _slackU && leaf.U1 > uLo - _slackU && leaf.V0 < vHi + _slackV && leaf.V1 > vLo - _slackV))
                                continue;
                            var (lu0, lu1, lv0, lv1) = (Math.Max(uLo, leaf.U0), Math.Min(uHi, leaf.U1), Math.Max(vLo, leaf.V0), Math.Min(vHi, leaf.V1));
                            covered += Math.Max(0, lu1 - lu0) * Math.Max(0, lv1 - lv0);
                            if (!cut)
                            {
                                cu.Add(leaf.ConeU!.Value);
                                cv.Add(leaf.ConeV!.Value);
                                continue;
                            }
                            var piece = lu0 > leaf.U0 || lu1 < leaf.U1 || lv0 > leaf.V0 || lv1 < leaf.V1 ? leaf.Cut(lu0, lu1, lv0, lv1, _slackU, _slackV) : leaf;
                            if (!piece.Directions(true, along) || !piece.Directions(false, across))
                                return false;
                        }
        // Every part of the rectangle must lie in a proved leaf: a part not proved (its leaf refused) proves nothing
        var area = (r.U1 - r.U0) * (r.V1 - r.V0);
        if (!(covered >= area * (1 - 1e-9)))
            return false;
        Cone? u, v;
        if (!cut)
            (u, v) = (Union(cu), Union(cv));
        else
            (u, v) = (Spanned(along), Spanned(across));
        return u is { } x && v is { } y && Transverse(x, y);
    }

    // The parts of an unwrapped range within the face's own parameters, and the shift that brought each there
    private static IEnumerable<(double Lo, double Hi, double Shift)> Parts(double lo, double hi, double[] knots, bool closed, double period)
    {
        var (first, last) = (knots[0], knots[^1]);
        if (!closed)
        {
            if (Math.Min(hi, last) > Math.Max(lo, first))
                yield return (Math.Max(lo, first), Math.Min(hi, last), 0);
            yield break;
        }
        foreach (var s in new[] { 0, period, -period })
        {
            var (a, b) = (Math.Max(lo - s, first), Math.Min(hi - s, last));
            if (b > a)
                yield return (a, b, s);
        }
    }

    /// <summary>
    /// A crossing of two tiny pieces, confirmed: Newton's method on S_a(line) = S_b(s, t), a line of one's parameters
    /// (along u or v) against the other's parameters, from guesses: where a segment of one's 4 × 4 sampled grid passes
    /// through a triangle of the other's (its edges and ends included, as a crossing on the pieces' own edges is still
    /// one: the two share no parameters), and from the two samples nearest each other. A common point within both pieces
    /// to 5e-14 of the size (rounding's, not a tolerance's: two sheets a tolerance apart aren't taken to meet), at two
    /// points of the face (<see cref="Distinct"/>), is a point the surface passes through twice. Null where none is confirmed.
    /// </summary>
    private V? Crossing(Piece a, Piece b)
    {
        const int n = 4;
        var (pa, pb) = (new V[n + 1, n + 1], new V[n + 1, n + 1]);
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
                (pa[i, j], pb[i, j]) = (a.Evaluate((double)i / n, (double)j / n).S, b.Evaluate((double)i / n, (double)j / n).S);
        (int I, int J, int K, int M) closest = default;
        var nearest = double.MaxValue;
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
                for (int k = 0; k <= n; k++)
                    for (int m = 0; m <= n; m++)
                        if ((pa[i, j] - pb[k, m]).Length is var d && d < nearest)
                            (nearest, closest) = (d, (i, j, k, m));
        // From the nearest samples, a line through a's along each of its directions
        var (ci, cj, ck, cm) = closest;
        foreach (var inU in (ReadOnlySpan<bool>)[true, false])
        {
            var start = inU ? (0.0, (double)cj / n) : ((double)ci / n, 0.0);
            var end = inU ? (1.0, (double)cj / n) : ((double)ci / n, 1.0);
            if (Newton(a, b, start, end, inU ? (double)ci / n : (double)cj / n, (double)ck / n, (double)cm / n) is { } point)
                return point;
            if (Touched())
                return null;
        }
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
                for (int along = 0; along < 2; along++)
                {
                    var (i1, j1) = along == 0 ? (i + 1, j) : (i, j + 1);
                    if (i1 > n || j1 > n)
                        continue;
                    for (int k = 0; k < n; k++)
                        for (int m = 0; m < n; m++)
                            for (int half = 0; half < 2; half++)
                            {
                                var (c1, c2) = half == 0 ? ((k + 1, m), (k + 1, m + 1)) : ((k + 1, m + 1), (k, m + 1));
                                if (SegmentCrosses(pa[i, j], pa[i1, j1], pb[k, m], pb[c1.Item1, c1.Item2], pb[c2.Item1, c2.Item2]) is not { } guess)
                                    continue;
                                // The guess: along the segment, and at the triangle's barycentric point
                                var start = ((double)i / n, (double)j / n);
                                var end = ((double)i1 / n, (double)j1 / n);
                                var (s0, t0) = ((double)k / n, (double)m / n);
                                var (s1, t1) = ((double)c1.Item1 / n, (double)c1.Item2 / n);
                                var (s2, t2) = ((double)c2.Item1 / n, (double)c2.Item2 / n);
                                var bs = s0 + guess.U * (s1 - s0) + guess.V * (s2 - s0);
                                var bt = t0 + guess.U * (t1 - t0) + guess.V * (t2 - t0);
                                if (Newton(a, b, start, end, guess.T, bs, bt) is { } point)
                                    return point;
                                if (Touched())
                                    return null;
                            }
                }
        return null;

        // Two points met that may be one point of the face: not proved there, and these two pieces looked at no further
        // (a seam a little open, or a row collapsed nearly to a point, would give the same meeting from every guess)
        bool Touched()
        {
            if (_touched is not { } touched)
                return false;
            _touched = null;
            NotProved(At(touched), "two parts of it meet there within rounding, where they may be one point of the face (a seam a little open, or a row collapsed nearly to a point)");
            return true;
        }
    }

    // A meeting Newton's method confirmed at two parameters that aren't shown to be two points of the face
    private V? _touched;

    // Möller and Trumbore's test, a crossing inside the triangle and the segment, their edges and ends included (only a
    // guess: Newton's method confirms it): the segment's share and the triangle's barycentric coordinates
    private static (double T, double U, double V)? SegmentCrosses(V p, V q, V a, V b, V c)
    {
        const double edge = 1e-9;
        var direction = q - p;
        var (e1, e2) = (b - a, c - a);
        var h = direction.Cross(e2);
        var det = e1.Dot(h);
        if (!(Math.Abs(det) > 1e-14 * e1.Length * e2.Length * direction.Length))
            return null;
        var f = 1 / det;
        var sv = p - a;
        var u = f * sv.Dot(h);
        if (u < -edge || u > 1 + edge)
            return null;
        var w = sv.Cross(e1);
        var v = f * direction.Dot(w);
        if (v < -edge || u + v > 1 + edge)
            return null;
        var t = f * e2.Dot(w);
        return t >= -edge && t <= 1 + edge ? (t, u, v) : null;
    }

    // Newton's method for S(line) = S(u, v) on the face's own surface (its patches, not the pieces, so that a common point a
    // little outside the two pieces, across an edge or a sliver of a span, is still found): the line is a's parameters
    // from start to end, (u, v) starts at b's (s, t). A common point to 5e-14 of the size at two parameters that are not
    // one point of the face (Distinct) is a point the surface passes through twice
    private V? Newton(Piece a, Piece b, (double S, double T) start, (double S, double T) end, double lambda, double s, double t)
    {
        var p0 = (U: a.U0 + start.S * (a.U1 - a.U0), V: a.V0 + start.T * (a.V1 - a.V0));
        var d = (U: (end.S - start.S) * (a.U1 - a.U0), V: (end.T - start.T) * (a.V1 - a.V0));
        var (u, v) = (b.U0 + s * (b.U1 - b.U0), b.V0 + t * (b.V1 - b.V0));
        for (int iteration = 0; iteration < 40; iteration++)
        {
            var (pu, pv) = Within(p0.U + lambda * d.U, p0.V + lambda * d.V);
            (u, v) = Within(u, v);
            var (pa, au, av) = OnFace(pu, pv);
            var (pb, bu, bv) = OnFace(u, v);
            var f = pa - pb;
            if (f.Length <= Confirmed * _scale)
            {
                switch (Distinct((pu, pv), (u, v), pa))
                {
                    case Meeting.Two:
                        return pa;
                    case Meeting.Unsure:
                        _touched = pa;
                        break;
                }
                return null;
            }
            // J = [dS/dλ along the line, −S_u, −S_v]; solve J·δ = −f by Cramer's rule
            var c0 = d.U * au + d.V * av;
            var (c1, c2) = (-bu, -bv);
            var det = c0.Dot(c1.Cross(c2));
            if (!(Math.Abs(det) > 1e-14 * c0.Length * c1.Length * c2.Length) || !double.IsFinite(det))
                return null;
            var r = -f;
            lambda += r.Dot(c1.Cross(c2)) / det;
            u += c0.Dot(r.Cross(c2)) / det;
            v += c0.Dot(c1.Cross(r)) / det;
            if (!double.IsFinite(lambda) || !double.IsFinite(u) || !double.IsFinite(v))
                return null;
        }
        return null;
    }

    // A parameter pair brought into the face's rectangle: round a closed side, else onto its edge
    private (double U, double V) Within(double u, double v)
    {
        static double Of(double x, double[] knots, bool closed, double period) =>
            closed ? knots[0] + ((x - knots[0]) % period + period) % period : Math.Clamp(x, knots[0], knots[^1]);
        return (Of(u, _ku, _closedU, _periodU), Of(v, _kv, _closedV, _periodV));
    }

    // The face's point and first derivatives (by its own parameters) at (u, v), from the patch that holds it
    private (V S, V Su, V Sv) OnFace(double u, double v)
    {
        var root = _rootGrid[RootIndex(_ku, u), RootIndex(_kv, v)];
        var (du, dv) = (root.U1 - root.U0, root.V1 - root.V0);
        var (point, su, sv) = root.Evaluate((u - root.U0) / du, (v - root.V0) / dv);
        return (point, su / du, sv / dv);
    }

    // How near two points must come, of the size, for a crossing: under the 1e-13 to which seams and poles are identified,
    // so that a seam or a pole a little wider than that is never taken for a crossing of its own two sides
    private const double Confirmed = 5e-14;

    // What a meeting of two parameter pairs is: one point (Newton's method came to one place twice, or a pole's row)
    private enum Meeting { One, Unsure, Two }

    // Whether two parameter pairs at one point (at) are two points of the face: apart by more than 1e-7 of a side, round a
    // closed side, and not both on one pole's row (else one point); then not on or beside opposite rows of an open side (a
    // seam a little open, or nearly closed by rounding, is no crossing), and the surface leaving the point by more than
    // 1e-7 of the size along the straight way between them (two points of a row collapsed to within a tolerance are one
    // point of the face to it). Else unsure: not proved there, never crossing
    private Meeting Distinct((double U, double V) p, (double U, double V) q, V at)
    {
        var du = q.U - p.U;
        var dv = q.V - p.V;
        if (_closedU && Math.Abs(du) > _periodU / 2)
            du -= Math.Sign(du) * _periodU;
        if (_closedV && Math.Abs(dv) > _periodV / 2)
            dv -= Math.Sign(dv) * _periodV;
        var onPole = (_poleLow && p.V == _kv[0] && q.V == _kv[0]) || (_poleHigh && p.V == _kv[^1] && q.V == _kv[^1]);
        if (onPole || !(Math.Abs(du) > 1e-7 * _periodU || Math.Abs(dv) > 1e-7 * _periodV))
            return Meeting.One;
        if ((!_closedU && Opposite(p.U, q.U, _ku)) || (!_closedV && Opposite(p.V, q.V, _kv)))
            return Meeting.Unsure;
        const int steps = 64;
        for (int k = 1; k < steps; k++)
        {
            var (u, v) = Within(p.U + du * k / steps, p.V + dv * k / steps);
            if ((OnFace(u, v).S - at).Length > 1e-7 * _scale)
                return Meeting.Two;
        }
        return Meeting.Unsure;

        static bool Opposite(double a, double b, double[] knots)
        {
            var beside = 1e-6 * (knots[^1] - knots[0]);
            var (aLow, aHigh) = (a - knots[0] <= beside, knots[^1] - a <= beside);
            var (bLow, bHigh) = (b - knots[0] <= beside, knots[^1] - b <= beside);
            return (aLow && bHigh) || (aHigh && bLow);
        }
    }
}
