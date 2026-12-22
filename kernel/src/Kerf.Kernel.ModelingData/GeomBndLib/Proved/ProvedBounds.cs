// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// Proved boxes of B-spline and Bézier surfaces (and offsets of them) and curves over a range of their parameters (K-40b,
/// docs/optimal-box-design.md): each side's upper bound from refining the Bézier pieces best first, and a point of the
/// geometry within ε of it, or the side said not to be tight. Never short beyond the rounding allowance it is grown by.
/// </summary>
/// <remarks>
/// <para>
/// The geometry's own pieces come from <see cref="ProvedPieces"/> (blossoming, every distinct knot a break, a companion of
/// sizes alongside), each checked at its corners against the geometry's evaluation: a check on the reading of the knots,
/// to 1e-9 of the point's size, not a bound (a misread piece is out by about its own size). A periodic direction's range is
/// laid over whole periods of the stored one, in the range's own (lifted) parameters, never folded. A non-periodic range
/// past the knots is the geometry continued there (decision 2683): the end pieces are blossomed over it, so the pieces
/// cover the range whatever the overhang, its sides are bounded where they are, and nothing is left to an allowance.
/// </para>
/// <para>
/// Over a range, a coordinate's extreme is at a point where both its partial derivatives vanish, or on the range's sides,
/// or on a crease: a knot line where the geometry is less than C¹ (a knot of multiplicity at least the degree, a periodic
/// direction's seam among them). The search takes every piece and, as curve items, each side of the range and each
/// crease, found by exact comparison of the pieces' knots with the creases' (no tolerance), with every piece's corners as
/// real points. A curve is the same in one parameter: its range's ends and its creases are among its pieces' ends.
/// </para>
/// <para>
/// The rounding allowance δ grows each side. A piece's polynomial as computed differs from the geometry's by its
/// coefficients' errors: each number within 2·γ_K of its companion, K = 1 + 5·(p + q) + 6·(p + q) + 3·(p·D_u + q·D_v) + 4
/// (the weighting, five roundings a blossom level as α is rounded too, two restrictions a direction at three a level, the
/// halvings, the division by the weight). Pointwise, the error of x/w is then at most (max e_x + |x/w|·max e_w)/w_min,
/// the Bernstein weights summing to one; the halvings' coefficients are convex combinations, so their companions stay
/// within the roots' largest. A restriction's 1 − s (BernsteinPatch's) is exact for s ≥ ½ (Sterbenz) and within a rounding
/// of itself below, so it weighs the rounded fraction's complement as the three roundings a level allow; it is the fraction
/// that is rounded, and with it where the piece is cut. Each restriction's ends are rounded fractions: the slivers so missed
/// are at most four units in the last place of the parameter at each end, crossed at most at the piece's speed, bounded
/// from its derivative numerators as the sign test reads them (|S_u| ≤ max (|a_i| + margin·c_i)/w_min² over the unit
/// range). Then 4·u·M for the hull's divisions and
/// an offset's additions. So δ = max over roots of those, M the largest projected coordinate plus |r|.
/// </para>
/// </remarks>
internal static class ProvedBounds
{
    private const double Unit = 1.1102230246251565e-16;

    /// <summary>
    /// A B-spline surface (or an offset of it by <paramref name="offset"/>) over [u1, u2] × [v1, v2], within
    /// <paramref name="region"/> (the whole range by default; a region gives its own boundary, or is searched without drops
    /// across it).
    /// </summary>
    public static ProvedBox? Surface(BSplineSurface surface, double u1, double u2, double v1, double v2,
                                     IUvRegion? region = null, double offset = 0, ProvedBudget? budget = null)
    {
        if (ProvedPieces.Of(surface, u1, u2, v1, v2) is not { } pieces || pieces.Count == 0)
        {
            return null;
        }
        return SurfaceOf(pieces, surface.IsUPeriodic ? surface.UPeriod : 0, surface.IsVPeriodic ? surface.VPeriod : 0,
                         Creases(surface, alongU: true), Creases(surface, alongU: false), (u, v) => surface.Value(u, v),
                         u1, u2, v1, v2, region, offset, budget);
    }

    /// <summary>A Bézier surface (or an offset of it) over [u1, u2] × [v1, v2] of its unit square, within <paramref name="region"/>.</summary>
    public static ProvedBox? Surface(BezierSurface surface, double u1, double u2, double v1, double v2,
                                     IUvRegion? region = null, double offset = 0, ProvedBudget? budget = null)
    {
        if (ProvedPieces.Of(surface, u1, u2, v1, v2) is not { } pieces)
        {
            return null;
        }
        return SurfaceOf(pieces, 0, 0, [], [], (u, v) => surface.Value(u, v), u1, u2, v1, v2, region, offset, budget);
    }

    /// <summary>A 3D B-spline curve over [t1, t2].</summary>
    public static ProvedBox? Curve(BSplineCurve3D curve, double t1, double t2, ProvedBudget? budget = null) =>
        ProvedPieces.Of(curve, t1, t2) is { Count: > 0 } pieces
            ? CurveOf(pieces, 3, curve.IsPeriodic ? curve.Period : 0, t => ToArray(curve.Value(t)), t1, t2, budget) : null;

    /// <summary>A 3D Bézier curve over [t1, t2] of [0, 1].</summary>
    public static ProvedBox? Curve(BezierCurve3D curve, double t1, double t2, ProvedBudget? budget = null) =>
        ProvedPieces.Of(curve, t1, t2) is { } pieces ? CurveOf(pieces, 3, 0, t => ToArray(curve.Value(t)), t1, t2, budget) : null;

    /// <summary>A 2D B-spline curve over [t1, t2].</summary>
    public static ProvedBox? Curve(BSplineCurve2D curve, double t1, double t2, ProvedBudget? budget = null) =>
        ProvedPieces.Of(curve, t1, t2) is { Count: > 0 } pieces
            ? CurveOf(pieces, 2, curve.IsPeriodic ? curve.Period : 0, t => ToArray(curve.Value(t)), t1, t2, budget) : null;

    /// <summary>A 2D Bézier curve over [t1, t2] of [0, 1].</summary>
    public static ProvedBox? Curve(BezierCurve2D curve, double t1, double t2, ProvedBudget? budget = null) =>
        ProvedPieces.Of(curve, t1, t2) is { } pieces ? CurveOf(pieces, 2, 0, t => ToArray(curve.Value(t)), t1, t2, budget) : null;

    private static double[] ToArray(Point3D p) => [p.X, p.Y, p.Z];

    private static double[] ToArray(Point2D p) => [p.X, p.Y];

    // The knot values of one direction where the surface is less than C¹ (multiplicity at least the degree), in the stored
    // parameters; a periodic direction's seam is its first knot and its last
    private static HashSet<double> Creases(BSplineSurface s, bool alongU)
    {
        var creases = new HashSet<double>();
        int degree = alongU ? s.UDegree : s.VDegree;
        int count = alongU ? s.UKnotCount : s.VKnotCount;
        bool periodic = alongU ? s.IsUPeriodic : s.IsVPeriodic;
        for (int i = 1; i <= count; i++)
        {
            int m = alongU ? s.UMultiplicity(i) : s.VMultiplicity(i);
            bool end = i == 1 || i == count;
            if (m >= degree && (!end || periodic))
            {
                creases.Add(alongU ? s.UKnot(i) : s.VKnot(i));
            }
        }
        if (periodic && creases.Contains(alongU ? s.UKnot(1) : s.VKnot(1)))
        {
            creases.Add(alongU ? s.UKnot(count) : s.VKnot(count));
        }
        return creases;
    }

    // What the allowance needs of one root: its pointwise rounding, and its speeds along u and v (per unit of parameter)
    private readonly record struct RootError(double Pointwise, double SpeedU, double SpeedV, double Scale);

    private static RootError ErrorOf(PatchPiece root, BernsteinPatch companion, int levels)
    {
        BernsteinPatch patch = root.Patch;
        int d = root.Dimension, stride = patch.Stride;
        double wMin = double.PositiveInfinity, maxX = 0, maxW = 0, scale = 0;
        for (int at = 0; at < patch.C.Length; at += stride)
        {
            double w = patch.C[at + d];
            wMin = Math.Min(wMin, w);
            maxW = Math.Max(maxW, companion.C[at + d]);
            for (int c = 0; c < d; c++)
            {
                maxX = Math.Max(maxX, companion.C[at + c]);
                scale = Math.Max(scale, Math.Abs(patch.C[at + c] / w));
            }
        }
        double gamma = 2 * PatchPiece.Gamma(levels);
        double pointwise = gamma * (maxX + scale * maxW) / wMin;
        double Speed(bool alongU, double width)
        {
            var (a, c) = root.Derivative(alongU);
            if (a is null || c is null || !(width > 0))
            {
                return 0;
            }
            double most = 0;
            for (int at = 0; at < a.C.Length; at += a.Stride)
            {
                double sq = 0;
                for (int k = 0; k < a.Stride; k++)
                {
                    double v = Math.Abs(a.C[at + k]) + root.Margin * c.C[at + k];
                    sq += v * v;
                }
                most = Math.Max(most, Math.Sqrt(sq));
            }
            return most / (wMin * wMin) / width * (1 + 8 * Unit);
        }
        return new RootError(pointwise, Speed(true, root.U1 - root.U0), Speed(false, root.V1 - root.V0), scale);
    }

    private static ProvedBox? SurfaceOf(List<ProvedPiece> pieces, double uPeriod, double vPeriod, HashSet<double> uCreases,
                                        HashSet<double> vCreases, Func<double, double, Point3D> evaluate, double u1, double u2,
                                        double v1, double v2, IUvRegion? region, double offset, ProvedBudget? budget)
    {
        budget ??= ProvedBudget.Default;
        region ??= WholeRegion.Instance;
        if (!(u2 > u1) || !(v2 > v1) || !double.IsFinite(u1 + u2 + v1 + v2) || !double.IsFinite(offset))
        {
            return null;
        }
        double a1 = pieces.Min(p => p.U0), a2 = pieces.Max(p => p.U1), b1 = pieces.Min(p => p.V0), b2 = pieces.Max(p => p.V1);
        if (Windows(u1, u2, a1, a2, uPeriod) is not { } uShifts || Windows(v1, v2, b1, b2, vPeriod) is not { } vShifts)
        {
            return null;
        }
        var context = new SearchContext(3, region, budget, offset);
        var roots = new List<PatchPiece>();
        var items = new List<SearchItem>();
        var points = new List<double[]>();
        if (!Roots(pieces, uShifts, vShifts, uCreases, vCreases, evaluate, u1, u2, v1, v2, offset, budget, sides: true, context, roots, items,
                   out double allowance, out double scale))
        {
            return null;
        }
        if (region.Boundary is { } boundary)
        {
            items.AddRange(boundary.Items);
            points.AddRange(boundary.Points);
        }
        foreach (PatchPiece root in roots)
        {
            var corners = root.Points(context);
            foreach (double[] c in corners)
            {
                // Each kept where the region proves it in
                if (region.Classify(c[3], c[3], c[4], c[4]) == RegionAnswer.In)
                {
                    points.Add(c);
                }
            }
        }
        return ProvedSearch.Run(items, points, context, allowance + 4 * Unit * scale);
    }

    // The search's root pieces over [u1, u2] × [v1, v2] (each piece laid over the range by its window's shifts, restricted
    // to it, checked at its corners), the curve items of the range's creases (and, with `sides`, its sides), and the rounding
    // allowance and scale their bounds are grown by. False where a weight isn't positive or a piece is misread
    private static bool Roots(List<ProvedPiece> pieces, List<double> uShifts, List<double> vShifts, HashSet<double> uCreases,
                              HashSet<double> vCreases, Func<double, double, Point3D> evaluate, double u1, double u2, double v1,
                              double v2, double offset, ProvedBudget budget, bool sides, SearchContext context, List<PatchPiece> roots,
                              List<SearchItem> items, out double allowance, out double scale)
    {
        allowance = 0;
        scale = Math.Abs(offset);
        foreach (double du in uShifts)
        {
            foreach (double dv in vShifts)
            {
                foreach (ProvedPiece piece in pieces)
                {
                    double pu0 = piece.U0 + du, pu1 = piece.U1 + du, pv0 = piece.V0 + dv, pv1 = piece.V1 + dv;
                    double s0 = Math.Max(u1, pu0), s1 = Math.Min(u2, pu1), t0 = Math.Max(v1, pv0), t1 = Math.Min(v2, pv1);
                    if (!(s1 > s0) || !(t1 > t0))
                    {
                        continue;
                    }
                    double fu0 = (s0 - pu0) / (pu1 - pu0), fu1 = (s1 - pu0) / (pu1 - pu0);
                    double fv0 = (t0 - pv0) / (pv1 - pv0), fv1 = (t1 - pv0) / (pv1 - pv0);
                    BernsteinPatch patch = piece.Patch.RestrictU(fu0, fu1).RestrictV(fv0, fv1);
                    BernsteinPatch companion = piece.Companion.RestrictU(fu0, fu1).RestrictV(fv0, fv1);
                    if (!Weights(patch, 3) || !Corners(patch, s0, s1, t0, t1, evaluate))
                    {
                        return false;
                    }
                    var root = new PatchPiece(patch, 3, s0, s1, t0, t1, budget.FloorUlps);
                    context.Hold(root.Bytes);
                    roots.Add(root);
                    items.Add(root);
                    int p = patch.Nu, q = patch.Nv;
                    var error = ErrorOf(root, companion, 1 + 11 * (p + q) + 3 * (p * root.HalvingsU + q * root.HalvingsV) + 4);
                    double mu = Math.Max(Math.Abs(s0), Math.Abs(s1)), mv = Math.Max(Math.Abs(t0), Math.Abs(t1));
                    double sliverU = 8 * (Math.BitIncrement(mu) - mu), sliverV = 8 * (Math.BitIncrement(mv) - mv);
                    allowance = Math.Max(allowance, error.Pointwise + error.SpeedU * sliverU + error.SpeedV * sliverV);
                    scale = Math.Max(scale, error.Scale + Math.Abs(offset));
                    // The range's sides (where asked), and the creases inside it, as curve items: a crease on the piece's far
                    // side only, so each is taken once; sides found exactly (s0 is u1 itself where the range cuts the piece),
                    // creases by the piece's own knot, unshifted
                    if (sides && s0 == u1)
                    {
                        items.Add(new RowItem(root, alongU: false, far: false));
                    }
                    bool uCrease = s1 == pu1 && uCreases.Contains(piece.U1);
                    if (sides ? s1 == u2 || uCrease : uCrease && s1 < u2)
                    {
                        items.Add(new RowItem(root, alongU: false, far: true));
                    }
                    if (sides && t0 == v1)
                    {
                        items.Add(new RowItem(root, alongU: true, far: false));
                    }
                    bool vCrease = t1 == pv1 && vCreases.Contains(piece.V1);
                    if (sides ? t1 == v2 || vCrease : vCrease && t1 < v2)
                    {
                        items.Add(new RowItem(root, alongU: true, far: true));
                    }
                }
            }
        }
        return roots.Count > 0;
    }

    /// <summary>
    /// Whether coordinate <paramref name="k"/> of a B-spline surface (or its offset by <paramref name="offset"/>) has, over
    /// [u1, u2] × [v1, v2], no point beyond <paramref name="bound"/> (above it for <paramref name="sign"/> +1, below for −1)
    /// at which its extreme over a region inside the range could lie other than on the region's boundary: a critical point
    /// (both partials zero) or a crease (a knot line less than C¹). So over any region inside the range, the coordinate's
    /// extreme beyond the bound is on the region's boundary (decision 2977: the cut of a face's optimal box back to its
    /// boundary, made sound). False where it isn't proved; see <see cref="NoInteriorExtremesBeyond(BSplineSurface, double, double, double, double, double[], double, ProvedBudget?, IUvRegion?)"/>.
    /// </summary>
    public static bool NoInteriorExtremeBeyond(BSplineSurface surface, double u1, double u2, double v1, double v2, int k, int sign,
                                               double bound, double offset = 0, ProvedBudget? budget = null) =>
        NoInteriorExtremesBeyond(surface, u1, u2, v1, v2, Sides(k, sign, bound), offset, budget)[Side(k, sign)];

    /// <summary>As the B-spline's, for a Bézier surface (or its offset).</summary>
    public static bool NoInteriorExtremeBeyond(BezierSurface surface, double u1, double u2, double v1, double v2, int k, int sign,
                                               double bound, double offset = 0, ProvedBudget? budget = null) =>
        NoInteriorExtremesBeyond(surface, u1, u2, v1, v2, Sides(k, sign, bound), offset, budget)[Side(k, sign)];

    /// <summary>
    /// The query for several sides at once (<paramref name="bounds"/>: the least x, y, z, then the greatest, NaN for a side
    /// not asked), sharing one search's pieces, as a box's sides do: for each side, whether it is proved. Each piece is
    /// dropped for a side where its bound, grown by the rounding allowance, isn't beyond, or where one partial of that
    /// coordinate keeps one sign (on an offset, where the offset is proved regular too), and halved otherwise; and the
    /// pieces' corners inside the range, where creases meet, are bounded by their own values. A side is false where a corner
    /// is beyond, a piece reaches the floor or the budget runs out undecided, or the pieces can't be had: not proved.
    /// </summary>
    public static bool[] NoInteriorExtremesBeyond(BSplineSurface surface, double u1, double u2, double v1, double v2, double[] bounds,
                                                  double offset = 0, ProvedBudget? budget = null, IUvRegion? region = null)
    {
        if (ProvedPieces.Of(surface, u1, u2, v1, v2) is not { } pieces || pieces.Count == 0)
        {
            return new bool[6];
        }
        return NoInteriorExtremesBeyond(pieces, surface.IsUPeriodic ? surface.UPeriod : 0, surface.IsVPeriodic ? surface.VPeriod : 0,
                                        Creases(surface, alongU: true), Creases(surface, alongU: false), (u, v) => surface.Value(u, v),
                                        u1, u2, v1, v2, bounds, offset, budget, region);
    }

    /// <summary>As the B-spline's, for a Bézier surface (or its offset).</summary>
    public static bool[] NoInteriorExtremesBeyond(BezierSurface surface, double u1, double u2, double v1, double v2, double[] bounds,
                                                  double offset = 0, ProvedBudget? budget = null, IUvRegion? region = null)
    {
        if (ProvedPieces.Of(surface, u1, u2, v1, v2) is not { } pieces || pieces.Count == 0)
        {
            return new bool[6];
        }
        return NoInteriorExtremesBeyond(pieces, 0, 0, [], [], (u, v) => surface.Value(u, v), u1, u2, v1, v2, bounds, offset, budget, region);
    }

    /// <summary>
    /// The query's budget by default, for each side asked: a few hundred pieces, a tenth of a box's, and on an offset, whose
    /// pieces each bound their normals, a few dozen. It decides the sides of a face's box, and a side undecided is left uncut,
    /// larger, never short; a full search for each side cost the sweep's faces up to 400 times their box (an offset of a
    /// rational Bézier patch, 21 s).
    /// </summary>
    public static readonly ProvedBudget QueryBudget = new(MaxPieces: 384);

    /// <summary>The query's budget on an offset by default (see <see cref="QueryBudget"/>).</summary>
    public static readonly ProvedBudget OffsetQueryBudget = new(MaxPieces: 48);

    private static int Side(int k, int sign) => sign < 0 ? k : 3 + k;

    private static double[] Sides(int k, int sign, double bound)
    {
        double[] bounds = [double.NaN, double.NaN, double.NaN, double.NaN, double.NaN, double.NaN];
        bounds[Side(k, sign)] = bound;
        return bounds;
    }

    private static bool[] NoInteriorExtremesBeyond(List<ProvedPiece> pieces, double uPeriod, double vPeriod, HashSet<double> uCreases,
                                                   HashSet<double> vCreases, Func<double, double, Point3D> evaluate, double u1, double u2,
                                                   double v1, double v2, double[] bounds, double offset, ProvedBudget? budget,
                                                   IUvRegion? region = null)
    {
        budget ??= offset == 0 ? QueryBudget : OffsetQueryBudget;
        var proved = new bool[6];
        if (!(u2 > u1) || !(v2 > v1) || !double.IsFinite(u1 + u2 + v1 + v2) || !double.IsFinite(offset) || bounds.Length != 6)
        {
            return proved;
        }
        double a1 = pieces.Min(p => p.U0), a2 = pieces.Max(p => p.U1), b1 = pieces.Min(p => p.V0), b2 = pieces.Max(p => p.V1);
        if (Windows(u1, u2, a1, a2, uPeriod) is not { } uShifts || Windows(v1, v2, b1, b2, vPeriod) is not { } vShifts)
        {
            return proved;
        }
        // Each side asked has the whole budget, counted by the pieces it asks for, made or already made by a side before it,
        // and the pieces made over all of them may reach the sides' budgets together: so no side can spend another's, and
        // what a side proves doesn't hang on the order they're asked in. (Round 1 split one budget among the sides, which
        // left an offset's side 8 pieces and its box up to 0.70 looser than a budget of its own proves)
        int asked = bounds.Count(b => !double.IsNaN(b) && !double.IsInfinity(b));
        int share = budget.MaxPieces;
        var context = new SearchContext(3, WholeRegion.Instance, budget with { MaxPieces = budget.MaxPieces * Math.Max(1, asked) }, offset);
        var roots = new List<PatchPiece>();
        var items = new List<SearchItem>();
        if (!Roots(pieces, uShifts, vShifts, uCreases, vCreases, evaluate, u1, u2, v1, v2, offset, budget, sides: false, context, roots, items,
                   out double allowance, out double scale))
        {
            return proved;
        }
        double grow = allowance + 4 * Unit * scale;
        // The pieces' corners inside the range: where creases cross, or a crease's function kinks at a knot across it, an
        // extreme may sit at a corner though every piece and crease row about it is one-signed. Each corner is a point of the
        // surface (the patch's corner coefficient), so it is bounded by its own value; a corner whose offset normal isn't
        // known can't be, and proves nothing
        var corners = new List<double[]>();
        foreach (PatchPiece root in roots)
        {
            var points = root.Points(context);
            if (points.Count < 4)
            {
                return proved;
            }
            corners.AddRange(points.Where(c => c[3] > u1 && c[3] < u2 && c[4] > v1 && c[4] < v2));
        }
        for (int side = 0; side < 6; side++)
        {
            if (double.IsNaN(bounds[side]) || double.IsInfinity(bounds[side]))
            {
                continue;
            }
            int k = side % 3, sign = side < 3 ? -1 : 1;
            double target = sign * bounds[side];
            // Kerf (decision 3170): given a region (a face's trim), a corner or an item it proves out of the region holds no
            // point of it, so none of its extremes
            if (corners.Exists(c => sign * c[k] + grow > target && (region is null || region.Classify(c[3], c[3], c[4], c[4]) != RegionAnswer.Out)))
            {
                continue;
            }
            proved[side] = true;
            var stack = new Stack<SearchItem>(items);
            int spent = 0;
            while (stack.Count > 0)
            {
                SearchItem item = stack.Pop();
                if (item.Value(k, sign, context) + grow <= target || item.Drop(k, context)
                    || (region is not null && region.Classify(item.U0, item.U1, item.V0, item.V1) == RegionAnswer.Out))
                {
                    continue;
                }
                spent += 2;
                if (spent > share || item.Children(context) is not { } children)
                {
                    proved[side] = false;
                    break;
                }
                foreach (SearchItem child in children)
                {
                    stack.Push(child);
                }
            }
        }
        return proved;
    }

    private static ProvedBox? CurveOf(List<ProvedPiece> pieces, int dimension, double period, Func<double, double[]> evaluate,
                                      double t1, double t2, ProvedBudget? budget)
    {
        budget ??= ProvedBudget.Default;
        if (!(t2 > t1) || !double.IsFinite(t1 + t2))
        {
            return null;
        }
        double a1 = pieces.Min(p => p.U0), a2 = pieces.Max(p => p.U1);
        if (Windows(t1, t2, a1, a2, period) is not { } shifts)
        {
            return null;
        }
        var items = new List<SearchItem>();
        var points = new List<double[]>();
        double allowance = 0, scale = 0;
        var context = new SearchContext(dimension, WholeRegion.Instance, budget, 0);
        foreach (double shift in shifts)
        {
            foreach (ProvedPiece piece in pieces)
            {
                double pa = piece.U0 + shift, pb = piece.U1 + shift;
                double s0 = Math.Max(t1, pa), s1 = Math.Min(t2, pb);
                if (!(s1 > s0))
                {
                    continue;
                }
                // A curve of thousands of spans stops when asked (decision 89402)
                if ((items.Count & 63) == 63)
                {
                    Cancellation.ThrowIfRequested();
                }
                double f0 = (s0 - pa) / (pb - pa), f1 = (s1 - pa) / (pb - pa);
                BernsteinPatch patch = piece.Patch.RestrictU(f0, f1);
                BernsteinPatch companion = piece.Companion.RestrictU(f0, f1);
                if (!Weights(patch, dimension))
                {
                    return null;
                }
                var root = new PatchPiece(patch, dimension, s0, s1, 0, 0, budget.FloorUlps);
                context.Hold(root.Bytes);
                var ends = root.Points(context);
                if (!Near(ends[0], evaluate(s0)) || !Near(ends[1], evaluate(s1)))
                {
                    return null;
                }
                items.Add(root);
                points.AddRange(ends);
                int p = patch.Nu;
                var error = ErrorOf(root, companion, 1 + 11 * p + 3 * p * root.HalvingsU + 4);
                double m = Math.Max(Math.Abs(s0), Math.Abs(s1));
                allowance = Math.Max(allowance, error.Pointwise + error.SpeedU * 8 * (Math.BitIncrement(m) - m));
                scale = Math.Max(scale, error.Scale);
            }
        }
        if (items.Count == 0)
        {
            return null;
        }
        return ProvedSearch.Run(items, points, context, allowance + 4 * Unit * scale);
    }

    // The shifts, by whole periods, that lay the stored range [a1, a2] over [t1, t2]; for a non-periodic direction, none,
    // its pieces continued over the range (null where they don't cover it, which the continuation rules out)
    private static List<double>? Windows(double t1, double t2, double a1, double a2, double period)
    {
        if (!(period > 0))
        {
            return t1 >= a1 && t2 <= a2 ? [0] : null;
        }
        // A range so many periods out that the shifts would round by more than the slivers allowed for is refused: the
        // caller keeps its pole hull
        if (Math.Abs(t1) + Math.Abs(t2) > 1e6 * (period + Math.Abs(a1) + Math.Abs(a2)))
        {
            return null;
        }
        var shifts = new List<double>();
        long first = (long)Math.Floor((t1 - a1) / period) - 1, last = (long)Math.Ceiling((t2 - a1) / period) + 1;
        for (long k = first; k <= last; k++)
        {
            double shift = k * period;
            if (a2 + shift > t1 && a1 + shift < t2)
            {
                shifts.Add(shift);
            }
        }
        return shifts.Count > 0 ? shifts : null;
    }

    // Whether every weight is positive and finite (the hull proves nothing otherwise)
    private static bool Weights(BernsteinPatch patch, int dimension)
    {
        for (int at = dimension; at < patch.C.Length; at += patch.Stride)
        {
            double w = patch.C[at];
            if (!(w > 0) || !double.IsFinite(w))
            {
                return false;
            }
        }
        return true;
    }

    // Whether the patch's corner coefficients are the surface at the range's corners, as a Bézier patch's corners are its
    // corner points: a check on the pieces' reading of the knots (the same 1e-9 test as the offset size check's)
    private static bool Corners(BernsteinPatch patch, double s0, double s1, double t0, double t1, Func<double, double, Point3D> evaluate)
    {
        foreach (var (i, j, u, v) in new[] { (0, 0, s0, t0), (patch.Nu, 0, s1, t0), (0, patch.Nv, s0, t1), (patch.Nu, patch.Nv, s1, t1) })
        {
            if (!Near(PatchPiece.Projected(patch, 3, i, j), ToArray(evaluate(u, v))))
            {
                return false;
            }
        }
        return true;
    }

    private static bool Near(double[] a, double[] b)
    {
        // b's coordinates only: a may carry its parameters after them
        double sq = 0, size = 0;
        for (int c = 0; c < b.Length; c++)
        {
            sq += (a[c] - b[c]) * (a[c] - b[c]);
            size += b[c] * b[c];
        }
        return Math.Sqrt(sq) <= 1e-9 * Math.Max(1, Math.Sqrt(size));
    }
}
