// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// The state of one proved search (K-40b): the region, the budget, an offset of the surface if any, the pieces made, and an
/// account of the bytes their coefficient arrays hold.
/// </summary>
internal sealed class SearchContext(int dimension, IUvRegion region, ProvedBudget budget, double offset)
{
    public int Dimension { get; } = dimension;

    public IUvRegion Region { get; } = region;

    public ProvedBudget Budget { get; } = budget;

    /// <summary>The distance of an offset surface from its basis, whose patches these are; 0 for the surface itself.</summary>
    public double Offset { get; } = offset;

    /// <summary>
    /// Whether every point of the region's boundary lies in an item the search bounds: the whole range (whose sides it bounds
    /// itself), or a region that gives its boundary. Where it doesn't, a piece the region leaves undecided is never dropped for
    /// its derivatives: a coordinate's extreme may lie on the region's boundary inside it, where no derivative vanishes.
    /// </summary>
    public bool BoundaryCovered { get; } = region.IsWhole || region.Boundary is not null;

    /// <summary>Whether drops are allowed at all (<see cref="ProvedBudget.Drops"/>).</summary>
    public bool Drops => Budget.Drops;

    public int Pieces { get; private set; }

    /// <summary>Whether the side being searched has run out of its share of the budget.</summary>
    public bool SideExhausted { get; private set; }

    /// <summary>The bytes the pieces' coefficient arrays hold now, and the most they held at once.</summary>
    public long Bytes { get; private set; }

    public long PeakBytes { get; private set; }

    // The most pieces the side being searched may bring the count to: a fair share of what is left, so one side's search
    // can't leave the others none
    private int _sideLimit = int.MaxValue;

    /// <summary>Starts a side, with <paramref name="sidesLeft"/> sides (this one among them) to share what is left.</summary>
    public void StartSide(int sidesLeft)
    {
        SideExhausted = false;
        _sideLimit = Pieces + Math.Max(0, Budget.MaxPieces - Pieces) / Math.Max(1, sidesLeft);
    }

    /// <summary>Counts <paramref name="count"/> new pieces, or says the side's share of the budget has run out.</summary>
    public bool Spend(int count)
    {
        if (Pieces + count > Math.Min(Budget.MaxPieces, _sideLimit))
        {
            SideExhausted = true;
            return false;
        }
        Pieces += count;
        return true;
    }

    /// <summary>Accounts for arrays of <paramref name="bytes"/> made (or, negative, let go).</summary>
    public void Hold(long bytes)
    {
        Bytes += bytes;
        PeakBytes = Math.Max(PeakBytes, Bytes);
    }
}

/// <summary>
/// A thing the search bounds: a piece of a patch (or of a curve), or a piece of a patch's side that is a boundary or a crease
/// of what is bounded. Its value on a side is an upper bound of that side's coordinate over it; its points are evaluated
/// points of it, used only when the region proves it in.
/// </summary>
internal abstract class SearchItem
{
    public double U0 { get; protected init; }

    public double U1 { get; protected init; }

    public double V0 { get; protected init; }

    public double V1 { get; protected init; }

    /// <summary>An upper bound of sign·x_k over the item.</summary>
    public abstract double Value(int k, int sign, SearchContext context);

    /// <summary>Whether the item is proved to hold no point where coordinate k can be extreme in the region's interior.</summary>
    public abstract bool Drop(int k, SearchContext context);

    /// <summary>Evaluated points of the item (its corners): each <see cref="SearchContext.Dimension"/> coordinates, then its u and v.</summary>
    public abstract IReadOnlyList<double[]> Points(SearchContext context);

    /// <summary>The item's two halves, kept once made; null where it is at the floor or the budget has run out.</summary>
    public abstract SearchItem[]? Children(SearchContext context);
}

/// <summary>
/// A piece of a rational Bézier patch, or of a curve (a patch of degree 0 in v), in homogeneous Bernstein form, with the
/// numerators of its coordinates' partial derivatives and their companions of absolute values, subdivided alongside it.
/// </summary>
/// <remarks>
/// <para>
/// For S = X/W, ∂S/∂u = (X_u·W − X·W_u)/W², and W &gt; 0, so the sign of each coordinate's partial derivative is the sign of
/// its numerator, a polynomial whose Bernstein coefficients bound it. Where every coefficient of one partial has one sign,
/// beyond the rounding margin, the coordinate has no critical point in the piece, so its extreme over a region can't be in
/// the piece's interior part of the region (it is on the region's boundary or a crease, which other items bound). The test
/// is of the piece's polynomial as computed; how far that is from the geometry is the rounding allowance's (ProvedBounds).
/// </para>
/// <para>
/// The margin (decision K-40b B) is 2·γ_k·Σ|terms|, γ_k = k·u/(1 − k·u), k = T + 5 + 3·(n_u·D_u + n_v·D_v): T the most
/// product terms in a coefficient, 5 for the differences, scalings and the subtraction, D the most halvings of the patch in
/// each direction down to the floor, n the arrays' degrees, and 3 roundings counted for each de Casteljau level (the
/// review's count; at ½ the scalings are exact and one rounding is all a level makes). Σ|terms| is the companion: the same
/// products of the factors' absolute values (a difference of the piece's own coefficients, which define its polynomial,
/// rounds once relative to itself, so its own size), subdivided by the same steps, each coefficient a convex combination
/// of its parent's, so it still bounds the exact terms' sizes.
/// </para>
/// <para>
/// Once a piece (not a root) is halved, it keeps only what the search may still ask of it, for any side: its hull, its
/// corners, whether each coordinate has no critical point in it, and for an offset its normal's ranges and regularity. Its
/// coefficient arrays are let go: only the pieces not yet halved hold them.
/// </para>
/// </remarks>
internal sealed class PatchPiece : SearchItem
{
    private BernsteinPatch? _patch;
    private BernsteinPatch? _au, _av, _cu, _cv;
    private readonly double _margin, _floorU, _floorV;
    private readonly double[] _lo, _hi;
    private SearchItem[]? _children;
    private bool _childrenTried;
    private IReadOnlyList<double[]>? _points;
    private OffsetBounds? _offset;
    private bool[]? _noCritical;
    private (double Lo, double Hi)?[]? _normal;
    private bool? _regular;
    private readonly PatchPiece? _parent;

    // The piece's width over its root's along u and v: exact powers of two, as every halving is at ½
    private readonly double _scaleU = 1, _scaleV = 1;

    /// <summary>A root piece: its derivative numerators and companions worked from its coefficients. Roots are never let go.</summary>
    /// <remarks>Its floors (the narrowest its pieces are halved to) are its own range's, which every piece of it keeps: so the
    /// halvings its margin counts bound those its pieces can make, wherever they lie.</remarks>
    public PatchPiece(BernsteinPatch patch, int dimension, double u0, double u1, double v0, double v1, double floorUlps)
    {
        _patch = patch;
        Dimension = dimension;
        IsRoot = true;
        (U0, U1, V0, V1) = (u0, u1, v0, v1);
        _floorU = Floor(Math.Max(Math.Abs(u0), Math.Abs(u1)), floorUlps);
        _floorV = Floor(Math.Max(Math.Abs(v0), Math.Abs(v1)), floorUlps);
        HalvingsU = Halvings(u1 - u0, _floorU);
        HalvingsV = patch.Nv > 0 ? Halvings(v1 - v0, _floorV) : 0;
        int p = patch.Nu, q = patch.Nv;
        // k = T + 5 + 3·(n_u·D_u + n_v·D_v), the arrays of degrees up to (2p, 2q)
        _margin = 2 * Gamma(2.0 * (p + 1) * (q + 1) + 5 + 3.0 * (2 * p * HalvingsU + 2 * q * HalvingsV));
        var x = patch.Part(0, dimension);
        var w = patch.Part(dimension, 1);
        (_au, _cu) = Numerator(x, w, alongU: true);
        if (patch.Nv > 0)
        {
            (_av, _cv) = Numerator(x, w, alongU: false);
        }
        (_lo, _hi) = Hull(patch, dimension);
    }

    private PatchPiece(PatchPiece parent, BernsteinPatch patch, double u0, double u1, double v0, double v1,
                       BernsteinPatch? au, BernsteinPatch? av, BernsteinPatch? cu, BernsteinPatch? cv)
    {
        _patch = patch;
        _parent = parent;
        Dimension = parent.Dimension;
        (U0, U1, V0, V1) = (u0, u1, v0, v1);
        (_margin, _floorU, _floorV) = (parent._margin, parent._floorU, parent._floorV);
        _scaleU = parent._scaleU * (u1 - u0 < parent.U1 - parent.U0 ? 0.5 : 1);
        _scaleV = parent._scaleV * (v1 - v0 < parent.V1 - parent.V0 ? 0.5 : 1);
        (_au, _av, _cu, _cv) = (au, av, cu, cv);
        (_lo, _hi) = Hull(patch, parent.Dimension);
    }

    /// <summary>The homogeneous coefficients (stride <see cref="Dimension"/> + 1); let go once a non-root piece is halved.</summary>
    public BernsteinPatch Patch => _patch ?? throw new InvalidOperationException("A halved piece keeps no coefficients.");

    public int Dimension { get; }

    /// <summary>Whether this is one of the search's first pieces, which rows of the range's sides share and which are kept.</summary>
    public bool IsRoot { get; }

    /// <summary>The bytes its arrays hold.</summary>
    public long Bytes => 8L * ((_patch?.C.Length ?? 0) + (_au?.C.Length ?? 0) + (_av?.C.Length ?? 0) + (_cu?.C.Length ?? 0) + (_cv?.C.Length ?? 0));

    /// <summary>The numerator of the partial derivative along u (or v), and its companion of sizes.</summary>
    internal (BernsteinPatch? Numerator, BernsteinPatch? Companion) Derivative(bool alongU) => alongU ? (_au, _cu) : (_av, _cv);

    internal double Margin => _margin;

    /// <summary>The least and greatest projected coordinates of the coefficients.</summary>
    internal (double[] Lo, double[] Hi) HullBox => (_lo, _hi);

    /// <summary>The most halvings (plus one) a piece of this root can make along u, and along v (0 on a curve).</summary>
    public int HalvingsU { get; }

    public int HalvingsV { get; }

    /// <summary>The narrowest width along u (or v) this root's pieces are halved to.</summary>
    internal double FloorAlong(bool alongU) => alongU ? _floorU : _floorV;

    /// <summary>γ_k = k·u/(1 − k·u), the bound on k roundings' relative effect.</summary>
    public static double Gamma(double k)
    {
        const double u = 1.1102230246251565e-16;
        return k * u / (1 - k * u);
    }

    /// <summary>How many halvings take a width down to the floor, plus one.</summary>
    public static int Halvings(double width, double floor)
    {
        if (!(width > floor) || !(floor > 0))
        {
            return 1;
        }
        return (int)Math.Ceiling(Math.Log2(width / floor)) + 1;
    }

    /// <summary>The narrowest width a piece is halved to about a parameter of the given size.</summary>
    public static double Floor(double magnitude, double floorUlps)
    {
        double a = Math.Abs(magnitude);
        double ulp = Math.BitIncrement(a) - a;
        return floorUlps * ulp;
    }

    public override double Value(int k, int sign, SearchContext context)
    {
        double hull = sign > 0 ? _hi[k] : -_lo[k];
        if (context.Offset == 0)
        {
            return hull;
        }
        var (lo, hi) = NormalRange(k, context);
        double r = context.Offset;
        return hull + Math.Abs(r) * (sign * r > 0 ? hi : -lo);
    }

    public override bool Drop(int k, SearchContext context)
    {
        bool none = _noCritical is { } known ? known[k] : OneSigned(_au, _cu, k, _margin, row: null) || OneSigned(_av, _cv, k, _margin, row: null);
        if (!none)
        {
            return false;
        }
        // On an offset, the basis's critical points are the offset's only where the offset is proved regular (A)
        return context.Offset == 0 || IsRegular(context);
    }

    public override IReadOnlyList<double[]> Points(SearchContext context)
    {
        if (_points is { } known)
        {
            return known;
        }
        int nu = Patch.Nu, nv = Patch.Nv;
        var corners = new List<double[]>(4);
        foreach (var (i, j) in nv == 0 ? new[] { (0, 0), (nu, 0) } : [(0, 0), (nu, 0), (0, nv), (nu, nv)])
        {
            double[] p = Projected(Patch, Dimension, i, j);
            if (context.Offset != 0)
            {
                // A corner whose normal its rounding leaves uncertain by more than a thousandth of ε at this offset isn't
                // taken as a real point (a thin piece's normal, worked from differences of nearly equal coefficients)
                if (OffsetOf(context).CornerNormal(i == 0 ? 0 : 1, j == 0 ? 0 : 1, context.Offset, 1e-3 * context.Budget.Epsilon) is not { } n)
                {
                    continue;
                }
                for (int c = 0; c < 3; c++)
                {
                    p[c] += context.Offset * n[c];
                }
            }
            // Its parameters after its coordinates, so the search can say where its best points lie
            corners.Add([.. p, i == 0 ? U0 : U1, j == 0 ? V0 : V1]);
        }
        _points = corners;
        return corners;
    }

    public override SearchItem[]? Children(SearchContext context)
    {
        if (_childrenTried)
        {
            return _children;
        }
        bool canU = U1 - U0 > _floorU;
        bool canV = Patch.Nv > 0 && V1 - V0 > _floorV;
        if (!canU && !canV)
        {
            _childrenTried = true;
            return null;
        }
        // Across the direction the net bends most: halving divides a direction's second differences by four, which is what
        // brings the hull to the surface; a straight direction gains nothing (a ridge along v is halved across u). Where
        // neither bends, the longer
        double bendU = Bend(alongU: true), bendV = canV ? Bend(alongU: false) : 0;
        bool acrossU = canU && (!canV || (bendU != bendV ? bendU > bendV : NetLength(alongU: true) >= NetLength(alongU: false)));
        if (!context.Spend(2))
        {
            return null;
        }
        _childrenTried = true;
        _children = [.. Halve(acrossU, context)];
        if (!IsRoot)
        {
            Release(context);
        }
        return _children;
    }

    /// <summary>The piece halved at the middle of u (or of v), with its numerators and companions alongside.</summary>
    internal PatchPiece[] Halve(bool acrossU, SearchContext context)
    {
        (BernsteinPatch, BernsteinPatch) Split(BernsteinPatch p) => acrossU ? p.SplitU(0.5) : p.SplitV(0.5);
        (BernsteinPatch?, BernsteinPatch?) SplitOrNull(BernsteinPatch? p) => p is null ? (null, null) : Split(p);
        var (h1, h2) = Split(Patch);
        var (au1, au2) = SplitOrNull(_au);
        var (av1, av2) = SplitOrNull(_av);
        var (cu1, cu2) = SplitOrNull(_cu);
        var (cv1, cv2) = SplitOrNull(_cv);
        PatchPiece[] halves;
        if (acrossU)
        {
            double um = 0.5 * (U0 + U1);
            halves = [new PatchPiece(this, h1, U0, um, V0, V1, au1, av1, cu1, cv1),
                      new PatchPiece(this, h2, um, U1, V0, V1, au2, av2, cu2, cv2)];
        }
        else
        {
            double vm = 0.5 * (V0 + V1);
            halves = [new PatchPiece(this, h1, U0, U1, V0, vm, au1, av1, cu1, cv1),
                      new PatchPiece(this, h2, U0, U1, vm, V1, au2, av2, cu2, cv2)];
        }
        context.Hold(halves[0].Bytes + halves[1].Bytes);
        return halves;
    }

    // Keeps what any side may still ask, then lets the arrays go
    internal void Release(SearchContext context)
    {
        if (IsRoot || _patch is null)
        {
            return;
        }
        _noCritical = new bool[Dimension];
        for (int k = 0; k < Dimension; k++)
        {
            _noCritical[k] = OneSigned(_au, _cu, k, _margin, row: null) || OneSigned(_av, _cv, k, _margin, row: null);
        }
        Points(context);
        if (context.Offset != 0)
        {
            for (int k = 0; k < Dimension; k++)
            {
                NormalRange(k, context);
            }
            IsRegular(context);
        }
        context.Hold(-Bytes - (_offset?.Bytes ?? 0));
        (_patch, _au, _av, _cu, _cv, _offset) = (null, null, null, null, null, null);
    }

    internal OffsetBounds OffsetOf(SearchContext context)
    {
        if (_offset is null)
        {
            // The root's numerators as subdivided with this piece, scaled to its own parameters (exactly: powers of two)
            BernsteinPatch Scaled(BernsteinPatch? p, double by) => p is null ? new BernsteinPatch(0, 0, Dimension, new double[Dimension])
                : by == 1 ? p : new BernsteinPatch(p.Nu, p.Nv, p.Stride, [.. p.C.Select(c => c * by)]);
            _offset = new OffsetBounds(Patch, Scaled(_au, _scaleU), Scaled(_av, _scaleV), Scaled(_cu, _scaleU), Scaled(_cv, _scaleV), _margin);
            context.Hold(_offset.Bytes);
        }
        return _offset;
    }

    // The range of the normal's coordinate k over the piece: its own, within its parent's (a piece lies in its parent, and a
    // thin piece's own bounds are worked from differences of nearly equal coefficients, so they lose what the parent had)
    internal (double Lo, double Hi) NormalRange(int k, SearchContext context)
    {
        _normal ??= new (double, double)?[Dimension];
        if (_normal[k] is not { } range)
        {
            range = OffsetOf(context).NormalRange(k, all: true, false, false);
            if (_parent is not null)
            {
                var (lo, hi) = _parent.NormalRange(k, context);
                range = (Math.Max(range.Lo, lo), Math.Min(range.Hi, hi));
            }
            _normal[k] = range;
        }
        return range;
    }

    // Whether the offset is proved regular over the piece: over its parent (which holds it), or by its own bound
    private bool IsRegular(SearchContext context)
    {
        _regular ??= (_parent is not null && _parent.IsRegular(context))
                     || Math.Abs(context.Offset) * OffsetOf(context).KappaBound * (1 + 4 * Gamma(1)) < 1;
        return _regular.Value;
    }

    /// <summary>
    /// Whether coefficient k of every coefficient of the array (or of one of its boundary rows) has one sign, each beyond
    /// <paramref name="margin"/> times its companion.
    /// </summary>
    /// <param name="a">The numerator's coefficients.</param>
    /// <param name="c">Their companion of sizes.</param>
    /// <param name="k">The coordinate.</param>
    /// <param name="margin">The rounding margin, 2·γ_k.</param>
    /// <param name="row">null for the whole array; else (alongU, at the far side) for the boundary row along u at v = 0 or 1,
    /// or along v at u = 0 or 1.</param>
    internal static bool OneSigned(BernsteinPatch? a, BernsteinPatch? c, int k, double margin, (bool AlongU, bool Far)? row)
    {
        if (a is null || c is null)
        {
            return false;
        }
        bool positive = true, negative = true;
        int iFrom = 0, iTo = a.Nu, jFrom = 0, jTo = a.Nv;
        if (row is { } r)
        {
            if (r.AlongU)
            {
                jFrom = jTo = r.Far ? a.Nv : 0;
            }
            else
            {
                iFrom = iTo = r.Far ? a.Nu : 0;
            }
        }
        for (int i = iFrom; i <= iTo; i++)
        {
            for (int j = jFrom; j <= jTo; j++)
            {
                int at = a.At(i, j) + k;
                double value = a.C[at], bound = margin * c.C[at];
                positive &= value > bound;
                negative &= value < -bound;
                if (!positive && !negative)
                {
                    return false;
                }
            }
        }
        return positive || negative;
    }

    /// <summary>Coefficient (i, j) of a homogeneous patch, divided by its weight.</summary>
    internal static double[] Projected(BernsteinPatch patch, int dimension, int i, int j)
    {
        int at = patch.At(i, j);
        double w = patch.C[at + dimension];
        var p = new double[dimension];
        for (int c = 0; c < dimension; c++)
        {
            p[c] = patch.C[at + c] / w;
        }
        return p;
    }

    private static (double[], double[]) Hull(BernsteinPatch patch, int dimension)
    {
        var lo = new double[dimension];
        var hi = new double[dimension];
        Array.Fill(lo, double.PositiveInfinity);
        Array.Fill(hi, double.NegativeInfinity);
        int stride = patch.Stride;
        for (int at = 0; at < patch.C.Length; at += stride)
        {
            double w = patch.C[at + dimension];
            for (int c = 0; c < dimension; c++)
            {
                double x = patch.C[at + c] / w;
                lo[c] = Math.Min(lo[c], x);
                hi[c] = Math.Max(hi[c], x);
            }
        }
        return (lo, hi);
    }

    // The largest second difference of the projected net along one direction
    private double Bend(bool alongU)
    {
        int nu = Patch.Nu, nv = Patch.Nv;
        double most = 0;
        for (int i = 0; i <= nu; i++)
        {
            for (int j = 0; j <= nv; j++)
            {
                if (alongU ? i + 2 > nu : j + 2 > nv)
                {
                    continue;
                }
                double[] a = Projected(Patch, Dimension, i, j);
                double[] b = alongU ? Projected(Patch, Dimension, i + 1, j) : Projected(Patch, Dimension, i, j + 1);
                double[] c = alongU ? Projected(Patch, Dimension, i + 2, j) : Projected(Patch, Dimension, i, j + 2);
                double sq = 0;
                for (int k = 0; k < Dimension; k++)
                {
                    double e = a[k] - 2 * b[k] + c[k];
                    sq += e * e;
                }
                most = Math.Max(most, sq);
            }
        }
        return Math.Sqrt(most);
    }

    // The control net's projected length along one direction, summed over its rows that way
    private double NetLength(bool alongU)
    {
        int nu = Patch.Nu, nv = Patch.Nv;
        double sum = 0;
        for (int i = 0; i <= nu; i++)
        {
            for (int j = 0; j <= nv; j++)
            {
                if (alongU ? i == nu : j == nv)
                {
                    continue;
                }
                double[] a = Projected(Patch, Dimension, i, j);
                double[] b = alongU ? Projected(Patch, Dimension, i + 1, j) : Projected(Patch, Dimension, i, j + 1);
                double sq = 0;
                for (int c = 0; c < Dimension; c++)
                {
                    sq += (a[c] - b[c]) * (a[c] - b[c]);
                }
                sum += Math.Sqrt(sq);
            }
        }
        return sum;
    }

    /// <summary>
    /// The numerator X_u·W − X·W_u (or along v) and its companion of sizes |X_u|·|W| + |X|·|W_u|.
    /// </summary>
    /// <remarks>
    /// X and W are the piece's coefficients, which define its polynomial (their own distance from the geometry is the
    /// allowance's), so a difference of two of them rounds once, relative to itself (the 5 in the margin's count): its size
    /// in the companion is its own. Differences of numbers that carry errors (the curvature bound's second derivatives) take
    /// the sum of their terms' sizes instead.
    /// </remarks>
    internal static (BernsteinPatch, BernsteinPatch) Numerator(BernsteinPatch x, BernsteinPatch w, bool alongU)
    {
        if (!alongU)
        {
            var (a, c) = Numerator(x.Transposed(), w.Transposed(), alongU: true);
            return (a.Transposed(), c.Transposed());
        }
        BernsteinPatch xu = x.DerivativeU(), wu = w.DerivativeU();
        BernsteinPatch numerator = Subtract(xu.Times(w), x.Times(wu));
        BernsteinPatch companion = Add(Abs(xu).Times(Abs(w)), Abs(x).Times(Abs(wu)));
        return (numerator, companion);
    }

    internal static BernsteinPatch Abs(BernsteinPatch p)
    {
        var c = new double[p.C.Length];
        for (int i = 0; i < c.Length; i++)
        {
            c[i] = Math.Abs(p.C[i]);
        }
        return new BernsteinPatch(p.Nu, p.Nv, p.Stride, c);
    }

    // The sizes of the u derivative's terms: Nu·(|c_{i+1}| + |c_i|)
    internal static BernsteinPatch SizeOfDerivativeU(BernsteinPatch p)
    {
        int row = (p.Nv + 1) * p.Stride;
        if (p.Nu == 0)
        {
            return new BernsteinPatch(0, p.Nv, p.Stride, new double[row]);
        }
        var d = new double[p.Nu * row];
        for (int i = 0; i < p.Nu; i++)
        {
            for (int k = 0; k < row; k++)
            {
                d[i * row + k] = p.Nu * (Math.Abs(p.C[(i + 1) * row + k]) + Math.Abs(p.C[i * row + k]));
            }
        }
        return new BernsteinPatch(p.Nu - 1, p.Nv, p.Stride, d);
    }

    internal static BernsteinPatch SizeOfDerivativeV(BernsteinPatch p) => SizeOfDerivativeU(p.Transposed()).Transposed();

    internal static BernsteinPatch Subtract(BernsteinPatch a, BernsteinPatch b)
    {
        var c = new double[a.C.Length];
        for (int i = 0; i < c.Length; i++)
        {
            c[i] = a.C[i] - b.C[i];
        }
        return new BernsteinPatch(a.Nu, a.Nv, a.Stride, c);
    }

    internal static BernsteinPatch Add(BernsteinPatch a, BernsteinPatch b, double scaleB = 1)
    {
        var c = new double[a.C.Length];
        for (int i = 0; i < c.Length; i++)
        {
            c[i] = a.C[i] + scaleB * b.C[i];
        }
        return new BernsteinPatch(a.Nu, a.Nv, a.Stride, c);
    }
}

/// <summary>
/// A side of a patch piece that is a boundary or a crease of what is bounded: the boundary row of the piece's coefficients,
/// a curve, halved along itself only. Its derivative's sign comes from the same row of the piece's numerator, worked when
/// it is made, so its piece's arrays can be let go once it is halved.
/// </summary>
internal sealed class RowItem : SearchItem
{
    private PatchPiece? _piece;
    private readonly bool _alongU, _far;
    private readonly double[] _lo, _hi;
    private readonly bool[] _noCritical;
    private SearchItem[]? _children;
    private bool _childrenTried;
    private IReadOnlyList<double[]>? _points;
    private (double Lo, double Hi)?[]? _normal;

    /// <param name="piece">The patch piece whose side this is.</param>
    /// <param name="alongU">The side runs along u (at v = V0, or V1 when <paramref name="far"/>); else along v.</param>
    /// <param name="far">The side at the piece's far v (or far u).</param>
    public RowItem(PatchPiece piece, bool alongU, bool far)
    {
        _piece = piece;
        _alongU = alongU;
        _far = far;
        if (alongU)
        {
            (U0, U1) = (piece.U0, piece.U1);
            V0 = V1 = far ? piece.V1 : piece.V0;
        }
        else
        {
            (V0, V1) = (piece.V0, piece.V1);
            U0 = U1 = far ? piece.U1 : piece.U0;
        }
        int d = piece.Dimension;
        _lo = new double[d];
        _hi = new double[d];
        Array.Fill(_lo, double.PositiveInfinity);
        Array.Fill(_hi, double.NegativeInfinity);
        foreach (var (i, j) in Row(piece.Patch))
        {
            double[] p = PatchPiece.Projected(piece.Patch, d, i, j);
            for (int c = 0; c < d; c++)
            {
                _lo[c] = Math.Min(_lo[c], p[c]);
                _hi[c] = Math.Max(_hi[c], p[c]);
            }
        }
        var (a, comp) = piece.Derivative(alongU);
        _noCritical = new bool[d];
        for (int k = 0; k < d; k++)
        {
            _noCritical[k] = PatchPiece.OneSigned(a, comp, k, piece.Margin, (alongU, far));
        }
    }

    public override double Value(int k, int sign, SearchContext context)
    {
        double hull = sign > 0 ? _hi[k] : -_lo[k];
        if (context.Offset == 0)
        {
            return hull;
        }
        var (lo, hi) = NormalRange(k, context);
        double r = context.Offset;
        return hull + Math.Abs(r) * (sign * r > 0 ? hi : -lo);
    }

    // An offset's side has no drop: along it, the offset's derivative isn't its basis's
    public override bool Drop(int k, SearchContext context) => context.Offset == 0 && _noCritical[k];

    public override IReadOnlyList<double[]> Points(SearchContext context)
    {
        if (_points is { } known)
        {
            return known;
        }
        var all = _piece!.Points(context);
        var ends = new List<double[]>(2);
        if (all.Count == 4 && _piece.Patch.Nv > 0)
        {
            // corners in the order (0,0), (1,0), (0,1), (1,1) of (u, v)
            int[] pick = _alongU ? (_far ? [2, 3] : [0, 1]) : (_far ? [1, 3] : [0, 2]);
            ends.AddRange(pick.Select(i => all[i]));
        }
        _points = ends;
        return ends;
    }

    public override SearchItem[]? Children(SearchContext context)
    {
        if (_childrenTried)
        {
            return _children;
        }
        double a = _alongU ? U0 : V0, b = _alongU ? U1 : V1;
        if (!(b - a > _piece!.FloorAlong(_alongU)))
        {
            _childrenTried = true;
            return null;
        }
        if (!context.Spend(2))
        {
            return null;
        }
        _childrenTried = true;
        var halves = _piece!.Halve(acrossU: _alongU, context);
        _children = [new RowItem(halves[0], _alongU, _far), new RowItem(halves[1], _alongU, _far)];
        // What this side may still be asked, then its piece let go (unless it is a root, shared with the patch's search)
        Points(context);
        if (context.Offset != 0)
        {
            for (int k = 0; k < _lo.Length; k++)
            {
                NormalRange(k, context);
            }
        }
        if (!_piece.IsRoot)
        {
            _piece.Release(context);
            _piece = null;
        }
        return _children;
    }

    private (double Lo, double Hi) NormalRange(int k, SearchContext context)
    {
        _normal ??= new (double, double)?[_lo.Length];
        if (_normal[k] is not { } range)
        {
            // Its row's own, within its piece's (and so its piece's ancestors')
            range = _piece!.OffsetOf(context).NormalRange(k, all: false, _alongU, _far);
            var (lo, hi) = _piece.NormalRange(k, context);
            range = (Math.Max(range.Lo, lo), Math.Min(range.Hi, hi));
            _normal[k] = range;
        }
        return range;
    }

    private IEnumerable<(int, int)> Row(BernsteinPatch p)
    {
        if (_alongU)
        {
            int j = _far ? p.Nv : 0;
            for (int i = 0; i <= p.Nu; i++)
            {
                yield return (i, j);
            }
        }
        else
        {
            int i = _far ? p.Nu : 0;
            for (int j = 0; j <= p.Nv; j++)
            {
                yield return (i, j);
            }
        }
    }
}

/// <summary>
/// Bounds an offset surface needs of a piece of its basis, worked from the piece's own coefficients (so in its own
/// parameters): the range of its normal's coordinates, and a bound on its curvature for whether the offset is regular over
/// it (K-40b A). Every rounding is bounded from a companion of sizes, as the sign test's is, never guessed.
/// </summary>
/// <remarks>
/// <para>
/// With A_u = X_u·W − X·W_u and A_v alike, S_u = A_u/W², so S_u × S_v = C/W⁴ with C = A_u × A_v, a polynomial whose
/// coefficients c_i hold its values in their positive hull. Each c_i is computed to within e_i = 2·γ_K·(the sum of its
/// companion's components), the companion worked by the same products from the factors' companions; K bounds the terms
/// summed into any coefficient and the depth of the operations (2·(4p + 1)·(4q + 1) + 40). With an axis a (the mean of the
/// c_i's directions), each c_i lies within θ_i = atan2(|a × c_i|, a·c_i) + asin(e_i/|c_i|) of a (atan2, not acos, which
/// loses 2e-8 rad near 0: the review of 9552b7e62), plus 16 units in the last place for the angle's own rounding; under
/// 90°, every normal lies within θ = max θ_i of a, so N_k lies between cos(φ_k + θ) and cos(max(0, φ_k − θ)), φ_k the
/// angle of a from axis k. And N_k = C_k/|C|, with |C| between min a·c_i and max |c_i| less and more their errors: exact
/// where the component is constant or zero, where the cone isn't.
/// </para>
/// <para>
/// The normal curvature in a direction t = (a, b) is II(t, t)/I(t, t), with |II| ≤ B·(a² + b²), B = |S_uu| + |S_uv| +
/// |S_vv|, and I ≥ λ_min·(a² + b²), λ_min ≥ |S_u × S_v|²/(|S_u|² + |S_v|²); so κ ≤ B·(|S_u|² + |S_v|²)/|S_u × S_v|²,
/// whatever the parametrisation's scales. S_uu = M_uu/W³ with M_uu = (A_u)_u·W − 2·A_u·W_u, S_uv = M_uv/W³ with
/// M_uv = (A_u)_v·W − 2·A_u·W_v, and S_vv alike; each M's size is at most its largest coefficient's length plus that
/// coefficient's error, W at least its least coefficient (the piece's own, exact), |C| at least the least a·c_i less its
/// error. κ̄ is grown by 16 units in the last place for its own few operations; the offset is regular where |r|·κ̄ &lt; 1.
/// </para>
/// </remarks>
internal sealed class OffsetBounds
{
    private const double Unit = 1.1102230246251565e-16;
    private readonly double[]? _c, _e;
    private readonly int _cu, _cv;
    private readonly double _gamma;
    private double[]? _axis;
    private double _theta = double.NaN;
    private double _kappaBound = double.NaN;
    private readonly BernsteinPatch? _au, _av, _cau, _cav, _w;

    /// <param name="patch">The piece's coefficients (its weights are used).</param>
    /// <param name="au">The numerator of S_u over the piece, in its own parameter: its root's, subdivided with it and scaled
    /// by the piece's width (an exact power of two), so a thin piece keeps its root's accuracy where differences of its own
    /// nearly equal coefficients would lose it.</param>
    /// <param name="av">The numerator of S_v alike.</param>
    /// <param name="cau">The companion of <paramref name="au"/>'s sizes.</param>
    /// <param name="cav">The companion of <paramref name="av"/>'s sizes.</param>
    /// <param name="margin">The numerators' own rounding, as a factor of their companions (the sign test's margin).</param>
    public OffsetBounds(BernsteinPatch patch, BernsteinPatch au, BernsteinPatch av, BernsteinPatch cau, BernsteinPatch cav, double margin)
    {
        if (patch.Nu == 0 || patch.Nv == 0 || patch.Stride != 4)
        {
            return;
        }
        int p = patch.Nu, q = patch.Nv;
        // Every error here is within this factor of its companion: the numerators' own, then the products' (K terms deep)
        _gamma = margin + 2 * PatchPiece.Gamma(2.0 * (4 * p + 1) * (4 * q + 1) + 40);
        var w = patch.Part(3, 1);
        _w = w;
        (_au, _cau, _av, _cav) = (au, cau, av, cav);
        // To degree (2p, 2q) each (convex combinations, so the companions alike), then C = A_u × A_v of degree (4p, 4q),
        // its companion from the factors' companions
        var e = _au.ElevatedU(1);
        var f = _av.ElevatedV(1);
        var ce = _cau.ElevatedU(1);
        var cf = _cav.ElevatedV(1);
        BernsteinPatch Cross(BernsteinPatch g, BernsteinPatch h, int i, int j) => PatchPiece.Subtract(g.Part(i, 1).Times(h.Part(j, 1)), g.Part(j, 1).Times(h.Part(i, 1)));
        BernsteinPatch Size(int i, int j) => PatchPiece.Add(ce.Part(i, 1).Times(cf.Part(j, 1)), ce.Part(j, 1).Times(cf.Part(i, 1)));
        var cx = Cross(e, f, 1, 2);
        var cy = Cross(e, f, 2, 0);
        var cz = Cross(e, f, 0, 1);
        var sx = Size(1, 2);
        var sy = Size(2, 0);
        var sz = Size(0, 1);
        _cu = cx.Nu;
        _cv = cx.Nv;
        _c = new double[cx.C.Length * 3];
        _e = new double[cx.C.Length];
        for (int i = 0; i < cx.C.Length; i++)
        {
            (_c[3 * i], _c[3 * i + 1], _c[3 * i + 2]) = (cx.C[i], cy.C[i], cz.C[i]);
            // A product's error: each factor's error times the other's size, the products' own rounding alike
            _e[i] = 2 * _gamma * (sx.C[i] + sy.C[i] + sz.C[i]);
        }
    }

    /// <summary>The bytes its arrays hold.</summary>
    public long Bytes => 8L * ((_c?.Length ?? 0) + (_e?.Length ?? 0) + (_au?.C.Length ?? 0) + (_av?.C.Length ?? 0)
                               + (_cau?.C.Length ?? 0) + (_cav?.C.Length ?? 0));

    /// <summary>The curvature bound κ̄ over the piece, or infinity where it isn't proved finite.</summary>
    internal double KappaBound
    {
        get
        {
            if (double.IsNaN(_kappaBound))
            {
                _kappaBound = Kappa();
            }
            return _kappaBound;
        }
    }

    /// <summary>
    /// The unit normal at a corner (0 or 1 in each of u and v), or null where it is undefined there, or where its rounding
    /// (the corner coefficient's error as an angle, times |<paramref name="r"/>|) could move the offset point by more than
    /// <paramref name="limit"/>.
    /// </summary>
    public double[]? CornerNormal(int u, int v, double r, double limit)
    {
        if (_c is null || _e is null)
        {
            return null;
        }
        int i = u == 0 ? 0 : _cu, j = v == 0 ? 0 : _cv;
        int at = i * (_cv + 1) + j;
        double x = _c[3 * at], y = _c[3 * at + 1], z = _c[3 * at + 2];
        double n = Math.Sqrt(x * x + y * y + z * z);
        if (!(n > 0) || !(Math.Abs(r) * 2 * (_e[at] / n + 4 * Unit) <= limit))
        {
            return null;
        }
        return [x / n, y / n, z / n];
    }

    /// <summary>
    /// The range of the normal's coordinate k over the piece (or one boundary row of it), from the cone of its coefficients'
    /// directions and from their component k, or [−1, 1] where neither proves more.
    /// </summary>
    public (double Lo, double Hi) NormalRange(int k, bool all, bool alongU, bool far)
    {
        if (_c is null || _e is null)
        {
            return (-1, 1);
        }
        double[] axis;
        double theta;
        if (all)
        {
            if (double.IsNaN(_theta))
            {
                (_axis, _theta) = Cone(Coefficients(all: true, false, false));
            }
            axis = _axis!;
            theta = _theta;
        }
        else
        {
            (axis, theta) = Cone(Coefficients(all: false, alongU, far));
        }
        if (!(theta < Math.PI / 2))
        {
            return (-1, 1);
        }
        // φ_k by atan2 too, then cos's own rounding
        double off = Math.Sqrt(Math.Max(0, axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2] - axis[k] * axis[k]));
        double phi = Math.Atan2(off, axis[k]);
        double lo = Math.Cos(Math.Min(Math.PI, phi + theta + 16 * Unit)) - 4 * Unit;
        double hi = Math.Cos(Math.Max(0, phi - theta - 16 * Unit)) + 4 * Unit;
        // And N_k = C_k/|C|: |C| ≥ (a·c_i − e_i)/|a| at least, |C| ≤ |c_i| + e_i at most, each with its own rounding
        double least = double.PositiveInfinity, largest = 0, cmin = double.PositiveInfinity, cmax = double.NegativeInfinity;
        double axisLength = Math.Sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]) * (1 + 4 * Unit);
        foreach (var (x, y, z, err) in Coefficients(all, alongU, far))
        {
            double dot = x * axis[0] + y * axis[1] + z * axis[2];
            double l1 = Math.Abs(x) + Math.Abs(y) + Math.Abs(z);
            least = Math.Min(least, (dot - err * (1 + 4 * Unit) - 5 * Unit * l1) / axisLength);
            largest = Math.Max(largest, (Math.Sqrt(x * x + y * y + z * z) + err) * (1 + 4 * Unit));
            double c = k == 0 ? x : k == 1 ? y : z;
            cmin = Math.Min(cmin, c - err);
            cmax = Math.Max(cmax, c + err);
        }
        if (least > 0)
        {
            hi = Math.Min(hi, (cmax >= 0 ? cmax / least : cmax / largest) * (1 + 2 * Unit) + 4 * Unit);
            lo = Math.Max(lo, (cmin <= 0 ? cmin / least : cmin / largest) * (1 + 2 * Unit) - 4 * Unit);
        }
        return (Math.Max(-1, lo), Math.Min(1, hi));
    }

    private IEnumerable<(double X, double Y, double Z, double Err)> Coefficients(bool all, bool alongU, bool far)
    {
        for (int i = 0; i <= _cu; i++)
        {
            for (int j = 0; j <= _cv; j++)
            {
                if (!all && (alongU ? j != (far ? _cv : 0) : i != (far ? _cu : 0)))
                {
                    continue;
                }
                int at = i * (_cv + 1) + j;
                yield return (_c![3 * at], _c[3 * at + 1], _c[3 * at + 2], _e![at]);
            }
        }
    }

    // The mean direction of the vectors and the widest angle of any from it, each vector's error as an angle added; π where
    // a vector's error reaches its length (its direction is then unknown)
    private static (double[] Axis, double Theta) Cone(IEnumerable<(double X, double Y, double Z, double Err)> vectors)
    {
        double sx = 0, sy = 0, sz = 0;
        var list = vectors.ToList();
        foreach (var (x, y, z, err) in list)
        {
            double n = Math.Sqrt(x * x + y * y + z * z);
            if (!(n > err * (1 + 4 * Unit)))
            {
                return ([0, 0, 1], Math.PI);
            }
            sx += x / n;
            sy += y / n;
            sz += z / n;
        }
        double m = Math.Sqrt(sx * sx + sy * sy + sz * sz);
        if (!(m > 0))
        {
            return ([0, 0, 1], Math.PI);
        }
        double[] axis = [sx / m, sy / m, sz / m];
        double theta = 0;
        foreach (var (x, y, z, err) in list)
        {
            double cx = axis[1] * z - axis[2] * y, cy = axis[2] * x - axis[0] * z, cz = axis[0] * y - axis[1] * x;
            double angle = Math.Atan2(Math.Sqrt(cx * cx + cy * cy + cz * cz), x * axis[0] + y * axis[1] + z * axis[2]);
            double n = Math.Sqrt(x * x + y * y + z * z);
            theta = Math.Max(theta, angle + Math.Asin(Math.Min(1, err * (1 + 4 * Unit) / n)));
        }
        return (axis, theta + 16 * Unit);
    }

    private double Kappa()
    {
        if (_c is null || _au is null || _av is null || _cau is null || _cav is null || _w is null)
        {
            return double.PositiveInfinity;
        }
        // W is the piece's rounded subdivision of its root's weights, where A_u and A_v are the root's numerators: positive
        // weights halved at ½ are convex combinations of positive numbers, so each is within γ of itself, γ for the halvings'
        // levels (fewer than the margin counts, so within _gamma); W_min and W_max are moved by that, and W's differences
        // take their terms' sizes, their errors within _gamma of those
        BernsteinPatch w = _w;
        double wMin = w.Min(0), wMax = 0;
        foreach (double x in w.C)
        {
            wMax = Math.Max(wMax, x);
        }
        wMin *= 1 - _gamma;
        wMax *= 1 + _gamma;
        if (!(wMin > 0))
        {
            return double.PositiveInfinity;
        }
        var wu = w.DerivativeU();
        var wv = w.DerivativeV();
        var absW = PatchPiece.Abs(w);
        var su = PatchPiece.SizeOfDerivativeU(w);
        var sv = PatchPiece.SizeOfDerivativeV(w);
        BernsteinPatch Scaled(BernsteinPatch p, double s) => new(p.Nu, p.Nv, p.Stride, [.. p.C.Select(c => c * s)]);
        // M = (A)_d·W − 2·A·W_e, its companion from A's companion: the derivative's terms' sizes times |W|, plus 2·companion·|W_e|
        var muu = PatchPiece.Subtract(_au.DerivativeU().Times(w), Scaled(_au.Times(wu), 2));
        var cuu = PatchPiece.Add(PatchPiece.SizeOfDerivativeU(_cau).Times(absW), _cau.Times(su), 2);
        var muv = PatchPiece.Subtract(_au.DerivativeV().Times(w), Scaled(_au.Times(wv), 2));
        var cuv = PatchPiece.Add(PatchPiece.SizeOfDerivativeV(_cau).Times(absW), _cau.Times(sv), 2);
        var mvv = PatchPiece.Subtract(_av.DerivativeV().Times(w), Scaled(_av.Times(wv), 2));
        var cvv = PatchPiece.Add(PatchPiece.SizeOfDerivativeV(_cav).Times(absW), _cav.Times(sv), 2);
        double w3 = wMin * wMin * wMin, w4 = w3 * wMin;
        double b = (Size(muu, cuu) + Size(muv, cuv) + Size(mvv, cvv)) / w3;
        double au = Size(_au, _cau), av = Size(_av, _cav);
        double tangents = (au * au + av * av) / w4;
        // |C| ≥ min a·c_i along the cone's axis, less each one's error, where that is positive
        var (axis, _) = Cone(Coefficients(all: true, false, false));
        double axisLength = Math.Sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]) * (1 + 4 * Unit);
        double least = double.PositiveInfinity;
        foreach (var (x, y, z, err) in Coefficients(all: true, false, false))
        {
            double l1 = Math.Abs(x) + Math.Abs(y) + Math.Abs(z);
            least = Math.Min(least, (x * axis[0] + y * axis[1] + z * axis[2] - err * (1 + 4 * Unit) - 5 * Unit * l1) / axisLength);
        }
        if (!(least > 0))
        {
            return double.PositiveInfinity;
        }
        double wMax4 = wMax * wMax * wMax * wMax;
        double cross = least / wMax4;
        return b * tangents / (cross * cross) * (1 + 16 * Unit);
    }

    // The largest length of a vector patch's coefficients, each grown by its error (2·γ times its companion's components)
    private double Size(BernsteinPatch m, BernsteinPatch companion)
    {
        double most = 0;
        for (int at = 0; at < m.C.Length; at += m.Stride)
        {
            double sq = 0, err = 0;
            for (int k = 0; k < m.Stride; k++)
            {
                sq += m.C[at + k] * m.C[at + k];
                err += companion.C[at + k];
            }
            most = Math.Max(most, (Math.Sqrt(sq) + 2 * _gamma * err) * (1 + 4 * Unit));
            // (2·_gamma covers both the factors' errors and the products' own rounding, as for C)
        }
        return most;
    }
}

/// <summary>
/// The best-first search for each side (K-40b): items in a queue by their upper bound; the best is dropped where the region
/// proves it out or no point of it can be extreme, gives its corners as real points where the region proves it in, and is
/// halved otherwise, until the best upper bound is within ε of the best real point.
/// </summary>
internal static class ProvedSearch
{
    /// <summary>
    /// Bounds the items over the region: <paramref name="points"/> are evaluated points already proved in it (the corners of
    /// what is bounded, the ends of its boundary and creases), and every point where a coordinate can be extreme over the
    /// region is inside an item or among them.
    /// </summary>
    public static ProvedBox Run(IReadOnlyList<SearchItem> items, IReadOnlyList<double[]> points, SearchContext context, double allowance)
    {
        int d = context.Dimension, sides = 2 * d;
        var outer = new double[sides];
        var inner = new double[sides];
        var tight = new bool[sides];
        var queues = new PriorityQueue<SearchItem, double>[sides];
        var best = new double[sides];
        var at = new double[sides][];
        var extra = new double[sides];
        var stopped = new bool[sides];
        for (int side = 0; side < sides; side++)
        {
            int k = side % d, sign = side < d ? -1 : 1;
            best[side] = double.NegativeInfinity;
            at[side] = [double.NaN, double.NaN];
            extra[side] = double.NegativeInfinity;
            foreach (double[] p in points)
            {
                Better(p, k, sign, d, ref best[side], ref at[side]);
            }
            queues[side] = new PriorityQueue<SearchItem, double>();
            foreach (SearchItem item in items)
            {
                queues[side].Enqueue(item, -item.Value(k, sign, context));
            }
        }
        // First each side with a fair share of the budget, then each side its share left unfinished with all that remains,
        // so a cheap side's share isn't lost to the side that needs it
        for (int side = 0; side < sides; side++)
        {
            context.StartSide(sides - side);
            stopped[side] = Side(side, queues[side], ref best[side], ref at[side], ref extra[side], context);
        }
        for (int side = 0; side < sides; side++)
        {
            if (stopped[side])
            {
                context.StartSide(1);
                stopped[side] = Side(side, queues[side], ref best[side], ref at[side], ref extra[side], context);
            }
        }
        double eps = context.Budget.Epsilon;
        bool exhausted = false;
        for (int side = 0; side < sides; side++)
        {
            int sign = side < d ? -1 : 1;
            double rest = queues[side].TryPeek(out _, out double p0) ? -p0 : double.NegativeInfinity;
            double bound = Math.Max(Math.Max(rest, extra[side]), best[side]);
            tight[side] = bound - best[side] <= eps;
            outer[side] = sign * (bound + allowance);
            inner[side] = sign * best[side];
            // Ended out of budget: a side stopped for it, and not tight
            exhausted |= stopped[side] && !tight[side];
        }
        return new ProvedBox(d, outer, inner, tight, context.Pieces, exhausted, allowance, context.PeakBytes) { InnerAt = at };
    }

    // Takes the point as the side's best where it is better, with its parameters where it carries them
    private static void Better(double[] p, int k, int sign, int d, ref double best, ref double[] at)
    {
        if (sign * p[k] > best)
        {
            best = sign * p[k];
            at = p.Length >= d + 2 ? [p[d], p[d + 1]] : [double.NaN, double.NaN];
        }
    }

    // Searches one side until its best bound is within ε of its best point, the queue is empty, or its share of the budget
    // runs out (true then, the item that couldn't be halved put back)
    private static bool Side(int side, PriorityQueue<SearchItem, double> queue, ref double best, ref double[] at, ref double extra,
                             SearchContext context)
    {
        int d = context.Dimension;
        int k = side % d, sign = side < d ? -1 : 1;
        double eps = context.Budget.Epsilon;
        int turns = 0;
        while (queue.TryPeek(out SearchItem? top, out double priority))
        {
            // A long search stops when asked (decision 89402)
            if ((++turns & 255) == 0)
            {
                Cancellation.ThrowIfRequested();
            }
            double value = -priority;
            if (Math.Max(value, extra) <= best + eps)
            {
                return false;
            }
            queue.Dequeue();
            RegionAnswer answer = context.Region.Classify(top.U0, top.U1, top.V0, top.V1);
            if (answer == RegionAnswer.Out && !context.Drops)
            {
                // Drops off: a piece the region proves out is kept and refined like any other (its corners not counted)
                answer = RegionAnswer.Undecided;
            }
            if (answer == RegionAnswer.Out)
            {
                continue;
            }
            if (answer == RegionAnswer.In)
            {
                foreach (double[] p in top.Points(context))
                {
                    Better(p, k, sign, d, ref best, ref at);
                }
            }
            if (context.Drops && (answer == RegionAnswer.In || context.BoundaryCovered) && top.Drop(k, context))
            {
                continue;
            }
            SearchItem[]? children = top.Children(context);
            if (children is null)
            {
                if (context.SideExhausted)
                {
                    queue.Enqueue(top, priority);
                    return true;
                }
                // At the floor: the item's bound stands
                extra = Math.Max(extra, value);
                continue;
            }
            foreach (SearchItem child in children)
            {
                queue.Enqueue(child, -child.Value(k, sign, context));
            }
        }
        return false;
    }
}
