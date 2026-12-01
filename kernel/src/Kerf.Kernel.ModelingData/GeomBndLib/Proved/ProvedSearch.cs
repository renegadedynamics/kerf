// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// The state of one proved search (K-40b): the region, the budget, an offset of the surface if any, and the pieces made.
/// </summary>
internal sealed class SearchContext(int dimension, IUvRegion region, ProvedBudget budget, double offset)
{
    public int Dimension { get; } = dimension;

    public IUvRegion Region { get; } = region;

    public ProvedBudget Budget { get; } = budget;

    /// <summary>The distance of an offset surface from its basis, whose patches these are; 0 for the surface itself.</summary>
    public double Offset { get; } = offset;

    /// <summary>
    /// Whether every point of the region's boundary lies in an item or among the real points given (the face's edges, a
    /// whole range's sides). Where it doesn't, a piece the region leaves undecided is never dropped for its derivatives:
    /// a coordinate's extreme may lie on the region's boundary inside it, where no derivative vanishes.
    /// </summary>
    public bool BoundaryCovered { get; init; } = true;

    public int Pieces { get; private set; }

    public bool Exhausted { get; private set; }

    /// <summary>Whether the side being searched has run out of its share of the budget.</summary>
    public bool SideExhausted { get; private set; }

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
            Exhausted = true;
            SideExhausted = true;
            return false;
        }
        Pieces += count;
        return true;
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
/// the piece's interior part of the region (it is on the region's boundary or a crease, which other items bound).
/// </para>
/// <para>
/// The margin (decision K-40b B) is 2·γ_k·Σ|terms|, γ_k = k·u/(1 − k·u), k = T + 5 + n_u·D_u + n_v·D_v: T the most
/// product terms in a coefficient, 5 for the differences, scalings and the subtraction, D the most halvings of the patch in
/// each direction down to the floor, and n the arrays' degrees (each halving at ½ is exact in its scalings and rounds once
/// per de Casteljau level). Σ|terms| is the companion: the same products of the factors' absolute values, the differences'
/// taken as the sums of their terms' sizes. The companion is subdivided by the same steps, each coefficient a convex
/// combination of its parent's, so it still bounds the exact terms' sizes.
/// </para>
/// </remarks>
internal sealed class PatchPiece : SearchItem
{
    private readonly BernsteinPatch? _au, _av, _cu, _cv;
    private readonly double _margin;
    private readonly double[] _lo, _hi;
    private SearchItem[]? _children;
    private bool _childrenTried;
    private IReadOnlyList<double[]>? _points;
    private OffsetBounds? _offset;

    /// <summary>A root piece: its derivative numerators and companions worked from its coefficients.</summary>
    public PatchPiece(BernsteinPatch patch, int dimension, double u0, double u1, double v0, double v1, double margin)
    {
        Patch = patch;
        Dimension = dimension;
        (U0, U1, V0, V1) = (u0, u1, v0, v1);
        _margin = margin;
        var x = patch.Part(0, dimension);
        var w = patch.Part(dimension, 1);
        (_au, _cu) = Numerator(x, w, alongU: true);
        if (patch.Nv > 0)
        {
            (_av, _cv) = Numerator(x, w, alongU: false);
        }
        (_lo, _hi) = Hull(patch, dimension);
    }

    private PatchPiece(BernsteinPatch patch, int dimension, double u0, double u1, double v0, double v1, double margin,
                       BernsteinPatch? au, BernsteinPatch? av, BernsteinPatch? cu, BernsteinPatch? cv)
    {
        Patch = patch;
        Dimension = dimension;
        (U0, U1, V0, V1) = (u0, u1, v0, v1);
        _margin = margin;
        (_au, _av, _cu, _cv) = (au, av, cu, cv);
        (_lo, _hi) = Hull(patch, dimension);
    }

    /// <summary>The homogeneous coefficients (stride <see cref="Dimension"/> + 1).</summary>
    public BernsteinPatch Patch { get; }

    public int Dimension { get; }

    /// <summary>The numerator of the partial derivative along u (or v), and its companion of sizes.</summary>
    internal (BernsteinPatch? Numerator, BernsteinPatch? Companion) Derivative(bool alongU) => alongU ? (_au, _cu) : (_av, _cv);

    internal double Margin => _margin;

    /// <summary>The least and greatest projected coordinates of the coefficients.</summary>
    internal (double[] Lo, double[] Hi) HullBox => (_lo, _hi);

    /// <summary>The u-degree's and v-degree's terms the margin needs for a patch of degrees p, q (T in the note).</summary>
    public static double MarginFor(int p, int q, int dimension, double widthU, double widthV, double magnitudeU, double magnitudeV,
                                   double floorUlps, bool curve)
    {
        _ = dimension;
        int nu = 2 * p, nv = curve ? 0 : 2 * q;
        int t = 2 * (p + 1) * (q + 1);
        double k = t + 5 + nu * Halvings(widthU, magnitudeU, floorUlps) + nv * (curve ? 0 : Halvings(widthV, magnitudeV, floorUlps));
        const double u = 1.1102230246251565e-16;
        double gamma = k * u / (1 - k * u);
        return 2 * gamma;
    }

    /// <summary>How many halvings take a width down to the floor about a parameter of the given size, plus one.</summary>
    public static int Halvings(double width, double magnitude, double floorUlps)
    {
        double floor = Floor(magnitude, floorUlps);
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
        return hull + OffsetOf(context).Term(k, sign, context.Offset);
    }

    public override bool Drop(int k, SearchContext context)
    {
        if (!(OneSigned(_au, _cu, k, _margin, row: null) || OneSigned(_av, _cv, k, _margin, row: null)))
        {
            return false;
        }
        // On an offset, the basis's critical points are the offset's only where the offset is proved regular (A)
        return context.Offset == 0 || OffsetOf(context).IsRegular(context.Offset);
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
                if (OffsetOf(context).CornerNormal(i == 0 ? 0 : 1, j == 0 ? 0 : 1) is not { } n)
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
        bool canU = U1 - U0 > Floor(Math.Max(Math.Abs(U0), Math.Abs(U1)), context.Budget.FloorUlps);
        bool canV = Patch.Nv > 0 && V1 - V0 > Floor(Math.Max(Math.Abs(V0), Math.Abs(V1)), context.Budget.FloorUlps);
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
        _children = [.. Halve(acrossU)];
        return _children;
    }

    /// <summary>The piece halved at the middle of u (or of v), with its numerators and companions alongside.</summary>
    internal PatchPiece[] Halve(bool acrossU)
    {
        (BernsteinPatch, BernsteinPatch) Split(BernsteinPatch p) => acrossU ? p.SplitU(0.5) : p.SplitV(0.5);
        (BernsteinPatch?, BernsteinPatch?) SplitOrNull(BernsteinPatch? p) => p is null ? (null, null) : Split(p);
        var (h1, h2) = Split(Patch);
        var (au1, au2) = SplitOrNull(_au);
        var (av1, av2) = SplitOrNull(_av);
        var (cu1, cu2) = SplitOrNull(_cu);
        var (cv1, cv2) = SplitOrNull(_cv);
        if (acrossU)
        {
            double um = 0.5 * (U0 + U1);
            return [new PatchPiece(h1, Dimension, U0, um, V0, V1, _margin, au1, av1, cu1, cv1),
                    new PatchPiece(h2, Dimension, um, U1, V0, V1, _margin, au2, av2, cu2, cv2)];
        }
        double vm = 0.5 * (V0 + V1);
        return [new PatchPiece(h1, Dimension, U0, U1, V0, vm, _margin, au1, av1, cu1, cv1),
                new PatchPiece(h2, Dimension, U0, U1, vm, V1, _margin, au2, av2, cu2, cv2)];
    }

    internal OffsetBounds OffsetOf(SearchContext context)
    {
        _ = context;
        return _offset ??= new OffsetBounds(Patch);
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
        int stride = a.Stride;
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
        _ = stride;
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

    // The numerator X_u·W − X·W_u (or along v) and its companion of sizes |X_u|·|W| + |X|·|W_u|, a difference's size taken as
    // the sum of its terms' sizes
    private static (BernsteinPatch, BernsteinPatch) Numerator(BernsteinPatch x, BernsteinPatch w, bool alongU)
    {
        if (!alongU)
        {
            var (a, c) = Numerator(x.Transposed(), w.Transposed(), alongU: true);
            return (a.Transposed(), c.Transposed());
        }
        BernsteinPatch numerator = Subtract(x.DerivativeU().Times(w), x.Times(w.DerivativeU()));
        BernsteinPatch companion = Add(SizeOfDerivativeU(x).Times(Abs(w)), Abs(x).Times(SizeOfDerivativeU(w)));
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

    internal static BernsteinPatch Subtract(BernsteinPatch a, BernsteinPatch b)
    {
        var c = new double[a.C.Length];
        for (int i = 0; i < c.Length; i++)
        {
            c[i] = a.C[i] - b.C[i];
        }
        return new BernsteinPatch(a.Nu, a.Nv, a.Stride, c);
    }

    internal static BernsteinPatch Add(BernsteinPatch a, BernsteinPatch b)
    {
        var c = new double[a.C.Length];
        for (int i = 0; i < c.Length; i++)
        {
            c[i] = a.C[i] + b.C[i];
        }
        return new BernsteinPatch(a.Nu, a.Nv, a.Stride, c);
    }
}

/// <summary>
/// A side of a patch piece that is a boundary or a crease of what is bounded: the boundary row of the piece's coefficients,
/// a curve, halved along itself only. Its derivative's sign comes from the same row of the piece's numerator.
/// </summary>
internal sealed class RowItem : SearchItem
{
    private readonly PatchPiece _piece;
    private readonly bool _alongU, _far;
    private readonly double[] _lo, _hi;
    private SearchItem[]? _children;
    private bool _childrenTried;
    private IReadOnlyList<double[]>? _points;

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
    }

    public override double Value(int k, int sign, SearchContext context)
    {
        double hull = sign > 0 ? _hi[k] : -_lo[k];
        if (context.Offset == 0)
        {
            return hull;
        }
        return hull + _piece.OffsetOf(context).RowTerm(k, sign, context.Offset, _alongU, _far);
    }

    public override bool Drop(int k, SearchContext context)
    {
        // An offset's side has no drop: along it, the offset's derivative isn't its basis's
        if (context.Offset != 0)
        {
            return false;
        }
        var (a, c) = _piece.Derivative(_alongU);
        return PatchPiece.OneSigned(a, c, k, _piece.Margin, (_alongU, _far));
    }

    public override IReadOnlyList<double[]> Points(SearchContext context)
    {
        if (_points is { } known)
        {
            return known;
        }
        var all = _piece.Points(context);
        // The piece's corners on this side
        int nv = _piece.Patch.Nv;
        var ends = new List<double[]>(2);
        if (all.Count == 4 && nv > 0)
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
        if (!(b - a > PatchPiece.Floor(Math.Max(Math.Abs(a), Math.Abs(b)), context.Budget.FloorUlps)))
        {
            _childrenTried = true;
            return null;
        }
        if (!context.Spend(2))
        {
            return null;
        }
        _childrenTried = true;
        var halves = _piece.Halve(acrossU: _alongU);
        _children = [new RowItem(halves[0], _alongU, _far), new RowItem(halves[1], _alongU, _far)];
        return _children;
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
/// parameters): the cone of its normal's directions, and whether the offset is proved regular over it (K-40b A).
/// </summary>
/// <remarks>
/// <para>
/// With A_u = X_u·W − X·W_u and A_v alike, S_u = A_u/W², so S_u × S_v = C/W⁴ with C = A_u × A_v, a polynomial whose
/// coefficients c_i hold its values in their positive hull. With an axis a (the mean of the c_i's directions) and θ the
/// widest angle of a c_i from it, under 90°, every normal lies within θ of a, so d·N lies between cos(∠(d, a) + θ) and
/// cos(max(0, ∠(d, a) − θ)).
/// </para>
/// <para>
/// The normal curvature in a direction t = (a, b) is II(t, t)/I(t, t), with |II| ≤ B·(a² + b²), B = |S_uu| + |S_uv| +
/// |S_vv|, and I ≥ λ_min·(a² + b²), λ_min ≥ |S_u × S_v|²/(|S_u|² + |S_v|²); so κ ≤ B·(|S_u|² + |S_v|²)/|S_u × S_v|²,
/// whatever the parametrisation's scales. S_uu = M_uu/W³ with M_uu = (A_u)_u·W − 2·A_u·W_u, S_uv = M_uv/W³ with
/// M_uv = (A_u)_v·W − 2·A_u·W_v, and S_vv alike; each M's size is at most its largest coefficient's length, W at least its
/// least coefficient, |C| at least the least a·c_i. The offset is regular where |r|·κ̄ &lt; 1 (less a part in 10⁹ for κ̄'s
/// own rounding).
/// </para>
/// </remarks>
internal sealed class OffsetBounds
{
    private readonly double[]? _c;
    private readonly int _cu, _cv;
    private double[]? _axis;
    private double _theta = double.NaN;
    private bool? _regular;
    private double _kappaBound = double.NaN;

    public OffsetBounds(BernsteinPatch patch)
    {
        if (patch.Nu == 0 || patch.Nv == 0 || patch.Stride != 4)
        {
            return;
        }
        var x = patch.Part(0, 3);
        var w = patch.Part(3, 1);
        var au = PatchPiece.Subtract(x.DerivativeU().Times(w), x.Times(w.DerivativeU()));
        var av = PatchPiece.Subtract(x.DerivativeV().Times(w), x.Times(w.DerivativeV()));
        Au = au;
        Av = av;
        W = w;
        // To degree (2p, 2q) each, then C = A_u × A_v of degree (4p, 4q)
        var e = au.ElevatedU(1);
        var f = av.ElevatedV(1);
        var cx = PatchPiece.Subtract(e.Part(1, 1).Times(f.Part(2, 1)), e.Part(2, 1).Times(f.Part(1, 1)));
        var cy = PatchPiece.Subtract(e.Part(2, 1).Times(f.Part(0, 1)), e.Part(0, 1).Times(f.Part(2, 1)));
        var cz = PatchPiece.Subtract(e.Part(0, 1).Times(f.Part(1, 1)), e.Part(1, 1).Times(f.Part(0, 1)));
        _cu = cx.Nu;
        _cv = cx.Nv;
        _c = new double[cx.C.Length * 3];
        for (int i = 0; i < cx.C.Length; i++)
        {
            (_c[3 * i], _c[3 * i + 1], _c[3 * i + 2]) = (cx.C[i], cy.C[i], cz.C[i]);
        }
    }

    internal BernsteinPatch? Au { get; }

    internal BernsteinPatch? Av { get; }

    internal BernsteinPatch? W { get; }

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

    /// <summary>Whether |r|·κ̄ &lt; 1 is proved over the piece.</summary>
    public bool IsRegular(double r)
    {
        _regular ??= Math.Abs(r) * KappaBound < 1 - 1e-9;
        return _regular.Value;
    }

    /// <summary>The upper bound of sign·r·N_k over the piece (r times the normal's coordinate k, signed).</summary>
    public double Term(int k, int sign, double r)
    {
        var (lo, hi) = NormalRange(k, all: true, false, false);
        return Math.Abs(r) * (sign * r > 0 ? hi : -lo);
    }

    /// <summary>As <see cref="Term"/>, over one boundary row of the piece only.</summary>
    public double RowTerm(int k, int sign, double r, bool alongU, bool far)
    {
        var (lo, hi) = NormalRange(k, all: false, alongU, far);
        return Math.Abs(r) * (sign * r > 0 ? hi : -lo);
    }

    /// <summary>The unit normal at a corner (0 or 1 in each of u and v), or null where it is undefined there.</summary>
    public double[]? CornerNormal(int u, int v)
    {
        if (_c is null)
        {
            return null;
        }
        int i = u == 0 ? 0 : _cu, j = v == 0 ? 0 : _cv;
        int at = 3 * (i * (_cv + 1) + j);
        double x = _c[at], y = _c[at + 1], z = _c[at + 2];
        double n = Math.Sqrt(x * x + y * y + z * z);
        return n > 0 ? [x / n, y / n, z / n] : null;
    }

    // The range of the normal's coordinate k over the piece (or a row of it), from the cone of its coefficients' directions,
    // or [−1, 1] where the cone isn't narrower than 90°
    private (double Lo, double Hi) NormalRange(int k, bool all, bool alongU, bool far)
    {
        if (_c is null)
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
        if (!(theta < Math.PI / 2 - 1e-9))
        {
            return (-1, 1);
        }
        double phi = Math.Acos(Math.Clamp(axis[k], -1, 1));
        double lo = Math.Cos(Math.Min(Math.PI, phi + theta)), hi = Math.Cos(Math.Max(0, phi - theta));
        // And N_k = C_k/|C| from the coefficients' own component k, with |C| between the least a·c_i and the largest |c_i|:
        // exact where the component is constant or zero (a normal square to a side all along it), where the cone isn't
        double least = double.PositiveInfinity, largest = 0, cmin = double.PositiveInfinity, cmax = double.NegativeInfinity;
        foreach (var (x, y, z) in Coefficients(all, alongU, far))
        {
            least = Math.Min(least, x * axis[0] + y * axis[1] + z * axis[2]);
            largest = Math.Max(largest, Math.Sqrt(x * x + y * y + z * z));
            double c = k == 0 ? x : k == 1 ? y : z;
            cmin = Math.Min(cmin, c);
            cmax = Math.Max(cmax, c);
        }
        least -= 1e-12 * largest;
        if (least > 0)
        {
            double slack = 1e-12 * largest / least;
            hi = Math.Min(hi, (cmax >= 0 ? cmax / least : cmax / largest) + slack);
            lo = Math.Max(lo, (cmin <= 0 ? cmin / least : cmin / largest) - slack);
        }
        return (lo, hi);
    }

    private IEnumerable<(double X, double Y, double Z)> Coefficients(bool all, bool alongU, bool far)
    {
        for (int i = 0; i <= _cu; i++)
        {
            for (int j = 0; j <= _cv; j++)
            {
                if (!all && (alongU ? j != (far ? _cv : 0) : i != (far ? _cu : 0)))
                {
                    continue;
                }
                int at = 3 * (i * (_cv + 1) + j);
                yield return (_c![at], _c[at + 1], _c[at + 2]);
            }
        }
    }

    // The mean direction of the vectors and the widest angle of any from it (π where one is zero or the angle can't be had),
    // grown by a part in 10⁹ for rounding
    private static (double[] Axis, double Theta) Cone(IEnumerable<(double X, double Y, double Z)> vectors)
    {
        double sx = 0, sy = 0, sz = 0;
        var list = vectors.ToList();
        foreach (var (x, y, z) in list)
        {
            double n = Math.Sqrt(x * x + y * y + z * z);
            if (!(n > 0))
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
        foreach (var (x, y, z) in list)
        {
            double n = Math.Sqrt(x * x + y * y + z * z);
            double cos = Math.Clamp((x * axis[0] + y * axis[1] + z * axis[2]) / n, -1, 1);
            theta = Math.Max(theta, Math.Acos(cos));
        }
        return (axis, theta + 1e-9);
    }

    private double Kappa()
    {
        if (_c is null || Au is null || Av is null || W is null)
        {
            return double.PositiveInfinity;
        }
        double wMin = W.Min(0);
        double wMax = 0;
        foreach (double x in W.C)
        {
            wMax = Math.Max(wMax, x);
        }
        if (!(wMin > 0))
        {
            return double.PositiveInfinity;
        }
        var wu = W.DerivativeU();
        var wv = W.DerivativeV();
        const double two = 2.0;
        BernsteinPatch Scaled(BernsteinPatch p, double s) => new(p.Nu, p.Nv, p.Stride, [.. p.C.Select(c => c * s)]);
        var muu = PatchPiece.Subtract(Au.DerivativeU().Times(W), Scaled(Au.Times(wu), two));
        var muv = PatchPiece.Subtract(Au.DerivativeV().Times(W), Scaled(Au.Times(wv), two));
        var mvv = PatchPiece.Subtract(Av.DerivativeV().Times(W), Scaled(Av.Times(wv), two));
        double w3 = wMin * wMin * wMin, w4 = w3 * wMin;
        double b = (muu.MaxNorm(3) + muv.MaxNorm(3) + mvv.MaxNorm(3)) / w3;
        double au = Au.MaxNorm(3), av = Av.MaxNorm(3);
        double tangents = (au * au + av * av) / w4;
        // |C| ≥ min a·c_i along the cone's axis, where that is positive
        var (axis, _) = Cone(Coefficients(all: true, false, false));
        double least = double.PositiveInfinity, largest = 0;
        foreach (var (x, y, z) in Coefficients(all: true, false, false))
        {
            least = Math.Min(least, x * axis[0] + y * axis[1] + z * axis[2]);
            largest = Math.Max(largest, Math.Sqrt(x * x + y * y + z * z));
        }
        // Rounding of C's coefficients is far below a part in 10¹² of the largest
        least -= 1e-12 * largest;
        if (!(least > 0))
        {
            return double.PositiveInfinity;
        }
        double wMax4 = wMax * wMax * wMax * wMax;
        double cross = least / wMax4;
        return b * tangents / (cross * cross);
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
                Side(side, queues[side], ref best[side], ref at[side], ref extra[side], context);
            }
        }
        double eps = context.Budget.Epsilon;
        for (int side = 0; side < sides; side++)
        {
            int sign = side < d ? -1 : 1;
            double rest = queues[side].TryPeek(out _, out double p0) ? -p0 : double.NegativeInfinity;
            double bound = Math.Max(Math.Max(rest, extra[side]), best[side]);
            tight[side] = bound - best[side] <= eps;
            outer[side] = sign * (bound + allowance);
            inner[side] = sign * best[side];
        }
        return new ProvedBox(d, outer, inner, tight, context.Pieces, context.Exhausted, allowance) { InnerAt = at };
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
        while (queue.TryPeek(out SearchItem? top, out double priority))
        {
            double value = -priority;
            if (Math.Max(value, extra) <= best + eps)
            {
                return false;
            }
            queue.Dequeue();
            RegionAnswer answer = context.Region.Classify(top.U0, top.U1, top.V0, top.V1);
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
            if ((answer == RegionAnswer.In || context.BoundaryCovered) && top.Drop(k, context))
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
