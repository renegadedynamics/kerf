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
/// The geometry's own pieces come from <see cref="BezierPieces"/> (blossoming, every distinct knot a break), each checked
/// at its corners against the geometry's evaluation. A periodic direction's range is laid over whole periods of the stored
/// one, in the range's own (lifted) parameters, never folded. A non-periodic range past the stored bounds by more than the
/// parametric tolerance is refused (null): the pieces no longer hold the geometry there.
/// </para>
/// <para>
/// Over a range, a coordinate's extreme is at a point where both its partial derivatives vanish, or on the range's sides,
/// or on a crease: a knot line where the geometry is less than C¹ (a knot of multiplicity at least the degree, a periodic
/// direction's seam among them). The search takes every piece and, as curve items, each side of the range and each
/// crease, with every piece's corners as real points. A curve is the same in one parameter: its range's ends and its
/// creases are among its pieces' ends.
/// </para>
/// <para>
/// The rounding allowance δ = 2·(p·D_u + q·D_v + 16)·u·M·ρ grows each side: u the unit roundoff, M the largest size of a
/// projected coefficient (plus the offset's), ρ the ratio of the largest weight to the least, D the halvings down to the
/// floor, one rounding per de Casteljau level and the rest for the blossoms and the divisions.
/// </para>
/// </remarks>
internal static class ProvedBounds
{
    private const double Unit = 1.1102230246251565e-16;

    /// <summary>
    /// A B-spline surface (or an offset of it by <paramref name="offset"/>) over [u1, u2] × [v1, v2], within
    /// <paramref name="region"/>. A region other than the whole range has a boundary of its own: give it as
    /// <paramref name="boundary"/> items and their ends as <paramref name="boundaryPoints"/> (a face's edges), or, without
    /// them, pieces across it are refined by their hulls alone, never dropped for their derivatives.
    /// </summary>
    public static ProvedBox? Surface(BSplineSurface surface, double u1, double u2, double v1, double v2,
                                     IUvRegion? region = null, double offset = 0, ProvedBudget? budget = null,
                                     IReadOnlyList<SearchItem>? boundary = null, IReadOnlyList<double[]>? boundaryPoints = null)
    {
        if (BezierPieces.Of(surface) is not { } pieces || pieces.Count == 0)
        {
            return null;
        }
        var uCreases = Creases(surface, alongU: true);
        var vCreases = Creases(surface, alongU: false);
        return SurfaceOf(pieces, surface.IsUPeriodic ? surface.UPeriod : 0, surface.IsVPeriodic ? surface.VPeriod : 0,
                         uCreases, vCreases, (u, v) => surface.Value(u, v), u1, u2, v1, v2, region, offset, budget, boundary, boundaryPoints);
    }

    /// <summary>A Bézier surface (or an offset of it) over [u1, u2] × [v1, v2] of its unit square, within <paramref name="region"/>.</summary>
    public static ProvedBox? Surface(BezierSurface surface, double u1, double u2, double v1, double v2,
                                     IUvRegion? region = null, double offset = 0, ProvedBudget? budget = null,
                                     IReadOnlyList<SearchItem>? boundary = null, IReadOnlyList<double[]>? boundaryPoints = null)
    {
        if (BezierPieces.Of(surface) is not { } pieces)
        {
            return null;
        }
        return SurfaceOf(pieces, 0, 0, [], [], (u, v) => surface.Value(u, v), u1, u2, v1, v2, region, offset, budget, boundary, boundaryPoints);
    }

    /// <summary>A 3D B-spline curve over [t1, t2].</summary>
    public static ProvedBox? Curve(BSplineCurve3D curve, double t1, double t2, ProvedBudget? budget = null)
    {
        if (BezierPieces.Of(curve) is not { } pieces || pieces.Count == 0)
        {
            return null;
        }
        return CurveOf(pieces, 3, curve.IsPeriodic ? curve.Period : 0, t => ToArray(curve.Value(t)), t1, t2, budget);
    }

    /// <summary>A 3D Bézier curve over [t1, t2] of [0, 1].</summary>
    public static ProvedBox? Curve(BezierCurve3D curve, double t1, double t2, ProvedBudget? budget = null)
    {
        if (BezierPieces.Of(curve) is not { } pieces)
        {
            return null;
        }
        return CurveOf(pieces, 3, 0, t => ToArray(curve.Value(t)), t1, t2, budget);
    }

    /// <summary>A 2D B-spline curve over [t1, t2].</summary>
    public static ProvedBox? Curve(BSplineCurve2D curve, double t1, double t2, ProvedBudget? budget = null)
    {
        if (BezierPieces.Of(curve) is not { } pieces || pieces.Count == 0)
        {
            return null;
        }
        return CurveOf(pieces, 2, curve.IsPeriodic ? curve.Period : 0, t => ToArray(curve.Value(t)), t1, t2, budget);
    }

    /// <summary>A 2D Bézier curve over [t1, t2] of [0, 1].</summary>
    public static ProvedBox? Curve(BezierCurve2D curve, double t1, double t2, ProvedBudget? budget = null)
    {
        if (BezierPieces.Of(curve) is not { } pieces)
        {
            return null;
        }
        return CurveOf(pieces, 2, 0, t => ToArray(curve.Value(t)), t1, t2, budget);
    }

    private static double[] ToArray(Point3D p) => [p.X, p.Y, p.Z];

    private static double[] ToArray(Point2D p) => [p.X, p.Y];

    // The knot values of one direction where the surface is less than C¹ (multiplicity at least the degree), in the stored
    // parameters; a periodic direction's seam is its first knot
    private static List<double> Creases(BSplineSurface s, bool alongU)
    {
        var creases = new List<double>();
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
        return creases;
    }

    private static ProvedBox? SurfaceOf(List<SurfacePiece> pieces, double uPeriod, double vPeriod, List<double> uCreases,
                                        List<double> vCreases, Func<double, double, Point3D> evaluate, double u1, double u2,
                                        double v1, double v2, IUvRegion? region, double offset, ProvedBudget? budget,
                                        IReadOnlyList<SearchItem>? boundary, IReadOnlyList<double[]>? boundaryPoints)
    {
        budget ??= ProvedBudget.Default;
        bool covered = region is null or WholeRegion || boundary is not null;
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
        double uTol = 1e-12 * (Math.Abs(u1) + Math.Abs(u2) + 1), vTol = 1e-12 * (Math.Abs(v1) + Math.Abs(v2) + 1);
        var roots = new List<PatchPiece>();
        var items = new List<SearchItem>();
        var points = new List<double[]>();
        double scale = Math.Abs(offset), wMin = double.PositiveInfinity, wMax = 0;
        int levels = 0;
        foreach (double du in uShifts)
        {
            foreach (double dv in vShifts)
            {
                foreach (SurfacePiece piece in pieces)
                {
                    double pu0 = piece.U0 + du, pu1 = piece.U1 + du, pv0 = piece.V0 + dv, pv1 = piece.V1 + dv;
                    double s0 = Math.Max(u1, pu0), s1 = Math.Min(u2, pu1), t0 = Math.Max(v1, pv0), t1 = Math.Min(v2, pv1);
                    if (!(s1 > s0) || !(t1 > t0))
                    {
                        continue;
                    }
                    BernsteinPatch patch = piece.Patch.RestrictU((s0 - pu0) / (pu1 - pu0), (s1 - pu0) / (pu1 - pu0))
                                                      .RestrictV((t0 - pv0) / (pv1 - pv0), (t1 - pv0) / (pv1 - pv0));
                    if (!Weights(patch, 3, ref wMin, ref wMax) || !Corners(patch, s0, s1, t0, t1, evaluate))
                    {
                        return null;
                    }
                    double mu = Math.Max(Math.Abs(s0), Math.Abs(s1)), mv = Math.Max(Math.Abs(t0), Math.Abs(t1));
                    double margin = PatchPiece.MarginFor(patch.Nu, patch.Nv, 3, s1 - s0, t1 - t0, mu, mv, budget.FloorUlps, curve: false);
                    levels = Math.Max(levels, patch.Nu * PatchPiece.Halvings(s1 - s0, mu, budget.FloorUlps)
                                              + patch.Nv * PatchPiece.Halvings(t1 - t0, mv, budget.FloorUlps));
                    var root = new PatchPiece(patch, 3, s0, s1, t0, t1, margin);
                    roots.Add(root);
                    items.Add(root);
                    var (lo, hi) = root.HullBox;
                    for (int c = 0; c < 3; c++)
                    {
                        scale = Math.Max(scale, Math.Max(Math.Abs(lo[c]), Math.Abs(hi[c])));
                    }
                    // The range's sides, and the creases inside it, as curve items: a crease on the piece's far side only, so
                    // each is taken once
                    if (Math.Abs(s0 - u1) <= uTol)
                    {
                        items.Add(new RowItem(root, alongU: false, far: false));
                    }
                    if (Math.Abs(s1 - u2) <= uTol || IsCrease(s1, uCreases, uPeriod, uTol))
                    {
                        items.Add(new RowItem(root, alongU: false, far: true));
                    }
                    if (Math.Abs(t0 - v1) <= vTol)
                    {
                        items.Add(new RowItem(root, alongU: true, far: false));
                    }
                    if (Math.Abs(t1 - v2) <= vTol || IsCrease(t1, vCreases, vPeriod, vTol))
                    {
                        items.Add(new RowItem(root, alongU: true, far: true));
                    }
                }
            }
        }
        if (roots.Count == 0)
        {
            return null;
        }
        var context = new SearchContext(3, region, budget, offset) { BoundaryCovered = covered };
        if (boundary is not null)
        {
            items.AddRange(boundary);
        }
        if (boundaryPoints is not null)
        {
            points.AddRange(boundaryPoints);
        }
        foreach (PatchPiece root in roots)
        {
            var corners = root.Points(context);
            // Corners in the order (u0, v0), (u1, v0), (u0, v1), (u1, v1), each kept where the region proves it in
            double[][] at = [[root.U0, root.V0], [root.U1, root.V0], [root.U0, root.V1], [root.U1, root.V1]];
            if (corners.Count == 4)
            {
                for (int i = 0; i < 4; i++)
                {
                    if (region.Classify(at[i][0], at[i][0], at[i][1], at[i][1]) == RegionAnswer.In)
                    {
                        points.Add(corners[i]);
                    }
                }
            }
        }
        double allowance = 2 * (levels + 16) * Unit * scale * (wMax / wMin);
        return ProvedSearch.Run(items, points, context, allowance);
    }

    private static ProvedBox? CurveOf(List<CurvePiece> pieces, int dimension, double period, Func<double, double[]> evaluate,
                                      double t1, double t2, ProvedBudget? budget)
    {
        budget ??= ProvedBudget.Default;
        if (!(t2 > t1) || !double.IsFinite(t1 + t2))
        {
            return null;
        }
        double a1 = pieces.Min(p => p.A), a2 = pieces.Max(p => p.B);
        if (Windows(t1, t2, a1, a2, period) is not { } shifts)
        {
            return null;
        }
        var items = new List<SearchItem>();
        var points = new List<double[]>();
        double scale = 0, wMin = double.PositiveInfinity, wMax = 0;
        int levels = 0;
        var context = new SearchContext(dimension, WholeRegion.Instance, budget, 0);
        foreach (double shift in shifts)
        {
            foreach (CurvePiece piece in pieces)
            {
                double pa = piece.A + shift, pb = piece.B + shift;
                double s0 = Math.Max(t1, pa), s1 = Math.Min(t2, pb);
                if (!(s1 > s0))
                {
                    continue;
                }
                BernsteinPatch patch = piece.Patch.RestrictU((s0 - pa) / (pb - pa), (s1 - pa) / (pb - pa));
                if (!Weights(patch, dimension, ref wMin, ref wMax))
                {
                    return null;
                }
                double m = Math.Max(Math.Abs(s0), Math.Abs(s1));
                double margin = PatchPiece.MarginFor(patch.Nu, 0, dimension, s1 - s0, 0, m, 0, budget.FloorUlps, curve: true);
                levels = Math.Max(levels, patch.Nu * PatchPiece.Halvings(s1 - s0, m, budget.FloorUlps));
                var root = new PatchPiece(patch, dimension, s0, s1, 0, 0, margin);
                var ends = root.Points(context);
                if (!Near(ends[0], evaluate(s0)) || !Near(ends[1], evaluate(s1)))
                {
                    return null;
                }
                items.Add(root);
                points.AddRange(ends);
                var (lo, hi) = root.HullBox;
                for (int c = 0; c < dimension; c++)
                {
                    scale = Math.Max(scale, Math.Max(Math.Abs(lo[c]), Math.Abs(hi[c])));
                }
            }
        }
        if (items.Count == 0)
        {
            return null;
        }
        double allowance = 2 * (levels + 16) * Unit * scale * (wMax / wMin);
        return ProvedSearch.Run(items, points, context, allowance);
    }

    // The shifts, by whole periods, that lay the stored range [a1, a2] over [t1, t2]; for a non-periodic direction, none
    // unless [t1, t2] lies within [a1, a2] to the parametric tolerance (null otherwise)
    private static List<double>? Windows(double t1, double t2, double a1, double a2, double period)
    {
        double slack = 1e-9 * (Math.Abs(a1) + Math.Abs(a2) + 1);
        if (!(period > 0))
        {
            return t1 >= a1 - slack && t2 <= a2 + slack ? [0] : null;
        }
        // A range so many periods out that the shifts would round is refused: the caller keeps its pole hull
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

    private static bool IsCrease(double t, List<double> creases, double period, double tol)
    {
        foreach (double c in creases)
        {
            double d = t - c;
            if (period > 0)
            {
                d -= Math.Round(d / period) * period;
            }
            if (Math.Abs(d) <= tol)
            {
                return true;
            }
        }
        return false;
    }

    // Whether every weight is positive (the hull proves nothing otherwise), keeping the least and greatest
    private static bool Weights(BernsteinPatch patch, int dimension, ref double least, ref double greatest)
    {
        for (int at = dimension; at < patch.C.Length; at += patch.Stride)
        {
            double w = patch.C[at];
            if (!(w > 0) || !double.IsFinite(w))
            {
                return false;
            }
            least = Math.Min(least, w);
            greatest = Math.Max(greatest, w);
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
