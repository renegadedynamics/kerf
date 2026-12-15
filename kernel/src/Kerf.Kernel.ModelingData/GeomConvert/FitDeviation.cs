// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Conversion;

/// <summary>What a proof of a fit's deviation settled (decision 2797).</summary>
internal enum FitVerdict
{
    /// <summary>Proved within the tolerance: the deviation's upper bound is no more than it.</summary>
    Within,

    /// <summary>Proved past it: a point was found further off than the tolerance.</summary>
    Past,

    /// <summary>Neither: no bound on the source's derivatives, or the search's budget spent before either was proved.</summary>
    Unconfirmed,
}

/// <summary>
/// A proved deviation (decision 2797): its <see cref="Verdict"/>, a proved <see cref="Upper"/> bound on the distance
/// (infinite where none is known), and the largest distance <see cref="Lower"/> found at a point, which the true largest is
/// at least.
/// </summary>
internal readonly record struct FitProof(FitVerdict Verdict, double Upper, double Lower)
{
    /// <summary>Whether the fit is proved within its tolerance.</summary>
    public bool IsWithin => Verdict == FitVerdict.Within;
}

/// <summary>
/// How far an approximation is from what it stands for, proved, not sampled (decision 2797): the one measure every
/// approximator's result and the corner fillings carry. AdvApprox's own figure, its error at the points it fitted, isn't
/// a measure of the fit between them, and its "done" is given when it stops cutting, within the tolerance or not; and a
/// sampled measure, however dense, misses what lies between its samples (it missed a narrow bump three times running).
/// </summary>
/// <remarks>
/// <para>
/// A B-spline or Bézier source, polynomial or rational, against a B-spline fit: both are cut at the union of every
/// distinct knot of either, so that on each interval both are single polynomials; there their difference is one too (for
/// a rational source, a numerator over a weight that is bounded below), whose Bernstein coefficients bound it. The bound
/// is refined by halving the interval where it is largest (branch and bound) until it is within the tolerance, or a point
/// is found past it and the bound is within twice what was found.
/// </para>
/// <para>
/// Any other source (an analytic curve or surface, an offset, a curve on a surface): its distance from the fit at the
/// ends of each interval, every knot and break of either, plus a second-order bound from proved bounds on both one's
/// second derivatives over the interval: |e(t)| ≤ max(|e(a)|, |e(b)|) + h²/8 · sup|e''|. Refined the same way. Where no
/// bound on the source's derivatives is known, the fit is unconfirmed, never within.
/// </para>
/// </remarks>
internal static class FitDeviation
{
    // How many halvings a proof may make, at least, and for each of the intervals it starts with (a fit of many spans
    // needs as many more); and, once a fit is proved past its tolerance, how many more it spends making its bound, the
    // figure its warning gives, within twice what it found. A fit proved within stops there: its bound is within the
    // tolerance, which is all its users ask
    private const int Budget = 20_000;
    private const int BudgetPerInterval = 64;
    private const int TightBudget = 200;

    /// <summary>For the tests' measures of its cost: how many halvings the last proof on this thread made.</summary>
    [ThreadStatic]
    internal static int s_halvings;

    /// <summary>The proved deviation of <paramref name="fit"/> from <paramref name="curve"/> at the same parameter, against <paramref name="tolerance"/>.</summary>
    public static FitProof Of(CurveAdaptorBase curve, BSplineCurve3D fit, double tolerance)
    {
        global::Kerf.InexactFits.Expect("a curve's fit");
        var pieces = BezierPieces.Of(fit) ?? throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("A fit is a plain B-spline.", nameof(fit)));
        return OfCurve(CurveSource.Of(curve), pieces, 3, fit.FirstParameter, fit.LastParameter, 0, 3, tolerance, (t, order, into) =>
        {
            if (order == 0)
            {
                Point3D p = fit.Evaluate(t);
                (into[0], into[1], into[2]) = (p.X, p.Y, p.Z);
            }
            else
            {
                Vector3D d = fit.DN(t, order);
                (into[0], into[1], into[2]) = (d.X, d.Y, d.Z);
            }
        });
    }

    /// <summary>The proved deviation of <paramref name="fit"/> from <paramref name="curve"/> at the same parameter.</summary>
    public static FitProof Of(Curve2DAdaptorBase curve, BSplineCurve2D fit, double tolerance)
    {
        global::Kerf.InexactFits.Expect("a 2D curve's fit");
        return Of2D(CurveSource.Of(curve), fit, 0, 2, tolerance);
    }

    /// <summary>The proved deviation of each coordinate of <paramref name="fit"/> from <paramref name="curve"/>'s, each against its own tolerance.</summary>
    public static (FitProof U, FitProof V) OfCoordinates(Curve2DAdaptorBase curve, BSplineCurve2D fit, double toleranceU, double toleranceV)
    {
        global::Kerf.InexactFits.Expect("a 2D curve's fit");
        var source = CurveSource.Of(curve);
        return (Of2D(source, fit, 0, 1, toleranceU), Of2D(source, fit, 1, 1, toleranceV));
    }

    private static FitProof Of2D(CurveSource source, BSplineCurve2D fit, int first, int count, double tolerance)
    {
        var pieces = BezierPieces.Of(fit) ?? throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("A fit is a plain B-spline.", nameof(fit)));
        return OfCurve(source, pieces, 2, fit.FirstParameter, fit.LastParameter, first, count, tolerance, (t, order, into) =>
        {
            if (order == 0)
            {
                Point2D p = fit.Evaluate(t);
                (into[0], into[1]) = (p.X, p.Y);
            }
            else
            {
                Vector2D d = fit.DN(t, order);
                (into[0], into[1]) = (d.X, d.Y);
            }
        });
    }

    /// <summary>The proved deviation of <paramref name="fit"/> from <paramref name="surface"/> at the same parameters.</summary>
    public static FitProof Of(SurfaceAdaptorBase surface, BSplineSurface fit, double tolerance)
    {
        global::Kerf.InexactFits.Expect("a surface's fit");
        try
        {
            return ProveSurface(surface, fit, tolerance);
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            return new FitProof(FitVerdict.Unconfirmed, double.PositiveInfinity, 0);
        }
    }

    private static FitProof ProveSurface(SurfaceAdaptorBase surface, BSplineSurface fit, double tolerance)
    {
        var pieces = BezierPieces.Of(fit) ?? throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("A fit is a plain B-spline.", nameof(fit)));
        fit.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
        var source = SurfaceSource.Of(surface);
        var fitSource = SurfaceSource.FromPieces(pieces, fit);
        double[] us = Cuts(u0, u1, source.UBreaks(u0, u1), pieces.SelectMany(p => new[] { p.U0, p.U1 }));
        double[] vs = Cuts(v0, v1, source.VBreaks(v0, v1), pieces.SelectMany(p => new[] { p.V0, p.V1 }));
        if (source.Exact is { } exact)
        {
            return ExactSurface(exact, pieces, us, vs, tolerance, source.Mismatch);
        }

        return source.HasBounds
            ? GenericSurface(source, fitSource, us, vs, tolerance)
            : Unbounded(us.Length * vs.Length, k =>
            {
                double u = us[k / vs.Length], v = vs[k % vs.Length];
                return source.Value(u, v).DistanceTo(fit.Evaluate(u, v));
            }, tolerance);
    }

    /// <summary>
    /// The proved distance of the curve <paramref name="boundary"/> over [<paramref name="t0"/>, <paramref name="t1"/>]
    /// from <paramref name="surface"/> (a corner filling's from its constraint): the distance from each of its points to a
    /// point of the surface, the surface's parameters from the feet <paramref name="foot"/> finds at the samples and
    /// straight between them, plus the second-order bound of both. <see cref="FitProof.Lower"/> is the largest distance
    /// found to a foot, which a projection that misses the nearest point can overstate: not proved, unlike a fit's.
    /// </summary>
    public static FitProof OfBoundary(CurveAdaptorBase boundary, double t0, double t1, BSplineSurface surface,
                                      Func<Point3D, (double U, double V)?> foot, double tolerance)
    {
        global::Kerf.InexactFits.Expect("a filling's constraint");
        try
        {
            return ProveBoundary(boundary, t0, t1, surface, foot, tolerance);
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            return new FitProof(FitVerdict.Unconfirmed, double.PositiveInfinity, 0);
        }
    }

    private static FitProof ProveBoundary(CurveAdaptorBase boundary, double t0, double t1, BSplineSurface surface,
                                          Func<Point3D, (double U, double V)?> foot, double tolerance)
    {
        var pieces = BezierPieces.Of(surface) ?? throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("A filling is a plain B-spline.", nameof(surface)));
        var source = CurveSource.Of(boundary);
        var fitSource = SurfaceSource.FromPieces(pieces, surface);
        surface.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
        double[] ts = Cuts(t0, t1, source.Breaks(t0, t1), Enumerable.Range(1, 31).Select(k => t0 + (t1 - t0) * k / 32));
        var context = new BoundaryContext(source, fitSource, foot, (u0, u1, v0, v1), Allowance(Scale(pieces.Select(p => p.Patch)), 0));
        var feet = ts.Select(t => context.Foot(t)).ToArray();
        if (feet.All(f => f is null))
        {
            return new FitProof(FitVerdict.Unconfirmed, double.PositiveInfinity, 0);
        }

        // a sample without a foot borrows its neighbour's: any point of the surface bounds the distance
        for (int i = 0; i < feet.Length; i++)
        {
            feet[i] ??= feet.Skip(i).FirstOrDefault(f => f is not null) ?? feet.Take(i).Last(f => f is not null);
        }

        var items = new List<Item>();
        for (int i = 0; i + 1 < ts.Length; i++)
        {
            items.Add(new BoundaryItem(context, ts[i], ts[i + 1], feet[i]!.Value, feet[i + 1]!.Value,
                                       context.Distance(ts[i], feet[i]!.Value), context.Distance(ts[i + 1], feet[i + 1]!.Value)));
        }

        return source.HasBounds
            ? Search(items, tolerance)
            : new FitProof(items.Max(i => i.Found) > tolerance ? FitVerdict.Past : FitVerdict.Unconfirmed, double.PositiveInfinity, items.Max(i => i.Found));
    }

    private static FitProof OfCurve(CurveSource source, List<CurvePiece> fit, int dim, double a, double b, int first, int count,
                                    double tolerance, Action<double, int, double[]> fitValue)
    {
        try
        {
            return ProveCurve(source, fit, dim, a, b, first, count, tolerance, fitValue);
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            // a point of the source its adaptor couldn't give: nothing proved
            return new FitProof(FitVerdict.Unconfirmed, double.PositiveInfinity, 0);
        }
    }

    private static FitProof ProveCurve(CurveSource source, List<CurvePiece> fit, int dim, double a, double b, int first, int count,
                                       double tolerance, Action<double, int, double[]> fitValue)
    {
        double[] cuts = Cuts(a, b, source.Breaks(a, b), fit.SelectMany(p => new[] { p.A, p.B }));
        if (source.Exact is { } exact)
        {
            return ExactCurve(exact, fit, dim, cuts, first, count, tolerance, source.Mismatch);
        }

        var fitSource = CurveSource.FromPieces(fit, dim, fitValue);
        var context = new CurveContext(source, fitSource, dim, first, count, Allowance(Scale(fit.Select(p => p.Patch)), 0));
        if (!source.HasBounds)
        {
            // what the samples find, at every break and eight between: a lower bound, never a proof of within
            var samples = cuts.SelectMany((t, i) => i + 1 < cuts.Length
                                              ? Enumerable.Range(0, 9).Select(k => t + (cuts[i + 1] - t) * k / 9)
                                              : [t]).ToArray();
            return Unbounded(samples.Length, k => context.Distance(samples[k]), tolerance);
        }

        var items = new List<Item>();
        double previous = context.Distance(cuts[0]);
        for (int i = 0; i + 1 < cuts.Length; i++)
        {
            double next = context.Distance(cuts[i + 1]);
            items.Add(new CurveItem(context, cuts[i], cuts[i + 1], previous, next));
            previous = next;
        }
        return Search(items, tolerance);
    }

    private static FitProof Unbounded(int count, Func<int, double> distance, double tolerance)
    {
        double found = 0;
        for (int k = 0; k < count; k++)
        {
            found = Math.Max(found, distance(k));
        }
        return new FitProof(found > tolerance ? FitVerdict.Past : FitVerdict.Unconfirmed, double.PositiveInfinity, found);
    }

    // The sorted distinct parameters in [a, b] at which either side's pieces change, a and b included
    private static double[] Cuts(double a, double b, IEnumerable<double> one, IEnumerable<double> other) =>
        [.. one.Concat(other).Where(t => t > a && t < b).Append(a).Append(b).Distinct().Order()];

    private static double Scale(IEnumerable<BernsteinPatch> patches) => BezierPieces.Scale(patches);

    // What rounding can add to a bound worked from coefficients of this size and degree
    private static double Allowance(double scale, int degree) => (1e-13 + 2e-14 * degree) * (1 + scale);

    // The piece of a sorted list holding [a, b]
    private static CurvePiece Holding(List<CurvePiece> pieces, double a, double b)
    {
        double mid = 0.5 * (a + b);
        int lo = 0, hi = pieces.Count - 1;
        while (lo < hi)
        {
            int m = (lo + hi + 1) / 2;
            if (pieces[m].A <= mid)
            {
                lo = m;
            }
            else
            {
                hi = m - 1;
            }
        }
        return pieces[lo];
    }

    private static FitProof ExactCurve(List<CurvePiece> source, List<CurvePiece> fit, int dim, double[] cuts, int first, int count,
                                       double tolerance, double mismatch)
    {
        bool polynomial = BezierPieces.ArePolynomial(source.Select(p => p.Patch)) && BezierPieces.ArePolynomial(fit.Select(p => p.Patch));
        int degree = source.Max(p => p.Patch.Nu) + fit.Max(p => p.Patch.Nu);
        double allowance = Allowance(Math.Max(Scale(source.Select(p => p.Patch)), Scale(fit.Select(p => p.Patch))), degree) + mismatch;
        var items = new List<Item>();
        for (int i = 0; i + 1 < cuts.Length; i++)
        {
            double a = cuts[i], b = cuts[i + 1];
            CurvePiece s = Holding(source, a, b), f = Holding(fit, a, b);
            if (a < s.A || b > s.B || a < f.A || b > f.B)
            {
                // a part of the fit the source doesn't cover: nothing to prove it by
                return new FitProof(FitVerdict.Unconfirmed, double.PositiveInfinity, 0);
            }

            var (d, w) = Difference(CurveSource.Restrict(s, a, b), CurveSource.Restrict(f, a, b), dim, first, count, polynomial);
            items.Add(new ExactItem(d, w, count, allowance));
        }
        return Search(items, tolerance);
    }

    // The difference of two homogeneous patches over the same box, in Bernstein form: for polynomials, the difference of
    // their points at a common degree; otherwise the numerator A w_F − F w_A over the weight w_A w_F
    private static (BernsteinPatch D, BernsteinPatch? W) Difference(BernsteinPatch s, BernsteinPatch f, int dim, int first, int count, bool polynomial)
    {
        if (polynomial)
        {
            int nu = Math.Max(s.Nu, f.Nu), nv = Math.Max(s.Nv, f.Nv);
            var a = s.ElevatedU(nu - s.Nu).ElevatedV(nv - s.Nv).Part(first, count);
            var b = f.ElevatedU(nu - f.Nu).ElevatedV(nv - f.Nv).Part(first, count);
            return (Minus(a, b), null);
        }

        BernsteinPatch ws = s.Part(dim, 1), wf = f.Part(dim, 1);
        return (Minus(s.Part(first, count).Times(wf), f.Part(first, count).Times(ws)), ws.Times(wf));
    }

    private static BernsteinPatch Minus(BernsteinPatch a, BernsteinPatch b)
    {
        var c = new double[a.C.Length];
        for (int i = 0; i < c.Length; i++)
        {
            c[i] = a.C[i] - b.C[i];
        }
        return new BernsteinPatch(a.Nu, a.Nv, a.Stride, c);
    }

    private static FitProof ExactSurface(List<SurfacePiece> source, List<SurfacePiece> fit, double[] us, double[] vs, double tolerance,
                                         double mismatch)
    {
        bool polynomial = BezierPieces.ArePolynomial(source.Select(p => p.Patch)) && BezierPieces.ArePolynomial(fit.Select(p => p.Patch));
        int degree = source.Max(p => p.Patch.Nu + p.Patch.Nv) + fit.Max(p => p.Patch.Nu + p.Patch.Nv);
        double allowance = Allowance(Math.Max(Scale(source.Select(p => p.Patch)), Scale(fit.Select(p => p.Patch))), degree) + mismatch;
        var sourceGrid = new PatchGrid(source);
        var fitGrid = new PatchGrid(fit);
        var items = new List<Item>();
        for (int i = 0; i + 1 < us.Length; i++)
        {
            for (int j = 0; j + 1 < vs.Length; j++)
            {
                double a = us[i], b = us[i + 1], c = vs[j], d = vs[j + 1];
                if (sourceGrid.Holding(a, b, c, d) is not { } s || fitGrid.Holding(a, b, c, d) is not { } f)
                {
                    return new FitProof(FitVerdict.Unconfirmed, double.PositiveInfinity, 0);
                }

                var (diff, w) = Difference(SurfaceSource.Restrict(s, a, b, c, d), SurfaceSource.Restrict(f, a, b, c, d), 3, 0, 3, polynomial);
                items.Add(new ExactItem(diff, w, 3, allowance));
            }
        }
        return Search(items, tolerance);
    }

    // The patches of a surface, found by the box they hold
    private sealed class PatchGrid
    {
        private readonly double[] _u;
        private readonly double[] _v;
        private readonly SurfacePiece?[,] _cells;

        public PatchGrid(List<SurfacePiece> pieces)
        {
            _u = [.. pieces.Select(p => p.U0).Distinct().Order()];
            _v = [.. pieces.Select(p => p.V0).Distinct().Order()];
            _cells = new SurfacePiece?[_u.Length, _v.Length];
            foreach (var p in pieces)
            {
                _cells[Array.BinarySearch(_u, p.U0), Array.BinarySearch(_v, p.V0)] = p;
            }
        }

        public SurfacePiece? Holding(double a, double b, double c, double d)
        {
            int i = Index(_u, 0.5 * (a + b)), j = Index(_v, 0.5 * (c + d));
            return i >= 0 && j >= 0 && _cells[i, j] is { } p && p.U0 <= a && b <= p.U1 && p.V0 <= c && d <= p.V1 ? p : null;
        }

        private static int Index(double[] starts, double t)
        {
            int k = Array.BinarySearch(starts, t);
            return k >= 0 ? k : ~k - 1;
        }
    }

    private static FitProof GenericSurface(SurfaceSource source, SurfaceSource fit, double[] us, double[] vs, double tolerance)
    {
        var context = new SurfaceContext(source, fit, Allowance(Scale(fit.Exact!.Select(p => p.Patch)), 0));
        var e = new double[us.Length, vs.Length];
        for (int i = 0; i < us.Length; i++)
        {
            for (int j = 0; j < vs.Length; j++)
            {
                e[i, j] = context.Distance(us[i], vs[j]);
            }
        }

        var items = new List<Item>();
        for (int i = 0; i + 1 < us.Length; i++)
        {
            for (int j = 0; j + 1 < vs.Length; j++)
            {
                items.Add(new SurfaceItem(context, us[i], us[i + 1], vs[j], vs[j + 1], e[i, j], e[i + 1, j], e[i, j + 1], e[i + 1, j + 1]));
            }
        }
        return Search(items, tolerance);
    }

    // Branch and bound: the interval whose bound is largest is halved until the largest bound is within the tolerance or
    // a point is found past it, and then until the bound is close to what was found or the budget is spent
    private static FitProof Search(List<Item> items, double tolerance)
    {
        if (items.Count == 0)
        {
            return new FitProof(FitVerdict.Unconfirmed, double.PositiveInfinity, 0);
        }

        var queue = new PriorityQueue<Item, double>(items.Count * 2);
        double found = 0;
        foreach (var item in items)
        {
            queue.Enqueue(item, -item.Upper);
            found = Math.Max(found, item.Found);
        }

        int splits = 0, settled = -1, budget = Math.Max(Budget, BudgetPerInterval * items.Count);
        double slack = 1e-3 * tolerance;
        while (true)
        {
            Item top = queue.Peek();
            double upper = top.Upper;
            bool decided = upper <= tolerance || found > tolerance;
            if (decided && settled < 0)
            {
                settled = splits;
            }

            bool close = upper <= tolerance || upper <= 2 * found + slack;
            if ((decided && (close || splits - settled >= TightBudget)) || splits >= budget)
            {
                break;
            }

            if (top.Split() is not { } children)
            {
                // an interval too small to halve: its bound is what it is
                break;
            }

            queue.Dequeue();
            foreach (var child in children)
            {
                queue.Enqueue(child, -child.Upper);
                found = Math.Max(found, child.Found);
            }
            splits++;
        }

        s_halvings = splits;
        double bound = Math.Max(queue.Peek().Upper, found);
        return new FitProof(bound <= tolerance ? FitVerdict.Within : found > tolerance ? FitVerdict.Past : FitVerdict.Unconfirmed, bound, found);
    }

    // An interval or box of the search: a proved bound on the distance over it, the largest distance found at its
    // corners, and its halves
    private abstract class Item
    {
        public double Upper { get; protected init; }

        public double Found { get; protected init; }

        public abstract Item[]? Split();

        protected static double Checked(double bound) => double.IsNaN(bound) ? double.PositiveInfinity : bound;

        protected static bool Splittable(double a, double b) => b - a > 1e-14 * Math.Max(1, Math.Max(Math.Abs(a), Math.Abs(b)));
    }

    // The difference of two Bernstein patches over a box of the unit square: bounded by its coefficients, found at its
    // corners, where a Bernstein patch takes its corner coefficients' values
    private sealed class ExactItem : Item
    {
        private readonly BernsteinPatch _d;
        private readonly BernsteinPatch? _w;
        private readonly int _count;
        private readonly double _allowance;
        private readonly int _depth;

        public ExactItem(BernsteinPatch d, BernsteinPatch? w, int count, double allowance, int depth = 0)
        {
            (_d, _w, _count, _allowance, _depth) = (d, w, count, allowance, depth);
            double least = w?.Min(0) ?? 1;
            Upper = least > 0 ? Checked(d.MaxNorm(count) / least + allowance) : double.PositiveInfinity;
            double corner = 0;
            foreach (var (i, j) in (ReadOnlySpan<(int, int)>)[(0, 0), (d.Nu, 0), (0, d.Nv), (d.Nu, d.Nv)])
            {
                double sq = 0;
                int at = d.At(i, j);
                for (int m = 0; m < count; m++)
                {
                    sq += d.C[at + m] * d.C[at + m];
                }
                double weight = w is null ? 1 : w.C[w.At(i, j)];
                corner = Math.Max(corner, Math.Sqrt(sq) / weight);
            }
            Found = corner;
        }

        public override Item[]? Split()
        {
            // a box of the unit square halved 50 times is below what doubles can tell apart
            if (_depth > 50)
            {
                return null;
            }

            var (vu, vv) = _d.Variation(_count);
            bool inU = _d.Nv == 0 || vu >= vv;
            var (l, r) = inU ? _d.SplitU(0.5) : _d.SplitV(0.5);
            var (wl, wr) = _w is null ? (null, null) : inU ? _w.SplitU(0.5) : _w.SplitV(0.5);
            return [new ExactItem(l, wl, _count, _allowance, _depth + 1), new ExactItem(r, wr, _count, _allowance, _depth + 1)];
        }
    }

    private sealed class CurveContext(CurveSource source, CurveSource fit, int dim, int first, int count, double allowance)
    {
        // Over [a, b], the largest the distance can be: where the source is a line or conic, by its linear equation, as
        // |e''| ≤ sup|L(P)| + |K| sup|e| gives sup|e| ≤ (max(|e(a)|, |e(b)|) + h²/8 sup|L(P)|) / (1 − |K| h²/8), L(P) a
        // polynomial in the fit's parameter, with nothing of the source's subdivided; otherwise by the derivatives' bounds
        public double Upper(double a, double b, double ea, double eb)
        {
            double found = Math.Max(ea, eb), h = b - a;
            if (source.Equation is { } equation && fit.EquationBound(a, b, equation) is { } l)
            {
                double q = Math.Abs(equation.K) * h * h / 8;
                if (q < 0.5)
                {
                    return (found + h * h / 8 * l + allowance) / (1 - q);
                }
            }
            return found + Term(a, b) + allowance;
        }

        private readonly double[] _p = new double[dim];
        private readonly double[] _q = new double[dim];
        private readonly double[] _sup = new double[5];

        public double Allowance => allowance;

        public double Distance(double t)
        {
            source.Value(t, _p);
            fit.Value(t, _q);
            double sq = 0;
            for (int m = first; m < first + count; m++)
            {
                sq += (_p[m] - _q[m]) * (_p[m] - _q[m]);
            }
            return Math.Sqrt(sq);
        }

        // What the interpolant of the ends' distances can be off by over [a, b], h²/8 sup|e''|, with sup|e''| bounded three
        // ways, the least taken: the sum of both sides' bounds; e'' at the middle, worked, plus h/2 times the sum of their
        // bounds on the third derivative; and e'' and e''' at the middle plus h²/8 times the sum of their bounds on the
        // fourth. Where the fit follows the curve, the last two shrink as h³ and h⁴, so a tight tolerance needs far fewer
        // halvings (an offset asked for 1e-7 spent 250,000 on the sum alone)
        public double Term(double a, double b)
        {
            double h = b - a;
            source.Bound(a, b, _sup);
            double s2 = _sup[2], s3 = _sup[3], s4 = _sup[4];
            fit.Bound(a, b, _sup);
            double second = s2 + _sup[2], third = s3 + _sup[3], fourth = s4 + _sup[4];
            double mid = 0.5 * (a + b);
            if (double.IsFinite(third) && DerivativesAt(mid, 2) is { } e2)
            {
                second = Math.Min(second, e2 + 0.5 * h * third);
                if (double.IsFinite(fourth) && DerivativesAt(mid, 3) is { } e3)
                {
                    second = Math.Min(second, e2 + 0.5 * h * e3 + h * h / 8 * fourth);
                }
            }
            return h * h / 8 * second;
        }

        // The size of the difference of both sides' derivatives of the order at t, with what its rounding may add; null
        // where the source can't give its own there
        private double? DerivativesAt(double t, int order)
        {
            try
            {
                source.Derivative(t, order, _p);
                fit.Derivative(t, order, _q);
            }
            catch (Exception e) when (Refusal.IsFailure(e))
            {
                return null;
            }

            double sq = 0, size = 0;
            for (int m = first; m < first + count; m++)
            {
                sq += (_p[m] - _q[m]) * (_p[m] - _q[m]);
                size = Math.Max(size, Math.Max(Math.Abs(_p[m]), Math.Abs(_q[m])));
            }
            return Math.Sqrt(sq) + 1e-12 * size;
        }
    }

    private sealed class CurveItem : Item
    {
        private readonly CurveContext _context;
        private readonly double _a, _b, _ea, _eb;

        public CurveItem(CurveContext context, double a, double b, double ea, double eb)
        {
            (_context, _a, _b, _ea, _eb) = (context, a, b, ea, eb);
            Upper = Checked(context.Upper(a, b, ea, eb));
            Found = Math.Max(ea, eb);
        }

        public override Item[]? Split()
        {
            if (!Splittable(_a, _b))
            {
                return null;
            }

            double m = 0.5 * (_a + _b), em = _context.Distance(m);
            return [new CurveItem(_context, _a, m, _ea, em), new CurveItem(_context, m, _b, em, _eb)];
        }
    }

    private sealed class SurfaceContext(SurfaceSource source, SurfaceSource fit, double allowance)
    {
        private readonly double[] _source = new double[SurfaceSource.Bounds];
        private readonly double[] _fit = new double[SurfaceSource.Bounds];

        public double Allowance => allowance;

        public double Distance(double u, double v) => source.Value(u, v).DistanceTo(fit.Value(u, v));

        // Over the box, the largest the distance can be, and whether halving it in u helps most: where the source is an
        // elementary surface, by its equations along u and v, as for a curve, |e_uu| ≤ sup|L_u(P)| + |K_u| sup|e|, and
        // sup|e| ≤ (the corners' largest + hu²/8 sup|L_u| + hv²/8 sup|L_v|) / (1 − (|K_u| hu² + |K_v| hv²)/8);
        // otherwise by the derivatives' bounds
        public (double Upper, bool InU) Bound(double u0, double u1, double v0, double v1, double found)
        {
            double hu = u1 - u0, hv = v1 - v0;
            if (source.Equations is { } e && fit.EquationBound(u0, u1, v0, v1, e.U, true) is { } lu
                && fit.EquationBound(u0, u1, v0, v1, e.V, false) is { } lv)
            {
                double q = (Math.Abs(e.U.K) * hu * hu + Math.Abs(e.V.K) * hv * hv) / 8;
                if (q < 0.5)
                {
                    double tu = hu * hu / 8 * (lu + Math.Abs(e.U.K) * found), tv = hv * hv / 8 * (lv + Math.Abs(e.V.K) * found);
                    return ((found + hu * hu / 8 * lu + hv * hv / 8 * lv + allowance) / (1 - q), tu >= tv);
                }
            }

            var (uu, vv) = Second(u0, u1, v0, v1);
            double su = hu * hu / 8 * uu, sv = hv * hv / 8 * vv;
            return (found + su + sv + allowance, su >= sv);
        }

        // sup|e_uu| and sup|e_vv| over the box, each bounded two ways, the less taken: by the sum of both sides' bounds;
        // and by e_uu (e_vv) at the middle, worked, plus half the box's sides times the sums of their bounds on e_uuu and
        // e_uuv (e_uvv and e_vvv), which shrinks with the box where the fit follows the surface
        public (double Uu, double Vv) Second(double u0, double u1, double v0, double v1)
        {
            source.Bound(u0, u1, v0, v1, _source);
            fit.Bound(u0, u1, v0, v1, _fit, second: false);
            double hu = u1 - u0, hv = v1 - v0;
            double uuu = _source[5] + _fit[5], uuv = _source[6] + _fit[6], uvv = _source[7] + _fit[7], vvv = _source[8] + _fit[8];
            double um = 0.5 * (u0 + u1), vm = 0.5 * (v0 + v1);
            double uu = double.PositiveInfinity, vv = double.PositiveInfinity;
            if (double.IsFinite(uuu + uuv + uvv + vvv) && source.SecondsAt(um, vm, out Vector3D suu, out Vector3D svv)
                && fit.SecondsAt(um, vm, out Vector3D fuu, out Vector3D fvv))
            {
                // the differences' rounding, from derivatives of this size
                double size = 1e-12 * Math.Max(Math.Max(suu.Magnitude, fuu.Magnitude), Math.Max(svv.Magnitude, fvv.Magnitude));
                uu = (suu - fuu).Magnitude + size + 0.5 * hu * uuu + 0.5 * hv * uuv;
                vv = (svv - fvv).Magnitude + size + 0.5 * hu * uvv + 0.5 * hv * vvv;
            }

            // the sums of both sides' second derivatives' bounds, where those are less (a box still large), or the third
            // aren't known
            if (!(Math.Max(uu, vv) <= 2 * Math.Min(_source[2] + _fit[2], _source[4] + _fit[4])) || !double.IsFinite(uu + vv))
            {
                fit.Bound(u0, u1, v0, v1, _fit);
                uu = Math.Min(uu, _source[2] + _fit[2]);
                vv = Math.Min(vv, _source[4] + _fit[4]);
            }
            return (uu, vv);
        }
    }

    // A box of a surface: the distance at its corners, plus the bilinear interpolant's error bound
    // hu²/8 sup|e_uu| + hv²/8 sup|e_vv|
    private sealed class SurfaceItem : Item
    {
        private readonly SurfaceContext _context;
        private readonly double _u0, _u1, _v0, _v1, _e00, _e10, _e01, _e11;
        private readonly bool _inU;

        public SurfaceItem(SurfaceContext context, double u0, double u1, double v0, double v1, double e00, double e10, double e01, double e11)
        {
            (_context, _u0, _u1, _v0, _v1, _e00, _e10, _e01, _e11) = (context, u0, u1, v0, v1, e00, e10, e01, e11);
            Found = Math.Max(Math.Max(e00, e10), Math.Max(e01, e11));
            (double upper, _inU) = context.Bound(u0, u1, v0, v1, Found);
            Upper = Checked(upper);
        }

        public override Item[]? Split()
        {
            if (_inU && Splittable(_u0, _u1))
            {
                double m = 0.5 * (_u0 + _u1), em0 = _context.Distance(m, _v0), em1 = _context.Distance(m, _v1);
                return [new SurfaceItem(_context, _u0, m, _v0, _v1, _e00, em0, _e01, em1),
                        new SurfaceItem(_context, m, _u1, _v0, _v1, em0, _e10, em1, _e11)];
            }
            if (Splittable(_v0, _v1))
            {
                double m = 0.5 * (_v0 + _v1), e0m = _context.Distance(_u0, m), e1m = _context.Distance(_u1, m);
                return [new SurfaceItem(_context, _u0, _u1, _v0, m, _e00, _e10, e0m, e1m),
                        new SurfaceItem(_context, _u0, _u1, m, _v1, e0m, e1m, _e01, _e11)];
            }
            return null;
        }
    }

    private sealed class BoundaryContext(CurveSource curve, SurfaceSource surface, Func<Point3D, (double U, double V)?> foot,
                                         (double U0, double U1, double V0, double V1) box, double allowance)
    {
        private readonly double[] _p = new double[3];
        private readonly double[] _c = new double[5];
        private readonly double[] _s = new double[SurfaceSource.Bounds];

        public double Allowance => allowance;

        public Point3D Point(double t)
        {
            curve.Value(t, _p);
            return new Point3D(_p[0], _p[1], _p[2]);
        }

        public (double U, double V)? Foot(double t) =>
            foot(Point(t)) is { } q ? (Math.Clamp(q.U, box.U0, box.U1), Math.Clamp(q.V, box.V0, box.V1)) : null;

        public double Distance(double t, (double U, double V) q) => Point(t).DistanceTo(surface.Value(q.U, q.V));

        // sup |e''| over [a, b] times h²/8, e(t) = C(t) − S(q(t)) with q straight from qa to qb:
        // h²/8 |C''| + (|Suu| du² + 2|Suv| |du dv| + |Svv| dv²)/8
        public double Term(double a, double b, (double U, double V) qa, (double U, double V) qb)
        {
            curve.Bound(a, b, _c);
            surface.Bound(Math.Min(qa.U, qb.U), Math.Max(qa.U, qb.U), Math.Min(qa.V, qb.V), Math.Max(qa.V, qb.V), _s);
            double du = qb.U - qa.U, dv = qb.V - qa.V, h = b - a;
            double ss = (du == 0 ? 0 : _s[2] * du * du) + (du == 0 || dv == 0 ? 0 : 2 * _s[3] * Math.Abs(du * dv)) + (dv == 0 ? 0 : _s[4] * dv * dv);
            return h * h / 8 * _c[2] + ss / 8;
        }
    }

    private sealed class BoundaryItem : Item
    {
        private readonly BoundaryContext _context;
        private readonly double _a, _b, _ea, _eb;
        private readonly (double U, double V) _qa, _qb;

        public BoundaryItem(BoundaryContext context, double a, double b, (double U, double V) qa, (double U, double V) qb, double ea, double eb)
        {
            (_context, _a, _b, _qa, _qb, _ea, _eb) = (context, a, b, qa, qb, ea, eb);
            Upper = Checked(Math.Max(ea, eb) + context.Term(a, b, qa, qb) + context.Allowance);
            Found = Math.Max(ea, eb);
        }

        public override Item[]? Split()
        {
            if (!Splittable(_a, _b))
            {
                return null;
            }

            double m = 0.5 * (_a + _b);
            var qm = _context.Foot(m) ?? (0.5 * (_qa.U + _qb.U), 0.5 * (_qa.V + _qb.V));
            double em = _context.Distance(m, qm);
            return [new BoundaryItem(_context, _a, m, _qa, qm, _ea, em), new BoundaryItem(_context, m, _b, qm, _qb, em, _eb)];
        }
    }
}
