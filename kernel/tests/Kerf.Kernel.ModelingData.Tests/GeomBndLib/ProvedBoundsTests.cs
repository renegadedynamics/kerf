// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// K-40b's core (docs/optimal-box-design.md, PR 1): proved boxes of B-spline and Bézier surfaces, offsets of them and
/// curves, over whole ranges or a region of them. Each box must hold a dense sample of what it bounds, and be tight (each
/// side within ε of an evaluated point) or say it isn't. The sweep runs periodic and open, rational (weights 0.01 to 100)
/// and plain, degrees 1 to 7 and 25, every multiplicity up to C0 creases, across seams and past a period, tiny ranges,
/// and coordinates at 1e5 and 1e-3; the folded offset in both parametrisations; and a region (a disc) of the parameters.
/// </summary>
public class ProvedBoundsTests(ITestOutputHelper output)
{
    private const double Eps = 1e-7;

    // A weight from 0.01 to 100, its logarithm even
    private static double Weight(Random rng) => Math.Pow(10, -2 + 4 * rng.NextDouble());

    // A B-spline surface: U periodic or not, of degree p with interior multiplicity m over `spans` spans; V of degree q, open,
    // 2 spans; poles a wavy sheet (or, periodic, a wavy ring) scaled by `scale` and moved by `shift`
    private static BSplineSurface Surface(int seed, bool uPeriodic, int p, int m, int q, bool rational, double scale = 1,
                                          double shift = 0, bool vPeriodic = false, int spans = 4)
    {
        var rng = new Random(seed);
        m = Math.Min(m, p);
        // A periodic B-spline needs more poles than its degree
        if (uPeriodic)
        {
            spans = Math.Max(spans, p + 2);
        }
        var uKnots = Enumerable.Range(0, spans + 1).Select(i => i + (i > 0 && i < spans ? 0.3 * (rng.NextDouble() - 0.5) : 0)).ToArray();
        int[] uMults = uPeriodic ? [.. Enumerable.Repeat(m, spans + 1)] : [p + 1, .. Enumerable.Repeat(m, spans - 1), p + 1];
        int nu = uPeriodic ? m * spans : uMults.Sum() - p - 1;
        int vSpans = 2;
        var vKnots = new double[] { 0, 0.6, 1.5 };
        int mv = vPeriodic ? Math.Max(1, q - 1) : 1;
        int[] vMults = vPeriodic ? [mv, mv, mv] : [q + 1, 1, q + 1];
        int nv = vPeriodic ? mv * vSpans : vMults.Sum() - q - 1;
        var poles = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                double a = 2 * Math.PI * i / nu, b = 2 * Math.PI * j / nv;
                double r = 3 + 2 * rng.NextDouble();
                Point3D pt = uPeriodic
                    ? new Point3D(r * Math.Cos(a), r * Math.Sin(a), vPeriodic ? 2 * Math.Sin(b) + rng.NextDouble() : 4.0 * j / nv + rng.NextDouble())
                    : new Point3D(5.0 * i / nu + 0.5 * rng.NextDouble(), 5.0 * j / nv + 0.5 * rng.NextDouble(), 3 * (rng.NextDouble() - 0.5));
                poles[i * nv + j] = new Point3D(shift + scale * pt.X, shift + scale * pt.Y, shift + scale * pt.Z);
                weights[i * nv + j] = rational ? Weight(rng) : 1;
            }
        }
        return new BSplineSurface(new Grid<Point3D>(poles, nu, nv), uKnots, vKnots, uMults, vMults, p, q, uPeriodic, vPeriodic,
                                  rational ? new Grid<double>(weights, nu, nv) : default);
    }

    // The box of a dense grid of the surface's (or its offset's) points over [u1, u2] × [v1, v2], within `inside` if given
    private static (double[] Lo, double[] Hi) Samples(Func<double, double, Point3D> at, double u1, double u2, double v1, double v2,
                                                     int n = 121, Func<double, double, bool>? inside = null)
    {
        var lo = new[] { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity };
        var hi = new[] { double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity };
        // A curve (v1 = v2) is sampled along u alone
        int m = v2 > v1 ? n : 0;
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= m; j++)
            {
                double u = u1 + (u2 - u1) * i / n, v = m == 0 ? v1 : v1 + (v2 - v1) * j / m;
                if (inside is not null && !inside(u, v))
                {
                    continue;
                }
                Point3D p = at(u, v);
                double[] c = [p.X, p.Y, p.Z];
                for (int k = 0; k < 3; k++)
                {
                    lo[k] = Math.Min(lo[k], c[k]);
                    hi[k] = Math.Max(hi[k], c[k]);
                }
            }
        }
        return (lo, hi);
    }

    // How far the box falls short of the samples (positive: short), and how far it reaches past them at most
    private static (double Short, double Past) Compare(ProvedBox box, (double[] Lo, double[] Hi) samples)
    {
        int d = box.Dimension;
        double shortBy = double.NegativeInfinity, past = 0;
        for (int k = 0; k < d; k++)
        {
            shortBy = Math.Max(shortBy, Math.Max(box.Outer[k] - samples.Lo[k], samples.Hi[k] - box.Outer[d + k]));
            past = Math.Max(past, Math.Max(samples.Lo[k] - box.Outer[k], box.Outer[d + k] - samples.Hi[k]));
        }
        return (shortBy, past);
    }

    // Inner lies within outer, and a tight side's gap is within ε
    private static void Consistent(ProvedBox box, string what)
    {
        int d = box.Dimension;
        for (int side = 0; side < 2 * d; side++)
        {
            double gap = box.Gap(side);
            Assert.True(gap >= -1e-12, $"{what}: side {side}'s inner {box.Inner[side]} lies past its outer {box.Outer[side]}");
            if (box.Tight[side])
            {
                Assert.True(gap <= Eps + box.Allowance + 1e-15, $"{what}: side {side} is called tight with a gap of {gap}");
            }
        }
    }

    // Each side's inner bound is reached by the surface (or offset) at the parameters the search gives for it
    private static void Reached(ProvedBox box, Func<double, double, Point3D> at, string what)
    {
        int d = box.Dimension;
        for (int side = 0; side < 2 * d; side++)
        {
            double[] uv = box.InnerAt[side];
            Assert.False(double.IsNaN(uv[0]), $"{what}: side {side} has no point");
            Point3D p = at(uv[0], uv[1]);
            double c = (side % d) switch { 0 => p.X, 1 => p.Y, _ => p.Z };
            Assert.True(Math.Abs(c - box.Inner[side]) <= 1e-9 * Math.Max(1, Math.Abs(c)),
                        $"{what}: side {side}'s inner {box.Inner[side]} isn't the point at ({uv[0]}, {uv[1]}), {c}");
        }
    }

    [Fact]
    public void A_sweep_of_spline_surfaces_is_held_and_tight()
    {
        int cases = 0, loose = 0;
        double worstShort = double.NegativeInfinity, worstPast = 0, totalPieces = 0;
        foreach (bool periodic in new[] { false, true })
        {
            foreach (int p in new[] { 1, 2, 3, 5, 7 })
            {
                foreach (int m in new[] { 1, p })
                {
                    foreach (bool rational in new[] { false, true })
                    {
                        foreach (int q in new[] { 1, 3 })
                        {
                            BSplineSurface s = Surface(1000 * p + 10 * m + q + (periodic ? 7 : 0), periodic, p, m, q, rational);
                            double period = periodic ? Math.Max(4, p + 2) : 4;
                            var ranges = periodic
                                ? new[] { (0.3, 0.6 * period, "inside"), (period - 0.8, period + 0.7, "across"), (-0.4, period + 0.4, "past a period"),
                                          (period + 1.3, period + 2.1, "a period on") }
                                : [(0.0, 4.0, "whole"), (0.7, 2.9, "inside")];
                            foreach (var (u1, u2, name) in ranges)
                            {
                                double v1 = 0.2, v2 = 1.3;
                                string what = $"{(periodic ? "periodic" : "open")} d{p} m{m} q{q} {(rational ? "rational" : "plain")} {name}";
                                ProvedBox? box = ProvedBounds.Surface(s, u1, u2, v1, v2);
                                Assert.True(box is not null, $"{what}: no box");
                                var (shortBy, past) = Compare(box!, Samples((u, v) => s.Value(u, v), u1, u2, v1, v2));
                                Consistent(box!, what);
                                Assert.True(shortBy <= 1e-12, $"{what}: short of its points by {shortBy}");
                                // Far past the grid's points is a spike between them (a pole of weight 0.01 is reached only
                                // in a sliver of parameters), never a box called tight on points that aren't the surface's:
                                // each side's inner bound is the surface evaluated where the search says it was found
                                Reached(box!, (u, v) => s.Value(u, v), what);
                                cases++;
                                loose += box!.IsTight ? 0 : 1;
                                worstShort = Math.Max(worstShort, shortBy);
                                worstPast = Math.Max(worstPast, past);
                                totalPieces += box.Pieces;
                                if (!box.IsTight)
                                {
                                    output.WriteLine($"{what}: not tight, gaps {string.Join(", ", Enumerable.Range(0, 6).Select(i => box.Gap(i).ToString("G3")))}, {box.Pieces} pieces");
                                }
                            }
                        }
                    }
                }
            }
        }
        output.WriteLine($"{cases} boxes, {loose} not tight; most short {worstShort:G3}, most past the samples {worstPast:G3}; {totalPieces / cases:F0} pieces a box");
        Assert.Equal(0, loose);
    }

    [Fact]
    public void Both_directions_periodic_with_extreme_weights_is_held()
    {
        foreach (int seed in new[] { 1, 2, 3, 4, 5 })
        {
            BSplineSurface s = Surface(seed, uPeriodic: true, 3, 2, 3, rational: true, vPeriodic: true);
            foreach (var (u1, u2, v1, v2) in new[] { (0.0, 4.0, 0.0, 1.5), (3.5, 4.6, 1.2, 1.9), (-1.0, 4.2, -0.3, 1.4) })
            {
                ProvedBox box = ProvedBounds.Surface(s, u1, u2, v1, v2)!;
                Assert.NotNull(box);
                var (shortBy, _) = Compare(box, Samples((u, v) => s.Value(u, v), u1, u2, v1, v2));
                Consistent(box, $"seed {seed}");
                Assert.True(shortBy <= 1e-12, $"seed {seed} [{u1}, {u2}] × [{v1}, {v2}]: short by {shortBy}");
                Assert.True(box.IsTight, $"seed {seed}: not tight");
            }
        }
    }

    // The kernel's highest degree, 25, as a Bézier surface and curve
    [Fact]
    public void Degree_25_is_held_and_tight()
    {
        var rng = new Random(25);
        int n = 26;
        var poles = new Point3D[n * 3];
        var weights = new double[n * 3];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                poles[i * 3 + j] = new Point3D(i + rng.NextDouble(), j + rng.NextDouble(), 10 * (rng.NextDouble() - 0.5));
                weights[i * 3 + j] = 0.5 + rng.NextDouble();
            }
        }
        var surface = new BezierSurface(new Grid<Point3D>(poles, n, 3), new Grid<double>(weights, n, 3));
        ProvedBox box = ProvedBounds.Surface(surface, 0, 1, 0, 1)!;
        var (shortBy, _) = Compare(box, Samples((u, v) => surface.Value(u, v), 0, 1, 0, 1, 300));
        Consistent(box, "degree 25 surface");
        Reached(box, (u, v) => surface.Value(u, v), "degree 25 surface");
        Assert.True(shortBy <= 1e-12, $"short by {shortBy}");
        Assert.True(box.IsTight);
        output.WriteLine($"degree 25 surface: {box.Pieces} pieces");

        var curve = new BezierCurve3D([.. Enumerable.Range(0, n).Select(i => poles[i * 3])], [.. Enumerable.Range(0, n).Select(i => Weight(rng))]);
        ProvedBox cbox = ProvedBounds.Curve(curve, 0, 1)!;
        var samples = Samples((u, _) => curve.Value(u), 0, 1, 0, 0, 20000);
        Assert.True(Compare(cbox, samples).Short <= 1e-12);
        Assert.True(cbox.IsTight);
        Consistent(cbox, "degree 25 curve");
    }

    // The folded offset: S = (u, b·v, 5u²) offset by r = 0.5 over u in [0.10, 0.18] folds (its radius of curvature reaches r);
    // its least x, -0.26688 at u = 0.1387, lies inside, where neither the edges nor the basis's critical points are. Rev 2's
    // curvature bound passed it as regular when b = 100 (the review's kappa_rev2.py); the bound used holds whatever b is
    [Theory]
    [InlineData(1.0, 0.5)]
    [InlineData(100.0, 0.5)]
    [InlineData(1.0, -0.5)]
    [InlineData(100.0, -0.5)]
    [InlineData(1.0, 0.01)]
    [InlineData(100.0, -0.01)]
    public void The_folded_offset_is_held_in_either_parametrisation(double b, double r)
    {
        // Degree 2 in u (z = 5u² exactly), 1 in v
        var poles = new Point3D[] { new(0, 0, 0), new(0, b, 0), new(0.5, 0, 0), new(0.5, b, 0), new(1, 0, 5), new(1, b, 5) };
        var basis = new BezierSurface(new Grid<Point3D>(poles, 3, 2));
        Point3D At(double u, double v)
        {
            Point3D s = basis.Value(u, v);
            double n = Math.Sqrt(1 + 100 * u * u);
            return new Point3D(s.X - r * 10 * u / n, s.Y, s.Z + r / n);
        }
        ProvedBox box = ProvedBounds.Surface(basis, 0.10, 0.18, 0, 1, offset: r)!;
        Assert.NotNull(box);
        var samples = Samples(At, 0.10, 0.18, 0, 1, 2000);
        var (shortBy, past) = Compare(box, samples);
        Consistent(box, $"b {b} r {r}");
        Reached(box, At, $"b {b} r {r}");
        output.WriteLine($"b {b}, r {r}: x from {box.Outer[0]:G8} (points {samples.Lo[0]:G8}), {box.Pieces} pieces, tight {box.IsTight}, past {past:G3}");
        Assert.True(shortBy <= 1e-12, $"short by {shortBy}");
        if (b == 1.0 && r == 0.5)
        {
            Assert.True(box.Outer[0] <= -0.26688, $"x min {box.Outer[0]} misses the fold's -0.26688");
        }
    }

    // A regular offset of a periodic surface, both ways, is held, and tight where the surface isn't rational with extreme
    // weights (whose curvature bound, through the weights' powers, proves the offset regular only on small pieces)
    [Theory]
    [InlineData(0.05, false)]
    [InlineData(-0.05, false)]
    [InlineData(0.05, true)]
    [InlineData(-0.05, true)]
    public void A_regular_offset_is_held_and_tight(double r, bool rational)
    {
        BSplineSurface s = Surface(77, uPeriodic: true, 3, 1, 2, rational);
        var offset = new OffsetSurface(s, r);
        ProvedBox box = ProvedBounds.Surface(s, 0.4, 3.1, 0.2, 1.3, offset: r)!;
        var (shortBy, past) = Compare(box, Samples((u, v) => offset.Value(u, v), 0.4, 3.1, 0.2, 1.3));
        Consistent(box, $"r {r}");
        Reached(box, (u, v) => offset.Value(u, v), $"r {r}");
        output.WriteLine($"r {r}, rational {rational}: {box.Pieces} pieces, tight {box.IsTight}, past {past:G3}");
        Assert.True(shortBy <= 1e-12, $"short by {shortBy}");
        if (!rational)
        {
            Assert.True(box.IsTight, "not tight");
        }
    }

    // Tiny ranges, and coordinates far from the origin or small
    [Theory]
    [InlineData(1e-6, 1, 0)]
    [InlineData(1e-9, 1, 0)]
    [InlineData(0.5, 1, 1e5)]
    [InlineData(0.5, 1e-3, 0)]
    [InlineData(1e-6, 1e-3, 1e5)]
    public void Tiny_ranges_and_far_or_small_coordinates_are_held(double width, double scale, double shift)
    {
        foreach (bool rational in new[] { false, true })
        {
            BSplineSurface s = Surface(9, uPeriodic: false, 3, 1, 3, rational, scale, shift);
            double u1 = 1.3, u2 = 1.3 + width, v1 = 0.4, v2 = 0.4 + width;
            ProvedBox box = ProvedBounds.Surface(s, u1, u2, v1, v2)!;
            Assert.NotNull(box);
            var (shortBy, _) = Compare(box, Samples((u, v) => s.Value(u, v), u1, u2, v1, v2, 40));
            Consistent(box, $"width {width} scale {scale} shift {shift}");
            Assert.True(shortBy <= 1e-12 * (1 + shift), $"width {width}, scale {scale}, shift {shift}: short by {shortBy}");
            output.WriteLine($"width {width}, scale {scale}, shift {shift}, rational {rational}: {box.Pieces} pieces, tight {box.IsTight}, allowance {box.Allowance:G3}");
        }
    }

    // A region of the parameters: a disc, its boundary not given (PR 2 gives a face's edges), so pieces across it are refined
    // by their hulls alone. The box holds the disc's points and comes within a hundredth of them; tight is PR 2's, with the
    // boundary given
    [Fact]
    public void A_disc_of_the_parameters_is_held_and_tight()
    {
        var disc = new Disc(2.0, 0.75, 0.45);
        foreach (int seed in new[] { 3, 4, 5, 6 })
        {
            BSplineSurface s = Surface(seed, uPeriodic: false, 3, 1, 3, rational: seed % 2 == 0);
            ProvedBox box = ProvedBounds.Surface(s, 0, 4, 0, 1.5, disc, budget: new ProvedBudget(Epsilon: 1e-5))!;
            var samples = Samples((u, v) => s.Value(u, v), 1.5, 2.5, 0.25, 1.25, 400, disc.Contains);
            var (shortBy, past) = Compare(box, samples);
            Assert.All(Enumerable.Range(0, 6), side => Assert.True(!box.Tight[side] || box.Gap(side) <= 1e-5 + box.Allowance));
            output.WriteLine($"disc, seed {seed}: {box.Pieces} pieces, tight {box.IsTight}, past the samples {past:G3}");
            Assert.True(shortBy <= 1e-12, $"short by {shortBy}");
            Assert.True(past <= 1e-2, $"past the disc's points by {past}: not bounded to the disc");
        }
    }

    // Curves: periodic and open, rational at extreme weights, every multiplicity, 3D and 2D
    [Fact]
    public void A_sweep_of_spline_curves_is_held_and_tight()
    {
        int loose = 0, cases = 0;
        foreach (bool periodic in new[] { false, true })
        {
            foreach (int p in new[] { 1, 2, 3, 5, 7 })
            {
                foreach (int m in new[] { 1, p })
                {
                    var rng = new Random(31 * p + m);
                    int spans = periodic ? Math.Max(6, p + 2) : 6;
                    var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i).ToArray();
                    int[] mults = periodic ? [.. Enumerable.Repeat(m, spans + 1)] : [p + 1, .. Enumerable.Repeat(m, spans - 1), p + 1];
                    int n = periodic ? m * spans : mults.Sum() - p - 1;
                    var poles3 = Enumerable.Range(0, n).Select(i => new Point3D(10 * rng.NextDouble(), 10 * rng.NextDouble(), 10 * rng.NextDouble())).ToArray();
                    var poles2 = poles3.Select(q => new Point2D(q.X, q.Y)).ToArray();
                    var w = Enumerable.Range(0, n).Select(_ => Weight(rng)).ToArray();
                    var c3 = new BSplineCurve3D(poles3, knots, mults, p, periodic, w);
                    var c2 = new BSplineCurve2D(poles2, knots, mults, p, periodic, w);
                    foreach (var (t1, t2) in periodic ? new[] { (0.5, spans - 0.5), (spans - 1.5, spans + 1.5), (-1.0, spans + 0.5) } : [(0.0, 6.0), (1.2, 4.9)])
                    {
                        ProvedBox b3 = ProvedBounds.Curve(c3, t1, t2)!;
                        ProvedBox b2 = ProvedBounds.Curve(c2, t1, t2)!;
                        var s3 = Samples((t, _) => c3.Value(t), t1, t2, 0, 0, 40000);
                        var s2l = new double[] { double.PositiveInfinity, double.PositiveInfinity };
                        var s2h = new double[] { double.NegativeInfinity, double.NegativeInfinity };
                        for (int i = 0; i <= 40000; i++)
                        {
                            Point2D q = c2.Value(t1 + (t2 - t1) * i / 40000);
                            (s2l[0], s2l[1], s2h[0], s2h[1]) = (Math.Min(s2l[0], q.X), Math.Min(s2l[1], q.Y), Math.Max(s2h[0], q.X), Math.Max(s2h[1], q.Y));
                        }
                        string what = $"{(periodic ? "periodic" : "open")} d{p} m{m} [{t1}, {t2}]";
                        Assert.True(Compare(b3, s3).Short <= 1e-12, $"{what}: 3D short by {Compare(b3, s3).Short}");
                        Assert.True(Compare(b2, (s2l, s2h)).Short <= 1e-12, $"{what}: 2D short");
                        Consistent(b3, what);
                        Consistent(b2, what);
                        loose += (b3.IsTight ? 0 : 1) + (b2.IsTight ? 0 : 1);
                        cases += 2;
                    }
                }
            }
        }
        output.WriteLine($"{cases} curve boxes, {loose} not tight");
        Assert.Equal(0, loose);
    }

    // Out of budget: still enclosing, and said not to be tight
    [Fact]
    public void A_search_out_of_budget_encloses_and_says_so()
    {
        BSplineSurface s = Surface(11, uPeriodic: true, 5, 1, 3, rational: true);
        ProvedBox box = ProvedBounds.Surface(s, 0.1, 3.9, 0.2, 1.3, budget: new ProvedBudget(MaxPieces: 8))!;
        var (shortBy, _) = Compare(box, Samples((u, v) => s.Value(u, v), 0.1, 3.9, 0.2, 1.3));
        Assert.True(shortBy <= 1e-12, $"short by {shortBy}");
        Assert.True(box.Exhausted);
        Consistent(box, "budget 8");
        Assert.False(box.IsTight);
    }

    // A ridge: a coordinate whose derivative is zero along a whole line inside the range (an exact circular arc in u, straight
    // in v, its top a line): no piece across the ridge may be dropped, however the rounding falls
    [Fact]
    public void A_ridge_is_never_dropped()
    {
        double a = Math.PI / 3;
        var poles = new[]
        {
            new Point3D(-5 * Math.Sin(a), 0, 5 * Math.Cos(a)), new Point3D(-5 * Math.Sin(a), 20, 5 * Math.Cos(a)),
            new Point3D(0, 0, 5 / Math.Cos(a)), new Point3D(0, 20, 5 / Math.Cos(a)),
            new Point3D(5 * Math.Sin(a), 0, 5 * Math.Cos(a)), new Point3D(5 * Math.Sin(a), 20, 5 * Math.Cos(a)),
        };
        var weights = new[] { 1, 1, Math.Cos(a), Math.Cos(a), 1, 1 };
        var arc = new BezierSurface(new Grid<Point3D>(poles, 3, 2), new Grid<double>(weights, 3, 2));
        foreach (var (u1, u2) in new[] { (0.0, 1.0), (0.2, 0.9), (0.49, 0.51), (0.5, 0.7) })
        {
            ProvedBox box = ProvedBounds.Surface(arc, u1, u2, 0, 1)!;
            var (shortBy, _) = Compare(box, Samples((u, v) => arc.Value(u, v), u1, u2, 0, 1, 2000));
            Assert.True(shortBy <= 1e-12, $"[{u1}, {u2}]: short by {shortBy}");
            Assert.True(box.IsTight);
            if (u1 <= 0.5 && u2 >= 0.5)
            {
                Assert.True(Math.Abs(box.Outer[5] - 5) <= Eps + box.Allowance, $"top {box.Outer[5]} for 5");
            }
        }
    }

    // Pcurves as segments: each kind's box holds its points; the index finds what trying every segment finds
    [Fact]
    public void Pcurve_segments_hold_their_curves_and_the_index_agrees()
    {
        var rng = new Random(5);
        var curves = new List<(Curve2D Curve, double First, double Last)>
        {
            (new LineCurve2D(new Point2D(0.1, 0.2), new Direction2D(1, 2)), -0.3, 0.9),
            (new CircleCurve2D(new Axis2D(new Point2D(0.5, 0.5), new Direction2D(1, 0)), 0.3), 0.2, 5.9),
            (new CircleCurve2D(new Axis2D(new Point2D(0.5, 0.5), new Direction2D(1, 0)), 0.3), 0, 2 * Math.PI),
            (new EllipseCurve2D(new Axis2D(new Point2D(1, 0), new Direction2D(1, 1)), 0.4, 0.1), -1, 2.5),
            (new BSplineCurve2D([.. Enumerable.Range(0, 7).Select(i => new Point2D(i * 0.3, rng.NextDouble()))], [0, 1, 2, 3, 4], [4, 1, 1, 1, 4], 3,
                                weights: [.. Enumerable.Range(0, 7).Select(_ => Weight(rng))]), 0.3, 3.7),
        };
        curves.Add((new OffsetCurve2D(curves[4].Curve, 0.05), 0.3, 3.7));
        var all = new List<UvSegment>();
        foreach (var (curve, first, last) in curves)
        {
            var segments = PcurveSegments.Of(curve, first, last);
            Assert.True(segments is not null, $"{curve.GetType().Name}: no segments");
            for (int i = 0; i <= 2000; i++)
            {
                Point2D q = curve.Value(first + (last - first) * i / 2000);
                Assert.Contains(segments!, s => q.X >= s.UMin - 1e-12 && q.X <= s.UMax + 1e-12 && q.Y >= s.VMin - 1e-12 && q.Y <= s.VMax + 1e-12);
            }
            all.AddRange(segments!);
        }
        var index = new SegmentIndex(all);
        var found = new List<int>();
        for (int t = 0; t < 500; t++)
        {
            double u0 = 3 * rng.NextDouble() - 0.5, v0 = 2 * rng.NextDouble() - 0.5, du = 0.3 * rng.NextDouble(), dv = 0.3 * rng.NextDouble();
            found.Clear();
            index.Query(u0, u0 + du, v0, v0 + dv, found);
            var brute = Enumerable.Range(0, all.Count).Where(i => !(all[i].UMin > u0 + du || all[i].UMax < u0 || all[i].VMin > v0 + dv || all[i].VMax < v0));
            Assert.Equal(brute.OrderBy(i => i), found.OrderBy(i => i));
        }
    }

    // The core against today's numerical search on the decision 12406 surface: the review's probe at seed 5, whose optimal
    // box fell 1.78 short. The proved box holds it
    [Fact]
    public void The_12406_probe_is_held()
    {
        var rng = new Random(5);
        int[] mults = [2, 1, 3, 1, 2, 1, 3, 1, 2];
        var knots = Enumerable.Range(0, mults.Length).Select(i => -2.7 + i).ToArray();
        int n = mults.Take(mults.Length - 1).Sum();
        var poles = new Point3D[n * 2];
        var weights = new double[n * 2];
        for (int i = 0; i < n; i++)
        {
            double angle = 2 * Math.PI * i / n, r = 2 + 11 * rng.NextDouble();
            double w = Math.Pow(10, -2 + 4.0 * i / (n - 1));
            poles[2 * i] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 0);
            poles[2 * i + 1] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 1);
            weights[2 * i] = weights[2 * i + 1] = w;
        }
        var s = new BSplineSurface(new Grid<Point3D>(poles, n, 2), knots, [0, 1], mults, [2, 2], 3, 1, uPeriodic: true,
                                   weights: new Grid<double>(weights, n, 2));
        s.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        ProvedBox box = ProvedBounds.Surface(s, u1, u2, v1, v2)!;
        var samples = Samples((u, v) => s.Value(u, v), u1, u2, v1, v2, 4000);
        var (shortBy, past) = Compare(box, samples);
        Box searched = new BSplineSurfaceBounds(s).BoxOptimal(u1, u2, v1, v2, 0);
        searched.Get(out double xmin, out double ymin, out _, out double xmax, out double ymax, out _);
        double searchedShort = Math.Max(Math.Max(xmin - samples.Lo[0], ymin - samples.Lo[1]), Math.Max(samples.Hi[0] - xmax, samples.Hi[1] - ymax));
        Reached(box, (u, v) => s.Value(u, v), "12406");
        output.WriteLine($"proved: short {shortBy:G3}, past {past:G3}, {box.Pieces} pieces, tight {box.IsTight}; today's search short {searchedShort:G3}");
        Assert.True(shortBy <= 1e-12);
        Assert.True(box.IsTight);
    }

    private sealed class Disc(double cu, double cv, double r) : IUvRegion
    {
        public bool Contains(double u, double v) => (u - cu) * (u - cu) + (v - cv) * (v - cv) <= r * r;

        public RegionAnswer Classify(double u0, double u1, double v0, double v1)
        {
            double du = Math.Max(Math.Max(u0 - cu, 0), cu - u1), dv = Math.Max(Math.Max(v0 - cv, 0), cv - v1);
            if (du * du + dv * dv > r * r * (1 + 1e-12))
            {
                return RegionAnswer.Out;
            }
            double fu = Math.Max(Math.Abs(u0 - cu), Math.Abs(u1 - cu)), fv = Math.Max(Math.Abs(v0 - cv), Math.Abs(v1 - cv));
            return fu * fu + fv * fv < r * r * (1 - 1e-12) ? RegionAnswer.In : RegionAnswer.Undecided;
        }
    }
}

