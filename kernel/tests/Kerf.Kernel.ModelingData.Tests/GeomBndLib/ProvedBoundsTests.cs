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

    // The drops-off search's inner bounds, real points found by refining hulls alone, which the drops-on box must hold on
    // every side: a sliver a drop lost (a spike between grid points, too narrow for any sample) would show here
    // Whether the drops-off search closed (didn't run out of budget); where it did, its own gap must be under ClosedGap on
    // every side, so a change that left its inner points far from the extremes (and the check vacuous) fails here
    private static bool HoldsDropsOff(ProvedBox on, Func<ProvedBudget, ProvedBox?> search, string what, int pieces = 3000)
    {
        ProvedBox off = search(new ProvedBudget(MaxPieces: pieces, Drops: false))!;
        int d = on.Dimension;
        for (int k = 0; k < d; k++)
        {
            Assert.True(on.Outer[k] <= off.Inner[k] + 1e-15, $"{what}: min {k} {on.Outer[k]} above the drops-off point {off.Inner[k]}");
            Assert.True(on.Outer[d + k] >= off.Inner[d + k] - 1e-15, $"{what}: max {k} {on.Outer[d + k]} below the drops-off point {off.Inner[d + k]}");
        }
        if (off.Exhausted)
        {
            return false;
        }
        for (int side = 0; side < 2 * d; side++)
        {
            Assert.True(off.Gap(side) <= ClosedGap, $"{what}: the drops-off search closed with a gap of {off.Gap(side)} on side {side}");
        }
        return true;
    }

    // The most a drops-off search that closed may leave between its outer and inner bounds (the review saw 3e-6 at most)
    private const double ClosedGap = 1e-5;

    // Reference points no grid finds: the surface at every pair of knots and of Greville points (where a heavy pole pulls
    // it), laid over the range by whole periods, added to a grid's box
    private static (double[] Lo, double[] Hi) Seeded((double[] Lo, double[] Hi) box, BSplineSurface s, double u1, double u2, double v1, double v2)
    {
        var us = Abscissae(s.IsUPeriodic ? s.WithUNotPeriodic() : s, alongU: true, u1, u2, s.IsUPeriodic ? s.UPeriod : 0);
        var vs = Abscissae(s.IsVPeriodic ? s.WithVNotPeriodic() : s, alongU: false, v1, v2, s.IsVPeriodic ? s.VPeriod : 0);
        foreach (double u in us)
        {
            foreach (double v in vs)
            {
                Point3D p = s.Value(u, v);
                double[] c = [p.X, p.Y, p.Z];
                for (int k = 0; k < 3; k++)
                {
                    box.Lo[k] = Math.Min(box.Lo[k], c[k]);
                    box.Hi[k] = Math.Max(box.Hi[k], c[k]);
                }
            }
        }
        return box;
    }

    private static List<double> Abscissae(BSplineSurface s, bool alongU, double from, double to, double period)
    {
        var flat = alongU ? s.UKnotSequence : s.VKnotSequence;
        int p = alongU ? s.UDegree : s.VDegree;
        var values = new List<double>(flat);
        for (int i = 0; i + p < flat.Count - 1; i++)
        {
            values.Add(Enumerable.Range(i + 1, p).Average(j => flat[j]));
        }
        var inside = new List<double>();
        foreach (double t in values)
        {
            for (int k = -3; k <= 3; k++)
            {
                double x = t + k * period;
                if (x >= from && x <= to && (period > 0 || k == 0))
                {
                    inside.Add(x);
                }
            }
        }
        return inside;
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
        int cases = 0, loose = 0, closed = 0;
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
                                var (shortBy, past) = Compare(box!, Seeded(Samples((u, v) => s.Value(u, v), u1, u2, v1, v2), s, u1, u2, v1, v2));
                                Consistent(box!, what);
                                closed += HoldsDropsOff(box!, b => ProvedBounds.Surface(s, u1, u2, v1, v2, budget: b), what) ? 1 : 0;
                                Assert.True(!box!.IsTight || !box.Exhausted, $"{what}: tight on every side, yet said to have ended out of budget");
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
        output.WriteLine($"{cases} boxes, {loose} not tight; most short {worstShort:G3}, most past the samples {worstPast:G3}; {totalPieces / cases:F0} pieces a box; "
                         + $"{closed} drops-off searches closed");
        // The check has power only where the drops-off search gets near the extremes: most must close
        Assert.True(closed >= cases / 2, $"only {closed} of {cases} drops-off searches closed");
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
                var (shortBy, _) = Compare(box, Seeded(Samples((u, v) => s.Value(u, v), u1, u2, v1, v2), s, u1, u2, v1, v2));
                Consistent(box, $"seed {seed}");
                HoldsDropsOff(box, b => ProvedBounds.Surface(s, u1, u2, v1, v2, budget: b), $"seed {seed}");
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
        HoldsDropsOff(box, b => ProvedBounds.Surface(surface, 0, 1, 0, 1, budget: b), "degree 25 surface");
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
        HoldsDropsOff(cbox, b => ProvedBounds.Curve(curve, 0, 1, b), "degree 25 curve");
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
        HoldsDropsOff(box, bu => ProvedBounds.Surface(basis, 0.10, 0.18, 0, 1, offset: r, budget: bu), $"b {b} r {r}", 20000);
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
        HoldsDropsOff(box, b => ProvedBounds.Surface(s, 0.4, 3.1, 0.2, 1.3, offset: r, budget: b), $"r {r}", 20000);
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
            HoldsDropsOff(box, b => ProvedBounds.Surface(s, u1, u2, v1, v2, budget: b), $"width {width} scale {scale} shift {shift}");
            Assert.True(shortBy <= 1e-12 * (1 + shift), $"width {width}, scale {scale}, shift {shift}: short by {shortBy}");
            output.WriteLine($"width {width}, scale {scale}, shift {shift}, rational {rational}: {box.Pieces} pieces, tight {box.IsTight}, allowance {box.Allowance:G3}");
        }
    }

    // A region of the parameters: a disc, its boundary not given (PR 2 gives a face's edges), so pieces across it are refined
    // by their hulls alone. The box holds the disc's points and comes within a hundredth of them; tight is PR 2's, with the
    // boundary given
    [Fact]
    public void A_disc_of_the_parameters_without_its_boundary_is_held_and_flagged()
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
            Assert.False(box.IsTight, "a region with no boundary given is never called tight here");
            HoldsDropsOff(box, b => ProvedBounds.Surface(s, 0, 4, 0, 1.5, disc, budget: b with { Epsilon = 1e-5 }), $"disc seed {seed}");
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
                        HoldsDropsOff(b3, b => ProvedBounds.Curve(c3, t1, t2, b), what);
                        HoldsDropsOff(b2, b => ProvedBounds.Curve(c2, t1, t2, b), what);
                        // The knots and Greville points, where a heavy pole's spike is, against the 3D box
                        var flat = periodic ? ((BSplineCurve3D)c3.Copy()).KnotSequence : c3.KnotSequence;
                        foreach (double t in flat.Concat(Enumerable.Range(0, Math.Max(0, flat.Count - p - 1)).Select(i => Enumerable.Range(i + 1, p).Average(j => flat[j]))))
                        {
                            foreach (double x in new[] { t - spans, t, t + spans })
                            {
                                if (x >= t1 && x <= t2)
                                {
                                    Point3D q = c3.Value(x);
                                    Assert.True(q.X >= b3.Outer[0] && q.Y >= b3.Outer[1] && q.Z >= b3.Outer[2]
                                                && q.X <= b3.Outer[3] && q.Y <= b3.Outer[4] && q.Z <= b3.Outer[5], $"{what}: misses the curve at {x}");
                                }
                            }
                        }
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
        // And a search that ends with every side tight never says it ran out, though a side ran out of its first share
        ProvedBox ample = ProvedBounds.Surface(s, 0.1, 3.9, 0.2, 1.3, budget: new ProvedBudget(MaxPieces: 600))!;
        Assert.Equal(!ample.IsTight, ample.Exhausted);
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
            HoldsDropsOff(box, b => ProvedBounds.Surface(arc, u1, u2, 0, 1, budget: b), $"ridge [{u1}, {u2}]");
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
        var samples = Seeded(Samples((u, v) => s.Value(u, v), u1, u2, v1, v2, 600), s, u1, u2, v1, v2);
        var (shortBy, past) = Compare(box, samples);
        Box searched = new BSplineSurfaceBounds(s).BoxOptimal(u1, u2, v1, v2, 0);
        searched.Get(out double xmin, out double ymin, out _, out double xmax, out double ymax, out _);
        double searchedShort = Math.Max(Math.Max(xmin - samples.Lo[0], ymin - samples.Lo[1]), Math.Max(samples.Hi[0] - xmax, samples.Hi[1] - ymax));
        Reached(box, (u, v) => s.Value(u, v), "12406");
        HoldsDropsOff(box, b => ProvedBounds.Surface(s, u1, u2, v1, v2, budget: b), "12406");
        output.WriteLine($"proved: short {shortBy:G3}, past {past:G3}, {box.Pieces} pieces, tight {box.IsTight}; today's search short {searchedShort:G3}");
        Assert.True(shortBy <= 1e-12);
        Assert.True(box.IsTight);
    }

    // A deep piece of small normal angle at a large offset (the review of 9552b7e62: acos under-read such angles by 2e-8 rad,
    // |r|·2e-8 short at r = 5): a nearly flat dome offset by 5, bounded tight, held at its corners and edges where the offset
    // reaches furthest, evaluated by the kernel's own offset surface
    [Theory]
    [InlineData(5.0)]
    [InlineData(-5.0)]
    public void A_small_angle_at_a_large_offset_is_held(double r)
    {
        var poles = new Point3D[9];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                poles[i * 3 + j] = new Point3D(i * 0.5, j * 0.5, 1e-3 * ((i - 1) * (i - 1) + (j - 1) * (j - 1)) + 2e-4 * i * j);
            }
        }
        var basis = new BezierSurface(new Grid<Point3D>(poles, 3, 3));
        var offset = new OffsetSurface(basis, r);
        ProvedBox box = ProvedBounds.Surface(basis, 0, 1, 0, 1, offset: r, budget: new ProvedBudget(MaxPieces: 20000))!;
        var samples = Samples((u, v) => offset.Value(u, v), 0, 1, 0, 1, 2000);
        var (shortBy, _) = Compare(box, samples);
        Consistent(box, $"r {r}");
        Reached(box, (u, v) => offset.Value(u, v), $"r {r}");
        HoldsDropsOff(box, b => ProvedBounds.Surface(basis, 0, 1, 0, 1, offset: r, budget: b), $"small angle r {r}", 20000);
        output.WriteLine($"r {r}: short {shortBy:G3}, {box.Pieces} pieces, tight {box.IsTight}, allowance {box.Allowance:G3}");
        Assert.True(shortBy <= 0, $"short by {shortBy}");
    }

    // Near-coincident knots (as STEP data has) with weights from 0.01 to 100: a blossom's α comes near 1, where 1 − α by
    // subtraction loses its relative accuracy (the review of e78fb3337), so its weight is worked directly as β. The box holds
    // its knots' and Greville points and the drops-off search's
    [Theory]
    [InlineData(1e-6)]
    [InlineData(1e-9)]
    [InlineData(1e-12)]
    public void Near_coincident_knots_with_extreme_weights_are_held(double gap)
    {
        var rng = new Random(13);
        double[] uKnots = [0, 1, 1 + gap, 2, 3];
        int[] uMults = [4, 1, 1, 1, 4];
        int nu = uMults.Sum() - 4;
        double[] vKnots = [0, 1];
        int[] vMults = [3, 3];
        var poles = new Point3D[nu * 3];
        var weights = new double[nu * 3];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                poles[i * 3 + j] = new Point3D(i + rng.NextDouble(), j + rng.NextDouble(), 10 * (rng.NextDouble() - 0.5));
                weights[i * 3 + j] = Weight(rng);
            }
        }
        var s = new BSplineSurface(new Grid<Point3D>(poles, nu, 3), uKnots, vKnots, uMults, vMults, 3, 2, weights: new Grid<double>(weights, nu, 3));
        var curve = new BSplineCurve3D([.. Enumerable.Range(0, nu).Select(i => poles[i * 3 + 1])], uKnots, uMults, 3,
                                       weights: [.. Enumerable.Range(0, nu).Select(i => weights[i * 3 + 1])]);
        ProvedBox box = ProvedBounds.Surface(s, 0, 3, 0, 1)!;
        Assert.NotNull(box);
        var (shortBy, _) = Compare(box, Seeded(Samples((u, v) => s.Value(u, v), 0, 3, 0, 1), s, 0, 3, 0, 1));
        Assert.True(shortBy <= 0, $"short by {shortBy}");
        Consistent(box, $"gap {gap}");
        Reached(box, (u, v) => s.Value(u, v), $"gap {gap}");
        HoldsDropsOff(box, b => ProvedBounds.Surface(s, 0, 3, 0, 1, budget: b), $"gap {gap}");
        ProvedBox cbox = ProvedBounds.Curve(curve, 0, 3)!;
        Assert.True(Compare(cbox, Samples((t, _) => curve.Value(t), 0, 3, 0, 0, 40000)).Short <= 0);
        HoldsDropsOff(cbox, b => ProvedBounds.Curve(curve, 0, 3, b), $"curve gap {gap}");
        output.WriteLine($"gap {gap}: surface {box.Pieces} pieces, tight {box.IsTight}, allowance {box.Allowance:G3}; curve tight {cbox.IsTight}");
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

    /// <summary>
    /// Decision 12701's query: no interior critical point (nor crease) of a coordinate beyond a bound. Proved true only where
    /// none is: every interior local extreme of a dense grid lies within the bound wherever the query says so (open and
    /// periodic, plain and rational, with a crease, an offset both ways), and false just inside a peak, true just past it, on a
    /// Bézier bump whose peak is known.
    /// </summary>
    [Theory]
    [InlineData(false, false, 1, 0.0)]
    [InlineData(false, true, 1, 0.0)]
    [InlineData(true, false, 1, 0.0)]
    [InlineData(true, true, 1, 0.0)]
    [InlineData(false, false, 3, 0.0)]
    [InlineData(true, false, 1, 0.05)]
    [InlineData(false, false, 1, -0.05)]
    public void No_interior_extreme_beyond_a_bound_is_said_only_where_there_is_none(bool periodic, bool rational, int multiplicity, double offset)
    {
        int said = 0, cases = 0;
        for (int seed = 0; seed < 6; seed++)
        {
            BSplineSurface s = Surface(300 + seed, periodic, 3, multiplicity, 2, rational);
            Surface evaluated = offset == 0 ? s : new OffsetSurface(s, offset);
            double u1 = periodic ? 0.4 : 0.3, u2 = periodic ? 3.4 : 2.7, v1 = 0.2, v2 = 1.3;
            const int n = 200;
            var grid = new double[n + 1, n + 1, 3];
            for (int i = 0; i <= n; i++)
            {
                for (int j = 0; j <= n; j++)
                {
                    Point3D p = evaluated.Value(u1 + (u2 - u1) * i / n, v1 + (v2 - v1) * j / n);
                    (grid[i, j, 0], grid[i, j, 1], grid[i, j, 2]) = (p.X, p.Y, p.Z);
                }
            }
            for (int k = 0; k < 3; k++)
            {
                foreach (int sign in new[] { -1, 1 })
                {
                    // The grid's interior local extremes beyond everything else around them
                    double best = double.NegativeInfinity, lo = double.PositiveInfinity, hi = double.NegativeInfinity;
                    for (int i = 0; i <= n; i++)
                    {
                        for (int j = 0; j <= n; j++)
                        {
                            double c = sign * grid[i, j, k];
                            (lo, hi) = (Math.Min(lo, c), Math.Max(hi, c));
                            if (i == 0 || j == 0 || i == n || j == n)
                            {
                                continue;
                            }
                            bool extreme = true;
                            for (int a = -1; a <= 1 && extreme; a++)
                            {
                                for (int b = -1; b <= 1 && extreme; b++)
                                {
                                    extreme = (a == 0 && b == 0) || c > sign * grid[i + a, j + b, k];
                                }
                            }
                            if (extreme)
                            {
                                best = Math.Max(best, c);
                            }
                        }
                    }
                    foreach (double fraction in new[] { 0.0, 0.5, 0.9, 1.01 })
                    {
                        double bound = sign * (lo + fraction * (hi - lo));
                        cases++;
                        if (ProvedBounds.NoInteriorExtremeBeyond(s, u1, u2, v1, v2, k, sign, bound, offset))
                        {
                            said++;
                            Assert.True(best <= sign * bound + 1e-9, $"seed {seed}, coordinate {k}, sign {sign}: said none beyond {bound}, but one is at {sign * best}");
                        }
                    }
                }
            }
        }
        output.WriteLine($"periodic {periodic}, rational {rational}, multiplicity {multiplicity}, offset {offset}: {said} of {cases} said");
        Assert.True(said > 0, "nothing was ever proved");
    }

    // A Bézier bump, its peak in z at (1/2, 1/2): the query is false just inside the peak and true just past it
    [Fact]
    public void A_bumps_peak_is_found_by_the_query()
    {
        var poles = new Point3D[9];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                poles[i * 3 + j] = new Point3D(i, j, i == 1 && j == 1 ? 4 : 0);
            }
        }
        var bump = new BezierSurface(new Grid<Point3D>(poles, 3, 3));
        double peak = bump.Value(0.5, 0.5).Z;
        Assert.False(ProvedBounds.NoInteriorExtremeBeyond(bump, 0, 1, 0, 1, 2, 1, peak - 1e-6));
        Assert.True(ProvedBounds.NoInteriorExtremeBeyond(bump, 0, 1, 0, 1, 2, 1, peak + 1e-6));
        // Off the peak's parameters, and off the rows where the bump is flat, it has no interior extreme at all
        Assert.True(ProvedBounds.NoInteriorExtremeBeyond(bump, 0.6, 1, 0.1, 0.9, 2, 1, double.MinValue / 2));
    }

    // A tent of four bilinear pieces, its peak where its two creases cross (u = v = 1): every piece and every crease row about
    // the peak is one-signed, so only the pieces' corners see it. The query is false just under the peak, true just over it
    [Fact]
    public void A_peak_where_creases_cross_is_found_by_the_query()
    {
        var poles = new Point3D[9];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                poles[i * 3 + j] = new Point3D(i, j, -Math.Abs(i - 1) - Math.Abs(j - 1));
            }
        }
        var tent = new BSplineSurface(new Grid<Point3D>(poles, 3, 3), [0, 1, 2], [0, 1, 2], [2, 1, 2], [2, 1, 2], 1, 1);
        Assert.False(ProvedBounds.NoInteriorExtremeBeyond(tent, 0, 2, 0, 2, 2, 1, -1e-6));
        Assert.True(ProvedBounds.NoInteriorExtremeBeyond(tent, 0, 2, 0, 2, 2, 1, 1e-6));
    }
}
