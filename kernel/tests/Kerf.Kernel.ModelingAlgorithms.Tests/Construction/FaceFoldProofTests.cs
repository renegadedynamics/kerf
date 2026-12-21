// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using Kerf.Construction;
using Kerf.Engine;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;
using Gordon = Kerf.Engine.Construction.Surfaces.Gordon;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>
/// The proof that one face neither folds nor crosses itself (decision 93001, <see cref="Surfaces.Folds(Surface, ValueTuple{Interval, Interval}?, CancellationToken)"/>):
/// the faces the sampled check let through (NetworkSurface's reviews: a pinch on a sample row, a sheet crossing itself
/// beside a boundary section, a flat bow-tie) are caught, faces that are right are proved, and each finding is checked
/// here by other means.
/// </summary>
public class FaceFoldProofTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // A clamped B-spline surface of the degrees given, uniform knots each of multiplicity mult (the poles' count must fit)
    private static BSplineSurface Spline(Point3D[,] poles, int p, int q, double[,]? weights = null, int multU = 1, int multV = 1)
    {
        var (nu, nv) = (poles.GetLength(0), poles.GetLength(1));
        var (ku, mu) = Knots(nu, p, multU);
        var (kv, mv) = Knots(nv, q, multV);
        var flat = new Point3D[nu * nv];
        var w = new double[nu * nv];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
                (flat[i * nv + j], w[i * nv + j]) = (poles[i, j], weights?[i, j] ?? 1);
        return new BSplineSurface(new Grid<Point3D>(flat, nu, nv), ku, kv, mu, mv, p, q,
                                  weights: weights is null ? default : new Grid<double>(w, nu, nv));
    }

    private static (double[] Knots, int[] Mults) Knots(int poles, int degree, int mult)
    {
        var spans = (poles - 1 - degree) / mult + 1;
        Assert.Equal(poles, (spans - 1) * mult + degree + 1);
        return ([.. Enumerable.Range(0, spans + 1).Select(i => (double)i / spans)],
                [.. Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? degree + 1 : mult)]);
    }

    private SurfaceFoldProof Prove(Surface surface, (Interval, Interval)? bounds = null)
    {
        var watch = Stopwatch.StartNew();
        var result = Surfaces.Folds(surface, bounds);
        Assert.True(result.IsSuccess);
        output.WriteLine($"{result.Value} in {watch.Elapsed.TotalMilliseconds:F1} ms");
        return result.Value;
    }

    // ---- Faces that are right, proved ----

    [Fact]
    public void A_saddle_is_proved()
    {
        // z = x y / 10 over [0, 10]²: a graph over the plane, so one-to-one, its normal (−y/10, −x/10, 1) never vanishing
        var saddle = Spline(new[,] { { P(0, 0, 0), P(0, 10, 0) }, { P(10, 0, 0), P(10, 10, 10) } }, 1, 1);
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(saddle).Outcome);
    }

    [Fact]
    public void A_six_by_six_networks_surface_of_degree_nine_is_proved_in_a_practical_time()
    {
        // The size of NetworkSurface's 6 x 6 network of splines: 30 x 30 Bézier patches of degree 9, 271 x 271 poles, on the
        // graph z = 2 sin(x/3) cos(y/4) (poles at a grid of x and y, so x and y rise along u and v: a graph, one-to-one)
        const int n = 271;
        var poles = new Point3D[n, n];
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                double x = 10.0 * i / (n - 1), y = 10.0 * j / (n - 1);
                poles[i, j] = P(x, y, 2 * Math.Sin(x / 3) * Math.Cos(y / 4));
            }
        var surface = Spline(poles, 9, 9, null, 9, 9);
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(surface).Outcome);
        // The least of three proofs, not their mean: the one a busy machine slowed least, so the bound guards the proof's
        // own cost (an order of magnitude) rather than the machine's load
        const int runs = 3;
        double ms = double.MaxValue;
        for (int k = 0; k < runs; k++)
        {
            var watch = Stopwatch.StartNew();
            Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(surface).Value.Outcome);
            ms = Math.Min(ms, watch.Elapsed.TotalMilliseconds);
        }
        output.WriteLine($"6 x 6 network's surface: {ms:F1} ms a proof at best");
        Assert.True(ms < 3000, $"{ms} ms at best");
    }

    [Fact]
    public void A_whole_cylinder_torus_and_sphere_are_proved_across_their_seams_and_poles()
    {
        // Converted exactly to rational B-splines: the cylinder and torus closed by equal rows of poles, the sphere's
        // ends poles; all one-to-one but for the seam and the poles, which are proved across
        var cylinder = new CylindricalSurface(new CoordinateSystem(), 5);
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(cylinder, (new Interval(0, 2 * Math.PI), new Interval(0, 10))).Outcome);
        var torus = new ToroidalSurface(new CoordinateSystem(), 10, 3);
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(torus, (new Interval(0, 2 * Math.PI), new Interval(0, 2 * Math.PI))).Outcome);
        var sphere = new SphericalSurface(new CoordinateSystem(), 5);
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(sphere, (new Interval(0, 2 * Math.PI), new Interval(-Math.PI / 2, Math.PI / 2))).Outcome);
        // A hemisphere: one pole, and its open rim
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(sphere, (new Interval(0, 2 * Math.PI), new Interval(0, Math.PI / 2))).Outcome);
    }

    [Fact]
    public void A_torus_whose_tube_passes_through_its_axis_is_not_proved()
    {
        // A spindle torus (tube 12 about a circle of 10) passes through its axis twice: the points (0, 0, ±√44) lie on it at
        // every u
        var spindle = new ToroidalSurface(new CoordinateSystem(), 10, 12);
        Assert.NotEqual(SurfaceFoldOutcome.Proved, Prove(spindle, (new Interval(0, 2 * Math.PI), new Interval(0, 2 * Math.PI))).Outcome);
    }

    // An octagonal tube along z, closed by equal rows (degree 1 round, creases of 45° at its corners), and over it, closed
    // to a point, a cap of degree 2 (the rows: the octagon at z = 0, at z = 3, and the apex at z = 4)
    private static BSplineSurface Tube(bool capped)
    {
        var rows = capped ? new[] { (5.0, 0.0), (5.0, 3.0), (0.0, 4.0) } : new[] { (5.0, 0.0), (5.0, 10.0) };
        var poles = new Point3D[9, rows.Length];
        for (int i = 0; i < 9; i++)
            for (int j = 0; j < rows.Length; j++)
            {
                var a = 2 * Math.PI * (i % 8) / 8;
                poles[i, j] = P(rows[j].Item1 * Math.Cos(a), rows[j].Item1 * Math.Sin(a), rows[j].Item2);
            }
        return Spline(poles, 1, rows.Length - 1);
    }

    [Fact]
    public void A_closed_tube_and_a_cap_closed_to_a_pole_are_proved()
    {
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(Tube(false)).Outcome);
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(Tube(true)).Outcome);
    }

    // ---- NetworkSurface's reviews: what the sampled check let through ----

    [Fact]
    public void The_bow_tie_with_its_pinch_on_a_sample_row_folds_there()
    {
        // NetworkSurface review 1: the bilinear surface through the bow-tie's sections (z = 0 from x = −5 to 5, z = 10 back)
        // has S_u = (10 − 20v, 0, 0): it vanishes along the whole row v = 1/2, which is one point, (0, 0, 5), inside the face
        var bow = Spline(new[,] { { P(-5, 0, 0), P(5, 0, 10) }, { P(5, 0, 0), P(-5, 0, 10) } }, 1, 1);
        var found = Prove(bow);
        Assert.Equal(SurfaceFoldOutcome.Folds, found.Outcome);
        Assert.True(found.At is { } at && at.DistanceTo(P(0, 0, 5)) < 1e-9, $"{found.At}");
    }

    [Fact]
    public void A_flat_fold_is_not_proved()
    {
        // (x, y) = (10u, 10(2v − 1)²) in the plane z = 0: the sheet folds back along v = 1/2 onto itself, every point but
        // the fold's covered twice, its normal (0, 0, ·) changing sign there; no triangle of it crosses another
        var flat = Spline(new[,] { { P(0, 10, 0), P(0, -10, 0), P(0, 10, 0) }, { P(10, 10, 0), P(10, -10, 0), P(10, 10, 0) } }, 1, 2);
        Assert.Equal(new Point3D(3, 2.5, 0).DistanceTo(flat.Value(0.3, 0.25)), flat.Value(0.3, 0.75).DistanceTo(P(3, 2.5, 0)), 12);
        // Its normal vanishes along the fold, the row v = 1/2, on y = 0
        var found = Prove(flat);
        Assert.Equal(SurfaceFoldOutcome.Folds, found.Outcome);
        Assert.True(found.At is { } at && Math.Abs(at.Y) < 1e-12 && Math.Abs(at.Z) < 1e-12, $"{found.At}");
    }

    // NetworkSurface review 2: two spirals, A at z = 0 with r = 10 + 2f·t and B at z = 10 with r = 30 − 2(1 − f)·t, t to
    // 2π + 1, and straight rulings A(t) to B(t). At t and t + 2π (one angle) the rulings' radii at height z differ by
    // 4πf − 4πz/10, so the sheet passes through itself at z = 10f, for t in [0, 1]: beside its boundary section z = 0
    private static Point3D SpiralA(double t, double f) => P((10 + 2 * f * t) * Math.Cos(t), (10 + 2 * f * t) * Math.Sin(t), 0);

    private static Point3D SpiralB(double t, double f) => P((30 - 2 * (1 - f) * t) * Math.Cos(t), (30 - 2 * (1 - f) * t) * Math.Sin(t), 10);

    private const double SpiralEnd = 2 * Math.PI + 1;

    // The ruled sheet: the spirals as cubic B-splines with poles on them (73 at even t), ruled straight across
    private static BSplineSurface RuledSpirals(double f)
    {
        const int n = 73;
        var poles = new Point3D[n, 2];
        for (int k = 0; k < n; k++)
            (poles[k, 0], poles[k, 1]) = (SpiralA(SpiralEnd * k / (n - 1), f), SpiralB(SpiralEnd * k / (n - 1), f));
        return Spline(poles, 3, 1);
    }

    // Where a point lies on the surface in each of two ranges of u: the nearest of a fine grid of each, and its u
    private static (double Distance, double U) Nearest(Surface surface, Point3D at, double u0, double u1)
    {
        (double, double) best = (double.MaxValue, 0);
        for (int i = 0; i <= 600; i++)
            for (int j = 0; j <= 200; j++)
            {
                var u = u0 + (u1 - u0) * i / 600;
                var d = surface.Value(u, j / 200.0).DistanceTo(at);
                if (d < best.Item1)
                    best = (d, u);
            }
        return best;
    }

    [Theory]
    [InlineData(0.05)]
    [InlineData(0.02)]
    public void A_ruled_sheet_crossing_itself_beside_its_boundary_section_is_found_crossing(double f)
    {
        var sheet = RuledSpirals(f);
        var found = Prove(sheet);
        Assert.Equal(SurfaceFoldOutcome.CrossesItself, found.Outcome);
        var at = found.At!.Value;
        // Checked here by other means: the point lies on the sheet's first turn and on its second (u past 2π / (2π + 1)),
        // near height 10f (the splines' poles lie on the spirals, so the sheet is near, not exactly, the rulings)
        var first = Nearest(sheet, at, 0, 1.2 / SpiralEnd);
        var second = Nearest(sheet, at, 2 * Math.PI / SpiralEnd, 1);
        output.WriteLine($"at {at}: first turn {first}, second {second}");
        Assert.True(first.Distance < 0.08 && second.Distance < 0.08, $"{first} {second}");
        Assert.True(Math.Abs(at.Z - 10 * f) < 0.1, $"{at}");
    }

    // The network surface NetworkSurface builds: the kernel's Gordon surface through the spirals (cubic B-splines with
    // poles on them) and straight rails from A(t) to B(t) at t = 0, 2, 3.5, 5 and the end
    private static BSplineSurface GordonSpirals(double f)
    {
        const int n = 73;
        var knots = Enumerable.Range(0, n - 2).Select(i => (double)i / (n - 3)).ToArray();
        int[] mults = [4, .. Enumerable.Repeat(1, n - 4), 4];
        var a = new BSplineCurve3D([.. Enumerable.Range(0, n).Select(k => SpiralA(SpiralEnd * k / (n - 1), f))], knots, mults, 3);
        var b = new BSplineCurve3D([.. Enumerable.Range(0, n).Select(k => SpiralB(SpiralEnd * k / (n - 1), f))], knots, mults, 3);
        var profiles = new NCollection_Array1<Curve3D>(1, 2) { [1] = a, [2] = b };
        double[] at = [0, 2, 3.5, 5, SpiralEnd];
        var guides = new NCollection_Array1<Curve3D>(1, at.Length);
        for (int k = 0; k < at.Length; k++)
        {
            var u = at[k] / SpiralEnd;
            guides[k + 1] = new BSplineCurve3D([a.Value(u), b.Value(u)], [0, 1], [2, 2], 1);
        }
        var gordon = new Gordon();
        gordon.Init(profiles, guides, 1e-4);
        gordon.Perform();
        Assert.True(gordon.IsDone);
        return gordon.Surface();
    }

    [Theory]
    [InlineData(0.05)]
    [InlineData(0.02)]
    public void The_network_sheet_crossing_itself_beside_its_boundary_section_is_found_crossing(double f)
    {
        var sheet = GordonSpirals(f);
        var found = Prove(sheet);
        Assert.Equal(SurfaceFoldOutcome.CrossesItself, found.Outcome);
        var at = found.At!.Value;
        sheet.ParameterBounds(out var u0, out var u1, out _, out _);
        // Profiles along u: the sheet's first turn and its second, the point on both
        var first = Nearest(sheet, at, u0, u0 + (u1 - u0) * 1.2 / SpiralEnd);
        var second = Nearest(sheet, at, u0 + (u1 - u0) * 2 * Math.PI / SpiralEnd, u1);
        output.WriteLine($"at {at}: first turn {first}, second {second}");
        Assert.True(first.Distance < 0.08 && second.Distance < 0.08, $"{first} {second}");
        Assert.True(Math.Abs(at.Z - 10 * f) < 0.5, $"{at}");
    }

    // ---- Adversarial ----

    // A sheet coiled one and a quarter turns about z, its second turn outside its first by the gap given: poles at
    // radius 10 + gap·a/(2π), angle a, height 0 and 10, a cubic B-spline along u with uniform knots, so that on the
    // spans away from its clamped ends (CoilBounds) its turns differ by the gap times about 0.994 along the radius alone.
    // (Its clamped ends pull it in: the last span's comes within the gap of the first turn, and is left out.)
    private const int PerTurn = 32, CoilPoles = PerTurn + PerTurn / 4 + 9;

    private static (Interval, Interval) CoilBounds => (new Interval(3.0 / (CoilPoles - 3), 1 - 3.0 / (CoilPoles - 3)), new Interval(0, 1));

    private static BSplineSurface Coil(double gap, double offset = 0)
    {
        const int n = CoilPoles;
        var poles = new Point3D[n, 2];
        for (int k = 0; k < n; k++)
        {
            var a = 2 * Math.PI * (k - 4) / PerTurn;
            var r = 10 + gap * a / (2 * Math.PI);
            (poles[k, 0], poles[k, 1]) = (P(r * Math.Cos(a), r * Math.Sin(a), 0), P(r * Math.Cos(a), r * Math.Sin(a), 10));
            (poles[k, 0], poles[k, 1]) = (P(poles[k, 0].X + offset, poles[k, 0].Y + offset, offset), P(poles[k, 1].X + offset, poles[k, 1].Y + offset, 10 + offset));
        }
        return Spline(poles, 3, 1);
    }

    [Theory]
    [InlineData(1.0, true)]
    [InlineData(1e-2, true)]
    [InlineData(1e-4, true)]
    [InlineData(0.0, false)]
    [InlineData(1e-9, false)]
    [InlineData(1e-8, false)]
    public void Two_turns_of_a_coil_a_gap_apart_are_proved_apart_and_a_gap_under_the_tolerance_is_not(double gap, bool proved)
    {
        // The turns' poles differ by the gap along the radius alone, so the turns of the sheet lie that far apart (or on
        // each other, gap 0); under the kernel's tolerance (1e-7) the two can't be told apart, and the face isn't proved
        var found = Prove(Coil(gap), CoilBounds);
        Assert.Equal(proved, found.Outcome == SurfaceFoldOutcome.Proved);
    }

    [Fact]
    public void A_thin_sheet_crossing_another_part_of_itself_at_a_shallow_angle_is_found()
    {
        // The coil's second turn tilted to pass through its first: its radius 10 + (z − 5)·0.002 more than the first's,
        // the turns crossing along z = 5 at an angle of about a tenth of a degree
        const int n = CoilPoles;
        var poles = new Point3D[n, 2];
        for (int k = 0; k < n; k++)
        {
            var a = 2 * Math.PI * (k - 4) / PerTurn;
            var lean = a / (2 * Math.PI) * 0.01;
            (poles[k, 0], poles[k, 1]) = (P((10 - lean) * Math.Cos(a), (10 - lean) * Math.Sin(a), 0), P((10 + lean) * Math.Cos(a), (10 + lean) * Math.Sin(a), 10));
        }
        var found = Prove(Spline(poles, 3, 1), CoilBounds);
        Assert.Equal(SurfaceFoldOutcome.CrossesItself, found.Outcome);
        Assert.True(Math.Abs(found.At!.Value.Z - 5) < 1e-6, $"{found.At}");
    }

    // N = 10·(t, 0.3·t·(t − 0.5)²), w = 0.16 + t² (LoftFoldProofTests' RationalLoop): N's control vectors lie within 21°
    // of +x, yet S = N/w passes through (10, 0.27) at t = 0.2 and 0.8; here along u, ruled straight up z (5 high). A gap
    // lifts the sheet by h·t, h = (5 + gap)/0.6 (z's numerator h·t·w, of Bernstein coefficients h·(0, 0.16/3, 0.32/3,
    // 1.16)), so the strip through the first pass ends the gap below the second's: a near miss, not a crossing
    private static BSplineSurface RationalLoop(double[] knots, double gap = double.NaN)
    {
        double[] x = [0, 1.0 / 3, 2.0 / 3, 1], y = [0, 0.025, -0.05, 0.075], w = [0.16, 0.16, 0.16 + 1.0 / 3, 1.16], tw = [0, 0.16 / 3, 0.32 / 3, 1.16];
        var lift = double.IsNaN(gap) ? 0 : (5 + gap) / 0.6;
        var poles = new Point3D[4, 2];
        var weights = new double[4, 2];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 2; j++)
                (poles[i, j], weights[i, j]) = (P(10 * x[i] / w[i], 10 * y[i] / w[i], 5 * j + lift * tw[i] / w[i]), w[i]);
        var s = Spline(poles, 3, 1, weights);
        foreach (var k in knots)
            s.InsertUKnot(k, 1, 0, true);
        return s;
    }

    [Theory]
    [InlineData(new double[0])]
    [InlineData(new double[] { 0.1, 0.3, 0.5, 0.7, 0.9 })]
    [InlineData(new double[] { 0.1, 0.2, 0.2 + 1e-10, 0.5, 0.8, 0.8 + 1e-10, 0.9 })]
    [InlineData(new double[] { 0.1, 0.2 - 1e-10, 0.2, 0.2 + 1e-10, 0.5, 0.8 - 2.6e-9, 0.8, 0.9 })]
    public void A_rational_face_whose_numerator_cone_is_narrow_but_which_crosses_itself_is_found_crossing(double[] knots)
    {
        var s = RationalLoop(knots);
        // Checked by the formula: N(0.2) = (2, 0.054), w = 0.2, at either t
        Assert.True(s.Value(0.2, 0.5).DistanceTo(P(10, 0.27, 2.5)) < 1e-12 && s.Value(0.8, 0.5).DistanceTo(P(10, 0.27, 2.5)) < 1e-12);
        var found = Prove(s);
        // Kerf (decision 99002): strict again, knots 1e-10 apart either side of the crossing too: the patches' bound is
        // carried pole by pole (decision 98201's count, a level for every knot, left the slivers' leaves unproved past the
        // work limit before the crossing was found)
        Assert.Equal(SurfaceFoldOutcome.CrossesItself, found.Outcome);
        var at = found.At!.Value;
        Assert.True(Math.Abs(at.X - 10) < 1e-6 && Math.Abs(at.Y - 0.27) < 1e-6, $"{at}");
    }

    [Theory]
    [InlineData(new double[0], 1e-3)]
    [InlineData(new double[] { 0.1, 0.2, 0.2 + 1e-10, 0.5, 0.8, 0.8 + 1e-10, 0.9 }, 1e-3)]
    public void The_same_face_with_its_two_passes_apart_is_proved_one_to_one(double[] knots, double gap)
    {
        // Decision 99002: the near miss: the strip through the first pass ends the gap below the second's, measured here
        // (1e-4 of the sheet's size, far past the rounding's bound; with three knots 1e-10 apart at the pass the crossing
        // search can't part the slivers from the other pass, "too near to tell apart": its depth, not the rounding, an open item)
        var s = RationalLoop(knots, gap);
        Assert.Equal(gap, s.Value(0.8, 0).DistanceTo(s.Value(0.2, 1)), 1e-9);
        var found = Prove(s);
        Assert.True(found.Outcome == SurfaceFoldOutcome.Proved, $"{found.Outcome} at {found.At}: {found.Reason}");
    }

    [Fact]
    public void A_crease_turning_the_sheet_back_by_177_degrees_without_crossing_is_proved_and_one_that_crosses_is_found()
    {
        // Degree 1 along u through (0, 0), (10, 0), (0, 0.5): the sheet turns back by 177° at its middle row of poles, its
        // two halves meeting only at the crease (the second rises from y = 0 at x = 10 to 0.5 at x = 0). One-to-one: the
        // joined proof's cone of S_u, about +y, holds both halves' directions within 88.6°
        var back = new[,] { { P(0, 0, 0), P(0, 0, 10) }, { P(10, 0, 0), P(10, 0, 10) }, { P(0, 0.5, 0), P(0, 0.5, 10) } };
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(Spline(back, 1, 1)).Outcome);
        // On through (10, 1) and down to (5, −1): the last leg crosses the first where y = 0, at x = 7.5, all the way up
        var crossing = new[,] { { P(0, 0, 0), P(0, 0, 10) }, { P(10, 0, 0), P(10, 0, 10) }, { P(10, 1, 0), P(10, 1, 10) }, { P(5, -1, 0), P(5, -1, 10) } };
        var found = Prove(Spline(crossing, 1, 1));
        Assert.Equal(SurfaceFoldOutcome.CrossesItself, found.Outcome);
        Assert.True(found.At is { } at && Math.Abs(at.X - 7.5) < 1e-9 && Math.Abs(at.Y) < 1e-9, $"{found.At}");
    }

    // ---- The face, and what isn't a face to prove ----

    private static BSplineSurface BowTie() => Spline(new[,] { { P(-5, 0, 0), P(5, 0, 10) }, { P(5, 0, 0), P(-5, 0, 10) } }, 1, 1);

    [Fact]
    public void A_face_is_proved_over_its_box_and_where_it_folds_is_said_in_its_placement()
    {
        // The bow-tie as a face, moved 100 along x: its pinch at (100, 0, 5)
        var face = ShapeFactory.FromSurface(BowTie(), checkResult: false).Value;
        var moved = face.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(100, 0, 0))));
        var found = Surfaces.Folds(moved).Value;
        Assert.Equal(SurfaceFoldOutcome.Folds, found.Outcome);
        Assert.True(found.At is { } at && at.DistanceTo(P(100, 0, 5)) < 1e-9, $"{found.At}");
        // Its lower half alone (v up to 0.4, short of the pinch) is proved: the face's box is what is proved
        var lower = ShapeFactory.FromSurface(BowTie(), (new Interval(0, 1), new Interval(0, 0.4)), checkResult: false).Value;
        Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(lower).Value.Outcome);
        // A plane's face at once; a cylinder's face across its seam
        var plane = ShapeFactory.FromSurface(new PlaneSurface(new CoordinateSystem()), (new Interval(0, 1), new Interval(0, 1)), boundary: null).Value;
        Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(plane).Value.Outcome);
        var tube = ShapeFactory.FromSurface(new CylindricalSurface(new CoordinateSystem(), 5), (new Interval(0, 2 * Math.PI), new Interval(0, 10)), boundary: null).Value;
        Assert.Equal(SurfaceFoldOutcome.Proved, Surfaces.Folds(tube).Value.Outcome);
    }

    [Fact]
    public void Hostile_inputs_are_not_proved_and_a_cancel_throws()
    {
        // Every pole one point: collapsed both ways
        var point = Spline(new[,] { { P(1, 1, 1), P(1, 1, 1) }, { P(1, 1, 1), P(1, 1, 1) } }, 1, 1);
        Assert.Equal(SurfaceFoldOutcome.NotProved, Prove(point).Outcome);
        // A box outside the surface, and an empty one
        Assert.Equal(SurfaceFoldOutcome.NotProved, Prove(BowTie(), (new Interval(2, 3), new Interval(0, 1))).Outcome);
        Assert.Equal(SurfaceFoldOutcome.NotProved, Prove(BowTie(), (new Interval(0.5, 0.5), new Interval(0, 1))).Outcome);
        Assert.Equal(SurfaceFoldOutcome.NotProved, Prove(BowTie(), (new Interval(0, double.PositiveInfinity), new Interval(0, 1))).Outcome);
        // Cancelled before it starts: a cancellation, never "not proved", which a host would keep (decision 97501); a time
        // limit reached is its own exception
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        var stopped = Assert.ThrowsAny<OperationCanceledException>(() => Surfaces.Folds(RuledSpirals(0.05), null, cancelled.Token));
        Assert.IsNotType<TimeLimitExceededException>(stopped);
        using (Cancellation.Within(TimeSpan.FromTicks(1)))
            Assert.Throws<TimeLimitExceededException>(() => Surfaces.Folds(RuledSpirals(0.05)));
    }

    // ---- Review 1's repros ----

    // A B-spline surface from flat poles (row by row along u) and weights, knots and multiplicities each way
    private static BSplineSurface Make(Point3D[,] poles, double[,]? weights, double[] uk, int[] um, int p, double[] vk, int[] vm, int q)
    {
        var (nu, nv) = (poles.GetLength(0), poles.GetLength(1));
        var flat = new Point3D[nu * nv];
        var w = new double[nu * nv];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
                (flat[i * nv + j], w[i * nv + j]) = (poles[i, j], weights?[i, j] ?? 1);
        return new BSplineSurface(new Grid<Point3D>(flat, nu, nv), uk, vk, um, vm, p, q,
                                  weights: weights is null ? default : new Grid<double>(w, nu, nv));
    }

    // A profile (r, z) revolved about z: u the exact rational circle of 9 poles (degree 2), v the profile
    private static BSplineSurface Revolved((double R, double Z)[] profile, double[] vk, int[] vm, int q, bool swap = false)
    {
        var (poles, weights) = (new Point3D[9, profile.Length], new double[9, profile.Length]);
        for (int i = 0; i < 9; i++)
            for (int j = 0; j < profile.Length; j++)
            {
                var a = Math.PI / 4 * i;
                var corner = i % 2 == 1;
                var r = profile[j].R * (corner ? Math.Sqrt(2) : 1);
                (poles[i, j], weights[i, j]) = (P(r * Math.Cos(a), r * Math.Sin(a), profile[j].Z), corner ? Math.Sqrt(2) / 2 : 1);
            }
        double[] uk = [0, 0.25, 0.5, 0.75, 1];
        int[] um = [3, 2, 2, 2, 3];
        if (!swap)
            return Make(poles, weights, uk, um, 2, vk, vm, q);
        var (sp, sw) = (new Point3D[profile.Length, 9], new double[profile.Length, 9]);
        for (int i = 0; i < 9; i++)
            for (int j = 0; j < profile.Length; j++)
                (sp[j, i], sw[j, i]) = (poles[i, j], weights[i, j]);
        return Make(sp, sw, vk, vm, q, uk, um, 2);
    }

    // A plane curve (x, y) along u, extruded 10 along z (degree 1 along v)
    private static BSplineSurface Extruded((double X, double Y)[] curve, double[]? weights, double[] uk, int[] um, int p)
    {
        var (poles, w) = (new Point3D[curve.Length, 2], new double[curve.Length, 2]);
        for (int i = 0; i < curve.Length; i++)
            for (int j = 0; j < 2; j++)
                (poles[i, j], w[i, j]) = (P(curve[i].X, curve[i].Y, 10 * j), weights?[i] ?? 1);
        return Make(poles, weights is null ? null : w, uk, um, p, [0, 1], [2, 2], 1);
    }

    // A regular octagon of radius r, its 9th pole the first moved out by the gap (closed where the gap is 0); its knots
    private static (double X, double Y)[] Octagon(double r, double gap = 0) =>
        [.. Enumerable.Range(0, 9).Select(i => i == 8 ? (r + gap, 0.0) : (r * Math.Cos(Math.PI / 4 * i), r * Math.Sin(Math.PI / 4 * i)))];

    private static readonly double[] OctagonKnots = [.. Enumerable.Range(0, 9).Select(i => i / 8.0)];
    private static readonly int[] OctagonMults = [2, 1, 1, 1, 1, 1, 1, 1, 2];

    [Fact]
    public void Bounds_wider_than_a_period_or_outside_the_surface_are_not_proved()
    {
        // Review 1: a trimmed surface folds 3π back to [0, π], and a periodic spline's span was cut to a period
        var cylinder = new CylindricalSurface(new CoordinateSystem(), 5);
        foreach (var span in (double[])[3 * Math.PI, 2 * Math.PI + 0.5, 4 * Math.PI])
        {
            var found = Prove(cylinder, (new Interval(0, span), new Interval(0, 10)));
            Assert.Equal(SurfaceFoldOutcome.NotProved, found.Outcome);
            Assert.Contains("wider than a period", found.Reason);
        }
        var spline = new BSplineSurface(GeomConvert.SurfaceToBSplineSurface(new TrimmedSurface(cylinder, 0, 2 * Math.PI, 0, 10)));
        // One period, before and after it is made periodic, is proved
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(spline).Outcome);
        spline.SetUPeriodic();
        spline.ParameterBounds(out var a, out var b, out _, out _);
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(spline, (new Interval(a + 0.3, b + 0.3), new Interval(0, 10))).Outcome);
        var wide = Prove(spline, (new Interval(a, a + 1.5 * (b - a)), new Interval(0, 10)));
        Assert.Equal(SurfaceFoldOutcome.NotProved, wide.Outcome);
        Assert.Contains("wider than a period", wide.Reason);
        // A range outside a surface that isn't periodic is refused, not cut back to the surface
        var outside = Prove(BowTie(), (new Interval(0, 1), new Interval(-0.5, 0.4)));
        Assert.Equal(SurfaceFoldOutcome.NotProved, outside.Outcome);
        Assert.Contains("runs outside", outside.Reason);
        // A sphere's v past its poles likewise
        var sphere = new SphericalSurface(new CoordinateSystem(), 5);
        Assert.Equal(SurfaceFoldOutcome.NotProved, Prove(sphere, (new Interval(0, Math.PI), new Interval(-2, 1))).Outcome);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_lemon_with_both_poles_in_one_span_is_proved(bool swap)
    {
        // Review 1: one span of v reaching both poles kept one tip for both rows, so halving snapped both to one point and
        // proved another surface. The lemon (r, z) = (0, 0), (5, 5), (0, 10) at degree 2, and a cubic (0, 0), (5, 2), (5, 8),
        // (0, 10), each revolved: one-to-one but at its poles, as with a knot at v = 1/2. Along u too (swap)
        var lemon = Revolved([(0, 0), (5, 5), (0, 10)], [0, 1], [3, 3], 2, swap);
        var cubic = Revolved([(0, 0), (5, 2), (5, 8), (0, 10)], [0, 1], [4, 4], 3, swap);
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(lemon).Outcome);
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(cubic).Outcome);
        foreach (var s in (BSplineSurface[])[lemon, cubic])
        {
            var knotted = new BSplineSurface(s);
            if (swap)
                knotted.InsertUKnot(0.5, 1, 0, true);
            else
                knotted.InsertVKnot(0.5, 1, 0, true);
            Assert.Equal(SurfaceFoldOutcome.Proved, Prove(knotted).Outcome);
        }
    }

    [Theory]
    [InlineData(5e-12)]
    [InlineData(1e-11)]
    [InlineData(1e-9)]
    public void A_seam_open_by_rounding_is_not_said_to_cross(double gap)
    {
        // Review 1: the octagonal tube's seam open by more than the 1e-13 that closes it, its two sides within rounding of
        // each other, was taken for a crossing. It is a seam a little open, not a point passed through twice
        var found = Prove(Extruded(Octagon(5, gap), null, OctagonKnots, OctagonMults, 1));
        Assert.Equal(SurfaceFoldOutcome.NotProved, found.Outcome);
    }

    [Fact]
    public void A_seam_whose_weights_are_proportional_is_closed()
    {
        // Review 1: the closed tube with its last row's weights 2, not 1: a row's weights scaled together leave its curve
        // (here the seam's line) as it is, so the seam is closed and proved across, as with equal weights. The surface is
        // the same: checked at points either side of the seam against the unweighted tube's
        var w = Enumerable.Repeat(1.0, 9).ToArray();
        w[8] = 2;
        var weighted = Extruded(Octagon(5), w, OctagonKnots, OctagonMults, 1);
        var plain = Extruded(Octagon(5), null, OctagonKnots, OctagonMults, 1);
        foreach (var v in (double[])[0, 0.3, 1])
            Assert.True(weighted.Value(1, v).DistanceTo(plain.Value(1, v)) < 1e-12 && weighted.Value(0, v).DistanceTo(weighted.Value(1, v)) < 1e-12);
        Assert.Equal(SurfaceFoldOutcome.Proved, Prove(weighted).Outcome);
    }

    [Theory]
    [InlineData(1e-11, false)]
    [InlineData(1e-9, false)]
    [InlineData(1e-7, true)]
    [InlineData(1e-5, true)]
    public void A_cap_whose_apex_ring_is_tiny_is_not_said_to_cross(double ring, bool proved)
    {
        // Review 1: the revolved cap (5, 0), (5, 3), (ρ, 4), its apex a ring of radius ρ too wide to be a pole: two points of
        // the ring at angles a little apart lie within rounding of each other, and were taken for a crossing. The ring is a
        // row collapsed to within a tolerance, one point of the face to it: not proved, never crossing
        var found = Prove(Revolved([(5, 0), (5, 3), (ring, 4)], [0, 1], [3, 3], 2));
        Assert.Equal(proved ? SurfaceFoldOutcome.Proved : SurfaceFoldOutcome.NotProved, found.Outcome);
    }

    [Fact]
    public void Heavy_weights_on_a_z_polygon_are_not_a_fold()
    {
        // Review 1: a rational cubic through the z-polygon (0, 0), (10, 10), (10, −10), (20, −10), weights 1, 1e6, 1e6, 1,
        // extruded 10: its speed varies by millions within a leaf, and a normal compared with the fastest sample's was
        // taken to vanish. Its normal is the curve's, never zero: |S_u × S_v| = 10·|C'|, checked here on a fine sampling
        var s = Extruded([(0, 0), (10, 10), (10, -10), (20, -10)], [1, 1e6, 1e6, 1], [0, 1], [4, 4], 3);
        for (int k = 0; k <= 10000; k++)
        {
            var u = k / 10000.0;
            var d = s.Derivatives(u, 0.5, 1);
            Assert.True(d.DerivativeU.Cross(d.DerivativeV).Magnitude > 1, $"{u}");
        }
        var found = Prove(s);
        Assert.NotEqual(SurfaceFoldOutcome.Folds, found.Outcome);
        Assert.NotEqual(SurfaceFoldOutcome.CrossesItself, found.Outcome);
    }

    [Fact]
    public void A_derivative_stalling_at_a_crease_is_not_a_fold()
    {
        // Review 1: degree 2 through (0, 0), (5, 0), (5, 0), (5, 5), extruded: the doubled pole stalls S_u at u = 1/2, where
        // the sheet turns a corner of 90° (along x, then along y). A crease, its normals either side 90° apart, not a fold
        var s = Extruded([(0, 0), (5, 0), (5, 0), (5, 5)], null, [0, 0.5, 1], [3, 1, 3], 2);
        var at = s.Derivatives(0.5, 0.5, 1);
        Assert.True(at.DerivativeU.Magnitude < 1e-12 && at.Point.DistanceTo(P(5, 0, 5)) < 1e-12, $"{at}");
        var (before, after) = (s.Derivatives(0.4, 0.5, 1).DerivativeU, s.Derivatives(0.6, 0.5, 1).DerivativeU);
        Assert.True(Math.Abs(before.Dot(after)) < 1e-12, $"{before} {after}");
        var found = Prove(s);
        Assert.True(found.Outcome == SurfaceFoldOutcome.NotProved, $"{found}");
        Assert.Contains("crease", found.Reason);
    }

    [Theory]
    [InlineData(1e-2, SurfaceFoldOutcome.Proved)]
    [InlineData(1e-4, SurfaceFoldOutcome.Proved)]
    [InlineData(1e-9, SurfaceFoldOutcome.NotProved)]
    public void A_coil_far_from_the_origin_is_proved_as_at_it(double gap, SurfaceFoldOutcome expected)
    {
        // Review 1: the slabs that part two pieces projected their poles from the origin, so a face far from it rounded
        // them by more than the margin. Moved 1e6 each way, the coil's outcomes are those at the origin
        Assert.Equal(expected, Prove(Coil(gap), CoilBounds).Outcome);
        Assert.Equal(expected, Prove(Coil(gap, 1e6), CoilBounds).Outcome);
    }
}
