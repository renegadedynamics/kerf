using Kerf.Sketching.Numerics;
using Kerf.Sketching.Solving;

namespace Kerf.Sketching.Tests;

/// <summary>Kerf's own angle functions against <see cref="Math"/>, the QR factorisation, and the analytic Jacobian against differences.</summary>
public class NumericsTests
{
    // ---- Kerf's atan2, cosine and sine ----

    [Fact]
    public void Atan2_is_within_four_units_in_the_last_place_of_Math()
    {
        // Math.Atan2 is itself within an ulp or so of the true value on .NET's platforms; this bounds Kerf's error near it
        var random = new Random(31101);
        double worst = 0;
        for (int i = 0; i < 200_000; i++)
        {
            double y = (random.NextDouble() - 0.5) * Math.Pow(10, random.Next(-6, 7));
            double x = (random.NextDouble() - 0.5) * Math.Pow(10, random.Next(-6, 7));
            double kerf = KerfAngles.Atan2(y, x), math = Math.Atan2(y, x);
            worst = Math.Max(worst, Math.Abs(kerf - math) / (Math.BitIncrement(Math.Abs(math)) - Math.Abs(math)));
        }

        Assert.True(worst <= 4, $"Kerf's atan2 is {worst} ulps from Math.Atan2 at worst");
    }

    [Fact]
    public void Atan2_at_the_axes_and_diagonals()
    {
        Assert.Equal(0, KerfAngles.Atan2Degrees(0, 0));
        Assert.Equal(0, KerfAngles.Atan2Degrees(0, 5));
        Assert.Equal(90, KerfAngles.Atan2Degrees(5, 0));
        Assert.Equal(180, KerfAngles.Atan2Degrees(0, -5));
        Assert.Equal(-90, KerfAngles.Atan2Degrees(-5, 0));
        Assert.Equal(45, KerfAngles.Atan2Degrees(1, 1), 13);
        Assert.Equal(-135, KerfAngles.Atan2Degrees(-1, -1), 13);
        Assert.Equal(30, KerfAngles.Atan2Degrees(1, Math.Sqrt(3)), 13);
    }

    [Fact]
    public void Cosine_and_sine_of_degrees_are_exact_at_right_angles_and_near_Math_elsewhere()
    {
        foreach (int k in new[] { -8, -4, -3, -2, -1, 0, 1, 2, 3, 4, 7 })
        {
            var (c, s) = KerfAngles.CosSinDegrees(90.0 * k);
            int q = ((k % 4) + 4) % 4;
            Assert.Equal(q switch { 0 => 1.0, 2 => -1.0, _ => 0.0 }, c);
            Assert.Equal(q switch { 1 => 1.0, 3 => -1.0, _ => 0.0 }, s);
        }

        var random = new Random(31102);
        double worst = 0;
        for (int i = 0; i < 200_000; i++)
        {
            double degrees = (random.NextDouble() - 0.5) * 1440;
            var (c, s) = KerfAngles.CosSinDegrees(degrees);
            double radians = (degrees - 360 * Math.Round(degrees / 360)) * Math.PI / 180;   // reduced first, so Math's conversion loses little
            worst = Math.Max(worst, Math.Max(Math.Abs(c - Math.Cos(radians)), Math.Abs(s - Math.Sin(radians))));
        }

        // Math's own conversion to radians rounds, so the comparison is absolute: both are within a few 1e-16
        Assert.True(worst <= 1e-15, $"Kerf's cos and sin differ from Math's by {worst} at worst");
    }

    // ---- QR ----

    [Fact]
    public void QR_solves_least_squares_and_reports_rank()
    {
        // A = [1 0; 0 1; 1 1], b = (1, 2, 3.3): the normal equations give x = (1.1, 2.1)
        double[] a = [1, 0, 1, 0, 1, 1];   // by columns
        var qr = new DenseQr((double[])a.Clone(), 3, 2);
        double[] x = qr.SolveLeastSquares([1, 2, 3.3]);
        Assert.Equal(1.1, x[0], 14);
        Assert.Equal(2.1, x[1], 14);
        Assert.Equal(2, qr.Rank(1e-10));

        // Pivoting puts the larger column first; a dependent column makes the rank 2 of 3
        var deficient = new DenseQr([1, 0, 0, 0, 3, 0, 1, 3, 0], 3, 3);
        Assert.Equal(2, deficient.Permutation(0));
        Assert.Equal(2, deficient.Rank(1e-10));
    }

    [Fact]
    public void QR_of_a_transposed_system_gives_its_minimum_norm_solution()
    {
        // x + y = 2 (one row of A, given as Aᵀ's column): the minimum-norm solution is (1, 1); a repeated row follows
        var qr = new DenseQr([1, 1, 2, 2], 2, 2);
        double[] w = qr.MinimumNormTransposedSolve([2, 4], qr.Rank(1e-10));
        Assert.Equal(1, w[0], 14);
        Assert.Equal(1, w[1], 14);
    }

    // ---- The Jacobian ----

    public static TheoryData<string> Sketches => [.. JacobianSketches().Keys];

    [Theory]
    [MemberData(nameof(Sketches))]
    public void The_analytic_Jacobian_matches_central_differences(string name)
    {
        var system = new SketchSystem(JacobianSketches()[name]);
        int m = system.Rows.Length, n = system.VariableCount;
        var x = (double[])system.Start.Clone();
        var r = new double[m];
        var jacobian = new double[m * n];
        SketchSolver.Evaluate(system, x, r, jacobian);
        var plus = new double[m];
        var minus = new double[m];
        const double h = 1e-6;
        for (int j = 0; j < n; j++)
        {
            double keep = x[j];
            x[j] = keep + h;
            SketchSolver.Evaluate(system, x, plus, []);
            x[j] = keep - h;
            SketchSolver.Evaluate(system, x, minus, []);
            x[j] = keep;
            for (int i = 0; i < m; i++)
            {
                double numeric = (plus[i] - minus[i]) / (2 * h);
                double analytic = jacobian[i * n + j];
                Assert.True(Math.Abs(numeric - analytic) <= 1e-6 * (1 + Math.Abs(analytic)),
                            $"{name}: row {i} ({system.Owners[system.Rows[i].Owner]}), variable {j}: analytic {analytic}, differences {numeric}");
            }
        }
    }

    // Every kind of row, at drawn positions that don't meet them
    private static Dictionary<string, ConstrainedSketch> JacobianSketches()
    {
        var b = new ConstrainedSketch()
            .Line("l1", new(0.3, -0.2), new(9.7, 1.4)).Line("l2", new(1.1, 4.8), new(8.2, 7.3))
            .Circle("c1", new(2.2, 9.1), 3.3).Arc("a1", new(12.1, 3.2), new(15.4, 2.9), new(11.6, 6.8))
            .Arc("a2", new(20.3, -4.1), new(23.2, -3.3), new(18.4, -1.2)).Point("p", new(4.4, 2.6)).Point("q", new(-3.1, 5.5));
        var e = b.Ellipse("e1", new(-6.2, -3.3), new(-1.4, -1.1), 2.1)
                 .EllipseArc("e2", new(3.1, 11.2), new(4.3, 15.9), 2.4, new(6.1, 12.4), new(0.6, 13.1));
        return new()
        {
            ["coincident"] = b.Coincident("k", "p", "l1.end"),
            ["on line"] = b.On("k", "p", "l1"),
            ["on circle"] = b.On("k", "p", "c1"),
            ["on arc"] = b.On("k", "p", "a1"),
            ["horizontal and vertical"] = b.Horizontal("k", "l1").Vertical("k2", "p", "q"),
            ["parallel"] = b.Parallel("k", "l1", "l2"),
            ["perpendicular"] = b.Perpendicular("k", "l1", "l2"),
            ["collinear"] = b.Collinear("k", "l1", "l2"),
            ["tangent line circle"] = b.Tangent("k", "l1", "c1"),
            ["tangent line arc"] = b.Tangent("k", "a1", "l2"),
            ["tangent circles"] = b.Tangent("k", "c1", "a1"),
            ["tangent inside"] = new ConstrainedSketch().Circle("c1", new(0, 0), 5).Arc("a1", new(1, 0.5), new(3.1, 0.2), new(0.4, 2.9)).Tangent("k", "c1", "a1"),
            ["tangent at ends"] = b.Tangent("k", "l1.end", "a1.start").Tangent("k2", "a1.end", "a2.start"),
            ["equal"] = b.Equal("k", "l1", "l2").Equal("k2", "c1", "a1").Equal("k3", "a2", "a1"),
            ["concentric"] = b.Concentric("k", "c1", "a2"),
            ["midpoint"] = b.Midpoint("k", "p", "l1").Midpoint("k2", "q", "a1"),
            ["symmetric"] = b.Symmetric("k", "p", "q", "l2").Symmetric("k2", "l1.start", "q", "p"),
            ["fix"] = b.Fix("k", "l1").Fix("k2", "c1").Fix("k3", "a1").Fix("k4", "p", new(1, 2)).WithPoint("a1.end", new(10, 7)).WithPoint("l1.start", new(-1, 0)),
            ["distances"] = b.Distance("k", "p", "q", 3).Distance("k2", "p", "l2", 2).Distance("k3", "l1", "l2", 4)
                             .HorizontalDistance("k4", "p", "q", 1).VerticalDistance("k5", "q", "p", 2),
            ["length radius diameter"] = b.Length("k", "l1", 4).Radius("k2", "c1", 2).Radius("k3", "a1", 2).Diameter("k4", "a2", 3),
            ["angle and sweep"] = b.Angle("k", "l1", "l2", Angle.FromDegrees(37)).SweepAngle("k2", "a1", Angle.FromDegrees(123)),
            ["on a spline"] = b.Spline("s", [new(1, 1), new(4, 6), new(9, -2), new(13, 3), new(17, 0.5)]).On("k", "p", "s").On("k2", "q", "s"),
            ["tangent at a spline's ends"] = b.Spline("s", [new(9.9, 1.2), new(12, 4), new(15, 0), new(15.6, 3.1)])
                .Spline("s2", [new(15.2, 2.8), new(18, 7), new(22, 5)], degree: 2)
                .Tangent("k", "s.start", "l1.end").Tangent("k2", "s.end", "a1.start").Tangent("k3", "s2.start", "s.end"),
            ["on ellipse"] = e.On("k", "p", "e1").On("k2", "q", "e2"),
            ["elliptical arc's own"] = e,
            ["tangent line ellipse"] = e.Tangent("k", "l1", "e1").Tangent("k2", "e2", "l2"),
            ["tangent line ellipse at a point"] = e.Coincident("j", "l1.end", "e2.start").Tangent("k", "l1", "e2"),
            ["tangent at elliptical ends"] = e.Tangent("k", "l1.end", "e2.start").Tangent("k2", "e2.end", "a1.start").Tangent("k3", "a2.end", "e2.start"),
            ["tangent ellipses at a point"] = e.On("j", "p", "e1").On("j2", "p", "e2").Tangent("k", "e1", "e2")
                                               .On("j3", "q", "e1").On("j4", "q", "c1").Tangent("k2", "c1", "e1"),
            ["ellipse axis"] = e.Horizontal("k", "e1").Vertical("k2", "e2").Angle("k3", "l1", "e1", Angle.FromDegrees(25)).Parallel("k4", "e2", "l2"),
            ["ellipse radii"] = e.MajorRadius("k", "e1", 4).MinorRadius("k2", "e2", 1.5),
            ["concentric ellipses"] = e.Concentric("k", "e1", "c1").Concentric("k2", "e2", "e1"),
            ["midpoint of an elliptical arc"] = e.Midpoint("k", "p", "e2"),
            ["symmetric about an ellipse"] = e.Symmetric("k", "p", "q", "e1"),
            ["fix ellipses"] = e.Fix("k", "e1").Fix("k2", "e2").WithPoint("e2.end", new(1, 13)).WithPoint("e1.major", new(-2, 2)),
            // Splines and ellipses together: a spline's parameter after the ellipses' minor radii, and a spline's end leg
            // along an elliptical arc's tangent at its ends
            ["on a spline and an ellipse"] = e.Spline("s", [new(-4, -1), new(-1, 3), new(2, -2), new(5, 1)]).On("k", "p", "s").On("k2", "p", "e1"),
            ["tangent at a spline's and an elliptical arc's ends"] = e.Spline("s", [new(9.9, 1.2), new(12, 4), new(7.5, 10.1), new(6.3, 12.9)])
                .Tangent("k", "s.end", "e2.start").Tangent("k2", "e2.end", "s.start"),
        };
    }
}
