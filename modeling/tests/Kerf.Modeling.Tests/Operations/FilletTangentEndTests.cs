using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// Lane RCF: a bar with a round boss as wide as the bar, whose sides run tangent into the boss (cause F1 of the rig: 32 fillets SolidCore builds and
/// Kerf refused). Kernel decisions 4061 to 4066. Every volume is worked out by slices of the round, apart from the kernel.
/// </summary>
public class FilletTangentEndTests
{
    private static readonly Alignment Min3 = new(Align.Minimum, Align.Minimum, Align.Minimum);
    private static readonly Alignment CenterCenterMin = new(Align.Center, Align.Center, Align.Minimum);

    // A bar 40 or 80 x 16 x 10 along x, and a boss of 8 to z = 20 at x = 40, its cylinder's seam at an angle from the x axis
    private static Part Peg(double seam = 0, double length = 40) =>
        new Box(length, 16, 10, align: Min3) + (Placement.Translation(40, 8, 0) * (Placement.Rotation(z: Angle.FromDegrees(seam)) * new Cylinder(8, 20, align: CenterCenterMin)));

    private static Edge TopEdge(Part peg, double y) =>
        peg.Edges().Single(e => e.GeometryKind == GeometryKind.Line && Math.Abs(e.PositionAt(0.5).Y - y) < 1e-6 && Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && e.Length > 20);

    // The boss's foot on the bar's top: every arc of it at z = 10 that isn't inside the bar's end
    private static Edge[] Foot(Part peg, double length = 40) =>
        [.. peg.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && e.PositionAt(0.5).X < length - 1e-6
                                   && Math.Abs(e.PositionAt(0.5).DistanceTo(new Point3D(40, 8, 10)) - 8) < 1e-6)];

    // How far a round, or a chamfer, of size d is above its face at x from its contact
    private static double Section(double d, double x, bool chamfer) => chamfer ? d - x : d - Math.Sqrt(Math.Max(0, d * d - (d - x) * (d - x)));

    // By slices, their widths squared at the edge where the section is steep
    private static double Slices(double d, Func<double, double> across, bool chamfer)
    {
        const int n = 20000;
        double sum = 0;
        for (int i = 0; i < n; i++)
        {
            double u = (i + 0.5) / n, x = d * u * u;
            sum += Section(d, x, chamfer) * across(x) * 2 * d * u / n;
        }
        return sum;
    }

    // Off a top edge: at y from the side, the bar runs from x = 0 to the boss
    private static double Taken(double d, bool chamfer) => Slices(d, y => 40 - Math.Sqrt(64 - (8 - y) * (8 - y)), chamfer);

    // On half the foot: at x from the boss, the arc of 8 + x within the bar's sides
    private static double Added(double d, bool chamfer) => Slices(d, x => 2 * (8 + x) * Math.Asin(8 / (8 + x)), chamfer);

    private static void Is(Result<Part> made, double volume)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(volume, made.Value.Volume, 1e-6 * volume);
    }

    // A case the Mac refuses, and Linux some of them, and Windows builds (for 0.15.0): there, right as above or refused as a fillet that failed
    private static void IsOrRefusedOffWindows(Result<Part> made, double volume)
    {
        if (!OperatingSystem.IsWindows() && made.IsFailure)
        {
            Assert.Equal(ModelingDiagnostics.FilletFailed, made.Error?.Code);
            return;
        }
        Is(made, volume);
    }

    [Theory]
    [InlineData(2.0, 0.0, false)]
    [InlineData(0.3, 0.0, false)]
    [InlineData(4.5, 180.0, false)]
    [InlineData(2.0, 90.0, false)]
    [InlineData(2.0, 270.0, false)]
    [InlineData(2.0, 0.0, true)]
    [InlineData(1.0, 270.0, true)] // the seam on the tangent line itself
    [InlineData(1.0, 90.0, true)]
    [InlineData(4.5, 180.0, true)]
    public void A_top_edge_ends_at_the_boss_its_face_runs_tangent_into(double size, double seam, bool chamfer)
    {
        Part peg = Peg(seam);
        double one = Taken(size, chamfer);
        foreach (double y in (double[])[0, 16])
        {
            Is(Made(peg, [TopEdge(peg, y)], size, chamfer), peg.Volume - one);
        }
        Is(Made(peg, [TopEdge(peg, 0), TopEdge(peg, 16)], size, chamfer), peg.Volume - 2 * one);
    }

    [Theory]
    [InlineData(2.0, 0.0, false)]
    [InlineData(0.3, 0.0, false)]
    [InlineData(4.5, 180.0, false)]
    [InlineData(2.0, 90.0, false)] // 9433.315 for 9434.384, valid and silent, with one end settled and the other guessed
    [InlineData(2.0, 100.0, false)] // the round's contact leaves the bar on the second edge of the foot
    [InlineData(2.0, 0.0, true)]
    [InlineData(1.0, 90.0, true)]
    [InlineData(4.5, 100.0, true)]
    public void The_foot_of_the_boss_ends_on_the_bars_sides(double size, double seam, bool chamfer)
    {
        Part peg = Peg(seam);
        Is(Made(peg, Foot(peg), size, chamfer), peg.Volume + Added(size, chamfer));
    }

    [Theory]
    [InlineData(2.0, 0.0, false)]
    [InlineData(4.5, 90.0, false)]
    [InlineData(2.0, 45.0, true)]
    public void The_foot_of_a_boss_in_the_middle_of_the_bar_is_built_on_both_sides(double size, double seam, bool chamfer)
    {
        Part peg = Peg(seam, 80);
        Edge[] foot = Foot(peg, 80);
        Is(Made(peg, foot, size, chamfer), peg.Volume + 2 * Added(size, chamfer));
        Is(Made(peg, foot.Where(e => e.PositionAt(0.5).X < 40), size, chamfer), peg.Volume + Added(size, chamfer));
    }

    // Together, the ball at the foot rolls over the top edge's round: what the two give one after the other. SolidCore gives 9399.383293 at 2 and
    // 9305.429 at 5; ending one edge right and guessing at the other gave 9402.436 and 9332.014, valid
    [Theory]
    [InlineData(1.0, 0.0, 9412.006916)]
    [InlineData(2.0, 0.0, 9399.383264)]
    [InlineData(2.0, 90.0, 9399.383264)]
    [InlineData(2.0, 180.0, 9399.383264)]
    [InlineData(2.0, 270.0, 9399.383264)]
    [InlineData(5.0, 0.0, 9305.429624)]
    public void A_top_edge_and_the_foot_together_are_what_they_are_one_after_the_other(double radius, double seam, double volume)
    {
        Part peg = Peg(seam);
        // At 5 the Mac refuses the two together ("couldn't be built there right") and the foot after the top edge ("no surface could be made"),
        // which the other systems build; for 0.15.0
        Action<Result<Part>, double> check = radius == 5 ? IsOrRefusedOffWindows : Is;
        check(Fillet(peg, [TopEdge(peg, 0), .. Foot(peg)], radius), volume);
        Part first = Fillet(peg, [TopEdge(peg, 0)], radius).Value;
        check(Fillet(first, Foot(first), radius), volume);
        if (radius < 5)
        {
            // Both top edges with it: as much again off the other side, the two corners apart from one another
            Is(Fillet(peg, [TopEdge(peg, 0), TopEdge(peg, 16), .. Foot(peg)], radius), 2 * volume - peg.Volume - Added(radius, false));
        }
    }

    // Two chamfers that meet there aren't told apart from one after the other: refused, saying to do so
    [Fact]
    public void A_top_edges_chamfer_and_the_foots_together_are_refused_and_build_one_after_the_other()
    {
        Part peg = Peg();
        var together = Chamfer(peg, [TopEdge(peg, 0), .. Foot(peg)], 2);
        Assert.True(together.IsFailure);
        Assert.Contains("It builds in two: chamfer the convex edges first, and then the others.", together.Error?.Message, StringComparison.Ordinal);
        Part first = Chamfer(peg, [TopEdge(peg, 0)], 1).Value;
        Is(Chamfer(first, Foot(first), 2), 9432.066057);
    }

    // The sides leaning in 5 degrees, the boss a cone: the two rounds together built 8278.857 for SolidCore's 8277.104, valid, with an end guessed at
    [Fact]
    public void On_a_drafted_peg_the_two_rounds_together_are_refused_without_advice_that_fails()
    {
        Sketch outline = new Rectangle(40, 16, align: new(Align.Minimum, Align.Minimum)) + Placement.Translation(40, 8, 0) * new Circle(8);
        double step = 10 * Math.Tan(Math.PI / 36);
        Part peg = Extrude([outline.Faces().Single()], 10, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value
                   + Placement.Translation(40, 8, 10) * new Cone(8 - step, 8 - 2 * step, 10, align: CenterCenterMin);
        Edge[] top = [.. peg.Edges().Where(e => Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && Math.Abs(e.PositionAt(0).Z - 10) < 1e-6)];
        Edge front = top.Where(e => e.GeometryKind == GeometryKind.Line && e.Length > 20).MinBy(e => e.PositionAt(0.5).Y)!;
        var together = Fillet(peg, [front, .. top.Where(e => e.GeometryKind == GeometryKind.Circle && e.PositionAt(0.5).X < 39)], 2);
        Assert.True(together.IsFailure);
        Assert.EndsWith("couldn't be built there right.", together.Error?.Message, StringComparison.Ordinal); // the foot is refused after the top edge too
    }

    // Unlike radii: the ball at the foot rolls over the top edge's round, integrated along its path without the kernel (one top edge, radius a, the foot b)
    [Theory]
    [InlineData(1.0, 2.0, 9424.214880)]
    [InlineData(2.0, 1.0, 9387.706050)]
    [InlineData(3.0, 0.5, 9345.211544)]
    [InlineData(0.5, 3.0, 9450.781695)]
    public void A_top_edge_and_the_foot_of_unlike_radii_build_together(double top, double foot, double volume)
    {
        foreach (double seam in new[] { 0.0, 90 })
        {
            Part peg = Peg(seam);
            Result<Part> made = Fillet(peg, [new EdgeFillet(TopEdge(peg, 0), top), .. Foot(peg).Select(e => new EdgeFillet(e, foot))]);
            if (top == 3 && seam == 0)
            {
                IsOrRefusedOffWindows(made, volume); // the Mac says that the foot "couldn't be built there right"; for 0.15.0
                continue;
            }
            Is(made, volume);
        }
    }

    // Past the end of a flat, or over a hole, nearer the wall than the radius: ChFi3d's was valid and 2.276 and 0.540 short (kernel decision 4069)
    [Theory]
    [InlineData(0.5, 2.0, false)]
    [InlineData(4.0, 5.0, false)]
    [InlineData(4.0, 5.0, true)]
    public void The_foots_round_runs_off_the_flat_before_the_bars_sides(double gap, double radius, bool hole)
    {
        double at = hole ? 40 : 8 + gap, middle = 32 - gap - 1.5;
        Part bar = (Part)new Box(at, 16, 10, align: Min3) + Placement.Translation(at, 8, 0) * new Cylinder(8, 20, align: CenterCenterMin);
        bar = hole ? bar - Placement.Translation(middle, 8, -1) * new Cylinder(1.5, 30, align: CenterCenterMin) : bar;
        Edge[] foot = [.. bar.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && e.PositionAt(0.5).X < at - 1e-6
                                                 && Math.Abs(e.PositionAt(0.5).DistanceTo(new Point3D(at, 8, 10)) - 8) < 1e-6)];

        // Rings about the boss, each cut off by the bar's sides and by its end or the hole
        const int rings = 1500, turns = 4000;
        double sum = 0;
        for (int i = 0; i < rings; i++)
        {
            double u = (i + 0.5) / rings, off = radius * u * u;
            int on = 0;
            for (int j = 0; j < turns; j++)
            {
                (double sin, double cos) = Math.SinCos(Math.PI * (0.5 + (j + 0.5) / turns));
                double x = at + (8 + off) * cos, y = 8 + (8 + off) * sin;
                on += y is > 0 and < 16 && (hole ? (x - middle) * (x - middle) + (y - 8) * (y - 8) > 2.25 : x > 0) ? 1 : 0;
            }
            sum += Section(radius, off, false) * (8 + off) * Math.PI * on / turns * 2 * radius * u / rings;
        }
        Result<Part> made = Fillet(bar, foot, radius);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(bar.Volume + sum, made.Value.Volume, 0.002);
    }

    [Theory]
    [InlineData(false, "radius")]
    [InlineData(true, "length")]
    public void A_foot_nearer_another_boss_than_its_size_is_refused(bool chamfer, string measure)
    {
        Part bar = (Part)new Box(18, 16, 10, align: Min3) + Placement.Translation(0, 8, 0) * new Cylinder(8, 20, align: CenterCenterMin)
                   + Placement.Translation(18, 8, 0) * new Cylinder(8, 20, align: CenterCenterMin);
        Edge[] foot = [.. bar.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6
                                                 && Math.Abs(e.PositionAt(0.5).DistanceTo(new Point3D(10, 8, 10))) < 1e-6)];
        Assert.Single(foot);
        Result<Part> made = Made(bar, foot, 5, chamfer); // 9005.499 for 9015.713, valid, as a round
        Assert.True(made.IsFailure);
        Assert.Contains($"ry a smaller {measure}", made.Error?.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("beside them", made.Error?.Message, StringComparison.Ordinal);
    }

    // A boss in the middle, every level edge at once: 14544.537 for 14506.828 chamfered 2, valid and silent, and 14693.163 for 14683.125 rounded 2,
    // with corner patches where the boss's wall touches the bar's sides (kernel decision 4070)
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Every_level_edge_of_a_bar_with_its_boss_in_the_middle_is_refused(bool chamfer)
    {
        Part bar = Peg(0, 80);
        Edge[] level = [.. bar.Edges().Where(e => Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && Math.Abs(e.PositionAt(0).Z - 10) < 1e-6)];
        Result<Part> made = Made(bar, level, 2, chamfer);
        Assert.True(made.IsFailure);
        Assert.DoesNotContain("It builds in two", made.Error?.Message, StringComparison.Ordinal);
    }

    private static Result<Part> Made(Part part, IEnumerable<Edge> edges, double size, bool chamfer) => chamfer ? Chamfer(part, edges, size) : Fillet(part, edges, size);

    // A bar 100 x 30 x 10 with a boss of 20 at its end, its foot rounded 2: the bar's top edge ends on that round, tangent to where it ends on the
    // bar's side, and the round of the edge runs on along it to the boss's wall. By hand: the highest a ball can reach at each place on the
    // bar, its centre the radius inside the side and under the top and the foot's round; past the wall the boss stands whole
    // (SolidCore: 49712.428168 and 49780.532198). In one piece, as read from a file, the upright line there was refused (kernel decision 4066)
    [Theory]
    [InlineData(2.0, false, 49712.428155)]
    [InlineData(2.0, true, 49712.428155)]
    [InlineData(0.5, false, 49780.532201)]
    [InlineData(0.5, true, 49780.532201)]
    public void A_top_edge_that_ends_on_the_foots_round_runs_on_along_it_to_the_boss(double radius, bool clean, double volume)
    {
        Part bar = (Part)(Placement.Translation(0, -15, 0) * (Part)new Box(100, 30, 10, align: Min3)) + (Part)new Cylinder(20, 20, align: CenterCenterMin);
        Part rounded = Fillet(bar, bar.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && e.PositionAt(0.5).X > 0), 2).Value;
        rounded = clean ? rounded.Clean() : rounded;
        foreach (double y in new[] { -15.0, 15 })
        {
            Edge top = rounded.Edges().Single(e => e.GeometryKind == GeometryKind.Line && Math.Abs(e.PositionAt(0.5).Y - y) < 1e-6 && Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && e.Length > 50);
            Is(Fillet(rounded, [top], radius), volume);
        }
    }
}
