using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// The review of lane RCF: the foot of a boss as wide as its bar, where the round's contact runs off the bar's top before it gets to the bar's sides: at another
/// boss, a rib, a hole or the bar's own end. Each must be right or refused. A bar wider than the boss gives these same volumes for the round over the narrow bar.
/// </summary>
public class FilletTangentEndReviewTests
{
    private static readonly Alignment Min3 = new(Align.Minimum, Align.Minimum, Align.Minimum);
    private static readonly Alignment CenterCenterMin = new(Align.Center, Align.Center, Align.Minimum);

    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation(x0, y0, z0) * new Box(x1 - x0, y1 - y0, z1 - z0, align: Min3);

    private static Part Boss(double x, double seam = 0) =>
        Placement.Translation(x, 8, 0) * (Placement.Rotation(z: Angle.FromDegrees(seam)) * new Cylinder(8, 20, align: CenterCenterMin));

    private static Edge[] Foot(Part part, double x) =>
        [.. part.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && e.PositionAt(0.5).X < x - 1e-6
                                    && Math.Abs(e.PositionAt(0.5).DistanceTo(new Point3D(x, 8, 10)) - 8) < 1e-6)];

    // The round of a ball of r at the foot of the boss at (x, 8), over that part of the bar's top there is: the sides cut it off at y = 0 and 16
    private static double Added(double r, double x, Func<double, double, bool> top)
    {
        const int rings = 1000, turns = 6000;
        double sum = 0;
        for (int i = 0; i < rings; i++)
        {
            double u = (i + 0.5) / rings, off = r * u * u, high = r - Math.Sqrt(Math.Max(0, r * r - (r - off) * (r - off)));
            int on = 0;
            for (int j = 0; j < turns; j++)
            {
                (double sin, double cos) = Math.SinCos(Math.PI * (0.5 + (j + 0.5) / turns));
                double px = x + (8 + off) * cos, py = 8 + (8 + off) * sin;
                on += py is > 0 and < 16 && top(px, py) ? 1 : 0;
            }
            sum += high * (8 + off) * Math.PI * on / turns * 2 * r * u / rings;
        }
        return sum;
    }

    private static void IsRightOrRefused(Part part, double x, double r, Func<double, double, bool> top)
    {
        Edge[] foot = Foot(part, x);
        Assert.NotEmpty(foot);
        Result<Part> made = Fillet(part, foot, r);
        if (made.IsSuccess)
        {
            Assert.Equal(part.Volume + Added(r, x, top), made.Value.Volume, 0.002);
        }
    }

    [Theory] // The gap between the two bosses is less than the radius
    [InlineData(4.0, 5.0)] // adds 107.179 for 108.295
    [InlineData(2.0, 5.0)] // 10.210 short
    [InlineData(0.5, 5.0)] // 12.184 short
    [InlineData(0.5, 2.0)] // 1.503 short
    [InlineData(6.0, 5.0)] // clear of it: right
    public void The_foot_of_one_boss_nearer_another_than_the_radius(double gap, double radius)
    {
        double length = 16 + gap;
        Part bar = Block(0, 0, 0, length, 16, 10) + Boss(0) + Boss(length);
        IsRightOrRefused(bar, length, radius, (x, y) => x * x + (y - 8) * (y - 8) > 64);
    }

    [Theory] // A rib 3 high across the bar
    [InlineData(4.0, 5.0)] // adds 106.438 for 108.239
    [InlineData(0.5, 2.0)] // adds 14.727 for 17.002
    public void The_foot_of_a_boss_nearer_a_rib_than_the_radius(double gap, double radius) =>
        IsRightOrRefused(Block(0, 0, 0, 40, 16, 10) + Block(20, 0, 0, 32 - gap, 16, 13) + Boss(40), 40, radius, (x, _) => x > 32 - gap);

    [Theory] // The bar ends nearer the boss than the radius
    [InlineData(4.0, 5.0)] // 1.800 short
    [InlineData(0.5, 2.0)] // 2.276 short
    [InlineData(2.0, 5.0)] // right
    public void The_foot_of_a_boss_nearer_the_bars_end_than_the_radius(double gap, double radius) =>
        IsRightOrRefused(Block(0, 0, 0, 8 + gap, 16, 10) + Boss(8 + gap), 8 + gap, radius, (x, _) => x > 0);

    [Theory] // A hole of 3 across
    [InlineData(4.0, 5.0)] // adds 107.803 for 108.343
    [InlineData(2.0, 5.0)] // right
    public void The_foot_of_a_boss_nearer_a_hole_than_the_radius(double gap, double radius)
    {
        double hole = 32 - gap - 1.5;
        Part bar = Block(0, 0, 0, 40, 16, 10) + Boss(40) - Placement.Translation(hole, 8, -1) * new Cylinder(1.5, 30, align: CenterCenterMin);
        IsRightOrRefused(bar, 40, radius, (x, y) => (x - hole) * (x - hole) + (y - 8) * (y - 8) > 2.25);
    }

    [Fact] // At 100 times the size the foot alone was refused, with "fillet the convex ones first, and then the others"
    public void Where_only_the_foot_was_asked_for_the_advice_is_not_to_fillet_the_convex_edges_first()
    {
        Part peg = (Block(0, 0, 0, 40, 16, 10) + Boss(40, 90)).Scaled(100);
        Edge[] foot = [.. peg.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 1000) < 1e-4 && e.PositionAt(0.5).X < 3999)];
        Assert.NotEmpty(foot);
        Result<Part> made = Fillet(peg, foot, 300);
        if (made.IsFailure)
        {
            Assert.DoesNotContain("convex edges first", made.Error!.Message, StringComparison.Ordinal);
        }
    }

    [Theory] // The drafted peg was refused with "fillet the convex ones first, and then the others"
    [InlineData(false)]
    [InlineData(true)]
    public void The_advice_given_on_a_drafted_peg_works_when_it_is_followed(bool far)
    {
        Sketch outline = new Rectangle(40, 16, align: new(Align.Minimum, Align.Minimum)) + Placement.Translation(40, 8, 0) * new Circle(8);
        double step = 10 * Math.Tan(Math.PI / 36);
        Part peg = Extrude([outline.Faces().Single()], 10, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value
                   + Placement.Translation(40, 8, 10) * new Cone(8 - step, 8 - 2 * step, 10, align: CenterCenterMin);
        Edge[] top = [.. peg.Edges().Where(e => Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && Math.Abs(e.PositionAt(0).Z - 10) < 1e-6)];
        Edge front = top.Where(e => e.GeometryKind == GeometryKind.Line && e.Length > 20).OrderBy(e => e.PositionAt(0.5).Y).ElementAt(far ? 1 : 0);
        Result<Part> together = Fillet(peg, [front, .. top.Where(e => e.GeometryKind == GeometryKind.Circle && e.PositionAt(0.5).X < 39)], 2);
        if (together.IsFailure && together.Error!.Message.Contains("convex edges first", StringComparison.Ordinal))
        {
            Result<Part> convex = Fillet(peg, [front], 2);
            Assert.True(convex.IsSuccess, convex.Error?.Message);
            Edge[] foot = [.. convex.Value.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && e.PositionAt(0.5).X < 39 && Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6
                                                              && Math.Abs(e.PositionAt(0).Z - 10) < 1e-6)];
            Assert.NotEmpty(foot);
            Result<Part> then = Fillet(convex.Value, foot, 2);
            Assert.True(then.IsSuccess, then.Error?.Message);
        }
    }

    [Fact] // 14544.537 for 14506.828, with two patches and no warning, before the lane too: the half bar with its boss is refused
    public void Both_kinds_of_chamfer_on_a_bar_with_its_boss_in_the_middle_are_twice_the_half_bars()
    {
        static Edge[] Level(Part part, bool foot, double length) =>
            [.. part.Edges().Where(e => Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && Math.Abs(e.PositionAt(0).Z - 10) < 1e-6
                                        && (e.GeometryKind == GeometryKind.Circle) == foot && (length > 40 || e.PositionAt(0.5).X < 40 - 1e-6))];

        Part half = Block(0, 0, 0, 40, 16, 10) + Boss(40);
        Part first = Chamfer(half, Level(half, false, 40), 2).Value;
        double taken = half.Volume - Chamfer(first, Level(first, true, 40), 2).Value.Volume;
        Part bar = Block(0, 0, 0, 80, 16, 10) + Boss(40);
        Result<Part> made = Chamfer(bar, [.. Level(bar, false, 80), .. Level(bar, true, 80)], 2);
        if (made.IsSuccess)
        {
            Assert.Equal(bar.Volume - 2 * taken, made.Value.Volume, 0.002);
        }
    }
}
