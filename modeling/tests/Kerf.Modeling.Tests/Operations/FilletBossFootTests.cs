using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// Issue 211: the foot of a boss whose uprights are sharp, rounded all the way round (kernel decisions 88706 to 88708). The ball turns about each
/// upright, so each corner has a part of a ring. Every volume is worked out by hand from the outline.
/// </summary>
public class FilletBossFootTests
{
    private static readonly Alignment CenterCenterMin = new(Align.Center, Align.Center, Align.Minimum);

    private static readonly double[] Square = [-15, -10, 15, -10, 15, 10, -15, 10];
    private static readonly double[] Skew = [-15, -10, 12, -12, 17, 9, -9, 13];
    private static readonly double[] SkewEll = [-15, -10, 15, -12, 13, 1, 1, -1, 3, 14, -15, 12];
    private static readonly double[] Tee = [-15, -5, 15, -5, 15, 5, 5, 5, 5, 15, -5, 15, -5, 5, -15, 5];

    // A plate 60 x 60 x 6 under z = 0, and a boss 12 high of the outline on it
    private static Part Boss(double[] outline, double lean = 0) =>
        (Part)(Placement.Translation(0, 0, -6) * (Part)new Box(60, 60, 6, align: CenterCenterMin))
        + (Part)Extrude((Sketch)new Polygon(Points(outline)), 12, new ModelExtrudeOptions { Taper = Angle.FromDegrees(lean) }).Value;

    private static Point3D[] Points(double[] outline) => [.. Enumerable.Range(0, outline.Length / 2).Select(i => new Point3D(outline[2 * i], outline[2 * i + 1], 0))];

    private static Edge[] Foot(Part boss) =>
        [.. boss.Edges().Where(e => e.PositionAt(0.5) is var p && Math.Abs(p.Z) < 1e-9 && Math.Abs(p.X) < 20 && Math.Abs(p.Y) < 20)];

    // Along an edge, r^2 (1 - pi/4). At an outward corner turned through t, a ring t r^3 (5/6 - pi/4) (Pappus); at an inward one turned through t
    // the two rounds share r^3 (5/3 - pi/2) tan(t/2)
    private static double Added(double[] outline, double r)
    {
        Point3D[] points = Points(outline);
        double sum = 0;
        for (int i = 0; i < points.Length; i++)
        {
            Vector3D before = new(points[(i + points.Length - 1) % points.Length], points[i]), after = new(points[i], points[(i + 1) % points.Length]);
            double turn = Math.Atan2(before.X * after.Y - before.Y * after.X, before.Dot(after));
            sum += after.Magnitude * r * r * (1 - Math.PI / 4) + (turn > 0 ? turn * r * r * r * (5.0 / 6 - Math.PI / 4) : -r * r * r * (5.0 / 3 - Math.PI / 2) * Math.Tan(-turn / 2));
        }
        return sum;
    }

    public static TheoryData<double[], double> Outlines => new()
    {
        { Square, 0.1 }, { Square, 1 }, { Square, 3 }, { Skew, 1 }, { Skew, 4.5 }, { Tee, 1 }, { Tee, 4.5 }, { SkewEll, 2 },
    };

    [Theory]
    [MemberData(nameof(Outlines))]
    public void The_foot_of_a_boss_with_sharp_uprights_is_rounded_all_round(double[] outline, double radius)
    {
        Part boss = Boss(outline);
        Edge[] foot = Foot(boss);
        Assert.Equal(outline.Length / 2, foot.Length);
        Result<Part> made = Fillet(boss, foot, radius);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        double want = Added(outline, radius);
        Assert.Equal(want, made.Value.Volume - boss.Volume, 3e-4 + 1e-5 * want);
    }

    [Fact]
    public void Two_foot_edges_that_meet_at_a_sharp_upright_are_rounded()
    {
        Part boss = Boss(Square);
        Edge[] foot = Foot(boss);
        Edge longer = foot.First(e => e.Length > 25), shorter = foot.First(e => e.Length < 25);
        Part made = Fillet(boss, [longer, shorter], 1).Value;
        Assert.True(made.IsValid);
        Assert.Equal(50 * (1 - Math.PI / 4) + Math.PI / 2 * (5.0 / 6 - Math.PI / 4), made.Volume - boss.Volume, 1e-4);
        Assert.Single(made.Faces(), f => f.GeometryKind == GeometryKind.Torus);
    }

    // Each end is on the next wall's plane carried on, as ChFi3d ends one edge alone: at u from the wall the strip stops u / tan(60) short
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(5)]
    public void Some_of_a_hexagons_foot_edges_end_on_the_next_walls(int count)
    {
        double[] hexagon = [.. Enumerable.Range(0, 6).SelectMany(i => new[] { 12 * Math.Cos(i * Math.PI / 3), 12 * Math.Sin(i * Math.PI / 3) })];
        Part boss = Boss(hexagon);
        Edge[] foot = [.. Foot(boss).OrderBy(e => (Math.Atan2(e.PositionAt(0.5).Y, e.PositionAt(0.5).X) + 2 * Math.PI) % (2 * Math.PI))];
        Part made = Fillet(boss, foot.Take(count), 2).Value;
        Assert.True(made.IsValid);
        double corner = 8 * (5.0 / 6 - Math.PI / 4);
        Assert.Equal(count * 12 * 4 * (1 - Math.PI / 4) + (count - 1) * Math.PI / 3 * corner - 2 * corner / Math.Sqrt(3), made.Volume - boss.Volume, 1e-3);
    }

    [Fact]
    public void Walls_that_lean_are_refused_at_the_corner_without_advice_and_build_with_every_upright_rounded()
    {
        Part boss = Boss(Square, lean: 5);
        Result<Part> refused = Fillet(boss, Foot(boss), 1);
        Assert.True(refused.IsFailure);
        Assert.Contains("two of its edges meet at the foot of a sharp edge", refused.Error!.Message);
        Assert.EndsWith("room on that face for the round.", refused.Error.Message); // a smaller radius, or one upright rounded, mostly didn't build

        Edge[] uprights = [.. boss.Edges().Where(e => Math.Abs(e.TangentAt(0.5).Z) > 0.9 && e.PositionAt(0.5).Z > 0)];
        Assert.Equal(4, uprights.Length);
        Part soft = Fillet(boss, uprights, 0.05).Value;
        Result<Part> made = Fillet(soft, Foot(soft), 1);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.InRange(made.Value.Volume - soft.Volume, 17, 18);
    }
}
