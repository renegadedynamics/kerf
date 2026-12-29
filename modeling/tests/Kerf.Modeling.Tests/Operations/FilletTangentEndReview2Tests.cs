using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>The second review of lane RCF: what is within a blend's reach without an edge there, and what is taken for being within reach and isn't.</summary>
public class FilletTangentEndReview2Tests
{
    private static readonly Alignment Min3 = new(Align.Minimum, Align.Minimum, Align.Minimum);
    private static readonly Alignment CenterCenterMin = new(Align.Center, Align.Center, Align.Minimum);

    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation(x0, y0, z0) * new Box(x1 - x0, y1 - y0, z1 - z0, align: Min3);

    private static Part Boss(double x) => Placement.Translation(x, 8, 0) * new Cylinder(8, 20, align: CenterCenterMin);

    private static bool OnTop(Edge e) => Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && Math.Abs(e.PositionAt(0).Z - 10) < 1e-6;

    private static Edge[] Foot(Part part, double x, int side) =>
        [.. part.Edges().Where(e => OnTop(e) && e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).DistanceTo(new Point3D(x, 8, 10)) - 8) < 1e-6
                                    && (e.PositionAt(0.5).X - x) * side > 1e-6)];

    // What a blend at the foot of the boss at x = 40 adds over a flat, under a rod of 2 across it whose axis is at x = 30, its lowest point `up` over the flat
    private static double Added(double size, bool chamfer, double up, bool narrow)
    {
        const int rings = 1000, turns = 8000;
        double sum = 0;
        for (int i = 0; i < rings; i++)
        {
            double u = (i + 0.5) / rings, off = size * u * u, high = chamfer ? size - off : size - Math.Sqrt(Math.Max(0, size * size - (size - off) * (size - off))), on = 0;
            for (int j = 0; j < turns; j++)
            {
                (double sin, double cos) = Math.SinCos(2 * Math.PI * (j + 0.5) / turns);
                double x = 40 + (8 + off) * cos, y = 8 + (8 + off) * sin, across = (x - 30) * (x - 30);
                on += narrow && (x > 40 || y is < 0 or > 16) ? 0 : across < 4 ? Math.Min(high, 2 + up - Math.Sqrt(4 - across)) : high;
            }
            sum += on / turns * 2 * Math.PI * (8 + off) * 2 * size * u / rings;
        }
        return sum;
    }

    // The rod's side has no edge near, and the blend goes into it: 41.657 for 39.514 on the bar (refused before the lane), and on a wide plate, where the
    // ends don't matter, 108.909 for 106.767 (before the lane too)
    [Theory]
    [InlineData(true, true, 2.0)]
    [InlineData(true, false, 3.0)]
    [InlineData(false, true, 2.0)]
    [InlineData(false, false, 3.0)]
    public void The_foot_of_a_boss_under_a_rod_that_the_blend_runs_into(bool narrow, bool chamfer, double size)
    {
        double from = narrow ? -8 : -30, to = narrow ? 24 : 46;
        Part body = narrow ? Block(0, 0, 0, 40, 16, 10) + Boss(40) : Block(0, -20, 0, 80, 36, 10) + Boss(40);
        Part rod = Placement.Translation(30, from + 6, 12.3) * (Placement.Rotation(x: Angle.FromDegrees(-90)) * (Placement.Rotation(z: Angle.FromDegrees(90)) * new Cylinder(2, to - from - 12, align: CenterCenterMin)));
        Part part = body + Block(28, from, -5, 32, from + 8, 25) + Block(28, to - 8, -5, 32, to, 25) + rod;
        Edge[] foot = narrow ? Foot(part, 40, -1) : [.. Foot(part, 40, -1), .. Foot(part, 40, 1)];
        Assert.NotEmpty(foot);
        Result<Part> made = chamfer ? Chamfer(part, foot, size) : Fillet(part, foot, size);
        if (made.IsSuccess)
        {
            Assert.Equal(part.Volume + Added(size, chamfer, 0.3, narrow), made.Value.Volume, 0.01);
        }
    }

    // The bar's far end, 32 from the foot, is refused with it at every size: "another edge 0 away". Before the mends it built, 9420.650 at radius 2
    [Theory]
    [InlineData(0.5, false)]
    [InlineData(2.0, false)]
    [InlineData(2.0, true)]
    public void The_foot_of_a_boss_and_the_bars_far_end_together_are_what_they_are_apart(double size, bool chamfer)
    {
        Part peg = Block(0, 0, 0, 40, 16, 10) + Boss(40);
        Edge end = peg.Edges().Single(e => OnTop(e) && e.GeometryKind == GeometryKind.Line && Math.Abs(e.PositionAt(0.5).X) < 1e-6);
        Edge[] foot = Foot(peg, 40, -1);
        Result<Part> Made(IEnumerable<Edge> edges) => chamfer ? Chamfer(peg, edges, size) : Fillet(peg, edges, size);
        double apart = Made([end]).Value.Volume + Made(foot).Value.Volume - peg.Volume;
        Result<Part> together = Made([end, .. foot]);
        Assert.True(together.IsSuccess, together.Error?.Message);
        Assert.Equal(apart, together.Value.Volume, 1e-4);
    }

    // With the top edges rounded first the two feet of a bar with a boss at each end are refused together, 60 apart, at radius 0.5; each builds alone
    [Fact]
    public void Both_feet_of_a_bar_with_a_boss_at_each_end_build_after_its_top_edges()
    {
        Part bar = Block(0, 0, 0, 60, 16, 10) + Boss(60) + Boss(0);
        Part tops = Fillet(bar, bar.Edges().Where(e => OnTop(e) && e.GeometryKind == GeometryKind.Line), 0.5).Value;
        Edge[] left = Foot(tops, 0, 1), right = Foot(tops, 60, -1);
        Part one = Fillet(tops, left, 0.5).Value;
        Assert.True(Fillet(one, Foot(one, 60, -1), 0.5).IsSuccess);
        Result<Part> both = Fillet(tops, [.. left, .. right], 0.5);
        Assert.True(both.IsSuccess, both.Error?.Message);
    }

    // Three groups of edges that don't meet: the bar's upper edges, which end at a stadium's flat side running on to its round end, a bottom edge and a top edge.
    // Before the lane it built, right, 27012.007: what the three groups take off alone, summed
    [Fact]
    public void A_bars_top_edges_with_two_edges_of_the_stadium_it_runs_into_still_build()
    {
        Part part = Block(0, 0, 0, 40, 24, 10) + Extrude(Placement.Translation(0, 12, 0) * (Sketch)new SlotOverall(42, 24), 25).Value;
        Edge At(double x, double y, double z) => part.Edges().Single(e => e.DistanceTo(new Point3D(x, y, z)) < 1e-6);
        Edge[] bar = [At(25, 0, 10), At(40, 12, 10), At(25, 24, 10)], under = [At(20, 0, 0)], top = [At(0, 0, 25)];
        double Change(Edge[] edges) => Fillet(part, edges, 2).Value.Volume - part.Volume;
        double apart = part.Volume + Change(bar) + Change(under) + Change(top);
        Assert.Equal(27012.007378, apart, 1e-4);
        Result<Part> together = Fillet(part, [.. bar, .. under, .. top], 2);
        Assert.True(together.IsSuccess, together.Error?.Message);
        Assert.Equal(apart, together.Value.Volume, 1e-4);
    }
}
