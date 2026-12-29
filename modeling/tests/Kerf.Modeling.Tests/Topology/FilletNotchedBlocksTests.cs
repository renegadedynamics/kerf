using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Blocks with square notches, every edge of the top and each notch's inner upright rounded in one call, with a dimple or a hole beside one of the edges. Right is the
/// same block without the hollow, less what the round leaves of it. Outer uprights nobody asked for were rounded too, without a word (kernel decision 95274).
/// </summary>
public class FilletNotchedBlocksTests
{
    private static Part Cube(double x0, double x1, double y0, double y1) => (Part)(Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, 0) * new Box(x1 - x0, y1 - y0, 20));

    private static Part Rod(double radius, double bottom, double top, double x, double y) => (Part)(Placement.Translation(x, y, (bottom + top) / 2) * new Cylinder(radius, top - bottom));

    private static Part Notched(string shape) => shape switch
    {
        "L" => Less(Cube(4, 16, 3, 11)),
        "T" => Less(Cube(4, 16, 3, 11), Cube(-16, -4, 3, 11)),
        "U" => Less(Cube(-5, 5, 2, 11)),
        "step" => Less(Cube(4, 16, 3, 11), Cube(9, 16, -3, 4)),
        "wide step" => Less(Cube(0, 16, 3, 11), Cube(8, 16, -3.5, 4)),
        _ => Less(Cube(4, 16, 3, 11), Cube(-16, -4, -11, -3)),
    };

    private static Part Less(params Part[] notches) => notches.Aggregate((Part)new Box(30, 20, 10), static (p, q) => (Part)(p - q));

    private static bool OnTop(Edge e) => e.GeometryKind == GeometryKind.Line && Math.Abs(e.PositionAt(0).Z - 5) < 1e-6 && Math.Abs(e.PositionAt(1).Z - 5) < 1e-6;

    // The straight edges of the top, and the uprights with material on three sides
    private static List<Edge> Asked(Part part, Part block) => [.. part.Edges().Where(e => OnTop(e) || (e.GeometryKind == GeometryKind.Line && Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 9
        && new[] { (-1, -1), (-1, 1), (1, -1), (1, 1) }.Count(d => block.IsInside(new Point3D(e.Center().X + 0.01 * d.Item1, e.Center().Y + 0.01 * d.Item2, 0))) == 3))];

    private static double Below(double size, double u) => u >= size ? 0 : size - Math.Sqrt(size * size - (size - u) * (size - u));

    // A height that depends on the distance from the edge, over a disc whose middle is a distance from it
    private static double OverDisc(double radius, double at, Func<double, double> height)
    {
        const int n = 20_000;
        return Enumerable.Range(0, n).Select(i => Math.PI * (i + 0.5) / n).Sum(a => 2 * radius * radius * Math.Sin(a) * Math.Sin(a) * height(at - radius * Math.Cos(a))) * Math.PI / n;
    }

    // All but the last three are from the 279 in 927 that came out wrong without a word; the last three numbers are where the hollow's middle is, and how far it is from the edge beside it
    [Theory]
    [InlineData("L", 1, 0.5, 10, 9.5, 1.8, 1.2)]
    [InlineData("L", 1, 0.3, 0.2, -14.2, 0, 0.8)]
    [InlineData("L", 1, 0.5, 1, 0, -9.2, 0.8)]
    [InlineData("L", 2, 0.3, 0.2, 0, -8.8, 1.2)]
    [InlineData("L", 2, 0.5, 1, 2.8, 6.5, 1.2)]
    [InlineData("L", 2, 0.5, 10, 7.3, 0.8, 2.2)]
    [InlineData("L", 3, 0.3, 0.2, -6, -7.8, 2.2)]
    [InlineData("L", 3, 0.5, 1, 0, -7.8, 2.2)]
    [InlineData("L", 3, 0.5, 10, 9.5, 1.8, 1.2)]
    [InlineData("T", 1, 0.3, 0.2, 9.5, 1.8, 1.2)]
    [InlineData("T", 1, 0.5, 10, -13.8, -3.5, 1.2)]
    [InlineData("T", 1, 0.5, 1, 7.3, 2.2, 0.8)]
    [InlineData("T", 2, 0.3, 0.2, 12.8, -3.5, 2.2)]
    [InlineData("T", 2, 0.5, 10, -14.2, -3.5, 0.8)]
    [InlineData("T", 2, 0.5, 1, 0, -7.8, 2.2)]
    [InlineData("T", 3, 0.5, 10, 14.2, -3.5, 0.8)]
    [InlineData("T", 3, 0.3, 0.2, -1.8, 6.5, 2.2)]
    [InlineData("T", 3, 0.5, 1, 0, -8.8, 1.2)]
    [InlineData("U", 1, 0.5, 10, 13.8, 4, 1.2)]
    [InlineData("U", 1, 0.3, 0.2, -13.8, 4, 1.2)]
    [InlineData("U", 1, 0.5, 1, 8, 8.8, 1.2)]
    [InlineData("U", 2, 0.5, 1, -10, 8.8, 1.2)]
    [InlineData("U", 2, 0.5, 10, 6.2, 6, 1.2)]
    [InlineData("U", 2, 0.3, 0.2, -7.2, 6, 2.2)]
    [InlineData("U", 3, 0.5, 1, 6.2, 6, 1.2)]
    [InlineData("U", 3, 0.3, 0.2, 14.2, 0, 0.8)]
    [InlineData("U", 3, 0.5, 10, 13.8, 4, 1.2)]
    [InlineData("Z", 1, 0.5, 10, 9.5, 2.2, 0.8)]
    [InlineData("Z", 1, 0.3, 0.2, -7.3, -2.2, 0.8)]
    [InlineData("Z", 1, 0.5, 1, 7.3, 2.2, 0.8)]
    [InlineData("Z", 2, 0.3, 0.2, -9.3, 8.8, 1.2)]
    [InlineData("Z", 2, 0.5, 10, -12.8, 6.1, 2.2)]
    [InlineData("Z", 2, 0.5, 1, 2.8, 6.5, 1.2)]
    [InlineData("Z", 3, 0.5, 1, -5.5, 7.8, 2.2)]
    [InlineData("Z", 3, 0.3, 0.2, 9.5, 2.2, 0.8)]
    [InlineData("Z", 3, 0.5, 10, -13.8, 3.5, 1.2)]
    [InlineData("step", 1, 0.3, 0.2, 2.8, 6.5, 1.2)]
    [InlineData("step", 1, 0.5, 1, 14.2, -6.5, 0.8)]
    [InlineData("step", 1, 0.5, 10, 7.8, 0, 1.2)]
    [InlineData("step", 2, 0.3, 0.2, 12, -4.2, 1.2)]
    [InlineData("step", 2, 0.5, 1, -9.3, 8.8, 1.2)]
    [InlineData("step", 2, 0.5, 10, -5.5, 8.8, 1.2)]
    [InlineData("wide step", 3, 0.3, 0.2, -14.2, 0, 0.8)]
    [InlineData("wide step", 3, 0.5, 1, 0, -8.8, 1.2)]
    [InlineData("wide step", 3, 0.5, 10, -12.8, 0, 2.2)]
    public void A_hollow_beside_an_edge_leaves_the_edges_not_asked_for_alone(string shape, double size, double radius, double deep, double x, double y, double u)
    {
        Part block = Notched(shape), part = (Part)(block - Rod(radius, deep > 5 ? -6 : 5 - deep, 8, x, y));
        Result<Part> plain = Fillet(block, Asked(block, block), size), made = Fillet(part, Asked(part, block), size);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.Equal(plain.Value.Volume - OverDisc(radius, u, v => Math.Max(0, deep - Below(size, v))), made.Value.Volume, 2e-3);
        Assert.All(block.Edges().Where(e => Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 9).Except(Asked(block, block)), e => Assert.Contains(made.Value.Edges(), o => o.DistanceTo(e.Center()) < 1e-6));
    }

    // A step with a hole or a dimple on its flat, and edges of both its levels: (x, y, z) of each edge's middle. The change is the same step's without the hollow, less
    // what the round takes of it, as built without the hollow and cut again
    [Theory]
    [InlineData(0.5, 9, 14, 1.1, 1.5, -6.318348, new double[] { 8, 5, 6, 8, 0, 9, 14, 0, 6, 20, 0, 3 })]
    [InlineData(0.3, 0.2, 9.4, 1.2, 1, -5.374803, new double[] { 8, 5, 6, 8, 0, 9, 14, 0, 6, 14, 10, 6, 20, 10, 3 })]
    public void A_hollow_on_a_step_leaves_the_edges_not_asked_for_alone(double radius, double deep, double x, double y, double size, double change, double[] middles)
    {
        Part block = (Part)((Part)(Placement.Translation(10, 5, 6) * new Box(20, 10, 12)) - (Part)(Placement.Translation(14.5, 5, 9.5) * new Box(13, 12, 7)));
        Part part = (Part)(block - Rod(radius, 6 - deep, 9, x, y));
        Edge[] asked = [.. middles.Chunk(3).Select(m => part.Edges().Single(e => e.GeometryKind == GeometryKind.Line && e.PositionAt(0.5).DistanceTo(new Point3D(m[0], m[1], m[2])) < 1e-6))];
        Result<Part> made = Fillet(part, asked, size);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.Equal(change, made.Value.Volume - part.Volume, 1e-4);
    }
}
