using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>The fourth review of lane RCF: holes under a round that decision 88712 doesn't count, a convex edge and a concave one in one call. All are older than the lane.</summary>
public class FilletTangentEndReview4Tests
{
    private static readonly Alignment Base = new(Align.Center, Align.Center, Align.Minimum);

    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation(x0, y0, z0) * new Box(x1 - x0, y1 - y0, z1 - z0, align: new Alignment(Align.Minimum, Align.Minimum, Align.Minimum));

    private static Part Bar(double x, double y, double z, double radius, double height) => Placement.Translation(x, y, z) * new Cylinder(radius, height, align: Base);

    private static Edge At(Part part, double x, double y, double z) => part.Edges().OrderBy(e => e.DistanceTo(new Point3D(x, y, z))).First();

    private static void AddUp(Part part, Edge edge, Edge foot, double radius)
    {
        double alone = Fillet(part, [edge], radius).Value.Volume + Fillet(part, [foot], radius).Value.Volume - part.Volume;
        Result<Part> both = Fillet(part, [edge, foot], radius);
        if (both.IsSuccess)
        {
            Assert.Equal(alone, both.Value.Volume, 1e-5);
        }
    }

    // A hole just under the plate's edge, and no hole anywhere near the wall's foot 28 away: a patch closes the part of the hole's mouth under the round
    [Theory]
    [InlineData(2.0, 2.0, 0.2)]
    [InlineData(2.0, 5.0, 0.2)]
    [InlineData(1.5, 3.0, 0.1)]
    public void A_hole_under_the_convex_edge_alone_stays_open(double radius, double hole, double under)
    {
        Part part = Block(0, 0, 0, 43, 60, 10) + Block(28, 0, 0, 43, 60, 22) - Bar(radius - under + hole, 30, -1, hole, 14);
        AddUp(part, At(part, 0, 3, 10), At(part, 28, 3, 10), radius);
    }

    // A round bar's end, with a blind hole across the bar that the end's round runs over, and the foot of that hole
    [Fact]
    public void A_round_bars_end_over_a_cross_hole_leaves_it_open()
    {
        Part part = Placement.Rotation(y: Angle.FromDegrees(90)) * new Cylinder(12, 70) - Bar(27.3735, 0, 0, 6.4, 40);
        AddUp(part, part.Edges().Single(e => e.PositionAt(0.5).X > 34.9 && e.PositionAt(0.2).X > 34.9), part.Edges().Single(e => Math.Abs(e.PositionAt(0.1).Z) < 1e-6 && Math.Abs(e.PositionAt(0.4).Z) < 1e-6 && e.PositionAt(0.1).X < 34), 2.56);
    }

    // The mouth of the hole under the foot is rounded, so no edge of it is sharp
    [Theory]
    [InlineData(1.5, 0.45)]
    [InlineData(2.0, 0.15)]
    public void A_hole_with_a_rounded_mouth_counts_as_a_hole(double radius, double under)
    {
        const double hole = 0.6, mouth = 0.2;
        double x = radius - under + hole + mouth;
        Part part = Block(0, 0, 0, 40, 40, 10) + Block(25, 0, 0, 40, 40, 22) - Bar(x, 13, -1, hole + mouth, 14) - Bar(25 - x, 27, -1, hole, 14);
        part = Fillet(part, [part.Edges().Single(e => Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && Math.Abs(e.PositionAt(0.5).DistanceTo(new Point3D(25 - x, 27, 10)) - hole) < 1e-6)], mouth).Value;
        AddUp(part, At(part, 0, 3, 10), At(part, 25, 3, 10), radius);
    }
}
