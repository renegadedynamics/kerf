// GitHub issues 114 to 118: sweeps that came out wrong, or not as their sections, with nothing said (kernel decisions
// 83201 to 83205).
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepIssuesTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static readonly Line Straight = new(P(0, 0, 0), P(0, 0, 30));

    private static Sketch Up(double z, Sketch sketch, double turn = 0) => (Sketch)(Placement.Translation(0, 0, z) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(turn)) * sketch);

    private static Sketch Disc(double radius, double x = 0, double y = 0) => (Sketch)(Placement.Translation(x, y) * new Circle(radius));

    private static ModelSweepFrame Turning(double degrees) => ModelSweepFrame.Rail(new Helix(30 * 360 / degrees, 30, 10));

    private static Result<Swept<ModelShape>> Through(IEnumerable<IShape> sections, ModelSweepFrame? frame = null, IShape1D? path = null) =>
        Sweep(sections, path ?? Straight, new ModelSweepOptions { Multisection = true, Frame = frame ?? ModelSweepFrame.MinimalTwist, Corners = SweepCorners.Mitered });

    private static Result<Swept<ModelShape>> Spaced(ModelSweepFrame? frame, params Sketch[] sections) =>
        Through(sections.Select((s, k) => (IShape)Up(30.0 * k / (sections.Length - 1), s)), frame);

    private static double Cone(double a, double b, double height) => Math.PI * height / 3 * (a * a + a * b + b * b);

    private static void Quiet(Result<Swept<ModelShape>> swept)
    {
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Empty(swept.Diagnostics);
    }

    private static double AreaAt(Result<Swept<ModelShape>> swept, double z) =>
        Section((Shape)swept.Value.Shape.Shape, Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Area;

    // ---- 118: circles whose seams the frame turns apart ----

    // 20°, 30° and 35° came out 2308.8, 2251.0 and 2214.2: the pairing took one circle's seam for the other's
    [Theory]
    [InlineData(1)]
    [InlineData(20)]
    [InlineData(30)]
    [InlineData(35)]
    [InlineData(40)]
    [InlineData(90)]
    public void Equal_discs_along_a_turning_rail_make_a_cylinder(double degrees)
    {
        var swept = Spaced(Turning(degrees), Disc(5), Disc(5));
        Quiet(swept);
        // The turning frame is fitted, within 2e-7 of the size
        Assert.Equal(750 * Math.PI, swept.Value.Shape.Volume, 5e-4);
        Assert.Equal(25 * Math.PI, AreaAt(swept, 15), 5e-5);
        // One side and two ends where the seams are near, as before; two sides where they are far apart
        Assert.Equal(degrees < 36 ? 3 : 4, swept.Value.Shape.Faces().Count);
    }

    [Theory]
    [InlineData(5, 5, 25)]
    [InlineData(5, 3, -25)]
    [InlineData(5, 3, 350)]
    public void Discs_whose_own_seams_are_turned_make_a_cone(double first, double second, double turn)
    {
        var swept = Through([Up(0, Disc(first)), Up(30, Disc(second), turn)]);
        Quiet(swept);
        Assert.Equal(Cone(first, second, 30), swept.Value.Shape.Volume, 1e-5);
    }

    [Theory]
    [InlineData(0, 30, 60)]
    [InlineData(0, 50, 60)]
    [InlineData(0, 30, -20)]
    [InlineData(-23, 22, 39)]
    public void Three_discs_with_their_seams_apart_make_a_cylinder(double a, double b, double c)
    {
        var swept = Through([Up(0, Disc(5), a), Up(15, Disc(5), b), Up(30, Disc(5), c)]);
        Quiet(swept);
        Assert.Equal(750 * Math.PI, swept.Value.Shape.Volume, 1e-4);
    }

    // A turned circle is the caller's still: its edge made the side
    [Fact]
    public void The_history_of_a_turned_circle_is_kept()
    {
        Wire[] rings = [.. new[] { (0.0, 0.0), (30.0, 25.0) }.Select(at => ((Face)Up(at.Item1, Disc(5), at.Item2).Faces()[0]).OuterWire().Value)];
        var swept = Sweeps.Sweep([.. rings.Select(w => (Shape)w)], ShapeFactory.FromEdges([Straight.Edges()[0]]).Value).Value;
        foreach (var ring in rings)
            Assert.Single(swept.History.Generated(ring.Edges().Single()), s => s.Type == ShapeKind.Face);
    }
}
