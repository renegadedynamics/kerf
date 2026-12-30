// A draft of an outline's whole side with free-form faces (decision 88303), each against the volume of its outline moved in or out: at
// a distance d in from a smooth outline without hollows, an area A round a length L leaves A - L d + pi d^2
using Kerf.Geometry;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class OutlineDraftTests
{
    private static readonly Point3D[] Points = [new(30, 0, 0), new(0, 18, 0), new(-30, 0, 0), new(0, -18, 0)];

    private static readonly Sketch Oval = FillOutline(new Spline(Points, periodic: true)).Value;

    private static Part Prism(double height) => Extrude(Oval, height).Value;

    private static List<Face> Sides(Shape shape) => [.. shape.Faces().Where(f => f.GeometryKind == GeometryKind.Extrusion)];

    // The volume the outline sweeps from one height to another, moved in by the slope times the height
    private static double Volume(double from, double to, double slope)
    {
        double area = Oval.Area, length = Oval.Edges().Sum(e => e.Length);
        double At(double z) => area * z - length * slope * z * z / 2 + Math.PI * slope * slope * z * z * z / 3;
        return At(to) - At(from);
    }

    [Theory]
    [InlineData(0, 3)]
    [InlineData(0, -3)]
    [InlineData(20, 3)]
    [InlineData(8, 3)]
    [InlineData(8, -5)]
    public void A_splined_side_leans_about_the_neutral_plane(double neutral, double degrees)
    {
        Part prism = Prism(20);
        prism = prism.WithTag("side", Sides(prism.Shape)[0]).WithTag("lid", prism.Faces().OrderBy(f => f.Center().Z).Last());
        var made = Draft(prism, prism.TaggedFace("side").Value, new Frame3D(new Point3D(0, 0, neutral), Direction3D.UnitZ), Angle.FromDegrees(degrees));
        Assert.True(made.IsSuccess, made.Error?.Message);
        double expected = Volume(-neutral, 20 - neutral, Math.Tan(degrees * Math.PI / 180));
        Assert.Equal(expected, made.Value.Volume, 1e-6 * expected);
        Assert.True(made.Value.IsValid);
        Assert.Equal(20, made.Value.TaggedFace("lid").Value.Center().Z, 1e-9);
        Assert.NotEmpty(made.Value.Tagged("side").Value);
    }

    // A boss's side about the plate it stands on, and a pocket's about the plate's top: the pocket opens
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_splined_boss_and_a_splined_pocket(bool boss)
    {
        double slope = Math.Tan(3 * Math.PI / 180);
        Part plate = new Box(100, 80, 20);
        Part part = boss ? plate + Placement.Translation(0, 0, 10) * Prism(12) : plate - Placement.Translation(0, 0, -2) * Prism(12);
        var made = Draft(part, Sides(part.Shape), new Frame3D(new Point3D(0, 0, boss ? 10 : -2), Direction3D.UnitZ), Angle.FromDegrees(3));
        Assert.True(made.IsSuccess, made.Error?.Message);
        // (a pocket's side leans the way its own outward normal does: up it grows wider)
        double expected = 160000 + (boss ? Volume(0, 12, slope) : -Volume(0, 12, -slope));
        Assert.Equal(expected, made.Value.Volume, 1e-7 * expected);
        Assert.True(made.Value.IsValid);
    }

    // Only a part of the outline, or a side that ends on a slanting face, is refused as it was
    [Fact]
    public void Part_of_an_outline_is_refused()
    {
        Part prism = Prism(20);
        Part half = prism - Placement.Translation(50, 0, 10) * new Box(100, 100, 100);
        var made = Draft(half, Sides(half.Shape), Frame3D.XY, Angle.FromDegrees(3));
        Assert.Equal(ModelingDiagnostics.DraftFailed, made.Error!.Code);
        Assert.Contains("a draft takes planes, cylinders and cones", made.Error.Message);
    }

    // The whole outline's sides, but drafted about a plane that doesn't cross them: the reason given isn't the faces' kind
    [Fact]
    public void An_outline_off_the_neutral_plane_is_refused_for_that()
    {
        Part prism = Prism(20);
        var made = Draft(prism, Sides(prism.Shape), new Frame3D(new Point3D(0, 0, 30), Direction3D.UnitZ), Angle.FromDegrees(3));
        Assert.Equal(ModelingDiagnostics.DraftFailed, made.Error!.Code);
        Assert.Equal("The faces to draft are the sides of an extruded outline, but the neutral plane doesn't cross them.", made.Error.Message);
    }

    [Fact]
    public void A_draft_past_the_middle_is_a_failure_that_names_the_side()
    {
        Part prism = Prism(20);
        var made = Draft(prism, Sides(prism.Shape), Frame3D.XY, Angle.FromDegrees(60));
        Assert.Equal(ModelingDiagnostics.DraftFailed, made.Error!.Code);
        Assert.True(made.Error.Shapes[0].IsSame(Sides(prism.Shape)[0]));
    }
}
