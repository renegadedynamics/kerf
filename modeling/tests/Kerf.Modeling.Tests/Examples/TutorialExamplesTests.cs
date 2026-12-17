using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Examples;

using Kerf;
using Kerf.Modeling;

/// <summary>
/// The .NET API (units 10M2 and 10M3) on build123d's classic tutorials, as modeling/docs/design.md shows them: a plate
/// with holes, a filleted box, and a sketch extruded and cut as a chain of operations that return results. Each result is checked against its volume worked out by hand.
/// </summary>
public class TutorialExamplesTests
{
    [Fact]
    public void APlateWithHoles()
    {
        Part plate = new Box(80, 60, 10);
        plate -= new GridPlacements(60, 40, 2, 2) * new Cylinder(5, 10);

        Assert.IsType<Part>(plate);
        Check.AlmostEqual(80 * 60 * 10 - 4 * Math.PI * 5 * 5 * 10, plate.Volume, 5);
        Assert.Equal(10, plate.Faces().Count);
        // The holes' walls, found by type rather than by index
        Assert.Equal(4, plate.Faces().Where(GeometryKind.Cylinder).Count);
        Assert.All(plate.Faces().Where(GeometryKind.Cylinder), f => Check.AlmostEqual(5, f.Radius!.Value, 7));
    }

    [Fact]
    public void AFilletedBox()
    {
        Part box = new Box(30, 20, 10);
        Result<Part> rounded = Fillet(box, box.Edges().ParallelTo(Axis3D.ZAxis), 3);
        Result<Part> tooLarge = Fillet(box, box.Edges(), 20);
        string shown = tooLarge.Match(p => $"{p.Volume:F0} mm³", error => error.Message);

        Assert.True(rounded.TryGetValue(out var part));
        Check.AlmostEqual(10 * (30 * 20 - 4 * (3 * 3 - Math.PI * 3 * 3 / 4)), part.Volume, 5);
        Assert.Equal(10, part.Faces().Count);

        // A radius larger than the box can take: a failure a caller can expect, as a result
        Assert.True(tooLarge.IsFailure);
        Assert.Equal(ModelingDiagnostics.FilletFailed, tooLarge.Error!.Code);
        Assert.StartsWith("The fillet with a radius of 20", shown);
        // Reading a failure's value is a programmer's error
        Assert.Contains("modeling.fillet-failed", Assert.ThrowsAny<InvalidOperationException>(() => tooLarge.Value).Message);
    }

    [Fact]
    public void ASketchExtrudedAndCut()
    {
        Sketch profile = new Circle(20) - new Rectangle(10, 10);
        Result<Part> pocketed =
            from disc in Extrude(profile, 5)
            let top = disc.Faces().Where(GeometryKind.Plane).OrderBy(Axis3D.ZAxis).Last()
            from pocket in Extrude(Frame3D.Of(top) * (Placement.Translation(12, 0) * new Circle(4)), -2)
            from cut in disc.Subtract(pocket)
            select cut;

        Assert.IsType<Sketch>(profile);
        var pocketedDisc = pocketed.Value;
        Check.AlmostEqual((Math.PI * 20 * 20 - 10 * 10) * 5 - Math.PI * 4 * 4 * 2, pocketedDisc.Volume, 5);
        // The pocket's floor is the one planar face between the top and the bottom
        Assert.Equal(3, pocketedDisc.Faces().ParallelTo(Axis3D.ZAxis).GroupBy(Axis3D.ZAxis).Count);
        Check.AlmostEqual(3, pocketedDisc.Faces().ParallelTo(Axis3D.ZAxis).GroupBy(Axis3D.ZAxis)[1].Single().Center().Z, 7);
    }
}
