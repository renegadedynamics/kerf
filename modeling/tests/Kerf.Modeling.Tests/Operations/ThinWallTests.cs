// A wall too thin is refused (kernel decision 96401; OVC's reviewer's lead). A plate 10 by 10 by 1 hollowed outwards by 1
// with its top open has a wall of 176.652; the wall made by 0.5 (78.901), given as the wall made by 1 to the check a
// repaired shell must pass, passed it: every face of the plate is within 1 of the opening, so no segment of the wall was
// tried, and nothing bounded its volume from below.
using Kerf.Offsets;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class ThinWallTests
{
    private static Face Top(Part part) => part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!;

    private static Kerf.Topology.Face KernelTop(Kerf.Topology.Shape shape) =>
        shape.AllFaces().MaxBy(f => f.AllVertices().Min(v => v.Point.Z));

    [Theory]
    [InlineData(1, 176.6519)]
    [InlineData(-0.3, 38.148)]
    public void A_plate_hollowed_is_its_wall_and_half_of_it_is_refused(double thickness, double wall)
    {
        Part plate = new Box(10, 10, 1);
        var made = Kerf.Modeling.Operations.Hollow(plate, thickness, new ModelOffsetOptions { Openings = [Top(plate)] });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(wall, made.Value.Volume, 1e-3);
        var half = Kerf.Modeling.Operations.Hollow(plate, thickness / 2, new ModelOffsetOptions { Openings = [Top(plate)] });
        Assert.True(half.IsSuccess, half.Error?.Message);
        // As Hollow checks a repaired shell: the volume's checks, then the faces'
        var input = plate.Solids()[0].AsShape();
        var top = KernelTop(input);
        Assert.Null(OffsetVolumes.Check(input, thickness, JoinKind.Arc, ((IShape)made.Value).AsShape(), "The hollow solid", isWall: true));
        Assert.Null(OffsetVolumes.CheckFaces(input, thickness, JoinKind.Arc, ((IShape)made.Value).AsShape(), [top], "The hollow solid"));
        var wrong = OffsetVolumes.Check(input, thickness, JoinKind.Arc, ((IShape)half.Value).AsShape(), "The hollow solid", isWall: true)
                    ?? OffsetVolumes.CheckFaces(input, thickness, JoinKind.Arc, ((IShape)half.Value).AsShape(), [top], "The hollow solid");
        Assert.NotNull(wrong);
        Assert.True(wrong!.IsError, wrong.Message);
    }
}
