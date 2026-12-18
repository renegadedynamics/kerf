using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

// A thickening holds no more than its thickness times the area of its own faces (decision 95801): a slab of 1 by 1 by
// 0.1 holds 0.1 against 0.1 × 2.4; a box of 1 by 1 by 0.35 given for 0.1 holds 0.35 against 0.1 × 3.4, though it
// reaches no further than the thickening's reach and the quarter of the square's diagonal allowed for a loose box
public class ThickeningVolumeBoundTests
{
    private static Face Square() =>
        Face.FromSurface(new PlaneSurface(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), (new Interval(0, 1), new Interval(0, 1))).Value;

    [Fact]
    public void A_thickening_holding_more_than_its_faces_can_is_refused()
    {
        Shape tooThick = Solid.Box(1, 1, 0.35).Value.Shape;
        Assert.Null(OffsetVolumes.ThickeningReaches(Square(), 0.1, tooThick, "The thickened solid"));
        Diagnostic? wrong = OffsetVolumes.ThickeningHolds(Square(), 0.1, tooThick, "The thickened solid");
        Assert.NotNull(wrong);
        Assert.Contains("times the area", wrong!.Message);
    }

    [Theory]
    [InlineData(0.1, JoinKind.Intersection)]
    [InlineData(-0.1, JoinKind.Arc)]
    public void The_kernels_thickening_passes(double thickness, JoinKind join)
    {
        Result<ShapeWithHistory<Solid>> made = Square().Thicken(thickness, new OffsetOptions { Join = join });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(0.1, made.Value.Shape.IntegrateVolume().Value, 1e-9);
        Assert.Null(OffsetVolumes.ThickeningHolds(Square(), thickness, made.Value.Shape, "The thickened solid"));
    }
}
