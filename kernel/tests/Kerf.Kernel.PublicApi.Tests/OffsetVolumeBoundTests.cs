using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The offset's check of what it adds or takes away against the faces bounding that (decision 95801): no more than the
/// distance times their area; and, from a solid, no face beside the result's solids. Before, a result many times too thick
/// passed where its box stayed within the input's grown by a quarter of its diagonal.
/// </summary>
public class OffsetVolumeBoundTests
{
    private static Shape Box(double size, double at = 0) =>
        Solid.Box(size, size, size).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(at, at, at))));

    // A box of 10 offset outwards by 0.1 must be the box of 10.2 with its edges rounded; the box of 12 adds 728 where the faces
    // bounding what it adds (600 and 864) times 0.1 hold 146.4, and its box is within the input's grown by a quarter of its
    // diagonal (4.33) and 0.3
    [Fact]
    public void An_offset_adding_more_than_its_faces_can_hold_is_refused()
    {
        Diagnostic? wrong = OffsetVolumes.Check(Box(10), 0.1, JoinKind.Arc, Box(12, -1), "The offset");
        Assert.NotNull(wrong);
        Assert.Equal(DiagnosticCode.InvalidResult, wrong!.Code);
        Assert.Contains("times the area", wrong.Message);
    }

    // Inwards: the box of 10 offset by -0.1 claimed as the box of 6 (takes away 784; the faces hold 0.1 × (600 + 216))
    [Fact]
    public void An_offset_taking_away_more_than_its_faces_can_hold_is_refused()
    {
        Diagnostic? wrong = OffsetVolumes.Check(Box(10), -0.1, JoinKind.Arc, Box(6, 2), "The offset");
        Assert.NotNull(wrong);
        Assert.Contains("takes away", wrong!.Message);
    }

    // The right offsets pass, and hold well inside the bound: the box's mitred offset outwards (the box of 10.2) adds
    // 61.208 against 0.1 × (600 + 624.24) = 122.4; inwards (the box of 9.8) takes away 58.808 against 0.1 × (600 + 576.24)
    [Theory]
    [InlineData(0.1, JoinKind.Intersection)]
    [InlineData(-0.1, JoinKind.Intersection)]
    [InlineData(0.1, JoinKind.Arc)]
    [InlineData(-2, JoinKind.Arc)]
    [InlineData(-4.9, JoinKind.Arc)]
    public void The_kernels_offsets_of_a_box_pass(double distance, JoinKind join)
    {
        Shape box = Box(10);
        Result<ShapeWithHistory<Shape>> made = box.Offset(distance, new OffsetOptions { Join = join });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Null(OffsetVolumes.Check(box, distance, join, made.Value.Shape, "The offset"));
    }

    // A wall 0.1 thick round a box of 10, open at the top, claimed as the box of 12 with the box of 10 taken out (728): the
    // faces bounding it (1464 and the rim's 44) times 0.1 hold 150.8. Before, it passed: a wall made outwards had no
    // rule of volume, and the box's centre isn't in it
    [Fact]
    public void A_wall_holding_more_than_its_faces_can_is_refused()
    {
        Shape box = Box(10);
        Shape cup = BooleanOperations.Cut([Box(12, -1)], [box]).Value.Shape;
        Diagnostic? wrong = OffsetVolumes.Check(box, 0.1, JoinKind.Arc, cup, "The thick solid", isWall: true);
        Assert.NotNull(wrong);
        Assert.Contains("it holds", wrong!.Message);
    }

    // A solid with a face beside it, from a solid: refused whatever its volume
    [Fact]
    public void A_face_beside_the_solid_is_refused()
    {
        Shape box = Box(10);
        Shape grown = box.Offset(0.1, new OffsetOptions { Join = JoinKind.Intersection }).Value.Shape;
        Shape withFace = Compound.Create([grown, Box(1, 20).AllFaces()[0]]);
        Diagnostic? wrong = OffsetVolumes.Check(box, 0.1, JoinKind.Intersection, withFace, "The offset");
        Assert.NotNull(wrong);
        Assert.Contains("in no solid", wrong!.Message);
    }
}
