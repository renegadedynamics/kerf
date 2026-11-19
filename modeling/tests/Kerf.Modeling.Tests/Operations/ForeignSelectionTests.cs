using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

/// <summary>
/// Edges or faces taken from another copy of the part fail with <c>modeling.foreign-selection</c>, carrying them: a
/// chamfer threw "Sequence contains no elements", a draft threw, an offset left the opening out without a word, and a
/// fillet's failure was the kernel's refused argument.
/// </summary>
public class ForeignSelectionTests
{
    private static readonly Part s_box = new Box(10, 10, 10);
    // An equal box, but another copy: its edges and faces aren't the first's
    private static readonly Part s_copy = new Box(10, 10, 10);

    private static void Foreign<T>(Result<T> result, string message, int shapes)
    {
        Assert.True(result.IsFailure);
        Assert.Equal(ModelingDiagnostics.ForeignSelection, result.Error!.Code);
        Assert.Equal(message, result.Error.Message);
        Assert.Equal(shapes, result.Error.Shapes.Length);
    }

    [Fact]
    public void A_chamfer_with_another_copys_edges_fails()
    {
        Foreign(Chamfer(s_box, s_copy.Edges(), 1),
                "The 12 edges to chamfer aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                12);
        Foreign(Chamfer(s_box, s_copy.Edges()[0], 1),
                "The edge to chamfer isn't the shape's own: it was taken from another shape, or from another copy of this one. Select it from the shape itself.",
                1);
        Foreign(Chamfer(s_box, [s_box.Edges()[0], s_copy.Edges()[1]], 1),
                "1 of the 2 edges to chamfer isn't the shape's own: it was taken from another shape, or from another copy of this one. Select it from the shape itself.",
                1);
        // A moved copy is another copy too
        Assert.Equal(ModelingDiagnostics.ForeignSelection,
                     Chamfer(s_box, s_box.Moved(new Location(new Point3D(0, 0, 1))).Edges(), 1).Error!.Code);
    }

    [Fact]
    public void A_chamfers_reference_face_from_another_copy_fails()
    {
        var edge = s_box.Edges()[0];
        var face = s_copy.Faces().First(f => f.Edges().Any(e => e.IsSame(s_copy.Edges()[0])));
        Foreign(Chamfer(s_box, edge, 1, 2, reference: face),
                "The face to measure the chamfer on isn't the shape's own: it was taken from another shape, or from another copy of this one. Select it from the shape itself.",
                1);
    }

    [Fact]
    public void A_fillet_fails_the_same_way()
    {
        Foreign(Fillet(s_box, s_copy.Edges(), 1),
                "The 12 edges to fillet aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                12);
        Assert.Throws<ModelingException>(() => s_box.SingleSolid().Fillet(1, s_copy.Edges()));
        Assert.Throws<ModelingException>(() => s_box.SingleSolid().Chamfer(1, null, s_copy.Edges()));
    }

    [Fact]
    public void A_draft_of_another_copys_faces_fails()
    {
        Foreign(Draft(s_box, s_copy.Faces().NotParallelTo(Axis.Z), Plane.XY, 5),
                "The 4 faces to draft aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                4);
    }

    [Fact]
    public void An_offset_with_another_copys_opening_fails()
    {
        // It gave the closed hollow box, 512, as if no face had been given
        Foreign(Offset(s_box, -1, new OffsetOptions { Openings = [s_copy.Faces()[0]] }),
                "The face to leave open isn't the shape's own: it was taken from another shape, or from another copy of this one. Select it from the shape itself.",
                1);
        Assert.Equal(424, Offset(s_box, -1, new OffsetOptions { Openings = [s_box.Faces()[0]] }).Value.Volume, 6);
    }

    [Fact]
    public void Its_own_edges_are_chamfered_as_before()
    {
        Assert.Equal(995, Chamfer(s_box, s_box.Edges()[0], 1).Value.Volume, 6);
        Assert.Equal(995, Chamfer(s_box, s_box.Edges()[0], 1, 1, reference: s_box.Faces().First(f => f.Edges().Any(e => e.IsSame(s_box.Edges()[0])))).Value.Volume, 6);
    }
}
