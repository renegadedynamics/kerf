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

    [Fact]
    public void A_2D_fillet_or_chamfer_of_another_copys_vertices_fails()
    {
        // A success that left the corners as they were, without a word: each face's own vertices are edited, and these aren't
        var square = new Rectangle(10, 10);
        var copy = new Rectangle(10, 10);
        Foreign(Fillet(square, copy.Vertices(), 1),
                "The 4 vertices to fillet aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                4);
        Foreign(Chamfer(square, copy.Vertices(), 1),
                "The 4 vertices to chamfer aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                4);
        Foreign(Fillet(square, [square.Vertices()[0], copy.Vertices()[1]], 1),
                "1 of the 2 vertices to fillet isn't the shape's own: it was taken from another shape, or from another copy of this one. Select it from the shape itself.",
                1);
        // Its own are filleted as before
        Assert.Equal(100 - (4 - Math.PI), Fillet(square, square.Vertices(), 1).Value.Area, 6);
    }

    [Fact]
    public void A_1D_fillet_or_chamfer_of_another_copys_vertices_fails()
    {
        // By position: an equal copy's corner was filleted, a moved copy's threw ArgumentException "Could not find fillet vertex on
        // wire", and a chamfer of an equal copy's threw "Sequence contains no elements"
        Point3D[] points = [new(0, 0, 0), new(10, 0, 0), new(10, 10, 0)];
        var line = new Polyline(points);
        var copy = new Polyline(points);
        Foreign(Fillet(line, copy.Vertices(), 1),
                "The 3 vertices to fillet aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                3);
        Foreign(Fillet(line, copy.Moved(new Location(new Point3D(1, 0, 0))).Vertices(), 1),
                "The 3 vertices to fillet aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                3);
        Foreign(Chamfer(line, copy.Vertices(), 1),
                "The 3 vertices to chamfer aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                3);
        Assert.Equal(3, Fillet(line, line.Vertices(), 1).Value.Edges().Count);
    }

    [Fact]
    public void A_sheets_fillet_of_another_copys_vertices_fails()
    {
        // Threw ArgumentException "A sheet's fillet vertices must be on the free boundary of one face."
        var sheet = new Sketch((Shape)Shell.Make([Face.MakeRect(10, 10)]));
        var copy = new Sketch((Shape)Shell.Make([Face.MakeRect(10, 10)]));
        Assert.True(sheet.AsShape().IsShell());
        Foreign(Fillet(sheet, copy.Vertices(), 1),
                "The 4 vertices to fillet aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                4);
    }

    [Fact]
    public void Hollow_MaxFillet_and_MaxChamfer_of_another_copys_selection_fail_the_same_way()
    {
        // They threw the kernel's argument exception: "An opening isn't one of the shape's faces.", "An edge isn't one of the shape's."
        var solid = s_box.SingleSolid();
        var hollow = Assert.Throws<ModelingException>(() => solid.Hollow([s_copy.Faces()[0]], -1));
        Assert.Equal(ModelingDiagnostics.ForeignSelection, hollow.Error.Code);
        Assert.Equal("The face to leave open isn't the shape's own: it was taken from another shape, or from another copy of this one. Select it from the shape itself.",
                     hollow.Error.Message);
        var fillet = Assert.Throws<ModelingException>(() => solid.MaxFillet(s_copy.Edges()));
        Assert.Equal(ModelingDiagnostics.ForeignSelection, fillet.Error.Code);
        Assert.Equal(12, fillet.Error.Shapes.Length);
        var chamfer = Assert.Throws<ModelingException>(() => solid.MaxChamfer([s_copy.Edges()[0]]));
        Assert.Equal(ModelingDiagnostics.ForeignSelection, chamfer.Error.Code);
        Assert.StartsWith("The edge to chamfer isn't the shape's own", chamfer.Error.Message, StringComparison.Ordinal);

        // Their own, as before
        Assert.Equal(1000 - 512, solid.Hollow([], -1).Volume, 6);
        Assert.Equal(10, solid.MaxFillet([solid.Edges()[0]]), 6);
    }
}
