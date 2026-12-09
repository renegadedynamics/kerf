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
                     Chamfer(s_box, s_box.Moved(Placement.At(new Point3D(0, 0, 1))).Edges(), 1).Error!.Code);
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
        Foreign(Draft(s_box, s_copy.Faces().NotParallelTo(Axis3D.ZAxis), Frame3D.XY, Angle.FromDegrees(5)),
                "The 4 faces to draft aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                4);
    }

    [Fact]
    public void An_offset_with_another_copys_opening_fails()
    {
        // It gave the closed hollow box, 512, as if no face had been given
        Foreign(Offset(s_box, -1, new ModelOffsetOptions { Openings = [s_copy.Faces()[0]] }),
                "The face to leave open isn't the shape's own: it was taken from another shape, or from another copy of this one. Select it from the shape itself.",
                1);
        Assert.Equal(424, Offset(s_box, -1, new ModelOffsetOptions { Openings = [s_box.Faces()[0]] }).Value.Volume, 6);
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
        Foreign(Fillet(line, copy.Moved(Placement.At(new Point3D(1, 0, 0))).Vertices(), 1),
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
        var sheet = new Sketch((Shape)((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape));
        var copy = new Sketch((Shape)((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape));
        Assert.True(sheet.Shape.IsShell());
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
        var fillet = solid.FindMaximumFilletRadius(s_copy.Edges());
        Assert.Equal(ModelingDiagnostics.ForeignSelection, fillet.Error!.Code);
        Assert.Equal(12, fillet.Error.Shapes.Length);
        var chamfer = solid.FindMaximumChamferDistance([s_copy.Edges()[0]]);
        Assert.Equal(ModelingDiagnostics.ForeignSelection, chamfer.Error!.Code);
        Assert.StartsWith("The edge to chamfer isn't the shape's own", chamfer.Error.Message, StringComparison.Ordinal);

        // Their own, as before
        Assert.Equal(1000 - 512, solid.Hollow([], -1).Volume, 6);
        Assert.Equal(10, solid.FindMaximumFilletRadius([solid.Edges()[0]]).Value, 6);
    }

    // A polyline of three edges, two inner corners
    private static Curve Corners() => new Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0));

    [Fact]
    public void A_curves_vertices_reached_through_its_edges_or_wires_are_its_own()
    {
        // The rule: a selection must be the shape's own, the same sub-shape (IsSame), not one equal to it. Each of these is: an
        // edge's vertices, the curve's wire's, and a wire made of its edges, which shares their vertices; so accepting them is
        // right, and the corners are filleted (two arcs added to the three edges)
        Curve curve = Corners();
        Assert.Equal(5, Fillet(curve, curve.Edges()[1].Vertices(), 1).Value.Edges().Count);
        Assert.Equal(5, Fillet(curve, curve.Wires()[0].Vertices(), 1).Value.Edges().Count);
        Assert.Equal(5, Fillet(curve, curve.Wires()[0].Vertices(), 1).Value.Edges().Count);
        var made = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(curve.Edges()).Value;
        Assert.All(made.Vertices(), v => Assert.Contains(curve.Vertices(), o => o.IsSame(v)));
        Assert.Equal(5, Fillet(curve, made.Vertices(), 1).Value.Edges().Count);
        // Another polyline's, equal but not the same, are not
        Foreign(Fillet(curve, Corners().Wires()[0].Vertices(), 1),
                "The 4 vertices to fillet aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.",
                4);
    }

    [Fact]
    public void A_located_sketchs_own_vertices_are_its_own_and_the_unmoved_ones_are_not()
    {
        // Moved, its vertices are the moved ones: those are its own, and its corners are filleted where it is. The sketch before it
        // was moved has the same vertices in another place, which aren't, either way round
        Sketch rect = new Rectangle(10, 10);
        Sketch located = Placement.Translation(20, 0) * rect;
        var filleted = Fillet(located, located.Vertices(), 1).Value;
        Assert.Equal(100 - (4 - Math.PI), filleted.Area, 6);
        Assert.Equal(20, filleted.Center().X, 6);
        const string Message = "The 4 vertices to fillet aren't the shape's own: they were taken from another shape, or from another copy of this one. Select them from the shape itself.";
        Foreign(Fillet(located, rect.Vertices(), 1), Message, 4);
        Foreign(Fillet(rect, located.Vertices(), 1), Message, 4);
    }

    [Fact]
    public void A_moved_parts_edges_and_faces_are_its_solids_own()
    {
        // A part moved by Pos: its solid carries the move, so the part's edges and faces are the solid's own, and MaxFillet and
        // Hollow take them, rightly, and work where it is. The unmoved box's are another copy's
        Part box = new Box(10, 10, 10);
        Part moved = Placement.Translation(20, 0, 0) * box;
        var solid = moved.SingleSolid();
        Assert.Equal(5, solid.FindMaximumFilletRadius(moved.Edges()).Value, 6);
        Assert.Equal(10, solid.FindMaximumFilletRadius([moved.Edges()[0]]).Value, 6);
        var hollow = solid.Hollow([moved.Faces().OrderBy(Axis3D.ZAxis).Last()], -1);
        Assert.Equal(1000 - 8 * 8 * 9, hollow.Volume, 6);
        Assert.Equal(20, hollow.Center().X, 6);
        Assert.Equal(ModelingDiagnostics.ForeignSelection, solid.FindMaximumFilletRadius(box.Edges()).Error!.Code);
        Assert.Equal(ModelingDiagnostics.ForeignSelection,
                     Assert.Throws<ModelingException>(() => solid.Hollow([box.Faces().OrderBy(Axis3D.ZAxis).Last()], -1)).Error.Code);
    }
}
