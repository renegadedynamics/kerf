using Kerf.Construction;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Fillets;
using Kerf.Modeling;

/// <summary>
/// Failures a program can explain without reading Kerf's sentences (Swarf's request 14): the numbers, shapes and codes
/// that were only in a message's words, or in an exception with no code.
/// </summary>
public class FailuresAsDataTests
{
    [Fact]
    public void A_fillet_too_large_says_the_most_that_fits_as_a_number_and_names_its_edges()
    {
        var box = new Box(40, 30, 20);
        var r = Fillet(box, box.Edges(), 20);
        Assert.Equal(ModelingDiagnostics.FilletFailed, r.Error!.Code);
        // Before: "the most that fits is 10" in the words only, and the layer's error named no edge
        var tooLarge = r.Diagnostics.Where(d => d.Code == FilletDiagnostics.TooLarge).ToList();
        // Each once (lane TOL2): the kernel's one limit was listed twice, the same diagnostic, unless a warning or info came
        // with the failure, which merged them
        Assert.Single(tooLarge);
        Assert.All(tooLarge, d => Assert.True(d.TryGetValue(DiagnosticValue.Limit, out double most) && most == 10));
        Assert.Equal(12, r.Error.Shapes.Length);
        Assert.All(r.Error.Shapes, s => Assert.Equal(ShapeKind.Edge, s.Type));
    }

    [Fact]
    public void A_fillet_past_a_rounded_corner_says_the_most_that_fits_and_names_the_arc()
    {
        // A box's vertical edge filleted at 2, then a top edge ending at it at 4: the contour runs on round the corner's arc of 2,
        // where no ball of 4 rolls. Before, ChFi3d's walk failed along the top edge and the two tangent edges it ran on to, and
        // modeling.fillet-failed named those three; now it's refused before ChFi3d (kernel decision 2974), naming the arc
        Part box = new Box(10, 10, 10);
        Part rounded = Fillet(box, box.Edges().ParallelTo(Axis3D.ZAxis).GroupBy(Axis3D.XAxis).Last().GroupBy(Axis3D.YAxis).Last(), 2).Value;
        var top = rounded.Edges().GroupBy(Axis3D.ZAxis).Last().ParallelTo(Axis3D.XAxis).GroupBy(Axis3D.YAxis).Last();
        var r = Fillet(rounded, top, 4);
        Assert.Equal(ModelingDiagnostics.FilletFailed, r.Error!.Code);
        Assert.Contains("the most that fits is 2, ", r.Error.Message, StringComparison.Ordinal);
        var tooLarge = r.Diagnostics.Where(d => d.Code == FilletDiagnostics.TooLarge).ToList();
        Assert.NotEmpty(tooLarge);
        Assert.All(tooLarge, d => Assert.True(d.TryGetValue(DiagnosticValue.Limit, out double most) && most == 2));
        Assert.Single(r.Error.Shapes);
        Assert.Equal(GeometryKind.Circle, new Part(r.Error.Shapes[0]).Edges().First().GeometryKind);
    }

    [Fact]
    public void A_fillet_the_kernel_names_no_edge_for_names_none()
    {
        // The same rounded corner, its second top edge filleted after the first: "there are no suitable edges", naming none.
        // Shapes holds only what the kernel named: where it named nothing, it's empty, which means not known which, never
        // "none at fault". Listing the edges given in its place would have a program draw innocent edges as failing.
        Part box = new Box(10, 10, 10);
        Part a = Fillet(box, box.Edges().ParallelTo(Axis3D.ZAxis).GroupBy(Axis3D.XAxis).Last().GroupBy(Axis3D.YAxis).Last(), 2).Value;
        Part b = Fillet(a, a.Edges().GroupBy(Axis3D.ZAxis).Last().ParallelTo(Axis3D.XAxis).GroupBy(Axis3D.YAxis).Last(), 2).Value;
        var third = b.Edges().GroupBy(Axis3D.ZAxis).Last().ParallelTo(Axis3D.YAxis).GroupBy(Axis3D.XAxis).Last();
        var r = Fillet(b, third, 2);
        Assert.Equal(ModelingDiagnostics.FilletFailed, r.Error!.Code);
        Assert.All(r.Diagnostics.Skip(1), d => Assert.Empty(d.Shapes));
        Assert.Empty(r.Error.Shapes);
    }

    [Fact]
    public void A_draft_of_a_face_it_cant_take_fails_naming_the_faces()
    {
        // Threw ArgumentException "Draft not supported on face(s) with geometry: SPHERE", with no code and no face
        var sphere = new Sphere(10);
        var r = Draft(sphere, sphere.Faces(), Frame3D.XY, Angle.FromDegrees(5));
        Assert.Equal(ModelingDiagnostics.DraftFailed, r.Error!.Code);
        Assert.Equal("The face to draft is a Sphere: a draft takes planes, cylinders and cones only.", r.Error.Message);
        Assert.Single(r.Error.Shapes);

        // A box with a sphere on top: the sphere's face among the box's sides
        Part ball = new Box(20, 20, 20) + Placement.Translation(0, 0, 10) * new Sphere(5);
        var faces = ball.Faces().Where(f => f.GeometryKind != GeometryKind.Plane || Math.Abs(f.NormalAt().Z) < 1e-9).ToList();
        var mixed = Draft(ball, faces, Frame3D.XY, Angle.FromDegrees(5));
        Assert.Equal(ModelingDiagnostics.DraftFailed, mixed.Error!.Code);
        Assert.Equal($"1 of the {faces.Count} faces to draft is of a kind a draft doesn't take (Sphere): it takes planes, cylinders and cones only.",
                     mixed.Error.Message);
        Assert.Equal(GeometryKind.Sphere, ((Face)Assert.Single(mixed.Error.Shapes)).GeometryKind);
    }

    [Fact]
    public void A_loft_through_sections_with_different_numbers_of_holes_fails_naming_them()
    {
        // Threw ArgumentException "All sections must have the same number of inner wires"
        var holed = new Rectangle(20, 20) - new Circle(3);
        var r = Loft([holed, Placement.Translation(0, 0, 10) * new Rectangle(20, 20)]);
        Assert.Equal(ConstructionDiagnostics.LoftSectionsDiffer, r.Error!.Code);
        Assert.Equal("construction.loft-sections-differ", r.Error.Code.Value);
        Assert.Equal("The loft's sections have different numbers of holes: section 1 has 1 and section 2 has 0, and a loft carries each "
                     + "hole through every section.", r.Error.Message);
        Assert.Equal(2, r.Error.Shapes.Length);
        Assert.Single(((Face)r.Error.Shapes[0]).InnerWires());

        // A section of several faces among others: 0.11's loft lofted them side by side; the one loft refuses it (an
        // object of several faces given alone is lofted through its faces in order, decision 3309)
        var two = new Sketch([.. holed.Faces().Select(f => (Shape)f), .. (Placement.Translation(30, 0) * holed).Faces().Select(f => (Shape)f)]);
        Assert.Contains("Section 1 holds 2 faces", KerfAssert.Throws<ArgumentException>(() => Loft([two, Placement.Translation(0, 0, 10) * two])).Message);

        // The same numbers loft as before
        Assert.True(Loft([holed, Placement.Translation(0, 0, 10) * holed]).IsSuccess);
    }

    [Fact]
    public void A_selector_step_that_doesnt_suit_the_shapes_names_the_step_and_the_shapes()
    {
        // Threw InvalidOperationException "Shape could not be reduced to a circle" from Radius, with no code; then threw
        // ModelingException; now a failed result (row 1 of the API review)
        // A plate with a round hole: its four vertical edges and the hole's seam are straight
        Part plate = new Box(20, 20, 5) - new Cylinder(3, 5);
        var byRadius = new Selector(ShapeKind.Edge, [new Selector.ParallelTo(Axis3D.ZAxis), new Selector.GroupByKey(ShapeKey.Radius, 0)]);
        var applied = byRadius.Apply(plate);
        Assert.True(applied.IsFailure);
        var e = applied.Error!;
        Assert.Equal(ModelingDiagnostics.SelectorNotApplicable, e.Code);
        Assert.StartsWith("Step 2 of Edges().ParallelTo(Axis3D.ZAxis).GroupBy(ShapeKey.Radius).First(), GroupBy(ShapeKey.Radius).First(), can't be applied "
                          + "to all of the 5 edges it was given: ", e.Message, StringComparison.Ordinal);
        Assert.EndsWith(" has no radius", e.Message, StringComparison.Ordinal);
        Assert.True(e.TryGetValue(DiagnosticValue.Step, out double step));
        Assert.Equal(1, step);
        // An index, held as a double as every value is: always a whole number
        Assert.True(double.IsInteger(step));
        Assert.Equal(5, e.Shapes.Length);
        // Reading its value is the caller's choice, and throws as any failed result's does
        Assert.ThrowsAny<InvalidOperationException>(() => applied.Value);

        // Over the top face's edges, only the four straight ones can't be measured, not the hole's circle
        var topByRadius = new Selector(ShapeKind.Edge, [new Selector.GroupByAxis(Axis3D.ZAxis, -1), new Selector.GroupByKey(ShapeKey.Radius, 0)]);
        var some = topByRadius.Apply(plate).Error!;
        Assert.Contains("can't be applied to 4 of the 5 edges", some.Message, StringComparison.Ordinal);
        Assert.All(some.Shapes, s => Assert.Equal(GeometryKind.Line, ((Edge)s).GeometryKind));

        // Where every shape suits it, it selects as before
        var circles = new Selector(ShapeKind.Edge, [new Selector.OfGeometryKind(GeometryKind.Circle), new Selector.GroupByKey(ShapeKey.Radius, 0)]);
        Assert.Equal(2, circles.Apply(plate).Value.Count);
    }

    [Fact]
    public void A_selector_step_that_fails_only_on_the_shapes_together_says_so_and_names_none()
    {
        // No step of today's fails on a list but on none of its shapes alone, but a measure across them could: it said "0 of the 5
        // edges", with no shapes. Which are at fault isn't known, so it names none (empty is not known which, never none)
        Part plate = new Box(20, 20, 5) - new Cylinder(3, 5);
        var step = new Selector.GroupByKey(ShapeKey.Radius, 0);
        var e = Selector.NotApplicable("Edges().GroupBy(ShapeKey.Radius).First()", 0, step, ShapeKind.Edge, 5, [],
                                       new InvalidOperationException("The keys can't be compared"));
        Assert.Equal(ModelingDiagnostics.SelectorNotApplicable, e.Error.Code);
        Assert.Equal("Step 1 of Edges().GroupBy(ShapeKey.Radius).First(), GroupBy(ShapeKey.Radius).First(), can't be applied to the 5 edges it was "
                     + "given together, though it can be to each alone: The keys can't be compared", e.Error.Message);
        Assert.Empty(e.Error.Shapes);
        Assert.True(e.Error.TryGetValue(DiagnosticValue.Step, out double index) && index == 0);
        // One shape, or all, or some: as before
        Assert.Contains("can't be applied to the edge it was given:", Selector.NotApplicable("s", 0, step, ShapeKind.Edge, 1, [plate.Edges()[0]], new InvalidOperationException("x")).Error.Message, StringComparison.Ordinal);
        Assert.Contains("can't be applied to 2 of the 3 faces it was given:", Selector.NotApplicable("s", 0, step, ShapeKind.Face, 3, [plate.Faces()[0], plate.Faces()[1]], new InvalidOperationException("x")).Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_shell_too_thick_says_which_faces_meet_and_the_most_that_fits()
    {
        // Swarf's example: a box 20 tall hollowed by 16 with its top open failed as kerf.invalid-result, "its volume is 24000 from
        // 24000. The offset failed; another kind of join may work.", with no shapes
        var box = new Box(40, 30, 20);
        var r = Offset(box, -16, new ModelOffsetOptions { Openings = [box.Faces().OrderBy(Axis3D.ZAxis).Last()] });
        Assert.Equal(OffsetDiagnostics.FacesMeet, r.Error!.Code);
        // A bound, not a limit: no more than 15 can fit, but the check of a wall fails 14.99 too (LimitAndBoundTests)
        Assert.True(r.Error.TryGetValue(DiagnosticValue.Bound, out double most));
        Assert.Equal(15, most, 9);
        Assert.False(r.Error.TryGetValue(DiagnosticValue.Limit, out _));
        Assert.Equal(2, r.Error.Shapes.Length);
        Assert.DoesNotContain("another kind of join", r.Error.Message, StringComparison.Ordinal);
        Assert.True(Offset(box, -14, new ModelOffsetOptions { Openings = [box.Faces().OrderBy(Axis3D.ZAxis).Last()] }).IsSuccess);

        // Closed, it made nothing ("offset.failed: it made no shape"); the top and bottom, 20 apart, meet at 10, a limit as the
        // box is convex, every face flat, and holds a ball of radius 10 halfway between them
        var closed = Offset(box, -16);
        Assert.Equal(OffsetDiagnostics.FacesMeet, closed.Error!.Code);
        Assert.True(closed.Error.TryGetValue(DiagnosticValue.Limit, out most));
        Assert.Equal(10, most, 9);

        // The shorthand throws it
        var e = Assert.Throws<ModelingException>(() => box.SingleSolid().Hollow([box.Faces().OrderBy(Axis3D.ZAxis).Last()], -16));
        Assert.Equal(OffsetDiagnostics.FacesMeet, e.Error.Code);
        var shut = Assert.Throws<ModelingException>(() => box.SingleSolid().Hollow([], -16));
        Assert.Equal(OffsetDiagnostics.FacesMeet, shut.Error.Code);
    }
}
