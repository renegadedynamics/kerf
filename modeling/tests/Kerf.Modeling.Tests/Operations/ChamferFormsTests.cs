using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// The chamfer's three forms and the fillet's (OPS-A, Q1 and Q3, decision 3105): each the same shape as the body it
/// forwards to, which is what the call before 0.11 ran; the refusals a caller can check without geometry; and the objects'
/// shorthands the same as the operations.
/// </summary>
public class ChamferFormsTests
{
    private static readonly DiagnosticCode Earlier = new("test.earlier");

    // Bit for bit: the same volume or area and the same vertices, in order
    private static void Same(Shape expected, Shape actual)
    {
        Assert.Equal(expected.Volume, actual.Volume);
        Assert.Equal(expected.Area, actual.Area);
        Assert.Equal(expected.Vertices().Select(v => v.Center()), actual.Vertices().Select(v => v.Center()));
    }

    private static IEnumerable<(string Name, Part Part, IReadOnlyList<Edge> Edges)> Parts()
    {
        var box = new Box(10, 10, 10);
        yield return ("box", box, box.Edges().GroupBy(Axis3D.ZAxis).Last());
        var cylinder = new Cylinder(5, 10);
        yield return ("cylinder", cylinder, cylinder.Edges().GroupBy(Axis3D.ZAxis).Last());
        var loft = Loft([new Rectangle(10, 10), Placement.Translation(0, 0, 10) * new Circle(4)]).Value.Part;
        yield return ("loft", loft, loft.Edges().GroupBy(Axis3D.ZAxis).First());
    }

    [Fact]
    public void Each_edge_form_is_the_body_before_it_bit_for_bit()
    {
        foreach (var (name, part, edges) in Parts())
        {
            // What Operations.Chamfer(part, edges, 1) and (part, edges, 1, 0.5, face) ran before 0.11: the body, which is now internal
            Same(part.ChamferedOrThrow(1, null, null, edges), Chamfer(part, edges, 1).Value);
            Same(part.ChamferedOrThrow(1, 0.5, null, edges), Chamfer(part, edges, 1, 0.5).Value);
            // The body given the kernel options the operation gives it: the fillet rule's tolerance for this part (decision 97805)
            Same(part.FilletedOrThrow(1, edges, ModelFilletOptions.Default.KernelFor(((IShape)part).AsShape(), 1)), Fillet(part, edges, 1).Value);
            Assert.True(Chamfer(part, edges, 1, Angle.FromDegrees(30)).Value.IsValid, name);
        }
    }

    [Fact]
    public void A_sketchs_and_a_curves_corners_are_the_body_before_them_bit_for_bit()
    {
        var rectangle = new Rectangle(10, 6);
        Face face = rectangle.Faces()[0];
        Same(face.Chamfer2DOrThrow(1, 1, rectangle.Vertices()), Chamfer(rectangle, rectangle.Vertices(), 1).Value);
        Same(face.Chamfer2DOrThrow(1, 2, rectangle.Vertices()), Chamfer(rectangle, rectangle.Vertices(), 1, 2).Value);
        Same(face.Fillet2DOrThrow(1, rectangle.Vertices()), Fillet(rectangle, rectangle.Vertices(), 1).Value);
        // In 2D the angle is still the second distance it makes, distance·tan(angle): the same as that distance given
        Same(Chamfer(rectangle, rectangle.Vertices(), 1, Math.Tan(Math.PI / 6)).Value, Chamfer(rectangle, rectangle.Vertices(), 1, Angle.FromRadians(Math.PI / 6)).Value);

        var corner = new Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0));
        Wire wire = corner.Wires()[0];
        // The body takes only corners; the operation skips the open wire's ends
        var inner = corner.Vertices().Where(v => v.Center().DistanceTo(new Point3D(10, 0, 0)) < 1e-9).ToList();
        Same(wire.Chamfer2DOrThrow(1, 2, inner), Chamfer(corner, corner.Vertices(), 1, 2).Value);
        Same(wire.Fillet2DOrThrow(1, inner), Fillet(corner, corner.Vertices(), 1).Value);
    }

    [Fact]
    public void Vertex_forms_are_typed_by_their_target()
    {
        var rectangle = new Rectangle(10, 6);
        Result<Sketch> sketch = Fillet(rectangle, rectangle.Vertices(), 1);
        Result<Sketch> chamfered = Chamfer(rectangle, rectangle.Vertices(), 1, Angle.FromDegrees(30));
        var corner = new Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0));
        Result<Curve> curve = Fillet(corner, corner.Vertices(), 1);
        Face face = rectangle.Faces()[0];
        Result<ModelShape> kernel = Fillet(face, face.Vertices(), 1);
        Assert.True(sketch.IsSuccess && chamfered.IsSuccess && curve.IsSuccess && kernel.IsSuccess);
        Assert.IsAssignableFrom<Sketch>(kernel.Value);
    }

    [Fact]
    public void Sizes_that_make_no_chamfer_and_empty_selections_are_refused_before_any_geometry()
    {
        var box = new Box(10, 10, 10);
        var edges = box.Edges();
        foreach (double bad in new[] { 0, -1, double.NaN, double.PositiveInfinity })
        {
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => Chamfer(box, edges, bad));
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => Chamfer(box, edges, 1, bad));
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => Chamfer(box, edges, bad, 1));
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => Chamfer(box, edges, bad, Angle.FromDegrees(30)));
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => Fillet(box, edges, bad));
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => box.Chamfer(edges, bad));
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => box.Fillet(edges, bad));
        }
        foreach (Angle bad in new[] { Angle.Zero, Angle.FromDegrees(-30), Angle.RightAngle, Angle.FromRadians(Math.PI / 2), Angle.FromDegrees(135) })
        {
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => Chamfer(box, edges, 1, bad));
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => box.Chamfer(edges, 1, bad));
        }
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Chamfer(box, Array.Empty<Edge>(), 1));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Fillet(box, Array.Empty<Edge>(), 1));
        var rectangle = new Rectangle(10, 6);
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Chamfer(rectangle, Array.Empty<Vertex>(), 1));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Fillet(rectangle, Array.Empty<Vertex>(), 1));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Chamfer(rectangle, rectangle.Vertices(), 1, 0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => rectangle.Chamfer2D(rectangle.Vertices(), 1, 0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => rectangle.Fillet2D(rectangle.Vertices(), -1));
    }

    [Fact]
    public void Each_shorthand_is_its_operation()
    {
        foreach (var (_, part, edges) in Parts())
        {
            Same(Fillet(part, edges, 1).Value, part.Fillet(edges, 1));
            Same(Chamfer(part, edges, 1).Value, part.Chamfer(edges, 1));
            Same(Chamfer(part, edges, 1, 0.5).Value, part.Chamfer(edges, 1, 0.5));
            Same(Chamfer(part, edges, 1, Angle.FromDegrees(30)).Value, part.Chamfer(edges, 1, Angle.FromDegrees(30)));
        }
        var rectangle = new Rectangle(10, 6);
        Same(Fillet(rectangle, rectangle.Vertices(), 1).Value, rectangle.Fillet2D(rectangle.Vertices(), 1));
        Same(Chamfer(rectangle, rectangle.Vertices(), 1).Value, rectangle.Chamfer2D(rectangle.Vertices(), 1));
        Same(Chamfer(rectangle, rectangle.Vertices(), 1, 2).Value, rectangle.Chamfer2D(rectangle.Vertices(), 1, 2));
        var corner = new Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0));
        Same(Fillet(corner, corner.Vertices(), 1).Value, corner.Fillet2D(corner.Vertices(), 1));
        Same(Chamfer(corner, corner.Vertices(), 1, 2).Value, corner.Chamfer2D(corner.Vertices(), 1, 2));

        // A failure is the operation's, thrown
        var box = new Box(1, 1, 1);
        var failed = Fillet(box, box.Edges(), 5);
        var thrown = Assert.Throws<ModelingException>(() => box.Fillet(box.Edges(), 5));
        Assert.Equal(failed.Error!.Code, thrown.Diagnostics.First(d => d.IsError).Code);
        Assert.StartsWith(failed.Error.Message, thrown.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_shorthands_object_carries_its_warnings_once_and_doesnt_throw_them()
    {
        // Before 0.11 the shorthands were on kernel shapes, which can't carry a warning: they threw it. An object carries it
        var warned = (Part)global::Kerf.Modeling.Failures.Try<ModelShape>(() =>
        {
            WarningLog.Raise(Diagnostic.Warning(Earlier, "an earlier step's warning"));
            return new Box(10, 10, 10);
        }).Value;
        var edges = warned.Edges().GroupBy(Axis3D.ZAxis).Last();
        Part filleted = warned.Fillet(edges, 1);
        Assert.Single(filleted.Warnings, w => w.Code == Earlier);
        Assert.Equal(Fillet(warned, edges, 1).Value.Warnings.Select(w => (w.Code, w.Message)), filleted.Warnings.Select(w => (w.Code, w.Message)));
        Part chamfered = warned.Chamfer(edges, 1, Angle.FromDegrees(30));
        Assert.Single(chamfered.Warnings, w => w.Code == Earlier);

        // A warning raised while it's made, in a step round it, is the object's, once
        var box = new Box(10, 10, 10);
        Part made = global::Kerf.Modeling.Failures.Step(() =>
        {
            WarningLog.Raise(Diagnostic.Warning(Earlier, "raised in the step"));
            return box.Fillet(box.Edges().GroupBy(Axis3D.ZAxis).Last(), 1);
        });
        Assert.Single(made.Warnings, w => w.Message == "raised in the step");
    }
}
