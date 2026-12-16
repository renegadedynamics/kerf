// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Rows 16 and 17 of the 0.11 API review (OPS-A, decision 3106): one set of forms per operation. The calls are compiled, not
// run (each is inside a lambda never called), so the static type each binds to is what is asserted, with no geometry.
using Kerf.Geometry;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

public class OverloadSetTests
{
    private static Type Of<T>(Func<T> call) => typeof(T);

    // Never read: the calls below are compiled against them, not run
    private static readonly Face face = default;
    private static readonly Shape shape = default;
    private static readonly Edge edge = default;
    private static readonly List<Face> faces = [];
    private static readonly List<Shape> shapes = [];
    private static readonly List<Edge> edges = [];
    private static readonly ShapeList<Face> faceList = [];
    private static readonly Box box = null!;
    private static readonly Rectangle rect = null!;
    private static readonly Line line = null!;
    private static readonly List<Box> boxes = [];
    private static readonly Part[] parts = [];
    private static readonly List<Rectangle> rects = [];
    private static readonly List<Line> lines = [];
    private static readonly List<IShape> mixed = [];
    private static readonly List<ModelShape> objects = [];
    private static readonly Frame3D plane = Frame3D.XY;
    private static readonly Axis3D axis = Axis3D.ZAxis;

    [Fact]
    public void Kernel_shapes_in_any_list_bind_to_the_struct_generic_and_give_the_base_kind()
    {
        Assert.Equal(typeof(ModelShape), Of(() => Mirror(faces, plane)));
        Assert.Equal(typeof(ModelShape), Of(() => Mirror(shapes, plane)));
        Assert.Equal(typeof(ModelShape), Of(() => Mirror(faceList, plane)));
        Assert.Equal(typeof(ModelShape), Of(() => Mirror([face, face], plane)));
        Assert.Equal(typeof(ModelShape), Of(() => Scale(faces, 2)));
        Assert.Equal(typeof(ModelShape), Of(() => Scale(edges, new Vector3D(1, 2, 3))));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => Split(faces, plane)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => Split(shapes, face)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => Offset(faces, 1)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => Project(faces, plane)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => BoundingBox(faces)));
        Assert.Equal(typeof(Result<Swept<ModelShape>>), Of(() => Sweep(faces, edge)));
        Assert.Equal(typeof(Result<Swept<ModelShape>>), Of(() => Sweep(faces, edges)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => FillOutline(edges)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => FindRegions(edges)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => Trace(edges)));
        Assert.Equal(typeof(Result<Part>), Of(() => Revolve(faces, axis)));
        Assert.Equal(typeof(Result<Part>), Of(() => Extrude(faces, 1)));
        Assert.Equal(typeof(Result<Part>), Of(() => Extrude([face, face], 1)));
        Assert.Equal(typeof(Result<Part>), Of(() => Thicken(faceList, 1)));
    }

    [Fact]
    public void Objects_of_one_class_bind_to_that_class_by_covariance_and_give_it()
    {
        Assert.Equal(typeof(Part), Of(() => Mirror(boxes, plane)));
        Assert.Equal(typeof(Part), Of(() => Mirror(parts, plane)));
        Assert.Equal(typeof(Part), Of(() => Mirror([box, box], plane)));
        Assert.Equal(typeof(Sketch), Of(() => Mirror(rects, plane)));
        Assert.Equal(typeof(Curve), Of(() => Mirror(lines, plane)));
        Assert.Equal(typeof(Part), Of(() => Scale(boxes, 2)));
        Assert.Equal(typeof(Sketch), Of(() => Scale(rects, new Vector3D(1, 2, 3))));
        Assert.Equal(typeof(Result<Part>), Of(() => Split(boxes, plane)));
        Assert.Equal(typeof(Result<Curve>), Of(() => Split(lines, face)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => Offset(rects, 1)));
        Assert.Equal(typeof(Result<Part>), Of(() => BoundingBox(boxes)));
    }

    [Fact]
    public void A_mixture_binds_to_the_IShape_list_and_gives_the_base_kind()
    {
        Assert.Equal(typeof(ModelShape), Of(() => Mirror(mixed, plane)));
        Assert.Equal(typeof(ModelShape), Of(() => Mirror(objects, plane)));
        Assert.Equal(typeof(ModelShape), Of(() => Mirror([box, rect], plane)));
        Assert.Equal(typeof(ModelShape), Of(() => Scale(objects, 2)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => Split(mixed, plane)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => Offset(objects, 1)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => Project(objects, plane)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => BoundingBox(objects)));
        Assert.Equal(typeof(Result<Swept<ModelShape>>), Of(() => Sweep(objects, edge)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => FillOutline(objects)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => FindRegions(mixed)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => Trace(objects)));
        Assert.Equal(typeof(Result<Part>), Of(() => Revolve(objects, axis)));
        Assert.Equal(typeof(Result<Part>), Of(() => Extrude(mixed, 1)));
        Assert.Equal(typeof(Result<Part>), Of(() => Thicken(objects, 1)));
    }

    [Fact]
    public void One_shape_binds_to_its_class_where_the_result_follows_it_and_to_IShape_otherwise()
    {
        Assert.Equal(typeof(Part), Of(() => Mirror(box, plane)));
        Assert.Equal(typeof(Sketch), Of(() => Mirror(rect, plane)));
        Assert.Equal(typeof(Curve), Of(() => Mirror(line, plane)));
        Assert.Equal(typeof(ModelShape), Of(() => Mirror(face, plane)));
        Assert.Equal(typeof(ModelShape), Of(() => Scale(shape, 2)));
        Assert.Equal(typeof(Part), Of(() => Scale(box, 2)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => Split(rect, plane)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => Split(face, plane)));
        Assert.Equal(typeof(Result<Curve>), Of(() => Offset(line, 1)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => Offset(edge, 1)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => Project(face, plane)));
        Assert.Equal(typeof(Result<Part>), Of(() => BoundingBox(box)));
        // A sketch's box is a Sketch only where it's flat along a world axis, so it isn't typed; a curve's is a Part, or an
        // empty Curve, so it isn't either
        Assert.Equal(typeof(Result<ModelShape>), Of(() => BoundingBox(rect)));
        Assert.Equal(typeof(Result<ModelShape>), Of(() => BoundingBox(line)));
        Assert.Equal(typeof(Result<Swept<Part>>), Of(() => Sweep(rect, edge)));
        Assert.Equal(typeof(Result<Swept<Sketch>>), Of(() => Sweep(line, edge)));
        Assert.Equal(typeof(Result<Swept<ModelShape>>), Of(() => Sweep(face, edge)));
        Assert.Equal(typeof(Result<Swept<ModelShape>>), Of(() => Sweep(edge, edges)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => FillOutline(line)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => FindRegions(edge)));
        Assert.Equal(typeof(Result<Sketch>), Of(() => Trace(line)));
        Assert.Equal(typeof(Result<Part>), Of(() => Revolve(rect, axis)));
        Assert.Equal(typeof(Result<Part>), Of(() => Extrude(face, 1)));
        Assert.Equal(typeof(Result<Part>), Of(() => Thicken(rect, 1)));
    }

    [Fact]
    public void A_list_of_parts_mirrored_scaled_split_and_offset_is_the_same_shape_as_the_mixture_gives()
    {
        List<Box> two = [new Box(2, 2, 2), Placement.Translation(5, 0, 0) * new Box(1, 2, 3)];
        var frame = Frame3D.At(new Point3D(0.5, 0, 0), zDirection: new Vector3D(1, 0, 0));
        AssertSame(Mirror((IEnumerable<IShape>)two, frame), Mirror(two, frame));
        AssertSame(Scale((IEnumerable<IShape>)two, 2), Scale(two, 2));
        AssertSame(Split((IEnumerable<IShape>)two, frame).Value, Split(two, frame).Value);
        AssertSame(Offset((IEnumerable<IShape>)two, 0.5).Value, Offset(two, 0.5).Value);
        AssertSame(BoundingBox((IEnumerable<IShape>)two).Value, BoundingBox(two).Value);
    }

    [Fact]
    public void Faces_given_as_a_list_extrude_and_thicken_as_before_and_objects_by_their_faces()
    {
        var square = new Rectangle(4, 2);
        List<Face> faces = [.. square.Faces()];
        // The list of faces is the faces as given, as the IEnumerable<Face> form took them
        Assert.Equal(16, Extrude(faces, 2).Value.Volume, 9);
        Assert.Equal(8, Thicken(faces, 1).Value.Volume, 9);
        // A list of objects extrudes their faces, carrying their lineage
        List<IShape> both = [square, Placement.Translation(10, 0, 0) * new Rectangle(1, 1)];
        Assert.Equal(18, Extrude(both, 2).Value.Volume, 9);
        // A thickness of nothing is refused before anything is built, in every form
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Thicken(faces, 0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Thicken(both, double.NaN));
        // Something with no faces fails, as one shape does
        Assert.False(Extrude(new List<IShape> { new Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)) }, 1).IsSuccess);
    }

    [Fact]
    public void A_revolve_takes_its_axis_and_its_clean_in_the_options()
    {
        var profile = new Rectangle(2, 2);
        var about = Axis3D.Through(new Point3D(0, -5, 0), new Vector3D(1, 0, 0));
        var cleaned = Revolve(profile, about).Value;
        Assert.Equal(cleaned.Volume, Revolve(profile, about, null, new ModelRevolveOptions { Clean = true }).Value.Volume);
        var uncleaned = Revolve(profile, about, Angle.FromDegrees(360), new ModelRevolveOptions { Clean = false }).Value;
        Assert.Equal(cleaned.Volume, uncleaned.Volume, 9);
        Assert.Equal(2 * 2 * 2 * Math.PI * 5, cleaned.Volume, 6);
    }

    [Fact]
    public void AsShapes_is_the_list_as_kernel_shapes_keeping_its_origin()
    {
        var box = new Box(1, 2, 3);
        var top = box.Edges().GroupBy(Axis3D.ZAxis).Last();
        var asShapes = top.AsShapes();
        Assert.Equal(top.Select(e => (Shape)e), asShapes);
        Assert.Same(top.Origin, asShapes.Origin);
        Assert.Null(new List<Edge>(top).AsShapes().Origin);
        KerfAssert.Throws<ArgumentNullException>(() => ((IEnumerable<Edge>)null!).AsShapes());
    }

    private static void AssertSame(ModelShape expected, ModelShape actual)
    {
        Assert.IsType(expected.GetType(), actual);
        Assert.Equal(expected.Volume, actual.Volume, 9);
        Assert.Equal(expected.Faces().Count, actual.Faces().Count);
        Assert.Equal(expected.Edges().Count, actual.Edges().Count);
    }
}
