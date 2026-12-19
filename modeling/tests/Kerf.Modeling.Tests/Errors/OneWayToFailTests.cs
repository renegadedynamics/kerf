using Kerf.Exchange;

using Kerf.Offsets;

namespace Kerf.Modeling.Tests.Errors;

using Kerf.Modeling;
using static Kerf.Modeling.Operations;

/// <summary>
/// Batch A1 of the API review, "one way to fail": an operation whose failure a caller should expect returns a result with a
/// code; misuse throws .NET's exceptions; a shorthand that can't return a result throws <see cref="ModelingException"/>
/// alone, with its result's diagnostics; a query with no answer for a shape's kind is null and never throws.
/// </summary>
public class OneWayToFailTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    // ---- queries with no answer are null ----

    [Fact]
    public void An_edge_that_isnt_a_circle_has_a_null_radius()
    {
        // Threw InvalidOperationException "Shape could not be reduced to a circle"
        Assert.Null(global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(10, 0)).Value.Radius);
        Assert.Equal(3, global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 3)).Value.Radius!.Value, 12);
        // A wire's is its first edge's
        Assert.Equal(2, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value]).Value.Radius!.Value, 12);
        Assert.Null(global::Kerf.Construction.ShapeFactory.Polygon([P(0, 0), P(1, 0), P(1, 1)], closed: true).Value.Radius);
    }

    [Fact]
    public void A_cylindrical_faces_length_and_width_are_null_until_they_can_be_measured()
    {
        // Threw NotImplementedException: no NotImplementedException is left in the public API
        var side = new Cylinder(5, 10).Faces().Where(GeometryKind.Cylinder)[0];
        Assert.Null(side.Length);
        Assert.Null(side.Width);
        Assert.Equal(10, global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value.Length!.Value, 9);
    }

    [Fact]
    public void A_centre_a_kind_hasnt_is_null()
    {
        var box = new Box(2, 2, 2);
        Assert.Null(box.Center(CenterOf.Geometry));
        Assert.Equal(new Point3D(0, 0, 0), box.Center(CenterOf.BoundingBox)!.Value);
        Assert.Null(box.Shells()[0].Center(CenterOf.Mass));
        Assert.NotNull(box.Shells()[0].Center(CenterOf.BoundingBox));
        // A vertex's centre is its point; a compound of vertices' centre of mass is their mean, where both threw NotSupportedException
        var vertex = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3));
        Assert.Equal(new Point3D(1, 2, 3), vertex.Center(CenterOf.Mass)!.Value);
        var points = Compound.Create(((IEnumerable<Vertex>)[global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(2, 4, 6))]).Select(shape => ((IShape)shape).AsShape()));
        Assert.Equal(new Point3D(1, 2, 3), points.Center());
        // An empty shape is still misuse
        Assert.Throws<InvalidOperationException>(() => new Part().Center(CenterOf.Mass));
    }

    [Fact]
    public void Grouping_by_a_measure_a_shape_hasnt_throws_the_layers_failure()
    {
        // A shorthand over shapes that lack the measure: ModelingException with a code naming the shape, not a plain
        // InvalidOperationException
        var lines = new Box(2, 2, 2).Edges();
        var e = Assert.Throws<ModelingException>(() => lines.GroupBy(ShapeKey.Radius).ToList());
        Assert.Equal(ModelingDiagnostics.NotMeasurable, e.Error.Code);
        Assert.Equal("modeling.not-measurable", e.Error.Code.Value);
        Assert.Single(e.Error.Shapes);
        Assert.Equal(ModelingDiagnostics.NotMeasurable,
                     Assert.Throws<ModelingException>(() => new Box(2, 2, 2).Vertices().OrderBy(ShapeKey.Length).ToList()).Error.Code);
    }

    // ---- Operations return results ----

    [Fact]
    public void Section_and_trace_are_results()
    {
        var sphere = new Sphere(10);
        Result<Sketch> section = Section(sphere, Frame3D.XY);
        Assert.Equal(100 * Math.PI, section.Value.Area, 5);
        Assert.True(Section(new Part(), Frame3D.XY).Value.IsEmpty);
        KerfAssert.Throws<ArgumentNullException>(() => Section(sphere, (IEnumerable<Frame3D>)null!));
        Result<Sketch> traced = Trace(global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(10, 0)).Value, 1);
        Assert.Equal(10, traced.Value.Area, 5);
    }

    [Fact]
    public void Hollow_is_a_result_and_its_shorthand_throws_only_ModelingException()
    {
        var box = new Box(20, 20, 20);
        var top = box.Faces().OrderBy(Axis3D.ZAxis).Last();
        var cup = Hollow(box, -2, new ModelOffsetOptions { Openings = [top] });
        Assert.Equal(8000 - 16 * 16 * 18, cup.Value.Volume, 6);
        Assert.Equal(cup.Value.Volume, box.Hollow([top], -2).Volume, 6);
        // Too thick: the kernel's code, as a failed result; the shorthand throws the same as a ModelingException
        var tooThick = Hollow(box, -12, new ModelOffsetOptions { Openings = [top] });
        Assert.True(tooThick.IsFailure);
        var thrown = Assert.Throws<ModelingException>(() => box.Hollow([top], -12));
        Assert.Equal(tooThick.Error!.Code, thrown.Error.Code);
        // An opening from another copy is a failure with the selection's code
        var copy = new Box(20, 20, 20);
        Assert.Equal(ModelingDiagnostics.ForeignSelection,
                     Hollow(box, -2, new ModelOffsetOptions { Openings = [copy.Faces().OrderBy(Axis3D.ZAxis).Last()] }).Error!.Code);
        // Misuse still throws
        KerfAssert.Throws<ArgumentNullException>(() => Hollow(null!, -2));
    }

    [Fact]
    public void The_largest_fillet_is_a_result_and_the_geometrys_limit_is_on_the_part()
    {
        var box = new Box(20, 20, 20);
        var top = box.Edges().GroupBy(Axis3D.ZAxis).Last();
        Result<double> largest = box.FindMaximumFilletRadius(top);
        Assert.True(largest.IsSuccess);
        Assert.Equal(10, largest.Value, 6);
        Assert.Equal(10, box.FilletRadiusBound(top)!.Value.Value, 9);
        Assert.Equal(10, box.ChamferDistanceBound(top)!.Value.Value, 9);
    }

    // ---- importers: options and the token last, one return type ----

    [Fact]
    public void Every_importer_gives_a_model()
    {
        var box = new Box(1, 2, 3);
        var brep = new MemoryStream();
        Assert.True(Kerf.Modeling.Exporters3D.ExportBrep(box, brep).IsSuccess);
        brep.Position = 0;
        Assert.IsType<Part>(Importers.ImportBrep(brep, ImportOptions.Default, CancellationToken.None).Value);
        var stl = new MemoryStream();
        Kerf.Modeling.Exporters3D.ExportStl(box, stl);
        stl.Position = 0;
        Assert.IsType<Sketch>(Importers.ImportStl(stl, LengthUnit.Millimeter, ImportOptions.Default, CancellationToken.None).Value);
        // A STEP stream's name is said in its messages
        var garbage = new MemoryStream("ISO-10303-21;\nHEADER;\ngarbage"u8.ToArray());
        var named = Importers.ImportStep(garbage, new ImportOptions { Name = "the bracket" });
        Assert.StartsWith("Could not import the bracket:", named.Error!.Message, StringComparison.Ordinal);
    }

    // ---- the review's round: failures that threw ----

    [Fact]
    public void A_hull_of_collinear_edges_fails_with_its_code()
    {
        // Two or three lines along one line made a closed there-and-back hull, a "valid" face of no area
        Edge[] two = [global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(5, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(P(6, 0), P(10, 0)).Value];
        Edge[] three = [.. two, global::Kerf.Construction.ShapeFactory.Line(P(-3, 0), P(-1, 0)).Value];
        Assert.Equal(ModelingDiagnostics.HullFailed, ConvexHull(two).Error!.Code);
        Assert.Equal(ModelingDiagnostics.HullFailed, ConvexHull(three).Error!.Code);
        Assert.Equal(3, ConvexHull(three).Error!.Shapes.Length);
        // An edge of next to no size: the hull's code, not the kernel's null object
        Assert.Equal(ModelingDiagnostics.HullFailed, ConvexHull(global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(1e-9, 0)).Value).Error!.Code);
    }

    [Fact]
    public void A_face_of_a_loop_that_isnt_planar_is_a_failed_result()
    {
        Curve bent = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 5), new Point3D(0, 10, 0)], close: true);
        var made = FillOutline(bent);
        Assert.Equal(ModelingDiagnostics.NotPlanar, made.Error!.Code);
        Assert.Equal("modeling.not-planar", made.Error.Code.Value);
        // The shorthand (Face.Make) went with decision 3039; the kernel's face of the wire is a failed result too, with the
        // kernel's code
        var kernel = global::Kerf.Construction.ShapeFactory.FromWire(bent.Wires()[0]);
        Assert.True(kernel.IsFailure);
        Assert.Equal("construction.not-planar", kernel.Error!.Code.Value);
    }

    [Fact]
    public void An_extrusion_up_to_a_target_it_misses_is_a_failed_result()
    {
        var target = Placement.Translation(100, 0, 0) * new Box(10, 10, 10);
        var made = Extrude(new Rectangle(4, 4), Until.Next, target);
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.ExtentNotReached, made.Error!.Code);
    }

    [Fact]
    public void A_sweep_along_edges_that_dont_join_is_a_failed_result()
    {
        Edge[] apart = [global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 20), new Point3D(0, 0, 30)).Value];
        var swept = Sweep([new Circle(1)], apart);
        Assert.Equal(ModelingDiagnostics.PathNotJoined, swept.Error!.Code);
    }

    [Fact]
    public void Queries_with_no_answer_are_null()
    {
        Assert.Null(global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(1, 0)).Value.ArcCenter);
        Assert.Equal(new Point3D(0, 0, 0), global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value.ArcCenter!.Value);
        Assert.Empty(new Cylinder(5, 10).Faces().Where(GeometryKind.Cylinder)[0].AxesOfSymmetry);
        var sheet = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        Assert.Null(sheet.ConvexityOf(sheet.Edges()[0]));
        var cube = new Box(1, 1, 1);
        Assert.Equal(Convexity.Convex, cube.ConvexityOf(cube.Edges()[0]));
        Assert.Null(new Helix(10, 20, 3).Edges()[0].Normal());
        Assert.NotNull(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value.Normal());
        // An empty edge is misuse, as its centre is
        Assert.Throws<InvalidOperationException>(() => new Edge().Radius);
        Assert.Throws<InvalidOperationException>(() => new Edge().Center(CenterOf.Mass));
    }

    [Fact]
    public void Vertices_in_common_are_the_vertex_where_they_meet()
    {
        var a = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3));
        Assert.True(((Shape)(a & global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3)))).IsSame(a));
        Assert.True(TopoUtilIsNothing(a & global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(5, 2, 3))));
    }

    private static bool TopoUtilIsNothing(Shape shape) => shape.IsDefault || shape.IsEmpty;

    [Fact]
    public void Misuse_throws_and_failures_are_results()
    {
        var box = new Box(20, 20, 20);
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Hollow(box, double.NaN));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Hollow(box, 0));
        Assert.Throws<InvalidOperationException>(() => Hollow(new Part(), -1));
        var line = global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(10, 0)).Value;
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Trace(line, 0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Trace(line, -1));
        // Another copy's edges are the selection's failure, as Fillet's are
        var copy = new Box(20, 20, 20);
        Assert.Equal(ModelingDiagnostics.ForeignSelection, Assert.Throws<ModelingException>(() => box.FilletRadiusBound(copy.Edges())).Error.Code);
        Assert.Throws<InvalidOperationException>(() => new Part().FilletRadiusBound(box.Edges()));
    }

    // ---- round 3: gaps said once, Split and Project results, quiet results made loud ----

    private static Curve Gapped => new Curve([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10)).Value,
                                             global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 11), new Point3D(0, 0, 20)).Value]);

    [Fact]
    public void Edges_that_dont_join_fail_the_same_in_every_form()
    {
        Curve gapped = Gapped;
        Assert.Equal(ModelingDiagnostics.PathNotJoined, Sweep([new Circle(1)], gapped).Error!.Code);
        Assert.Equal(ModelingDiagnostics.PathNotJoined, Sweep(new Circle(1), gapped).Error!.Code);
        Assert.Equal(ModelingDiagnostics.PathNotJoined, Sweep([new Circle(1)], Gapped.Edges()).Error!.Code);
        var flat = new Curve([global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(10, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(P(11, 0), P(20, 0)).Value]);
        Assert.Equal(ModelingDiagnostics.PathNotJoined, Offset(flat, 1).Error!.Code);
        // The shorthand (Wire.Make) went with decision 3039; the kernel's wire of the edges is a failed result too, with the
        // kernel's code, carrying the two edges as the shorthand did
        var thrown = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(Gapped.Edges());
        Assert.True(thrown.IsFailure);
        Assert.Equal("construction.wire-not-connected", thrown.Error!.Code.Value);
        Assert.Equal(2, thrown.Error.Shapes.Length);   // the edges given (the owner's ruling, decision 3045)
    }

    [Fact]
    public void A_split_is_a_result_and_a_splitter_that_misses_fails()
    {
        var box = new Box(10, 10, 10);
        Result<Part> halved = Split(box, Frame3D.XY);
        Assert.Equal(500, halved.Value.Volume, 6);
        // The box wholly on one side of a finite face's surface: kept, or left out, by that side, as before, but said, where
        // it was quiet
        var above = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY.Offset(100)))), (new Interval(-5 * 0.5, 5 * 0.5), new Interval(-5 * 0.5, 5 * 0.5)), checkResult: true).Value;
        var missed = Split(box, above, Keep.Bottom);
        Assert.Equal(1000, missed.Value.Volume, 6);
        var warning = Assert.Single(missed.Diagnostics);
        Assert.Equal(ModelingDiagnostics.NotSplit, warning.Code);
        Assert.Equal(2, warning.Shapes.Length);
        Assert.Contains("doesn't reach the part", warning.Message, StringComparison.Ordinal);
        Assert.True(Split(box, above, Keep.Top).Value.IsEmpty);
    }

    [Theory]
    [InlineData("partly inside", 5.0, 0.0, 4.0)]
    [InlineData("beside on the mid-plane", 20.0, 0.0, 4.0)]
    [InlineData("wholly inside", 0.0, 0.0, 2.0)]
    public void A_split_by_a_face_that_meets_the_part_but_doesnt_divide_it_fails(string where, double x, double y, double size)
    {
        // The face's surface passes through the box, but the face doesn't cut it in two: no side of it to keep, whatever is
        // asked, where Top gave nothing and Bottom and All the whole box, each silently
        _ = where;
        var box = new Box(10, 10, 10);
        var splitter = Placement.Translation(x, y, 0) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-size * 0.5, size * 0.5), new Interval(-size * 0.5, size * 0.5)), checkResult: true).Value;
        foreach (var keep in new[] { Keep.Top, Keep.Bottom, Keep.Both, Keep.All })
        {
            var split = Split(box, splitter, keep);
            Assert.Equal(ModelingDiagnostics.NotSplit, split.Error!.Code);
            Assert.Contains("meets the part but doesn't divide it", split.Error.Message, StringComparison.Ordinal);
            Assert.Equal(2, split.Error.Shapes.Length);
        }
    }

    [Fact]
    public void A_projection_of_nothing_fails_saying_why()
    {
        var projected = Project(new Box(10, 10, 10), Frame3D.XY);
        Assert.Equal(ModelingDiagnostics.NothingProjected, projected.Error!.Code);
        Assert.Contains("only faces project", projected.Error.Message, StringComparison.Ordinal);
        // A sketch's faces, held in a compound, project
        var sketch = Frame3D.XY.Offset(5) * new Rectangle(4, 2);
        Assert.NotEmpty(Project(sketch, Frame3D.XY).Value.Faces());
    }

    [Fact]
    public void Quiet_results_are_loud()
    {
        var box = new Box(20, 20, 20);
        KerfAssert.Throws<ArgumentException>(() => box.FindMaximumFilletRadius([]));
        KerfAssert.Throws<ArgumentException>(() => box.FindMaximumChamferDistance([]));
        // A sphere of radius 5 hollowed by 6: the kernel's reason, with the most that fits
        var hollowed = Hollow(new Sphere(5), -6);
        Assert.Equal(OffsetDiagnostics.TooLarge, hollowed.Error!.Code);
        Assert.True(hollowed.Error.TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(5, most, 6);
        Assert.Contains("to or past its centre", hollowed.Error.Message, StringComparison.Ordinal);
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Thicken(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-5 * 0.5, 5 * 0.5), new Interval(-5 * 0.5, 5 * 0.5)), checkResult: true).Value, 0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Operations.Thicken(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-5 * 0.5, 5 * 0.5), new Interval(-5 * 0.5, 5 * 0.5)), checkResult: true).Value, double.NaN).Value.Solids()[0]);
    }

    [Fact]
    public void A_closed_hollow_of_any_single_solid_part_is_built()
    {
        // An object holds its solid in a compound, which the kernel's thick solid with no openings made a shell of, failing
        // "from a solid it made a Shell" for an ordinary box; the solid itself is hollowed now
        var box = new Box(10, 10, 10);
        Assert.Equal(1000 - 6 * 6 * 6, Hollow(box, -2).Value.Volume, 6);
        Assert.Equal(1000 - 6 * 6 * 6, box.Hollow([], -2).Volume, 6);
        var sphere = new Sphere(5);
        Assert.Equal(4.0 / 3 * Math.PI * (125 - 27), Hollow(sphere, -2).Value.Volume, 3);
        var joined = new Box(10, 10, 10) + Placement.Translation(0, 0, 5) * new Cylinder(3, 6);
        Assert.Single(joined.Solids());
        var hollowJoined = Hollow(joined, -1);
        Assert.True(hollowJoined.IsSuccess);
        Assert.True(hollowJoined.Value.Volume < joined.Volume);
        Assert.True(hollowJoined.Value.IsValid);
    }

    // ---- round 5: each solid judged alone, curved splitters must divide, several solids hollowed ----

    private static Part TwoBoxes => new Box(10, 10, 10) + Placement.Translation(30, 0, 0) * new Box(10, 10, 10);

    [Theory]
    [InlineData(0.0, 12.0)]
    [InlineData(10.0, 32.0)]
    public void A_part_and_a_list_of_its_solids_split_alike(double x, double width)
    {
        // A face on z = 0 across the first box only, or across it and partly into the second: the second isn't divided
        // and the plane passes through it, so no side of it can be kept, where Top quietly dropped it
        var part = TwoBoxes;
        Assert.Equal(2, part.Solids().Count);
        var face = Placement.Translation(x, 0, 0) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-width * 0.5, width * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value;
        foreach (var keep in new[] { Keep.Top, Keep.Bottom, Keep.Both, Keep.All })
        {
            var asPart = Split(part, face, keep);
            var asList = Split(part.Solids().Select(s => (Shape)s), face, keep);
            Assert.Equal(ModelingDiagnostics.NotSplit, asPart.Error!.Code);
            Assert.Equal(ModelingDiagnostics.NotSplit, asList.Error!.Code);
        }
        // A face right across both divides both
        Assert.Equal(1000, Split(part, Placement.Translation(15, 0, 0) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-50 * 0.5, 50 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, Keep.Top).Value.Volume, 6);
    }

    [Fact]
    public void A_curved_splitter_that_doesnt_divide_fails_whatever_is_kept()
    {
        var box = new Box(10, 10, 10);
        var inside = new Cylinder(3, 4).Faces().Where(GeometryKind.Cylinder)[0];
        foreach (var keep in new[] { Keep.Top, Keep.Bottom, Keep.Both, Keep.All })
        {
            var split = Split(box, inside, keep);
            Assert.Equal(ModelingDiagnostics.NotSplit, split.Error!.Code);
            Assert.Contains("a curved splitter must cut right through", split.Error.Message, StringComparison.Ordinal);
        }
        // One right through divides it, as before
        var through = new Cylinder(3, 20).Faces().Where(GeometryKind.Cylinder)[0];
        Assert.True(Split(box, through, Keep.Both).Value.Solids().Count == 2);
    }

    [Fact]
    public void A_part_of_several_solids_is_hollowed_solid_by_solid()
    {
        var hollowed = Hollow(TwoBoxes, -2);
        Assert.Equal(2 * (1000 - 6 * 6 * 6), hollowed.Value.Volume, 6);
        Assert.Equal(2, hollowed.Value.Solids().Count);
    }

    // ---- round 6: closed splitters, loose shapes in a hollow ----

    [Fact]
    public void A_closed_splitter_keeps_its_inside_beneath_and_its_outside_on_top()
    {
        // A sphere's face wholly inside a box divides it. Its half-space put every piece on one side: Bottom gave nothing,
        // quietly, and then Top, Bottom and Both failed modeling.not-split (decision 3087). The pieces' own faces on
        // it tell their sides (decision 3358): the ball is beneath its outward normal, the rest on top
        var box = new Box(10, 10, 10);
        var sphere = new Sphere(4).Faces()[0];
        double ball = 4.0 / 3.0 * Math.PI * 64;
        Assert.Equal(ball, Split(box, sphere, Keep.Bottom).Value.Volume, 6);
        Assert.Equal(1000 - ball, Split(box, sphere, Keep.Top).Value.Volume, 6);
        Assert.Equal(2, Split(box, sphere, Keep.Both).Value.Solids().Count);
        Assert.Equal(1000, Split(box, sphere, Keep.All).Value.Volume, 6);
        Assert.Equal(2, Split(box, sphere, Keep.All).Value.Solids().Count);
        // A sphere cutting the box's corners, and a cylinder right through, still split
        var corners = Split(box, new Sphere(6).Faces()[0], Keep.Both);
        Assert.Equal(1000, corners.Value.Volume, 3);
        Assert.True(corners.Value.Solids().Count > 1);
        Assert.Equal(2, Split(box, new Cylinder(3, 20).Faces().Where(GeometryKind.Cylinder)[0], Keep.Both).Value.Solids().Count);
    }

    [Fact]
    public void A_failed_split_names_which_solid_of_the_part()
    {
        // A face across the first box only: the second isn't divided
        var split = Split(TwoBoxes, global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-12 * 0.5, 12 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, Keep.Top);
        // Named by where it is, and carried, so a maker can find it: the box at x = 30
        Assert.Contains("the solid at (30, 0, 0) of the part", split.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(30, split.Error.Shapes[0].Center().X, 6);
    }

    [Fact]
    public void A_hollow_refuses_loose_shapes_and_openings_on_no_solid()
    {
        var loose = Placement.Translation(60, 0, 0) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        var part = new Part([.. TwoBoxes.Solids().Select(s => (Shape)s), loose]);
        Assert.Equal(ModelingDiagnostics.MixedDimensions, Hollow(part, -2).Error!.Code);
        var single = new Part([new Box(10, 10, 10).SingleSolid(), loose]);
        Assert.Equal(ModelingDiagnostics.MixedDimensions, Hollow(single, -2).Error!.Code);
        // An opening that is no solid's face would open nothing
        var stray = Hollow(TwoBoxes, -2, new ModelOffsetOptions { Openings = [global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value] });
        Assert.Equal(ModelingDiagnostics.ForeignSelection, stray.Error!.Code);
    }

    // Kernel decision 97402: IsInside on a loft damaged to 1e300 (a kernel fixture) let a zero-norm ArgumentException out
    // of the kernel's classifier, which blamed the caller; now the point is undecided, and IsInside throws its documented
    // failure
    [Fact]
    public void IsInside_on_a_loft_damaged_to_1e300_throws_its_documented_failure()
    {
        string path = Path.Combine(ApiSurface.RepositoryRoot(), "kernel", "tests", "Kerf.Kernel.DataExchange.Tests", "DamagedFiles", "1822-loft.brep");
        var solid = Assert.Single(Importers.ImportBrep(path).Value.Solids());
        foreach (Point3D point in (Point3D[])[new(5, 5, 6), new(9.65239603987541, 4.212016120651744, 10.780306018320985)])
        {
            var e = Assert.Throws<ModelingException>(() => solid.IsInside(point));
            Assert.Equal(global::Kerf.Measurement.MeasurementDiagnostics.ClassificationUnknown, e.Error.Code);
        }
    }

    // Kernel decision 97403: a fault inside the kernel's classifier is IsInside's documented failure, ClassificationUnknown,
    // carrying the kernel's warning that names the fault; cancellation still throws
    [Fact]
    public void A_fault_inside_the_classifier_is_IsInsides_documented_failure_naming_it()
    {
        var box = new Box(10, 10, 10);
        global::Kerf.Engine.Classification.SClassifier.t_failForTest = true;
        ModelingException e;
        try
        {
            e = Assert.Throws<ModelingException>(() => box.IsInside(new Point3D(5, 5, 5)));
        }
        finally
        {
            global::Kerf.Engine.Classification.SClassifier.t_failForTest = false;
        }
        Assert.Equal(global::Kerf.Measurement.MeasurementDiagnostics.ClassificationUnknown, e.Error.Code);
        Assert.Contains("failed", e.Error.Message, StringComparison.Ordinal);
        Assert.Contains(e.Diagnostics, d => d.Code == global::Kerf.Measurement.MeasurementDiagnostics.ClassificationFailed
                                            && d.Message.Contains("InvalidOperationException", StringComparison.Ordinal));
        Assert.True(box.IsInside(new Point3D(5, 5, 5)));
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        using (global::Kerf.Cancellation.Use(cancelled.Token))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => new Box(10, 10, 10).IsInside(new Point3D(4, 3, 2)));
        }
    }
}
