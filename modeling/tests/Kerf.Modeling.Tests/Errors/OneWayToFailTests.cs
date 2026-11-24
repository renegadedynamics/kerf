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
        Assert.Null(Edge.MakeLine(P(0, 0), P(10, 0)).Radius);
        Assert.Equal(3, Edge.MakeCircle(3).Radius!.Value, 12);
        // A wire's is its first edge's
        Assert.Equal(2, Wire.MakeCircle(2).Radius!.Value, 12);
        Assert.Null(Wire.MakePolygon([P(0, 0), P(1, 0), P(1, 1)]).Radius);
    }

    [Fact]
    public void A_cylindrical_faces_length_and_width_are_null_until_they_can_be_measured()
    {
        // Threw NotImplementedException: no NotImplementedException is left in the public API
        var side = new Cylinder(5, 10).Faces().Where(GeomType.Cylinder)[0];
        Assert.Null(side.Length);
        Assert.Null(side.Width);
        Assert.Equal(10, Face.MakeRect(10, 4).Length!.Value, 9);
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
        var vertex = Vertex.Make(new Point3D(1, 2, 3));
        Assert.Equal(new Point3D(1, 2, 3), vertex.Center(CenterOf.Mass)!.Value);
        var points = Compound.Make([Vertex.Make(new Point3D(0, 0, 0)), Vertex.Make(new Point3D(2, 4, 6))]);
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
        Result<Sketch> section = Section(sphere, Plane.XY);
        Assert.Equal(100 * Math.PI, section.Value.Area, 5);
        Assert.True(Section(new Part(), Plane.XY).Value.IsEmpty);
        Assert.Throws<ArgumentNullException>(() => Section(sphere, (IEnumerable<Plane>)null!));
        Result<Sketch> traced = Trace(Edge.MakeLine(P(0, 0), P(10, 0)), 1);
        Assert.Equal(10, traced.Value.Area, 5);
    }

    [Fact]
    public void Hollow_is_a_result_and_its_shorthand_throws_only_ModelingException()
    {
        var box = new Box(20, 20, 20);
        var top = box.Faces().OrderBy(Axis.Z).Last();
        var cup = Hollow(box, -2, new OffsetOptions { Openings = [top] });
        Assert.Equal(8000 - 16 * 16 * 18, cup.Value.Volume, 6);
        Assert.Equal(cup.Value.Volume, box.Hollow([top], -2).Volume, 6);
        // Too thick: the kernel's code, as a failed result; the shorthand throws the same as a ModelingException
        var tooThick = Hollow(box, -12, new OffsetOptions { Openings = [top] });
        Assert.True(tooThick.IsFailure);
        var thrown = Assert.Throws<ModelingException>(() => box.Hollow([top], -12));
        Assert.Equal(tooThick.Error!.Code, thrown.Error.Code);
        // An opening from another copy is a failure with the selection's code
        var copy = new Box(20, 20, 20);
        Assert.Equal(ModelingDiagnostics.ForeignSelection,
                     Hollow(box, -2, new OffsetOptions { Openings = [copy.Faces().OrderBy(Axis.Z).Last()] }).Error!.Code);
        // Misuse still throws
        Assert.Throws<ArgumentNullException>(() => Hollow(null!, -2));
    }

    [Fact]
    public void The_largest_fillet_is_a_result_and_the_geometrys_limit_is_on_the_part()
    {
        var box = new Box(20, 20, 20);
        var top = box.Edges().GroupBy(Axis.Z).Last();
        Result<double> largest = box.MaxFillet(top);
        Assert.True(largest.IsSuccess);
        Assert.Equal(10, largest.Value, 6);
        Assert.Equal(10, box.FilletSizeLimit(top)!.Value.Value, 9);
        Assert.Equal(10, box.ChamferSizeLimit(top)!.Value.Value, 9);
        // Another shape's edges are misuse, as the kernel's limit says
        Assert.ThrowsAny<ArgumentException>(() => new Box(20, 20, 20).FilletSizeLimit(top));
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
        Assert.IsType<Sketch>(Importers.ImportStl(stl, Unit.Millimeter, ImportOptions.Default, CancellationToken.None).Value);
        // A STEP stream's name is said in its messages
        var garbage = new MemoryStream("ISO-10303-21;\nHEADER;\ngarbage"u8.ToArray());
        var named = Importers.ImportStep(garbage, new ImportOptions { Name = "the bracket" });
        Assert.StartsWith("Could not import the bracket:", named.Error!.Message, StringComparison.Ordinal);
    }
}
