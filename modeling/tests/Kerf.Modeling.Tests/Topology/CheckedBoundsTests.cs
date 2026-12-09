using Kerf.Meshing;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Modeling;

/// <summary>
/// The kernel's decisions 2679 to 2682 at the modelling layer: <c>CheckedBounds</c> gives a part's box as far as it is
/// known, kept with its geometry and raising nothing into <see cref="Warnings"/>; Kerf's meshing defaults
/// (<see cref="MeshOptions.For"/>, <c>Triangulate()</c>) cope with a box that isn't known, saying so; and a mesh export
/// judges such a part by its mesh, not by a box of the whole space. Swarf's request 66 (its second half) and the box seam
/// moved into Kerf (the owner, 5 December 2026).
/// </summary>
public class CheckedBoundsTests
{
    private const string Fallback = "measurement.box-fallback";
    private const string Estimated = "mesh.deflection-estimated";

    private static Shape Resource(string name)
    {
        using Stream stream = typeof(CheckedBoundsTests).Assembly.GetManifestResourceStream("Topology.Issues." + name)!;
        return Importers.ImportBrep(stream).Value;
    }

    // Swarf's turned bowl (a Bezier side turned about Y) as Kerf writes it, its top circle's pcurve on the turned face taken
    // away and the circle moved 0.5 off the face: a damaged face with an edge it can't read, whose boxes are the whole
    // space (Swarf's tests/DamagedShapes.cs, request 66's example)
    private static Shape DamagedBowl() => Resource("damaged-bowl.brep");

    // A rational patch continued past its knots through a zero of its weight (BoxFallbackWarningTests)
    private static Shape PastAZeroWeight() => Resource("past-a-zero-weight.brep");

    private static Shape WholePlane() =>
        ShapeFactory.FromPlane(new Plane3D(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)))).Value;

    [Fact]
    public void A_parts_box_is_known_and_is_its_bounds()
    {
        var part = new Box(10, 20, 30);
        foreach (bool optimal in new[] { true, false })
        {
            ShapeBox box = part.CheckedBounds(optimal);
            Assert.True(box.IsKnown);
            Assert.Equal(part.Bounds(optimal), box.Box);
        }

        Assert.True(new Box(1, 1, 1).Shape.Moved(Placement.Translation(new Vector3D(5, 0, 0))).CheckedBox().IsKnown);
        Assert.True(Compound.Create([]).CheckedBox().Box.IsEmpty);
    }

    [Theory]
    [InlineData("bowl")]
    [InlineData("weight")]
    public void An_unknown_box_is_said_by_its_value_and_raises_nothing(string which)
    {
        Shape shape = which == "bowl" ? DamagedBowl() : PastAZeroWeight();
        for (int read = 0; read < 2; read++)
        {
            using var warnings = Warnings.Capture();
            ShapeBox box = shape.CheckedBox();
            Assert.Equal(ShapeBoxKind.Unknown, box.Kind);
            Assert.Equal(Fallback, box.Reason!.Code.Value);
            Assert.Empty(warnings.Diagnostics);
            var e = Assert.ThrowsAny<InvalidOperationException>(() => box.Box);
            Assert.Equal("measurement.box-unknown", Diagnostic.FromException(e).Code.Value);
        }
    }

    // Bounds() is unchanged: a figure, and the kernel's warning raised to every reader, not only the first now it is kept
    [Fact]
    public void Bounds_still_warns_every_reader()
    {
        Shape shape = DamagedBowl();
        for (int read = 0; read < 2; read++)
        {
            using var warnings = Warnings.Capture();
            Assert.True(shape.BoxWithWarnings().IsInfinite);
            Assert.Equal(Fallback, Assert.Single(warnings.Diagnostics).Code.Value);
        }
    }

    [Fact]
    public void The_default_tolerances_are_todays_where_the_box_is_known()
    {
        var part = new Sphere(5);
        using var warnings = Warnings.Capture();
        MeshOptions tolerances = MeshOptions.For(part);
        Assert.Equal(part.Bounds().Diagonal * 0.1 / 100, tolerances.LinearDeflection);
        Assert.Empty(warnings.Diagnostics);
    }

    // Request 66's example: the bowl was meshed at 3.46e97 (six triangles) without a word
    [Fact]
    public void An_unknown_box_is_meshed_by_its_edges_extent_and_said()
    {
        Shape bowl = DamagedBowl();
        using (var warnings = Warnings.Capture())
        {
            MeshOptions tolerances = MeshOptions.For(bowl);
            Assert.InRange(tolerances.LinearDeflection!.Value, 0.01, 1);
            Diagnostic said = Assert.Single(warnings.Diagnostics);
            Assert.Equal(Estimated, said.Code.Value);
            Assert.Contains("edges", said.Message, StringComparison.Ordinal);
        }

        using (var warnings = Warnings.Capture())
        {
            ViewerMesh mesh = bowl.Triangulate();
            Assert.InRange(mesh.Options.LinearDeflection!.Value, 0.01, 1);
            Assert.True(mesh.TriangleCount > 50, $"{mesh.TriangleCount} triangles");
            Assert.Contains(warnings.Diagnostics, d => d.Code.Value == Estimated);
        }
    }

    // Review 1: the edges' extent is their tight boxes', as Swarf's rule took it. The patch's second edge is rational: its
    // loose box, its control polygon's, is 306,158 across, its curve's 2,558, so the default was 306 and the patch had 8
    // triangles where at 0.01 its mesh spans 6.6
    [Fact]
    public void The_edges_extent_is_their_tight_boxes()
    {
        Shape patch = PastAZeroWeight();
        using var warnings = Warnings.Capture();
        MeshOptions tolerances = MeshOptions.For(patch);
        Assert.InRange(tolerances.LinearDeflection!.Value, 2.5, 2.6);
        Assert.Equal(Estimated, Assert.Single(warnings.Diagnostics).Code.Value);
        ViewerMesh mesh = patch.Triangulate();
        Assert.Equal(tolerances.LinearDeflection, mesh.Options.LinearDeflection);
        Assert.True(mesh.TriangleCount > 8, $"{mesh.TriangleCount} triangles");
    }

    // Review 1: an edge with no finite box (an infinite line beside a part) is left out of the estimate, and said; only
    // where no edge has one does the estimate fail
    [Fact]
    public void An_edge_with_no_finite_box_is_left_out_of_the_estimate_and_said()
    {
        Shape line = ShapeFactory.FromCurve(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0))).Value;
        Shape cube = new Box(10, 20, 30);
        Shape cubeAndLine = Compound.Create([cube, line]);
        Assert.Equal(ShapeBoxKind.Unknown, cubeAndLine.CheckedBox().Kind);
        using (var warnings = Warnings.Capture())
        {
            MeshOptions tolerances = MeshOptions.For(cubeAndLine);
            Assert.Equal(cube.BoxWithWarnings().Diagonal * 0.1 / 100, tolerances.LinearDeflection!.Value, 6);
            Diagnostic said = Assert.Single(warnings.Diagnostics);
            Assert.Equal(Estimated, said.Code.Value);
            Assert.True(said.TryGetValue("unbounded-edges", out double left) && left == 1);
            Assert.Contains("1 of its 13 edges has no finite box", said.Message, StringComparison.Ordinal);
            Assert.Equal(12, cubeAndLine.Triangulate().TriangleCount);
        }

        Shape bowlAndLine = Compound.Create([DamagedBowl(), line]);
        using (var warnings = Warnings.Capture())
        {
            double bowlAlone = MeshOptions.For(DamagedBowl()).LinearDeflection!.Value;
            Assert.Equal(bowlAlone, MeshOptions.For(bowlAndLine).LinearDeflection);
            Assert.True(bowlAndLine.Triangulate().TriangleCount > 50);
        }

        // Nothing but the line: nothing to estimate from
        var e = Assert.Throws<ModelingException>(() => MeshOptions.For(Compound.Create([line])));
        Assert.Equal("mesh.deflection-unknown", e.Error.Code.Value);
        Assert.Contains("no edge of it has a finite box", e.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void No_default_tolerance_for_a_whole_plane_is_a_failure_saying_why()
    {
        var e = Assert.Throws<ModelingException>(() => MeshOptions.For(WholePlane()));
        Assert.Equal("mesh.deflection-unknown", e.Error.Code.Value);
        Assert.Throws<ModelingException>(() => WholePlane().Triangulate());
    }

    // Decision 2682: 3MF and glTF judged a part by its box, and refused the bowl as reaching infinity; STL judged it by its
    // mesh and wrote it. Now all three judge an unknown box's part by its mesh, and all three say its damaged face has no
    // triangles (review 1: 3MF and glTF wrote it without a word); the two that read its box say why it isn't known
    [Fact]
    public void A_part_whose_box_isnt_known_is_written_when_its_mesh_fits_and_says_its_missing_face()
    {
        Shape bowl = DamagedBowl();
        using var stl = new MemoryStream();
        using var threeMf = new MemoryStream();
        using var gltf = new MemoryStream();
        Result written = Exporters3D.ExportStl(bowl, stl);
        Assert.True(written.IsSuccess, string.Join("; ", written.Diagnostics));
        Assert.Contains(written.Diagnostics, d => d.Code.Value == "mesh.faces-not-meshed");
        foreach (Func<Stream, Result> export in new Func<Stream, Result>[] { s => Exporters3D.ExportThreeMf(bowl, s), s => Exporters3D.ExportGltf(bowl, s) })
        {
            using var stream = new MemoryStream();
            written = export(stream);
            Assert.True(written.IsSuccess, string.Join("; ", written.Diagnostics));
            Assert.Contains(written.Diagnostics, d => d.Code.Value == "mesh.faces-not-meshed" && !d.IsError);
            Assert.Contains(written.Diagnostics, d => d.Code.Value == Fallback && !d.IsError);
        }
    }

    [Fact]
    public void A_part_on_a_whole_plane_isnt_written_and_the_failure_is_its_meshing()
    {
        using var threeMf = new MemoryStream();
        Result written = Exporters3D.ExportThreeMf(WholePlane(), threeMf);
        Assert.True(written.IsFailure);
        Assert.Equal("mesh.failed", written.Diagnostics.First(d => d.IsError).Code.Value);
    }
}
