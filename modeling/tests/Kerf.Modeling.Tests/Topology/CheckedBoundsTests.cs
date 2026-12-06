namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Modeling;

/// <summary>
/// The kernel's decisions 5051 to 5054 at the modelling layer: <c>CheckedBounds</c> gives a part's box as far as it is
/// known, kept with its geometry and raising nothing into <see cref="Warnings"/>; Kerf's meshing defaults
/// (<see cref="MeshTolerances.For"/>, <c>Triangulate()</c>) cope with a box that isn't known, saying so; and a mesh export
/// judges such a part by its mesh, not by a box of the whole space. Swarf's request 66 (its second half) and the box seam
/// moved into Kerf (the owner, 5 December 2026).
/// </summary>
public class CheckedBoundsTests
{
    private const string Fallback = "measurement.box-fallback";
    private const string Estimated = "meshing.deflection-estimated";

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

        Assert.True(new Box(1, 1, 1).Shape.Moved(new Location(new Vector3D(5, 0, 0))).CheckedBounds().IsKnown);
        Assert.True(Compound.Make([]).CheckedBounds().Box.IsEmpty);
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
            ShapeBox box = shape.CheckedBounds();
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
            Assert.True(shape.Bounds().IsInfinite);
            Assert.Equal(Fallback, Assert.Single(warnings.Diagnostics).Code.Value);
        }
    }

    [Fact]
    public void The_default_tolerances_are_todays_where_the_box_is_known()
    {
        var part = new Sphere(5);
        using var warnings = Warnings.Capture();
        MeshTolerances tolerances = MeshTolerances.For(part);
        Assert.Equal(part.Bounds().Diagonal * 0.1 / 100, tolerances.Linear);
        Assert.Empty(warnings.Diagnostics);
    }

    // Request 66's example: the bowl was meshed at 3.46e97 (six triangles) without a word
    [Fact]
    public void An_unknown_box_is_meshed_by_its_edges_extent_and_said()
    {
        Shape bowl = DamagedBowl();
        using (var warnings = Warnings.Capture())
        {
            MeshTolerances tolerances = MeshTolerances.For(bowl);
            Assert.InRange(tolerances.Linear, 0.01, 1);
            Diagnostic said = Assert.Single(warnings.Diagnostics);
            Assert.Equal(Estimated, said.Code.Value);
            Assert.Contains("edges", said.Message, StringComparison.Ordinal);
        }

        using (var warnings = Warnings.Capture())
        {
            ShapeMesh mesh = bowl.Triangulate();
            Assert.InRange(mesh.Tolerances.Linear, 0.01, 1);
            Assert.True(mesh.TriangleCount > 50, $"{mesh.TriangleCount} triangles");
            Assert.Contains(warnings.Diagnostics, d => d.Code.Value == Estimated);
        }
    }

    [Fact]
    public void No_default_tolerance_for_a_whole_plane_is_a_failure_saying_why()
    {
        var e = Assert.Throws<ModelingException>(() => MeshTolerances.For(WholePlane()));
        Assert.Equal("meshing.deflection-unknown", e.Error.Code.Value);
        Assert.Throws<ModelingException>(() => WholePlane().Triangulate());
    }

    // Decision 5054: 3MF and glTF judged a part by its box, and refused the bowl as reaching infinity; STL judged it by its
    // mesh and wrote it. Now all three judge an unknown box's part by its mesh
    [Fact]
    public void A_part_whose_box_isnt_known_is_written_when_its_mesh_fits()
    {
        Shape bowl = DamagedBowl();
        using var stl = new MemoryStream();
        using var threeMf = new MemoryStream();
        using var gltf = new MemoryStream();
        Assert.True(Exporters3D.ExportStl(bowl, stl).IsSuccess);
        Result written = Exporters3D.Export3mf(bowl, threeMf);
        Assert.True(written.IsSuccess, string.Join("; ", written.Diagnostics));
        written = Exporters3D.ExportGltf(bowl, gltf);
        Assert.True(written.IsSuccess, string.Join("; ", written.Diagnostics));
    }

    [Fact]
    public void A_part_on_a_whole_plane_isnt_written_and_the_failure_is_its_meshing()
    {
        using var threeMf = new MemoryStream();
        Result written = Exporters3D.Export3mf(WholePlane(), threeMf);
        Assert.True(written.IsFailure);
        Assert.Equal("meshing.failed", written.Diagnostics.First(d => d.IsError).Code.Value);
    }
}
