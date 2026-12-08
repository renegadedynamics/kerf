namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Modeling;

/// <summary>
/// The kernel's decisions 2742 and 2743 at the modelling layer: a face that meshes to no triangle of any area (the revolved
/// offset of a cusp) is said by <c>Triangulate()</c> and every export, and a part none of whose faces does fails, where
/// <c>Triangulate()</c> gave an empty mesh and 3MF and glTF wrote an empty file without a word.
/// </summary>
public class EmptyFaceMeshTests
{
    private const string NotMeshed = "meshing.faces-not-meshed";
    private const string Failed = "meshing.failed";

    private static Shape Cusp() => ShapeFactory.FromSurface(
        new RevolutionSurface(new OffsetCurve3D(new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(1, 0, 1), new Point3D(0, 0, 1), new Point3D(1, 0, 0)]), 0.1, new Direction3D(0, 1, 0)),
            new Axis3D(new Point3D(-5, 0, 0), new Direction3D(0, 0, 1))),
        (new Interval(0.3, 1.5), new Interval(0.25, 0.75)), checkResult: false).Value;

    private static Shape CuspAndCube() => Kerf.Topology.Compound.Create([Cusp(), new Box(10, 20, 30).Shape]).AsShape();

    private static IEnumerable<Func<Stream, Result>> Exports(Shape shape) =>
    [
        s => Exporters3D.ExportStl(shape, s), s => Exporters3D.ExportThreeMf(shape, s), s => Exporters3D.ExportGltf(shape, s),
    ];

    [Fact]
    public void Triangulating_a_part_none_of_whose_faces_meshes_fails()
    {
        // Breaking (behaviour): an empty mesh of a part with a face, without a word, before
        var e = Assert.Throws<ModelingException>(() => Cusp().Triangulate());
        Assert.Equal(Failed, e.Error.Code.Value);
    }

    [Fact]
    public void Triangulating_a_part_with_a_face_that_meshes_to_nothing_says_so()
    {
        using var warnings = Warnings.Capture();
        var mesh = CuspAndCube().Triangulate();
        Assert.Equal(12, mesh.Faces.Sum(f => f.Triangles.Length / 3));
        Assert.Single(warnings.Diagnostics, d => d.Code.Value == NotMeshed);
    }

    [Fact]
    public void Every_export_of_a_part_with_a_face_that_meshes_to_nothing_says_so()
    {
        foreach (Func<Stream, Result> export in Exports(CuspAndCube()))
        {
            using var stream = new MemoryStream();
            Result written = export(stream);
            Assert.True(written.IsSuccess, string.Join("; ", written.Diagnostics));
            Assert.Contains(written.Diagnostics, d => d.Code.Value == NotMeshed && !d.IsError);
        }
    }

    [Fact]
    public void Every_export_of_a_part_none_of_whose_faces_meshes_fails()
    {
        foreach (Func<Stream, Result> export in Exports(Cusp()))
        {
            using var stream = new MemoryStream();
            Result written = export(stream);
            Assert.True(written.IsFailure);
            Assert.Equal(Failed, written.Error!.Code.Value);
            Assert.Equal(0, stream.Length);
        }
    }
}
