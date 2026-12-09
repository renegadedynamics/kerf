using Kerf.Exchange;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;

/// <summary>
/// Where the layer meshes, it passes on the kernel's <c>mesh.deflection-exceeded</c> as it does other warnings: the
/// exporters in their results, <c>Tessellate</c> and <c>Triangulate</c> (and so a <c>MeshNode</c>) to <see cref="Warnings"/> (the kernel's decision 2071).
/// </summary>
public class MeshDeflectionWarningTests
{
    // A cylinder of radius 10 and height 40, its top edge filleted at 0.3: at a relative deflection of 0.005 and an angle
    // of 0.5 the fillet, a torus, is 1.005 times its deflection by its guard's measure, and a point of it 1.032 times by the
    // bound on every face's mesh once made (decisions 2860, 2868)
    private static Part FilletedCylinder()
    {
        var cylinder = new Cylinder(10, 40);
        return (Part)Ops.Fillet(cylinder, cylinder.Edges().Where(GeometryKind.Circle).GroupBy(Axis3D.ZAxis).Last(), 0.3).Value;
    }

    private const string Code = "mesh.deflection-exceeded";

    public static TheoryData<string> Exporters => ["stl", "glb", "gltf", "3mf"];

    private static Result Export(string format, IShape shape, double tolerance, Stream stream) => format switch
    {
        "stl" => Exporters3D.ExportStl(shape, stream, new StlWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
        "glb" => Exporters3D.ExportGltf(shape, stream, new GltfWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
        "gltf" => Exporters3D.ExportGltf(shape, stream, new GltfWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5), Binary = false }),
        _ => Exporters3D.ExportThreeMf(shape, stream, new ThreeMfWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
    };

    [Theory]
    [MemberData(nameof(Exporters))]
    public void AnExporterMeshesToADistanceWhichTheFilletKeeps(string format)
    {
        // The exporters' tolerance is a distance (the kernel's decision 2705), which the guards keep on every surface met
        // (decision 1954): at 0.005 mm the fillet that a relative 0.005 left 1.005 times out is within it, and nothing is said
        var written = Export(format, FilletedCylinder(), 0.005, new MemoryStream());
        Assert.True(written.IsSuccess);
        Assert.Empty(written.Diagnostics);
    }

    [Fact]
    public void TessellateRaisesTheWarning()
    {
        var part = FilletedCylinder();
        using var warnings = Warnings.Capture();
        part.Tessellate(0.005, Angle.FromRadians(0.5));
        var raised = Assert.Single(warnings.Raised);
        Assert.Equal(Code, raised.Code?.Value);
        Assert.Contains("a point of it is 0.05586 from it, 1.032 times", raised.Message);
    }

    [Fact]
    public void TriangulateRaisesTheWarning()
    {
        var part = FilletedCylinder();
        using var warnings = Warnings.Capture();
        part.Triangulate(0.005, Angle.FromRadians(0.5), isRelative: true);
        Assert.Equal(Code, Assert.Single(warnings.Raised).Code?.Value);
    }

    [Fact]
    public void AMeshWithinItsDeflectionRaisesNothing()
    {
        var part = FilletedCylinder();
        using var warnings = Warnings.Capture();
        part.Tessellate(0.01, Angle.FromRadians(0.5));
        part.Triangulate(0.01, Angle.FromRadians(0.5), isRelative: true);
        part.Triangulate(0.05, Angle.FromRadians(0.5));
        Assert.Empty(warnings.Messages);
    }
}
