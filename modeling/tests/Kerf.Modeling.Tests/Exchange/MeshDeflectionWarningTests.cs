using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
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
    // of 0.5 a point of the fillet, a torus, was 1.032 times its deflection from it, with a warning (the kernel's decisions
    // 2071, 2860, 2868); its triangles are split until it is within (decision 84402)
    private static Part FilletedCylinder()
    {
        var cylinder = new Cylinder(10, 40);
        return (Part)Ops.Fillet(cylinder, cylinder.Edges().Where(GeometryKind.Circle).GroupBy(Axis3D.ZAxis).Last(), 0.3).Value;
    }

    // A cylinder of radius 10 and height 40 whose top edge's curve is a circle of radius 10.05, with that said as its tolerance:
    // the side's mesh follows its edge, 0.05 from the surface, however it is refined (the kernel's decision 84401)
    internal static Part LooseCylinder()
    {
        Shape cylinder = new Copy(new Cylinder(10, 40).Shape).InternalShape();
        var builder = new BrepBuilder();
        foreach (Edge edge in cylinder.SubShapes<Edge>())
        {
            var curve = new EdgeCurveAdaptor(edge);
            if (curve.GetType() == CurveKind.Circle && curve.Value(curve.FirstParameter()).Z > 0)
            {
                builder.UpdateEdge(edge, new CircleCurve3D(new Circle3D(curve.Circle().Frame, 10.05)), 0.051);
                foreach (Vertex vertex in ((Shape)edge).SubShapes<Vertex>())
                {
                    builder.UpdateVertex(vertex, 0.051);
                }
            }
        }

        return new Part(cylinder);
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
    public void Tessellates_result_carries_the_warning()
    {
        var mesh = LooseCylinder().Tessellate(0.0005, Angle.FromRadians(0.5));
        var raised = Assert.Single(mesh.Diagnostics);
        Assert.Equal(Code, raised.Code.Value);
        Assert.Contains("a point of it is 0.05 from it", raised.Message);
        Assert.Contains("Its edges are up to 0.05 from its surface", raised.Message);
    }

    [Fact]
    public void Triangulates_mesh_carries_the_warning()
    {
        var mesh = LooseCylinder().Triangulate(0.01, Angle.FromRadians(0.5));
        Assert.Equal(Code, Assert.Single(mesh.Warnings).Code.Value);
    }

    [Fact]
    public void A_mesh_within_its_deflection_carries_nothing()
    {
        var part = FilletedCylinder();
        Assert.Empty(part.Tessellate(0.005, Angle.FromRadians(0.5)).Diagnostics);
        Assert.Empty(part.Tessellate(0.01, Angle.FromRadians(0.5)).Diagnostics);
        Assert.Empty(part.Triangulate(0.01, Angle.FromRadians(0.5), isRelative: true).Warnings);
        Assert.Empty(part.Triangulate(0.05, Angle.FromRadians(0.5)).Warnings);
    }
}
