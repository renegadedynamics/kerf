// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// The writers that mesh a model (glTF, 3MF, OBJ, STL) mesh it to a distance (decision 2705), and a model's scene passes
/// on <c>mesh.deflection-exceeded</c> for a part whose faces are meshed further from their surfaces than the
/// deflection, naming the part (decision 2071).
/// </summary>
public class MeshWriterDeflectionWarningTests
{
    // A cylinder of radius 10 and height 40, its top edge filleted at 0.3: at a relative deflection of 0.005 and an angle
    // of 0.5 its fillet is 1.005 times its deflection by its guard's measure
    private static Shape FilletedCylinder()
    {
        Shape cylinder = new ApiMakeCylinder(10, 40).Shape();
        var fillet = new MakeFillet(cylinder);
        foreach (Shape edge in MeshExtraction.Edges(cylinder))
        {
            var curve = new EdgeCurveAdaptor(ShapeCasts.Edge(edge));
            if (curve.GetType() == CurveKind.Circle && curve.Value(curve.FirstParameter()).Z > 39)
            {
                fillet.Add(0.3, ShapeCasts.Edge(edge));
            }
        }

        return fillet.Shape();
    }

    // A cylinder of radius 10 and height 40 whose top edge's curve is a circle of radius 10.05, with that said as its tolerance:
    // the side's mesh follows its edge, 0.05 from the surface, however it is refined (decision 84401)
    private static Shape LooseCylinder()
    {
        Shape cylinder = new Copy(new ApiMakeCylinder(10, 40).Shape()).InternalShape();
        var builder = new BrepBuilder();
        foreach (Edge edge in cylinder.SubShapes<Edge>())
        {
            var curve = new EdgeCurveAdaptor(edge);
            if (curve.GetType() == CurveKind.Circle && curve.Value(curve.FirstParameter()).Z > 39)
            {
                builder.UpdateEdge(edge, new CircleCurve3D(new Circle3D(curve.Circle().Frame, 10.05)), 0.051);
                foreach (Vertex vertex in ((Shape)edge).SubShapes<Vertex>())
                {
                    builder.UpdateVertex(vertex, 0.051);
                }
            }
        }

        return cylinder;
    }

    private static readonly MeshOptions Over = new() { LinearDeflection = 0.005, AngularDeflection = Angle.FromRadians(0.5), IsRelative = true };

    public static TheoryData<string> Writers => ["glb", "gltf", "3mf", "obj", "stl"];

    private static Result Write(string writer, ModelNode model, double tolerance, Stream stream) => writer switch
    {
        "glb" => Gltf.Write(model, stream, new GltfWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
        "gltf" => Gltf.Write(model, stream, new GltfWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5), Binary = false }),
        "3mf" => ThreeMf.Write(model, stream, new ThreeMfWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
        "stl" => Stl.Write(model, stream, new StlWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
        _ => Obj.Write(model, stream, options: new ObjWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
    };

    [Theory]
    [MemberData(nameof(Writers))]
    public void A_writer_meshes_to_a_distance_which_the_fillet_keeps(string writer)
    {
        // At the relative deflection that left the fillet 1.005 times out, the writers warned; their tolerance is a
        // distance now (decision 2705), which the guards keep on every surface met (decision 1954), so nothing is said
        Shape part = FilletedCylinder();
        ModelNode model = ModelNode.Assembly([ModelNode.Part(part, "knob"), ModelNode.Part(new MakeBox(10, 10, 10).Shape(), "block")]);
        Result written = Write(writer, model, 0.005, new MemoryStream());

        Assert.True(written.IsSuccess);
        Assert.Empty(written.Diagnostics);
    }

    [Fact]
    public void A_models_scene_passes_the_warning_on()
    {
        Result<Drawing.Scene> scene = ModelNode.Part(LooseCylinder(), "knob").ToScene(Over with { IsRelative = false });
        Assert.True(scene.IsSuccess);
        Assert.Equal(MeshDiagnostics.DeflectionExceeded, Assert.Single(scene.Diagnostics).Code);
    }
}
