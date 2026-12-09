// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// The writers that mesh a model (glTF, 3MF, OBJ, STL) carry <c>mesh.volume-short</c> for a part whose closed solid's mesh
/// holds less than the solid by more than 5% of its volume, naming the part, as the mesher does (decision 54001); a block
/// beside it, and the part at a finer deflection, say nothing.
/// </summary>
public class MeshWriterVolumeWarningTests
{
    // The review's ruled loft of ellipses 5 x 0.5 at 0, 90 and 180 degrees of a ring of radius 100 (lane RING): at a
    // deflection of 0.15 its mesh is 7.86% short, every point of it within 0.90 of the deflection
    private static Shape ThinLoft()
    {
        var sections = new List<Shape>();
        foreach (double degrees in new[] { 0.0, 90, 180 })
        {
            double t = degrees * Math.PI / 180;
            var frame = new Frame3D(new Point3D(100 * Math.Cos(t), 100 * Math.Sin(t), 0), new Direction3D(-Math.Sin(t), Math.Cos(t), 0), new Direction3D(0, 0, 1));
            sections.Add(new MakeWire(new MakeEdge(new Ellipse3D(frame, 5, 0.5)).Edge()).Wire());
        }

        return Sweeps.Loft(sections, new LoftOptions { Ruled = true }).Value.Shape;
    }

    public static TheoryData<string> Writers => ["glb", "gltf", "3mf", "obj", "stl"];

    private static Result Write(string writer, ModelNode model, double tolerance, Stream stream) => writer switch
    {
        "glb" => Gltf.Write(model, stream, new GltfWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
        "gltf" => Gltf.Write(model, stream, new GltfWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5), Binary = false }),
        "3mf" => ThreeMf.Write(model, stream, new ThreeMfWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
        "stl" => Stl.Write(model, stream, new StlWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
        _ => Obj.Write(model, stream, options: new ObjWriteOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.5) }),
    };

    private static ModelNode Model() =>
        ModelNode.Assembly([ModelNode.Part(ThinLoft(), "blade"), ModelNode.Part(new MakeBox(new Point3D(0, -300, 0), 10, 10, 10).Shape(), "block")]);

    [Theory]
    [MemberData(nameof(Writers))]
    public void A_writer_carries_the_warning_naming_the_part(string writer)
    {
        Result written = Write(writer, Model(), 0.15, new MemoryStream());
        Assert.True(written.IsSuccess);
        Diagnostic warning = Assert.Single(written.Diagnostics, d => d.Code == MeshDiagnostics.VolumeShort);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.True(warning.TryGetValue("shortfall", out double shortfall));
        Assert.InRange(shortfall, 0.0780, 0.0792);
        // The other writers name the part in the sentence; STL, which has no parts, before it, as it says a face not meshed
        Assert.Contains(writer == "stl" ? "In blade: The mesh of the solid holds" : "The mesh of the solid of blade holds", warning.Message);
        Assert.Contains("% less volume than the solid", warning.Message);
        Assert.Contains("at a deflection of 0.15", warning.Message);
    }

    [Theory]
    [MemberData(nameof(Writers))]
    public void A_writer_at_a_finer_deflection_says_nothing(string writer)
    {
        Result written = Write(writer, Model(), 0.019, new MemoryStream());
        Assert.True(written.IsSuccess);
        Assert.DoesNotContain(written.Diagnostics, d => d.Code == MeshDiagnostics.VolumeShort);
    }

    [Fact]
    public void A_models_scene_passes_the_warning_on()
    {
        Result<Drawing.Scene> scene = ModelNode.Part(ThinLoft(), "blade").ToScene(new MeshOptions { LinearDeflection = 0.15, AngularDeflection = Angle.FromRadians(0.5) });
        Assert.True(scene.IsSuccess);
        Assert.Equal(MeshDiagnostics.VolumeShort, Assert.Single(scene.Diagnostics).Code);
    }
}
