// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Exchange;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// Decision 2682: a mesh writer judges a part whose box isn't known by its mesh, and writes it where the mesh fits, as STL
/// does; but never in silence. Each format's result says what STL's says, <c>mesh.faces-not-meshed</c> for the faces
/// left without triangles, and the formats that read the box (3MF, glTF, OBJ) say why it isn't known,
/// <c>measurement.box-fallback</c>, naming the part. Two of the OCCT corpus's parts whose box is the whole space and one
/// face of which meshes at no deflection: <c>cube_ellips.brep</c> and <c>bug26933.brep</c> (whose damaged face, at the
/// writers' own tolerance, is refused by every format alike: <c>mesh.faces-refused</c>, decision 1942).
/// </summary>
public class DamagedPartExportTests
{
    public static TheoryData<string, string> Cases => new()
    {
        { "cube_ellips.brep", "stl" }, { "cube_ellips.brep", "3mf" }, { "cube_ellips.brep", "glb" }, { "cube_ellips.brep", "obj" },
        { "bug26933.brep", "stl" }, { "bug26933.brep", "3mf" }, { "bug26933.brep", "glb" }, { "bug26933.brep", "obj" },
    };

    private static Result Write(string writer, ModelNode model, Stream stream, double? tolerance) => writer switch
    {
        "glb" => Gltf.Write(model, stream, tolerance is { } t ? new GltfWriteOptions { LinearDeflection = t } : null),
        "3mf" => ThreeMf.Write(model, stream, tolerance is { } t ? new ThreeMfWriteOptions { LinearDeflection = t } : null),
        "stl" => Stl.Write(model, stream, tolerance is { } t ? new StlWriteOptions { LinearDeflection = t } : null),
        _ => Obj.Write(model, stream, options: tolerance is { } t ? new ObjWriteOptions { LinearDeflection = t } : null),
    };

    private static Shape? Corpus(string file)
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "brep", file);
        if (!File.Exists(path))
        {
            // The corpus (tools/get-occt-testdata.ps1) isn't here
            return null;
        }

        using FileStream data = File.OpenRead(path);
        return Brep.Read(data).Value;
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void A_part_written_with_a_face_missing_says_so(string file, string writer)
    {
        if (Corpus(file) is not { } part)
        {
            return;
        }

        Assert.Equal(Kerf.Geometry.ShapeBoxKind.Unknown, part.CheckedBounds().Kind);

        using var stream = new MemoryStream();
        Result written = Write(writer, ModelNode.Part(part, "damaged"), stream, 0.1);

        Assert.True(written.IsSuccess, string.Join("; ", written.Diagnostics));
        Assert.True(stream.Length > 0);
        Diagnostic missing = Assert.Single(written.Diagnostics, d => d.Code == MeshDiagnostics.FacesNotMeshed);
        Assert.False(missing.IsError);
        if (writer != "stl")
        {
            // The formats that judge a part by its box say why it was judged by its mesh, naming it
            Diagnostic reason = Assert.Single(written.Diagnostics, d => d.Code == MeasurementDiagnostics.BoxFallback);
            Assert.False(reason.IsError);
            Assert.StartsWith("damaged was judged by its mesh", reason.Message, StringComparison.Ordinal);
        }
    }

    [Theory]
    [InlineData("stl")]
    [InlineData("3mf")]
    [InlineData("glb")]
    [InlineData("obj")]
    public void A_damaged_face_refused_at_the_writers_tolerance_is_refused_by_every_format(string writer)
    {
        if (Corpus("bug26933.brep") is not { } part)
        {
            return;
        }

        Result written = Write(writer, ModelNode.Part(part, "damaged"), new MemoryStream(), null);
        Assert.True(written.IsFailure);
        Assert.Equal(MeshDiagnostics.FacesRefused, written.Error!.Code);
    }

    // Review 1: an edge with no finite box is left out of the default's estimate, and said; the estimate fails only where no
    // edge has a finite box. OCC298 is a finite face among four infinite ones: it meshes, its face's two triangles
    [Fact]
    public void A_part_with_some_infinite_edges_is_meshed_by_its_finite_ones()
    {
        if (Corpus("OCC298.brep") is not { } part)
        {
            return;
        }

        Result<MeshOptions> options = Drawing.Renderer.DefaultMeshOptions(part);
        Assert.True(options.IsSuccess);
        Diagnostic estimated = Assert.Single(options.Diagnostics);
        Assert.Equal(MeshDiagnostics.DeflectionEstimated, estimated.Code);
        Assert.True(estimated.TryGetValue("unbounded-edges", out double left) && left == 4);
        Assert.Equal(Math.Sqrt(2) / 1000, options.Value.LinearDeflection!.Value, 6);
        Result<ShapeMesh> mesh = part.Mesh(options.Value);
        Assert.Equal(2, mesh.Value.TriangleCount);
    }

    // The corpus's parts that can't be meshed at all (whole planes, lone infinite edges, faces with no edges) still fail
    // before meshing, saying why
    [Theory]
    [InlineData("OCC22703-pln.brep")]
    [InlineData("OCC454_b1.brep")]
    [InlineData("buc60531b.brep")]
    [InlineData("buc60531c.brep")]
    [InlineData("bug24934_f1.brep")]
    [InlineData("bug26525_a.brep")]
    [InlineData("bug26558_s.brep")]
    [InlineData("bug26697_aFrom.brep")]
    [InlineData("bug26697_aTo.brep")]
    [InlineData("bug29968_h.brep")]
    [InlineData("pro5363axe.brep")]
    [InlineData("topo107-t.brep")]
    public void A_part_with_no_finite_edge_has_no_default_deflection(string file)
    {
        if (Corpus(file) is not { } part)
        {
            return;
        }

        Result<MeshOptions> options = Drawing.Renderer.DefaultMeshOptions(part);
        Assert.True(options.IsFailure);
        Assert.Equal(MeshDiagnostics.DeflectionUnknown, options.Error!.Code);
    }
}
