// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Drawing;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// Decisions 2742 and 2743, from the boxes review's SHOULD 1 and NITs 2 and 3. A face that meshes to no triangle of any
/// area (the revolved offset of a cusp) is said by every mesh writer and by <c>ToScene</c>, naming it; a part none of whose
/// faces does fails, as <c>Mesh</c> does, in every format, where 3MF, glTF and OBJ wrote an empty file and STL refused for
/// want of triangles. A part with no faces (a line, an edge, a wire) is said to put nothing in the file. And a writer
/// that stops at a part keeps the warnings it had already collected.
/// </summary>
public class EmptyFaceExportTests
{
    public static TheoryData<string> Writers => ["stl", "3mf", "glb", "obj"];

    private static Result Write(string writer, ModelNode model, Stream stream, double? tolerance = null) => writer switch
    {
        "glb" => Gltf.Write(model, stream, tolerance is { } t ? new GltfWriteOptions { LinearDeflection = t } : null),
        "3mf" => ThreeMf.Write(model, stream, tolerance is { } t ? new ThreeMfWriteOptions { LinearDeflection = t } : null),
        "stl" => Stl.Write(model, stream, tolerance is { } t ? new StlWriteOptions { LinearDeflection = t } : null),
        _ => Obj.Write(model, stream, options: tolerance is { } t ? new ObjWriteOptions { LinearDeflection = t } : null),
    };

    // The revolved offset of a cusp: the mesher's grid on it gives no point, and the face no triangles, without a word
    private static Shape Cusp() => ShapeFactory.FromSurface(
        new RevolutionSurface(new OffsetCurve3D(new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(1, 0, 1), new Point3D(0, 0, 1), new Point3D(1, 0, 0)]), 0.1, new Direction3D(0, 1, 0)),
            new Axis3D(new Point3D(-5, 0, 0), new Direction3D(0, 0, 1))),
        (new Interval(0.3, 1.5), new Interval(0.25, 0.75)), checkResult: false).Value;

    private static Shape Cube() => Primitives.Box(10, 20, 30).Value.Shape;

    private static Shape CuspAndCube() => Compound.Create([Cusp(), Cube()]).AsShape();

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
    [MemberData(nameof(Writers))]
    public void A_part_whose_only_face_meshes_to_nothing_is_refused_naming_it(string writer)
    {
        Shape cusp = Cusp();
        using var stream = new MemoryStream();

        Result written = Write(writer, ModelNode.Part(cusp, "cusp"), stream);

        Assert.True(written.IsFailure);
        Assert.Equal(MeshDiagnostics.Failed, written.Error!.Code);
        Assert.True(Assert.Single(written.Error.Shapes).IsSame(cusp.SubShapes<Face>().Single()));
        Assert.Equal(0, stream.Length);
    }

    [Theory]
    [MemberData(nameof(Writers))]
    public void A_face_that_meshes_to_nothing_beside_a_cube_is_said_and_named(string writer)
    {
        Shape both = CuspAndCube();
        using var stream = new MemoryStream();

        Result written = Write(writer, ModelNode.Part(both, "both"), stream);

        Assert.True(written.IsSuccess, string.Join("; ", written.Diagnostics));
        Assert.True(stream.Length > 0);
        Diagnostic missing = Assert.Single(written.Diagnostics, d => d.Code == MeshDiagnostics.FacesNotMeshed);
        Assert.False(missing.IsError);
        Assert.True(Assert.Single(missing.Shapes).IsSame(both.SubShapes<Face>().First()));
        Assert.Contains(writer == "stl" ? "In both: Face 0" : "Face 0 of both", missing.Message, StringComparison.Ordinal);
    }

    [Theory]
    [MemberData(nameof(Writers))]
    public void A_cube_beside_a_part_that_meshes_to_nothing_doesnt_carry_it_in_silence(string writer)
    {
        // Two parts of an assembly: the cusp's fails the write, as its STL did for want of triangles only when alone
        ModelNode model = ModelNode.Assembly([ModelNode.Part(Cube(), "cube"), ModelNode.Part(Cusp(), "cusp")], "assembly");

        Result written = Write(writer, model, new MemoryStream());

        Assert.True(written.IsFailure);
        Assert.Equal(MeshDiagnostics.Failed, written.Error!.Code);
    }

    [Fact]
    public void A_scene_says_a_face_that_meshes_to_nothing_and_fails_a_part_of_nothing_else()
    {
        Result<Scene> both = ModelNode.Part(CuspAndCube(), "both").ToScene();
        Assert.True(both.IsSuccess);
        Assert.Equal(12, both.Value.Items.Sum(i => i.Mesh.TriangleCount));
        Assert.Single(both.Diagnostics, d => d.Code == MeshDiagnostics.FacesNotMeshed);

        Result<Scene> alone = ModelNode.Part(Cusp(), "cusp").ToScene();
        Assert.True(alone.IsFailure);
        Assert.Equal(MeshDiagnostics.Failed, alone.Error!.Code);
    }

    public static TheoryData<string, string> NoFaces => new()
    {
        { "line", "stl" }, { "line", "3mf" }, { "line", "glb" }, { "line", "obj" },
        { "edge", "stl" }, { "edge", "3mf" }, { "edge", "glb" }, { "edge", "obj" },
        { "bug29368_1.brep", "stl" }, { "bug29368_1.brep", "3mf" }, { "bug29368_1.brep", "glb" }, { "bug29368_1.brep", "obj" },
        { "bug29368_2.brep", "stl" }, { "bug29368_2.brep", "3mf" }, { "bug29368_2.brep", "glb" }, { "bug29368_2.brep", "obj" },
    };

    [Theory]
    [MemberData(nameof(NoFaces))]
    public void A_part_with_no_faces_is_said_to_put_nothing_in_the_file(string part, string writer)
    {
        Shape? shape = part switch
        {
            "line" => ShapeFactory.FromCurve(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0))).Value,
            "edge" => Cube().SubShapes<Edge>().First().AsShape(),
            _ => Corpus(part),
        };
        if (shape is not { } faceless)
        {
            return;
        }

        Result written = Write(writer, ModelNode.Part(faceless, "wire"), new MemoryStream());

        Diagnostic nothing = Assert.Single(written.Diagnostics, d => d.Code.Value == "exchange.part-not-written");
        Assert.False(nothing.IsError);
        Assert.StartsWith("wire has no faces, so nothing of it is written", nothing.Message, StringComparison.Ordinal);
        // The formats could hold lines (glTF, OBJ); it is Kerf's writers that write only triangles
        Assert.Contains("Kerf's mesh writers write only faces' triangles", nothing.Message, StringComparison.Ordinal);
        if (writer == "stl")
        {
            // STL has nothing to write at all, and refuses, as before
            Assert.True(written.IsFailure);
            Assert.Equal("exchange.write-failed", written.Error!.Code.Value);
        }
        else
        {
            Assert.True(written.IsSuccess);
        }
    }

    [Theory]
    [MemberData(nameof(Writers))]
    public void An_edge_beside_a_cube_is_said_to_put_nothing_in_the_file(string writer)
    {
        ModelNode model = ModelNode.Assembly([ModelNode.Part(Cube().SubShapes<Edge>().First().AsShape(), "edge"), ModelNode.Part(Cube(), "cube")], "assembly");

        Result written = Write(writer, model, new MemoryStream());

        Assert.True(written.IsSuccess);
        Assert.StartsWith("edge has no faces", Assert.Single(written.Diagnostics).Message, StringComparison.Ordinal);
    }

    [Theory]
    [MemberData(nameof(Writers))]
    public void An_empty_part_says_nothing_as_it_has_nothing_to_write(string writer)
    {
        ModelNode model = ModelNode.Assembly([ModelNode.Part(Compound.Create([]).AsShape(), "nothing"), ModelNode.Part(Cube(), "cube")], "assembly");

        Result written = Write(writer, model, new MemoryStream());

        Assert.True(written.IsSuccess);
        Assert.Empty(written.Diagnostics);
    }

    // The corpus's faces meshed to triangles of no area. A B-spline sliver of area 3e-10 to 1.3e-6, thinner than its
    // deflection, meshed to one triangle on three nodes in a line, is within its deflection of it: meshed as it is. Three
    // torus faces of shading_170, area 79 to 891, whose 24 or 30 triangles have corners meeting in pairs, are missed by
    // their meshes and named
    [Theory]
    [InlineData("bug25044_face7.brep")]
    [InlineData("bug25044_face17.brep")]
    [InlineData("bug25044_face18.brep")]
    [InlineData("bug25044_face56.brep")]
    [InlineData("bug25044_face57.brep")]
    public void A_corpus_sliver_thinner_than_its_deflection_is_meshed_as_it_is(string file)
    {
        if (Corpus(file) is not { } face)
        {
            return;
        }

        Result<ShapeMesh> meshed = face.Mesh(Drawing.Renderer.DefaultMeshOptions(face).Value);

        Assert.True(meshed.IsSuccess);
        Assert.Empty(meshed.Diagnostics);
        Assert.Equal(1, meshed.Value.TriangleCount);
    }

    [Fact]
    public void A_corpus_part_whose_torus_faces_meshed_to_strips_of_no_area_names_them()
    {
        if (Corpus("shading_170.brep") is not { } part)
        {
            return;
        }

        Result<ShapeMesh> meshed = part.Mesh(Drawing.Renderer.DefaultMeshOptions(part).Value);

        Assert.True(meshed.IsSuccess);
        Diagnostic missing = Assert.Single(meshed.Diagnostics, d => d.Code == MeshDiagnostics.FacesNotMeshed);
        Assert.Equal(3, missing.Shapes.Length);
        Assert.StartsWith("3 faces (faces 0, 1, 3) couldn't be meshed", missing.Message, StringComparison.Ordinal);
    }

    // NIT 3: the glTF, 3MF and OBJ writers' failure where meshing a part stops dropped the warnings already collected. The
    // first part's face that meshes to nothing is said before the second part, none of whose faces meshes, stops the write
    [Theory]
    [MemberData(nameof(Writers))]
    public void A_write_stopped_at_a_part_keeps_the_warnings_collected_before_it(string writer)
    {
        ModelNode model = ModelNode.Assembly([ModelNode.Part(CuspAndCube(), "first"), ModelNode.Part(Cusp(), "second")], "assembly");

        Result written = Write(writer, model, new MemoryStream());

        Assert.True(written.IsFailure);
        Assert.Equal(MeshDiagnostics.Failed, written.Error!.Code);
        Assert.Contains("second", written.Error.Message, StringComparison.Ordinal);
        Diagnostic earlier = Assert.Single(written.Diagnostics, d => d.Code == MeshDiagnostics.FacesNotMeshed);
        Assert.Contains("first", earlier.Message, StringComparison.Ordinal);
    }

    // And where the second part's face is refused (decision 1942), and the first part's warning is its box's reason: the
    // review's own case
    [Theory]
    [MemberData(nameof(Writers))]
    public void A_write_stopped_at_a_refused_face_keeps_the_box_reason_collected_before_it(string writer)
    {
        if (Corpus("cube_ellips.brep") is not { } unknown)
        {
            return;
        }

        using Stream resource = typeof(DamagedFileTests).Assembly.GetManifestResourceStream("DamagedFiles.1430-cone.brep")!;
        Shape damaged = Brep.Read(resource).Value;
        Assert.Equal(ShapeBoxKind.Unknown, unknown.CheckedBounds().Kind);
        ModelNode model = ModelNode.Assembly([ModelNode.Part(unknown, "first"), ModelNode.Part(damaged, "second")], "assembly");

        Result written = Write(writer, model, new MemoryStream(), 0.1);

        Assert.True(written.IsFailure);
        Assert.NotEmpty(written.Diagnostics.Where(d => !d.IsError));
        if (writer != "stl")
        {
            Assert.Single(written.Diagnostics, d => d.Code == MeasurementDiagnostics.BoxFallback && d.Message.StartsWith("first", StringComparison.Ordinal));
        }
    }
}
