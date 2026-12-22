// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Drawing;
using Kerf.Engine.Meshing;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 2742: a face left without triangles, or with triangles of no area though it is wider than its deflection,
/// counts as not meshed, whether or not a step of the mesher said so. The revolved offset of a cusp meshed to no triangles
/// in silence (the boxes review, SHOULD 1); it is now said by <c>mesh.faces-not-meshed</c>, naming the face, or fails
/// with <c>mesh.failed</c> where no face of the shape is meshed. A face of no area (a patch whose poles lie on one
/// line) meshed to triangles of no area is meshed as it is.
/// </summary>
public class MesherEmptyFaceTests
{
    private static readonly MeshOptions Options = new() { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.5) };

    // The revolved offset of a cusp: the mesher's grid on it gives no point, and the face no triangles, without a word
    internal static Shape Cusp() => ShapeFactory.FromSurface(
        new RevolutionSurface(new OffsetCurve3D(new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(1, 0, 1), new Point3D(0, 0, 1), new Point3D(1, 0, 0)]), 0.1, new Direction3D(0, 1, 0)),
            new Axis3D(new Point3D(-5, 0, 0), new Direction3D(0, 0, 1))),
        (new Interval(0.3, 1.5), new Interval(0.25, 0.75)), checkResult: false).Value;

    // A Bezier patch whose poles all lie on one line: meshed to four triangles, all of no area
    internal static Shape Flat() => ShapeFactory.FromSurface(
        new BezierSurface(new Grid<Point3D>(new Point3D[] { new(0, 0, 0), new(1, 0, 0), new(2, 0, 0), new(3, 0, 0) }, 2, 2)),
        (new Interval(0, 1), new Interval(0, 1)), checkResult: false).Value;

    internal static Shape Cube() => Primitives.Box(10, 20, 30).Value.Shape;

    private static Shape Beside(Shape face, Shape cube) => Compound.Create([face, cube]).AsShape();

    public static TheoryData<string> Empty => ["cusp"];

    private static Shape Make(string name) => Cusp();

    [Theory]
    [MemberData(nameof(Empty))]
    public void A_shape_whose_only_face_has_no_triangle_of_any_area_fails_naming_it(string name)
    {
        Shape face = Make(name);

        Result<ShapeMesh> meshed = face.Mesh(Options);

        Assert.False(meshed.IsSuccess);
        Assert.Equal(MeshDiagnostics.Failed, meshed.Error!.Code);
        Assert.True(Assert.Single(meshed.Error.Shapes).IsSame(face.SubShapes<Face>().Single()));
        Assert.True(meshed.TryGetInvalid(out ShapeMesh? mesh));
        Assert.Single(mesh.Faces);
    }

    [Theory]
    [MemberData(nameof(Empty))]
    public void A_face_with_no_triangle_of_any_area_beside_a_cube_is_said_and_named(string name)
    {
        Shape face = Make(name);
        Shape both = Beside(face, Cube());

        Result<ShapeMesh> meshed = both.Mesh(Options);

        Assert.True(meshed.IsSuccess);
        Diagnostic missing = Assert.Single(meshed.Diagnostics, d => d.Code == MeshDiagnostics.FacesNotMeshed);
        Assert.False(missing.IsError);
        Assert.True(Assert.Single(missing.Shapes).IsSame(face.SubShapes<Face>().Single()));
        Assert.StartsWith("Face 0 couldn't be meshed", missing.Message, StringComparison.Ordinal);
        // The triangles are the cube's, as before: only what is said changes
        Assert.Equal(12, meshed.Value.TriangleCount);
    }

    [Fact]
    public void A_face_left_empty_and_moved_is_named_where_it_is()
    {
        var turn = new Placement(Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), Angle.FromRadians(0.5))
            .Multiplied(Transform3D.Translation(new Vector3D(3, 4, 5))));
        Shape moved = Cusp().Moved(turn);
        Shape both = Beside(moved, Cube());

        // The compound moved too: the mesher meshes it as drawn and places it last
        foreach (Shape shape in new[] { both, both.Moved(turn) })
        {
            Result<ShapeMesh> meshed = shape.Mesh(Options);
            Diagnostic missing = Assert.Single(meshed.Diagnostics, d => d.Code == MeshDiagnostics.FacesNotMeshed);
            Shape named = Assert.Single(missing.Shapes);
            Assert.True(named.IsSame(meshed.Value.Faces[0].Face));
            Assert.Equal(meshed.Value.Faces[0].Face.Placement.Transform.TranslationPart, named.Placement.Transform.TranslationPart);
        }
    }

    [Fact]
    public void A_face_of_no_area_meshed_to_triangles_of_no_area_is_meshed_as_it_is()
    {
        // Its four triangles lie on its line: right, as the face is that line
        foreach (Shape shape in new[] { Flat(), Beside(Flat(), Cube()) })
        {
            Result<ShapeMesh> meshed = shape.Mesh(Options);
            Assert.True(meshed.IsSuccess);
            Assert.Empty(meshed.Diagnostics);
        }
    }

    [Fact]
    public void Triangles_of_no_area_miss_a_face_only_where_it_is_wider_than_its_deflection()
    {
        // A box's face, 20 by 30, and the flat patch, each with three nodes on one line
        Face wide = Cube().SubShapes<Face>().First();
        Engine.Meshing.Triangulation line = Of(new(0, 0, 0), new(0, 10, 0), new(0, 20, 0));
        Assert.True(IncrementalMesh.WiderThanItsDeflection(wide, line, 0.01));
        Assert.False(IncrementalMesh.WiderThanItsDeflection(Flat().SubShapes<Face>().Single(), Of(new(0, 0, 0), new(1, 0, 0), new(3, 0, 0)), 0.01));
        // A face no wider than the deflection along the mesh's extent is within it
        Assert.False(IncrementalMesh.WiderThanItsDeflection(wide, line, 31));
    }

    private static Engine.Meshing.Triangulation Of(params Point3D[] nodes)
    {
        var triangulation = new Engine.Meshing.Triangulation(3, 1, false);
        for (int i = 0; i < 3; i++)
        {
            triangulation.SetNode(i + 1, nodes[i]);
        }

        triangulation.SetTriangle(1, new Engine.Meshing.Triangle1(1, 2, 3));
        return triangulation;
    }

    [Fact]
    public void A_shape_whose_faces_all_mesh_says_nothing()
    {
        Result<ShapeMesh> meshed = Cube().Mesh(Options);

        Assert.True(meshed.IsSuccess);
        Assert.Empty(meshed.Diagnostics);
    }

    [Fact]
    public void A_wire_has_no_faces_to_leave_empty_and_meshes_as_before()
    {
        Shape edge = Cube().SubShapes<Edge>().First().AsShape();

        Result<ShapeMesh> meshed = edge.Mesh(Options);

        Assert.True(meshed.IsSuccess);
        Assert.Empty(meshed.Diagnostics);
        Assert.Equal(0, meshed.Value.TriangleCount);
        Assert.Single(meshed.Value.Edges);
    }

    [Theory]
    [MemberData(nameof(Empty))]
    public void The_status_the_readers_take_says_failure_while_OCCTs_own_is_kept(string name)
    {
        Shape face = Make(name);
        var parameters = Options.ToEngine();

        // OCCT's status, which the port's comparisons with native OCCT read, says nothing of the face
        var occt = new IncrementalMesh(face, parameters);
        Assert.Equal(0, occt.GetStatusFlags() & (int)StatusModel.Failure);

        // Kerf's readers' status says it failed, and names it
        IncrementalMesh.Meshed(face, parameters, out _, out _, out int status, out var unmeshed);
        Assert.NotEqual(0, status & (int)StatusModel.Failure);
        var (index, named, empty) = Assert.Single(unmeshed);
        Assert.Equal(0, index);
        Assert.True(empty);
        Assert.True(named.IsSame(face.SubShapes<Face>().Single()));
    }

    [Fact]
    public void A_triangle_has_area_unless_its_corners_lie_on_one_line()
    {
        Assert.False(IncrementalMesh.HasArea(null));
        Assert.False(IncrementalMesh.HasArea(Of(new(1, 1, 1), new(1, 1, 1), new(1, 1, 1))));
        Assert.False(IncrementalMesh.HasArea(Of(new(0, 0, 0), new(1, 2, 3), new(2, 4, 6))));
        Assert.True(IncrementalMesh.HasArea(Of(new(0, 0, 0), new(1, 0, 0), new(0, 1e-9, 0))));
        Assert.True(IncrementalMesh.HasArea(Of(new(0, 0, 0), new(1e-6, 0, 0), new(0, 1e-6, 0))));
    }

    // Review 1, MUST 1: in relative mode the rule read the face's own deflection, which the mesher raises to twice its
    // edges' tolerances (587 and 1,021 on shading_170, a part about 80 across), so its threshold was about 2,000 and its
    // three tori, meshed to strips of no area, passed in silence at every relative deflection. It now reads the deflection
    // asked: the relative share of the face's size (0.5, 0.7 and 2.4 for faces 0, 1 and 3 at 0.1)
    [Theory]
    [InlineData(0.001)]
    [InlineData(0.01)]
    [InlineData(0.1)]
    [InlineData(1.0)]
    public void A_corpus_part_whose_tori_mesh_to_no_area_names_them_at_a_relative_deflection(double relative)
    {
        if (Dataset("shading_170.brep") is not { } part)
        {
            return;
        }

        Result<ShapeMesh> meshed = part.Mesh(Renderer.DefaultMeshOptions(part).Value with { LinearDeflection = relative, IsRelative = true });

        Assert.True(meshed.IsSuccess);
        Diagnostic missing = Assert.Single(meshed.Diagnostics, d => d.Code == MeshDiagnostics.FacesNotMeshed);
        Assert.Equal("3 faces (faces 0, 1, 3) couldn't be meshed: they have no triangle of any area.", missing.Message);
        Shape[] faces = [.. part.SubShapes<Face>()];
        Assert.Equal(new[] { 0, 1, 3 }, missing.Shapes.Select(s => Array.FindIndex(faces, f => f.IsSame(s))));
    }

    [Fact]
    public void At_a_relative_deflection_a_face_left_empty_is_said_and_a_face_of_no_area_isnt()
    {
        var relative = new MeshOptions { LinearDeflection = 0.1, AngularDeflection = Angle.FromRadians(0.5), IsRelative = true };

        Result<ShapeMesh> both = Beside(Cusp(), Cube()).Mesh(relative);
        Diagnostic missing = Assert.Single(both.Diagnostics, d => d.Code == MeshDiagnostics.FacesNotMeshed);
        Assert.StartsWith("Face 0 couldn't be meshed: it has no triangle of any area", missing.Message, StringComparison.Ordinal);
        Assert.False(Cusp().Mesh(relative).IsSuccess);

        // The patch whose poles lie on one line: its triangles of no area are right, at a relative deflection too
        foreach (Shape shape in new[] { Flat(), Beside(Flat(), Cube()) })
        {
            Result<ShapeMesh> meshed = shape.Mesh(relative);
            Assert.True(meshed.IsSuccess);
            Assert.Empty(meshed.Diagnostics);
        }
    }

    // Review 1, SHOULD 2: the face's length is the smaller of its mesh's extent and its box's diagonal, so a mesh wrong in
    // a second way (a node far off) can't widen its own allowance
    [Fact]
    public void A_stray_node_doesnt_lengthen_a_face_meshed_to_no_area()
    {
        // A 10 by 10 square, 5 from a strip of no area along its middle, at a deflection of 0.1
        Face square = Planar(new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0));
        Assert.True(IncrementalMesh.WiderThanItsDeflection(square, Of(new(0, 5, 0), new(5, 5, 0), new(10, 5, 0)), 0.1));
        // The same strip with one node 2,000 away: its extent would allow a face 2,000 long and 0.1 wide
        Assert.True(IncrementalMesh.WiderThanItsDeflection(square, Of(new(0, 5, 0), new(10, 5, 0), new(2000, 5, 0)), 0.1));
    }

    [Fact]
    public void The_rule_compares_a_faces_mean_width_not_its_greatest()
    {
        // The rule's known limit (decision 2742): an L of an arm 1000 by 0.05 and a square 2 by 2 at its end, meshed to a
        // strip along the arm, is 53.9 in area, under 0.1 times its length of 1,000, so it passes, though the square's far
        // corner is about 2 from the strip. A greatest width needs the face sampled; no mesher makes such a mesh known
        Face l = Planar(new(0, 0, 0), new(1000, 0, 0), new(1000, 2, 0), new(998, 2, 0), new(998, 0.05, 0), new(0, 0.05, 0));
        Assert.False(IncrementalMesh.WiderThanItsDeflection(l, Of(new(0, 0.025, 0), new(500, 0.025, 0), new(1000, 0.025, 0)), 0.1));
    }

    // Review 1, NIT 4: a face a step of the mesher failed may keep triangles with area, so the message says why only where
    // no face named has a triangle of any area
    [Fact]
    public void A_face_a_step_failed_that_keeps_triangles_is_named_without_a_reason()
    {
        Shape[] faces = [.. Cube().SubShapes<Face>().Select(f => f.AsShape())];

        Assert.Equal("Face 2 couldn't be meshed.", Mesher.NotMeshedWarning([new UnmeshedFace(2, faces[2], false)], null).Message);
        Assert.Equal("Face 2 of cube couldn't be meshed, so the file lacks it.",
                     Mesher.NotMeshedWarning([new UnmeshedFace(2, faces[2], false)], "cube").Message);
        Assert.Equal("2 faces (faces 0, 2) couldn't be meshed.",
                     Mesher.NotMeshedWarning([new UnmeshedFace(0, faces[0], true), new UnmeshedFace(2, faces[2], false)], null).Message);
        Assert.Equal("2 faces (faces 0, 2) couldn't be meshed: they have no triangle of any area.",
                     Mesher.NotMeshedWarning([new UnmeshedFace(0, faces[0], true), new UnmeshedFace(2, faces[2], true)], null).Message);
    }

    private static Face Planar(params Point3D[] corners)
    {
        var polygon = new MakePolygon();
        foreach (Point3D corner in corners)
        {
            polygon.Add(corner);
        }

        polygon.Close();
        return new MakeFace(polygon.Wire()).Face();
    }

    private static Shape? Dataset(string file)
    {
        string path = Path.Combine(typeof(MesherEmptyFaceTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                       .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", file);
        if (!File.Exists(path))
        {
            // The corpus (tools/get-occt-testdata.ps1) isn't here
            return null;
        }

        return BrepTools.Read(out Shape shape, path) ? shape : null;
    }

    [Fact]
    public void A_polygonal_drawing_says_a_face_left_empty()
    {
        Shape both = Beside(Cusp(), Cube());

        Result<LineDrawing> drawing = DrawingOperations.ProjectLines([both], Camera.Isometric, new DrawingOptions { Method = HiddenLineMethod.Polygonal });

        Assert.True(drawing.IsSuccess);
        Assert.Contains(drawing.Diagnostics, d => d.Code == DrawingDiagnostics.FacesNotMeshed);
    }
}
