// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Drawing;
using Kerf.Engine.Meshing;
using Kerf.Engine.Meshing.Model;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 5201: a face left without a triangle of any area counts as not meshed, whether or not a step of the mesher
/// said so. The revolved offset of a cusp meshed to no triangles in silence (the boxes review, SHOULD 1), and a patch whose
/// poles lie on one line to triangles of no area; each is now said by <c>meshing.faces-not-meshed</c>, naming the face, or
/// fails with <c>meshing.failed</c> where no face of the shape has a triangle of any area.
/// </summary>
public class MesherEmptyFaceTests
{
    private static readonly MeshOptions Options = new() { LinearDeflection = 0.01, AngularDeflection = 0.5 };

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

    public static TheoryData<string> Empty => ["cusp", "flat"];

    private static Shape Make(string name) => name == "cusp" ? Cusp() : Flat();

    [Theory]
    [MemberData(nameof(Empty))]
    public void A_shape_whose_only_face_has_no_triangle_of_any_area_fails_naming_it(string name)
    {
        Shape face = Make(name);

        Result<ShapeMesh> meshed = face.Mesh(Options);

        Assert.False(meshed.IsSuccess);
        Assert.Equal(Mesher.MeshFailed, meshed.Error!.Code);
        Assert.True(Assert.Single(meshed.Error.Shapes).IsSame(face.Explore<Face>().Single()));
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
        Diagnostic missing = Assert.Single(meshed.Diagnostics, d => d.Code == Mesher.FacesNotMeshed);
        Assert.False(missing.IsError);
        Assert.True(Assert.Single(missing.Shapes).IsSame(face.Explore<Face>().Single()));
        Assert.StartsWith("Face 0 couldn't be meshed", missing.Message, StringComparison.Ordinal);
        // The triangles are the cube's and the flat patch's, as before: only what is said changes
        Assert.Equal(name == "cusp" ? 12 : 16, meshed.Value.TriangleCount);
    }

    [Fact]
    public void A_face_left_empty_and_moved_is_named_where_it_is()
    {
        var turn = new Placement(Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 0.5)
            .Multiplied(Transform3D.Translation(new Vector3D(3, 4, 5))));
        Shape moved = Cusp().Moved(turn);
        Shape both = Beside(moved, Cube());

        // The compound moved too: the mesher meshes it as drawn and places it last
        foreach (Shape shape in new[] { both, both.Moved(turn) })
        {
            Result<ShapeMesh> meshed = shape.Mesh(Options);
            Diagnostic missing = Assert.Single(meshed.Diagnostics, d => d.Code == Mesher.FacesNotMeshed);
            Shape named = Assert.Single(missing.Shapes);
            Assert.True(named.IsSame(meshed.Value.Faces[0].Face));
            Assert.Equal(meshed.Value.Faces[0].Face.Placement.Transformation.TranslationPart, named.Placement.Transformation.TranslationPart);
        }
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
        Shape edge = Cube().Explore<Edge>().First().AsShape();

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
        var (index, named) = Assert.Single(unmeshed);
        Assert.Equal(0, index);
        Assert.True(named.IsSame(face.Explore<Face>().Single()));
    }

    [Fact]
    public void A_triangle_has_area_unless_its_corners_lie_on_one_line()
    {
        static Engine.Meshing.Triangulation Of(params Point3D[] nodes)
        {
            var triangulation = new Engine.Meshing.Triangulation(3, 1, false);
            for (int i = 0; i < 3; i++)
            {
                triangulation.SetNode(i + 1, nodes[i]);
            }

            triangulation.SetTriangle(1, new Engine.Meshing.Triangle1(1, 2, 3));
            return triangulation;
        }

        Assert.False(IncrementalMesh.HasArea(null));
        Assert.False(IncrementalMesh.HasArea(Of(new(1, 1, 1), new(1, 1, 1), new(1, 1, 1))));
        Assert.False(IncrementalMesh.HasArea(Of(new(0, 0, 0), new(1, 2, 3), new(2, 4, 6))));
        Assert.True(IncrementalMesh.HasArea(Of(new(0, 0, 0), new(1, 0, 0), new(0, 1e-9, 0))));
        Assert.True(IncrementalMesh.HasArea(Of(new(0, 0, 0), new(1e-6, 0, 0), new(0, 1e-6, 0))));
    }

    [Fact]
    public void A_polygonal_drawing_says_a_face_left_empty()
    {
        Shape both = Beside(Cusp(), Cube());

        Result<LineDrawing> drawing = DrawingOperations.ProjectLines([both], Camera.Isometric, new DrawingOptions { Method = HiddenLineMethod.Polygonal });

        Assert.True(drawing.IsSuccess);
        Assert.Contains(drawing.Diagnostics, d => d.Code == DrawingOperations.FacesNotMeshed);
    }
}
