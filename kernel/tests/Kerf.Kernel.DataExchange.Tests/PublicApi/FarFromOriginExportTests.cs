// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using System.IO.Compression;
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Construction;
using Kerf.Engine.Exchange.Framework.Selection;
using Kerf.Engine.Exchange.Step;
using Kerf.Engine.Topology;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// Lane FAR: STL and 3MF say when a part is too far from the origin for single precision (decision 83017), glTF writes such a
/// part about a point near it (83018), and STEP writes a placed face's triangles where the face is (83012).
/// </summary>
public class FarFromOriginExportTests
{
    private static readonly Vector3D Way = new(0.62, -0.48, 0.62);

    private static Shape Rod => Solid.Cylinder(9, 24).Value.Shape.AsShape();

    private static Shape Baked(double far) => Rod.Transformed(Transform3D.Translation(Way * far), copyGeometry: true).Value.Shape;

    private static Result Write(string format, ModelNode model, Stream stream) => format switch
    {
        "stl" => Stl.Write(model, stream, new StlWriteOptions { LinearDeflection = 0.01 }),
        "ascii" => Stl.Write(model, stream, new StlWriteOptions { LinearDeflection = 0.01, Ascii = true }),
        "3mf" => ThreeMf.Write(model, stream, new ThreeMfWriteOptions { LinearDeflection = 0.01 }),
        _ => Gltf.Write(model, stream, new GltfWriteOptions { LinearDeflection = 0.01 }),
    };

    [Theory]
    [InlineData("stl")]
    [InlineData("ascii")]
    [InlineData("3mf")]
    public void A_far_parts_lost_precision_is_said(string format)
    {
        Result written = Write(format, ModelNode.Part(Baked(1e6), "rod"), new MemoryStream());
        Assert.True(written.IsSuccess);
        Diagnostic lost = Assert.Single(written.Diagnostics, static d => d.Code == ExchangeDiagnostics.PrecisionLost);
        Assert.Equal(Severity.Warning, lost.Severity);
        Assert.Contains("In rod: the mesh", lost.Message);
        Assert.Contains("near the origin, or as STEP", lost.Message);
        Assert.True(lost.TryGetValue("moved", out double moved));
        Assert.InRange(moved, 0.01, 0.06); // a kilometre is known to 0.06 in single precision, so rounded by half of it at most on each axis
        Assert.True(lost.TryGetValue("limit", out double limit));
        Assert.Equal(0.01, limit);
    }

    [Theory]
    [InlineData("stl", 0)]
    [InlineData("stl", 1000)]
    [InlineData("ascii", 1000)]
    [InlineData("3mf", 1000)]
    [InlineData("glb", 1e8)]
    public void Nothing_is_said_where_nothing_is_lost(string format, double far)
    {
        Result written = Write(format, ModelNode.Part(Baked(far), "rod"), new MemoryStream());
        Assert.True(written.IsSuccess, written.Error?.Message);
        Assert.DoesNotContain(written.Diagnostics, static d => d.Code == ExchangeDiagnostics.PrecisionLost);
    }

    [Fact]
    public void A_far_part_kept_by_its_placement_is_written_whole_in_3mf_and_said_in_stl()
    {
        // 3MF has an item's transform for the placement; STL has nowhere for it
        ModelNode model = ModelNode.Part(Rod.Moved(Placement.Translation(Way * 1e6)), "rod");
        Assert.Empty(Write("3mf", model, new MemoryStream()).Diagnostics);
        Assert.Single(Write("stl", model, new MemoryStream()).Diagnostics, static d => d.Code == ExchangeDiagnostics.PrecisionLost);
    }

    [Fact]
    public void A_mesh_given_far_off_is_told_by_its_size()
    {
        TriangleMesh mesh = Baked(1e6).Mesh(new MeshOptions { LinearDeflection = 0.01 }).Value.ToTriangleMesh()!;
        Assert.Single(Stl.Write(mesh, new MemoryStream()).Diagnostics, static d => d.Code == ExchangeDiagnostics.PrecisionLost);
        Assert.Empty(Stl.Write(Rod.Mesh().Value.ToTriangleMesh()!, new MemoryStream()).Diagnostics);
        // What a file in single precision held already loses nothing in being written again
        var file = new MemoryStream();
        Stl.Write(mesh, file);
        file.Position = 0;
        Assert.Empty(Stl.Write(Stl.Read(file).Value, new MemoryStream()).Diagnostics);
    }

    private static Shape TwoRods(double apart) =>
        Compound.Create([Rod.Moved(Placement.Translation(-apart / 2, 0, 0)), Rod.Moved(Placement.Translation(apart / 2, 0, 0))]).AsShape();

    [Theory]
    [InlineData("stl", 1e6)]
    [InlineData("ascii", 1e6)]
    [InlineData("3mf", 1e6)]
    [InlineData("stl", 1e7)]
    [InlineData("3mf", 1e7)]
    public void Two_parts_far_apart_in_one_shape_are_told_by_how_far_their_points_move(string format, double apart)
    {
        // The compound is as near the origin as its size: that was taken for nothing to say
        Result written = Write(format, ModelNode.Part(TwoRods(apart), "rods"), new MemoryStream());
        Assert.True(written.IsSuccess);
        Diagnostic lost = Assert.Single(written.Diagnostics, static d => d.Code == ExchangeDiagnostics.PrecisionLost);
        Assert.Contains("files of their own", lost.Message);
        Assert.True(lost.TryGetValue("moved", out double moved) && moved > 0.01);
        Assert.DoesNotContain(Write(format, ModelNode.Part(TwoRods(1000), "rods"), new MemoryStream()).Diagnostics, static d => d.Code == ExchangeDiagnostics.PrecisionLost);
    }

    [Fact]
    public void Two_parts_far_apart_in_a_mesh_given_are_told_by_the_parts_size()
    {
        TriangleMesh mesh = TwoRods(1e6).Mesh(new MeshOptions { LinearDeflection = 0.01 }).Value.ToTriangleMesh()!;
        Assert.Single(Stl.Write(mesh, new MemoryStream()).Diagnostics, static d => d.Code == ExchangeDiagnostics.PrecisionLost);
    }

    [Theory]
    [InlineData(1e6)]
    [InlineData(1e7)]
    public void Two_parts_far_apart_in_one_shape_have_nodes_of_their_own_in_gltf(double apart)
    {
        var file = new MemoryStream();
        ModelNode model = ModelNode.Part(TwoRods(apart).Moved(Placement.Translation(3, 4, 5)), "rods");
        Result written = Write("glb", model, file);
        Assert.True(written.IsSuccess);
        Assert.DoesNotContain(written.Diagnostics, static d => d.Code == ExchangeDiagnostics.PrecisionLost);
        file.Position = 0;
        List<TriangleMesh> back = Meshes(Gltf.Read(file).Value, new Placement());
        Assert.Equal(2, back.Count);
        TriangleMesh near = Rod.Mesh(new MeshOptions { LinearDeflection = 0.01 }).Value.ToTriangleMesh()!;
        foreach (double side in new[] { -1.0, 1.0 })
        {
            TriangleMesh rod = Assert.Single(back, m => Math.Sign(m.PointPositions.Span[0]) == (int)side);
            Assert.Equal(near.Triangles.Length, rod.Triangles.Length);
            ReadOnlySpan<double> p = rod.PointPositions.Span;
            double worst = 0;
            for (int i = 0; i < p.Length; i += 3)
            {
                double r = Math.Sqrt(Math.Pow(p[i] - 3 - side * apart / 2, 2) + Math.Pow(p[i + 1] - 4, 2));
                worst = Math.Max(worst, r - 9); // no point is outside the rod
            }

            Assert.InRange(worst, -1e-3, 1e-5);
        }
    }

    [Fact]
    public void A_long_parts_lost_precision_is_said_in_gltf()
    {
        // One solid a kilometre long: no node can carry it
        Result written = Gltf.Write(ModelNode.Part(Solid.Box(1e6 + 0.123456, 5, 5).Value.Shape.AsShape(), "rail"), new MemoryStream(), new GltfWriteOptions { LinearDeflection = 0.001 });
        Assert.True(written.IsSuccess);
        Assert.Single(written.Diagnostics, static d => d.Code == ExchangeDiagnostics.PrecisionLost);
    }

    [Fact]
    public void A_sliver_left_flat_by_a_move_far_below_the_tolerance_is_nothing_to_say()
    {
        // The points move by about 1e-5, the mesh being true to 0.1; the second triangle is a sliver 1e-7 high
        double[] points = [210, -130, 90, 221, -130, 90, 215.5, -130 + 1e-7, 90, 215, -119, 112];
        int[] corners = [0, 1, 3, 0, 1, 2];
        Assert.Null(SinglePrecision.Lost(points, corners, 0.1, "STL", null));
        Assert.Null(SinglePrecision.Lost(points, corners, null, "STL", null));
        Diagnostic? asked = SinglePrecision.Lost(points, corners, 1e-9, "STL", null);
        Assert.NotNull(asked);
        Assert.Contains("1 triangle flat", asked.Message);
    }

    private static List<TriangleMesh> Meshes(ModelNode node, Placement placement)
    {
        if (node.Mesh is { } mesh)
        {
            return [mesh.Placed(placement.Transform)];
        }

        Placement inner = placement * node.Placement;
        return [.. node.Children.SelectMany(c => Meshes(c, inner))];
    }

    [Theory]
    [InlineData(1e5)]
    [InlineData(1e6)]
    [InlineData(1e8)]
    public void A_far_part_comes_back_whole_from_gltf(double far)
    {
        var file = new MemoryStream();
        Assert.True(Write("glb", ModelNode.Part(Baked(far), "rod"), file).IsSuccess);
        file.Position = 0;
        TriangleMesh back = Assert.Single(Meshes(Gltf.Read(file).Value, new Placement()));
        TriangleMesh near = Rod.Mesh(new MeshOptions { LinearDeflection = 0.01 }).Value.ToTriangleMesh()!;
        // About the part's own middle, where double precision holds the figure
        ReadOnlySpan<double> p = back.PointPositions.Span;
        ReadOnlySpan<int> t = back.Triangles.Span;
        Vector3D Of(ReadOnlySpan<double> q, int i) => new(q[3 * i] - Way.X * far, q[3 * i + 1] - Way.Y * far, q[3 * i + 2] - Way.Z * far);
        double volume = 0;
        for (int i = 0; i < t.Length; i += 3)
        {
            volume += Of(p, t[i]).Dot(Of(p, t[i + 1]).Cross(Of(p, t[i + 2]))) / 6;
        }

        Assert.Equal(near.Triangles.Length, back.Triangles.Length);
        Assert.Equal(1, volume / near.Measure(Kerf.Measurement.Dimension.Volume).Value.Mass, 1e-5);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(5000)]
    public void An_ordinary_parts_gltf_has_no_new_matrix(double far)
    {
        var json = new MemoryStream();
        Gltf.Write(ModelNode.Part(Baked(far), "rod"), json, new GltfWriteOptions { Binary = false });
        Assert.DoesNotContain("matrix", Encoding.UTF8.GetString(json.ToArray()));
    }

    [Fact]
    public void A_placed_faces_triangles_are_written_to_step_where_the_face_is()
    {
        // The writer's tessellated geometry beside the B-rep (off by default): the triangles were written in each face's own
        // frame, so a placed face's were away from it
        Shape placed = new Kerf.Engine.Meshing.IncrementalMesh(Solid.Box(4, 5, 6).Value.Shape.AsShape(), 0.1).Shape().Moved(Placement.Translation(100, 200, 300));
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        Shell shell = new();
        builder.MakeShell(ref shell);
        foreach (Face face in placed.AllFaces())
        {
            builder.Add(shell, face);
        }

        var writer = new Writer();
        var parameters = new Parameters { WriteSchema = Parameters.WriteMode_StepSchema.WriteMode_StepSchema_AP242DIS, WriteTessellated = Parameters.RWMode_Tessellated.RWMode_Tessellated_On };
        Assert.Equal(ReturnStatus.RetDone, writer.Transfer(shell, ModelType.AsIs, parameters));
        var stream = new MemoryStream();
        writer.WriteStream(stream);
        string text = Regex.Replace(Encoding.Latin1.GetString(stream.ToArray()), "\\s", "");
        MatchCollection lists = Regex.Matches(text, "COORDINATES_LIST\\('[^']*',\\d+,\\((\\([^;]*\\))\\)\\);");
        Assert.NotEmpty(lists);
        foreach (Match list in lists)
        {
            foreach (Match point in Regex.Matches(list.Groups[1].Value, "\\(([^()]*)\\)"))
            {
                double[] c = [.. point.Groups[1].Value.Split(',').Select(static v => double.Parse(v, CultureInfo.InvariantCulture))];
                Assert.InRange(c[0], 100 - 1e-9, 104 + 1e-9);
                Assert.InRange(c[1], 200 - 1e-9, 205 + 1e-9);
                Assert.InRange(c[2], 300 - 1e-9, 306 + 1e-9);
            }
        }
    }

    [Theory]
    [InlineData(1e6)]
    [InlineData(1e7)]
    [InlineData(1e8)]
    public void A_far_part_comes_back_from_step_as_it_was(double far)
    {
        // Baked: 13 digits put a cylinder's circles and its axis up to 5e-6 apart at 100 km, past their tolerance
        foreach (Shape near in new[] { Rod, Solid.Torus(11, 4).Value.Shape.AsShape(), Solid.Cone(11, 5, 22).Value.Shape.AsShape() })
        {
            Shape there = near.Transformed((Placement.Translation(Way * far) * Placement.Rotation(Angle.FromDegrees(31), Angle.FromDegrees(17), Angle.FromDegrees(53))).Transform, copyGeometry: true).Value.Shape;
            var file = new MemoryStream();
            Assert.True(Step.Write(ModelNode.Part(there, "part"), file).IsSuccess);
            file.Position = 0;
            Result<ModelNode> read = Step.Read(file);
            Assert.True(read.IsSuccess, read.Error?.Message);
            Assert.DoesNotContain(read.Diagnostics, static d => d.Severity == Severity.Warning);
            Shape back = Shapes(read.Value).Single();
            Assert.True(Kerf.Healing.HealingOperations.Validate(back).IsValid);
            // The corners to the last digits a coordinate there has
            Point3D[] a = Corners(there), b = Corners(back);
            Assert.Equal(a.Length, b.Length);
            Assert.All(a, p => Assert.True(b.Min(q => q.DistanceTo(p)) <= 4 * 2.2e-16 * far, $"{b.Min(q => q.DistanceTo(p)):G3} off"));
        }

        static Point3D[] Corners(Shape shape) => [.. shape.SubShapes<Kerf.Topology.Vertex>().Select(static v => Kerf.Engine.Topology.Brep.Tool.Pnt(v))];
        static IEnumerable<Shape> Shapes(ModelNode node) => node.Shape is { } shape ? [shape] : node.Children.SelectMany(Shapes);
    }
}
