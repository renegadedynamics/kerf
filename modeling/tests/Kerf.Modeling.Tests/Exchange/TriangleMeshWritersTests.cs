using System.Globalization;
using System.Text;
using Kerf.Exchange;
using Kerf.Meshing;
using Kerf.Modeling;

namespace Kerf.Modeling.Tests.Exchange;

/// <summary>
/// The kernel's decision 2812 (Swarf's request 48): every mesh writer writes a <see cref="TriangleMesh"/>'s own triangles
/// on its own points, in its order, each corner to the writer's precision, read back by the tests' own readers
/// (<see cref="MeshFileReading"/>); and the modelling layer's <c>ImportStep</c> names the file's units (request 49).
/// </summary>
public class TriangleMeshWritersTests
{
    // A closed tetrahedron on points 0, 1, 2 and 4, with point 3 used by no triangle, numbers single precision can't hold
    private static readonly double[] Points =
        [1.0 / 3.0, 0.1, 0.7, 10.123456789, 0.2, 0.3, 0.4, 9.87654321, 0.5, 100, 100, 100, 0.6, 0.7, 11.1111111111];

    private static readonly int[] Corners = [0, 2, 1, 0, 1, 4, 0, 4, 2, 1, 2, 4];

    private static TriangleMesh Mesh() => new(Points, Corners);

    private static (float, float, float) Single(int point) => ((float)Points[3 * point], (float)Points[3 * point + 1], (float)Points[3 * point + 2]);

    public static TheoryData<string> Writers => ["stl", "stl text", "stl of a model", "3mf", "obj", "glb"];

    private static byte[] Written(string writer)
    {
        var stream = new MemoryStream();
        ModelNode node = ModelNode.Part(Mesh(), "tetrahedron");
        Result written = writer switch
        {
            "stl" => Stl.Write(Mesh(), stream),
            "stl text" => Stl.Write(Mesh(), stream, new StlWriteOptions { Ascii = true }),
            "stl of a model" => Stl.Write(node, stream),
            "3mf" => ThreeMf.Write(node, stream),
            "obj" => Obj.Write(node, stream),
            _ => Gltf.Write(node, stream, new GltfWriteOptions { Binary = true, Unit = LengthUnit.Meter }),
        };
        Assert.True(written.IsSuccess, string.Join("; ", written.Diagnostics));
        return stream.ToArray();
    }

    [Theory]
    [MemberData(nameof(Writers))]
    public void Every_writer_writes_the_meshs_own_triangles_in_order_each_corner_to_its_precision(string writer)
    {
        byte[] data = Written(writer);
        switch (writer)
        {
            case "stl" or "stl of a model" or "stl text":
            {
                // STL holds each triangle's corners in single precision: the triangles in order, each corner its point's
                MeshFileReading.Mesh file = writer == "stl text" ? MeshFileReading.TextStl(data) : MeshFileReading.BinaryStl(data);
                Assert.Equal(Corners.Select(Single), file.Triangles.SelectMany(t => t).Select(i => file.Points[i]));
                Assert.Equal(0, file.Joined().OpenEdges());
                break;
            }
            case "3mf":
            {
                // 3MF's vertices in single precision: every point in order, the unused one too, and the triangles on them
                MeshFileReading.Mesh file = Assert.Single(MeshFileReading.ThreeMf(data).Objects);
                Assert.Equal(Enumerable.Range(0, 5).Select(Single), file.Points);
                Assert.Equal(Corners, file.Triangles.SelectMany(t => t));
                Assert.Equal(0, file.OpenEdges());
                break;
            }
            case "obj":
            {
                // OBJ's vertices in double precision, the shortest text that reads back as each
                var (points, triangles) = ObjDoubles(data);
                Assert.Equal(Points, points);
                Assert.Equal(Corners, triangles);
                Assert.Equal(0, new MeshFileReading.Mesh([.. Enumerable.Range(0, 5).Select(Single)], [.. triangles.Chunk(3)]).OpenEdges());
                break;
            }
            default:
            {
                // glTF's positions in single precision, Z up turned Y up, in metres (here the model's unit): (x, z, -y)
                MeshFileReading.Mesh file = MeshFileReading.Glb(data);
                Assert.Equal(Enumerable.Range(0, 5).Select(p => ((float)Points[3 * p], (float)Points[3 * p + 2], (float)-Points[3 * p + 1])), file.Points);
                Assert.Equal(Corners, file.Triangles.SelectMany(t => t));
                Assert.Equal(0, file.OpenEdges());
                break;
            }
        }
    }

    // An OBJ's v lines as doubles and its f lines' vertices (from 0)
    private static (List<double> Points, List<int> Triangles) ObjDoubles(byte[] data)
    {
        var points = new List<double>();
        var triangles = new List<int>();
        foreach (string line in Encoding.ASCII.GetString(data).Split('\n'))
        {
            string[] words = line.Trim().Split(' ', StringSplitOptions.RemoveEmptyEntries);
            if (words is ["v", _, _, _])
            {
                points.AddRange(words.Skip(1).Select(w => double.Parse(w, NumberStyles.Float, CultureInfo.InvariantCulture)));
            }
            else if (words is ["f", _, _, _])
            {
                triangles.AddRange(words.Skip(1).Select(w => int.Parse(w.Split('/')[0], CultureInfo.InvariantCulture) - 1));
            }
        }

        return (points, triangles);
    }

    [Fact]
    public void An_stl_read_back_is_the_same_triangles_on_the_same_points_in_single_precision()
    {
        TriangleMesh read = Stl.Read(new MemoryStream(Written("stl"))).Value;
        // The unused point isn't in an STL; the others come back in the order first met, the triangles in order
        Assert.Equal(Corners.Select(Single), read.Triangles.ToArray().Select(i => ((float)read.PointPositions.Span[3 * i], (float)read.PointPositions.Span[3 * i + 1], (float)read.PointPositions.Span[3 * i + 2])));
        Assert.Equal(4, read.PointCount);
    }

    [Fact]
    public void A_mesh_placed_in_an_assembly_through_a_mirror_still_faces_out()
    {
        // A mirror through the origin, then a move
        var mirror = new Kerf.Topology.Placement(Kerf.Geometry.Transform3D.Translation(new Vector3D(0, 0, 7)) * Kerf.Geometry.Transform3D.Mirror(new Point3D(0, 0, 0)));
        Assert.True(mirror.Transform.IsNegative);
        var stream = new MemoryStream();
        Assert.True(Stl.Write(ModelNode.Assembly([ModelNode.Part(Mesh())], placement: mirror), stream).IsSuccess);
        MeshFileReading.Mesh file = MeshFileReading.BinaryStl(stream.ToArray()).Joined();
        Assert.Equal(0, file.OpenEdges());
        // Mirrored, the winding is swapped so the triangles still face out: the volume keeps its sign
        double volume = MeshFileReading.Nodes(Mesh()).Volume();
        Assert.Equal(volume, file.Volume(), 1e-3);
    }

    // ---- request 49: ImportStep names the file's units ----

    [Fact]
    public void ImportStep_names_the_units_the_file_declares_as_the_kernel_does()
    {
        var box = new Box(10, 20, 30);
        var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(box, stream, new StepWriteOptions { FileUnit = LengthUnit.Inch, Timestamp = "2026-11-24T00:00:00" }).IsSuccess);
        Result<ModelShape> read = Importers.ImportStep(new MemoryStream(stream.ToArray()));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(new[] { "INCH" }, read.Value.FileUnits.Select(u => u.ToUpperInvariant()));
        Assert.Equal(box.Volume, read.Value.Volume, 1e-6); // converted to millimetres

        // Kept as it is moved; gone from what an operation that changes its geometry makes
        Assert.Equal(read.Value.FileUnits, read.Value.Moved(Placement.At(new Point3D(5, 0, 0))).FileUnits);
        Assert.Empty(new Box(1, 1, 1).FileUnits);
        // A mirror builds a mirrored copy of the geometry, so its lengths are said to be no file's, as a scale's
        Assert.Empty(read.Value.Mirrored(Frame3D.YZ).FileUnits);
        Assert.Empty(read.Value.Scaled(2).FileUnits);

        // In millimetres, the unit is named too
        var mm = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(box, mm, new StepWriteOptions { Timestamp = "2026-11-24T00:00:00" }).IsSuccess);
        Assert.Contains("metre", Assert.Single(Importers.ImportStep(new MemoryStream(mm.ToArray())).Value.FileUnits), StringComparison.OrdinalIgnoreCase);
    }

    [Fact]
    public void ImportStep_passes_on_the_warning_of_a_part_with_no_unit()
    {
        var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(new Box(10, 20, 30), stream, new StepWriteOptions { Timestamp = "2026-11-24T00:00:00" }).IsSuccess);
        string text = Encoding.ASCII.GetString(stream.ToArray());
        var list = System.Text.RegularExpressions.Regex.Match(text, @"GLOBAL_UNIT_ASSIGNED_CONTEXT\s*\(\s*\(([^)]*)\)");
        var length = System.Text.RegularExpressions.Regex.Match(text, @"#(\d+)\s*=\s*\(\s*LENGTH_UNIT\s*\(\s*\)");
        Assert.True(list.Success && length.Success);
        string kept = string.Join(",", list.Groups[1].Value.Split(',', StringSplitOptions.TrimEntries).Where(r => r != "#" + length.Groups[1].Value));
        string unitless = text.Remove(list.Groups[1].Index, list.Groups[1].Length).Insert(list.Groups[1].Index, kept);
        Result<ModelShape> read = Importers.ImportStep(new MemoryStream(Encoding.ASCII.GetBytes(unitless)));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Contains(read.Diagnostics, d => d.Code.Value == "exchange.unit-missing");
        Assert.Empty(read.Value.FileUnits);
    }
}
