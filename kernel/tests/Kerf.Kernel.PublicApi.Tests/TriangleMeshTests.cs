// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Buffers.Binary;
using System.Text;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Batch K1b (decisions 2812 to 2815): a mesh's triangles as a value of their own (<see cref="TriangleMesh"/>, Swarf's
/// request 48), the STL reader failing where it read in part (request 50) and saying the triangles it leaves out, and a
/// STEP length unit with an empty name kept (request 51).
/// </summary>
public class TriangleMeshTests(Xunit.Abstractions.ITestOutputHelper output)
{
    // ---- the type (request 48) ----

    private static readonly double[] TetrahedronPoints = [0, 0, 0, 10, 0, 0, 0, 10, 0, 0, 0, 10];
    private static readonly int[] TetrahedronCorners = [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3];

    [Fact]
    public void Request_48s_tetrahedron_is_a_face_of_its_four_triangles_on_its_four_points_in_order()
    {
        var mesh = new TriangleMesh(TetrahedronPoints, TetrahedronCorners);
        Assert.Equal(4, mesh.PointCount);
        Assert.Equal(4, mesh.TriangleCount);
        Assert.Equal(TetrahedronPoints, mesh.PointPositions.ToArray());
        Assert.Equal(TetrahedronCorners, mesh.Triangles.ToArray());

        Face face = mesh.ToFace();
        ShapeMesh meshed = Mesher.Mesh(face).Value;
        Assert.Equal(4, meshed.TriangleCount);
        Assert.Equal(4, meshed.NodeCount);
        FaceMesh only = Assert.Single(meshed.Faces);
        Assert.Equal(Enumerable.Range(0, 4).Select(mesh.PointAt), only.ToNodeArray());
        Assert.Equal(TetrahedronCorners, only.Triangles.ToArray());
        // and back: the same points and triangles
        TriangleMesh again = meshed.ToTriangleMesh()!;
        Assert.Equal(TetrahedronPoints, again.PointPositions.ToArray());
        Assert.Equal(TetrahedronCorners, again.Triangles.ToArray());
    }

    [Fact]
    public void Points_are_kept_as_given_not_merged_or_rounded()
    {
        // Two points at one place, a point no triangle uses, and numbers single precision can't hold
        double third = 1.0 / 3.0;
        double[] points = [third, 0, 0, 10, 0, 0, 0, 10, 0, third, 0, 0, 5, 5, 5];
        var mesh = new TriangleMesh(points, [0, 1, 2, 3, 2, 1]);
        Assert.Equal(5, mesh.PointCount);
        Assert.Equal(third, mesh.PointAt(3).X);
        Assert.Equal(new Point3D(5, 5, 5), mesh.PointAt(4));
        Assert.Equal(points, mesh.PointPositions.ToArray());
    }

    [Fact]
    public void The_buffers_are_copied_so_the_mesh_never_changes()
    {
        double[] points = [.. TetrahedronPoints];
        int[] corners = [.. TetrahedronCorners];
        var mesh = new TriangleMesh(points, corners);
        points[0] = 99;
        corners[0] = 3;
        Assert.Equal(0, mesh.PointPositions.Span[0]);
        Assert.Equal(0, mesh.Triangles.Span[0]);
    }

    [Theory]
    [InlineData(new double[] { 0, 0, 0, 1, 0 }, new[] { 0, 1, 2 }, "multiple of three")]
    [InlineData(new double[] { 0, 0, 0, 1, 0, 0, 0, 1, 0 }, new[] { 0, 1 }, "multiple of three")]
    [InlineData(new double[] { 0, 0, 0, 1, 0, 0, 0, 1, 0 }, new int[0], "at least one triangle")]
    [InlineData(new double[] { 0, 0, 0, 1, 0, 0, 0, 1, double.NaN }, new[] { 0, 1, 2 }, "Coordinate 8")]
    [InlineData(new double[] { 0, 0, 0, 1, 0, 0, 0, 1, 0 }, new[] { 0, 1, 3 }, "Triangle 0")]
    [InlineData(new double[] { 0, 0, 0, 1, 0, 0, 0, 1, 0 }, new[] { 0, 1, 2, 2, 1, -1 }, "Triangle 1")]
    [InlineData(new double[] { 0, 0, 0, 1, 0, 0, 0, 1, 0 }, new[] { 0, 1, 2, 1, 1, 2 }, "two corners at point 1")]
    public void A_mesh_no_file_can_hold_is_refused_naming_what(double[] points, int[] corners, string said)
    {
        var e = Assert.ThrowsAny<ArgumentException>(() => new TriangleMesh(points, corners));
        Assert.Contains(said, e.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Three_corners_in_a_line_are_a_triangle()
    {
        var mesh = new TriangleMesh([0, 0, 0, 1, 0, 0, 2, 0, 0], [0, 1, 2]);
        Assert.Equal(1, mesh.TriangleCount);
    }

    [Fact]
    public void A_shapes_mesh_is_its_triangles_on_its_shared_points_closed_by_index()
    {
        ShapeMesh shape = Fixtures.Box().Mesh().Value;
        TriangleMesh mesh = shape.ToTriangleMesh()!;
        Assert.Equal(shape.PointCount, mesh.PointCount);
        Assert.Equal(shape.ToPointArray(), Enumerable.Range(0, mesh.PointCount).Select(mesh.PointAt));
        Assert.Equal(shape.ToPointTriangleArray().SelectMany(t => new[] { t.A, t.B, t.C }), mesh.Triangles.ToArray());
        Assert.Equal(0, OpenEdges(mesh.Triangles.ToArray()));
    }

    [Fact]
    public void A_model_of_a_mesh_shows_as_its_triangles()
    {
        var scene = ModelNode.Part(new TriangleMesh(TetrahedronPoints, TetrahedronCorners)).ToScene();
        Assert.True(scene.IsSuccess, scene.Error?.Message);
    }

    // The edges not between exactly two triangles running opposite ways along them, by index
    private static int OpenEdges(int[] corners)
    {
        var edges = new Dictionary<(int, int), int>();
        for (int t = 0; t < corners.Length; t += 3)
        {
            for (int k = 0; k < 3; k++)
            {
                var e = (corners[t + k], corners[t + (k + 1) % 3]);
                edges[e] = edges.GetValueOrDefault(e) + 1;
            }
        }

        return edges.Count(kv => kv.Value != 1 || edges.GetValueOrDefault((kv.Key.Item2, kv.Key.Item1)) != 1);
    }

    // A closed grid cube of side 2n, n by n squares a face, two triangles each, its points shared along the edges
    private static TriangleMesh GridCube(int n)
    {
        var index = new Dictionary<(int, int, int), int>();
        var positions = new List<double>();
        var corners = new List<int>();
        int Point(int x, int y, int z)
        {
            if (!index.TryGetValue((x, y, z), out int i))
            {
                i = index[(x, y, z)] = positions.Count / 3;
                positions.AddRange([2 * x, 2 * y, 2 * z]);
            }

            return i;
        }

        for (int face = 0; face < 6; face++)
        {
            int axis = face / 2, level = face % 2 == 0 ? 0 : n;
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++)
                {
                    int P(int a, int b) => axis switch { 0 => Point(level, a, b), 1 => Point(b, level, a), _ => Point(a, b, level) };
                    int[] quad = face % 2 == 0 ? [P(i, j), P(i, j + 1), P(i + 1, j + 1), P(i + 1, j)] : [P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1)];
                    corners.AddRange([quad[0], quad[1], quad[2], quad[0], quad[2], quad[3]]);
                }
            }
        }

        return new TriangleMesh([.. positions], [.. corners]);
    }

    [Fact]
    public void A_large_mesh_costs_its_buffers_and_writes_in_proportion()
    {
        // 480,000 triangles on 240,002 points: what an imported scan of a part might hold
        TriangleMesh cube = GridCube(200);
        Assert.Equal(480_000, cube.TriangleCount);
        Assert.Equal(0, OpenEdges(cube.Triangles.ToArray()));
        double[] positions = cube.PointPositions.ToArray();
        int[] corners = cube.Triangles.ToArray();
        long buffers = 8L * positions.Length + 4L * corners.Length;

        // The least of five: where making one of these large buffers itself starts a garbage collection, the thread's
        // unused allocation block (8 kB) is given up and counted as allocated: 8,248 bytes over the buffers for 80, about
        // once in 90 meshes on Windows, and the 11,528,296 bytes Linux once gave. What the action allocates is in all five
        long Allocated(Action action)
        {
            action(); // warm
            long least = long.MaxValue;
            for (int i = 0; i < 5; i++)
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                action();
                least = Math.Min(least, GC.GetAllocatedBytesForCurrentThread() - before);
            }
            return least;
        }

        long made = Allocated(() => _ = new TriangleMesh(positions, corners));
        var stl = new MemoryStream(84 + 50 * cube.TriangleCount);
        long written = Allocated(() => { stl.SetLength(0); Assert.True(Stl.Write(cube, stl).IsSuccess); });
        long face = Allocated(() => _ = cube.ToFace());
        byte[] file = stl.ToArray();
        long read = Allocated(() => _ = Stl.Read(new MemoryStream(file)).Value);
        output.WriteLine(FormattableString.Invariant(
            $"{cube.TriangleCount:N0} triangles, {cube.PointCount:N0} points, buffers {buffers:N0} B: made {made:N0} B, STL written {written:N0} B (file {file.Length:N0} B), face {face:N0} B, STL read {read:N0} B"));

        // The mesh is its two buffers, copied once
        Assert.InRange(made, buffers, buffers + 1_000);
        // Writing allocates the file and the single-precision points and triangles beside it, nothing in proportion more
        Assert.InRange(written, file.Length, file.Length + 12L * cube.PointCount + 12L * cube.TriangleCount + 100_000);
        // The face holds the points and triangles in the engine's triangulation: at most twice the buffers
        Assert.InRange(face, 0, 2 * buffers);
        // A mesh made from its numbers costs a fraction of one read from an STL of them, as Swarf made its 3MF meshes
        Assert.True(made < read / 4, $"made {made:N0} B, read {read:N0} B");
    }

    // ---- text STL that can't be read is refused, naming the line (request 50) ----

    // A 10 x 20 x 30 box's twelve triangles as text STL, a line each, LF line ends: the header is line 1, and triangle t's
    // (from 0) corners are lines 4 + 7t to 6 + 7t
    private static List<string> BoxText(string name = "box")
    {
        double[] p = [0, 0, 0, 10, 0, 0, 10, 20, 0, 0, 20, 0, 0, 0, 30, 10, 0, 30, 10, 20, 30, 0, 20, 30];
        int[] t = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
        var lines = new List<string> { $"solid {name}" };
        for (int i = 0; i < t.Length; i += 3)
        {
            lines.Add(" facet normal 0 0 0");
            lines.Add("  outer loop");
            for (int k = 0; k < 3; k++)
            {
                lines.Add(FormattableString.Invariant($"   vertex {p[3 * t[i + k]]} {p[3 * t[i + k] + 1]} {p[3 * t[i + k] + 2]}"));
            }

            lines.Add("  endloop");
            lines.Add(" endfacet");
        }

        lines.Add($"endsolid {name}");
        return lines;
    }

    private static Result<TriangleMesh> ReadText(IEnumerable<string> lines, string end = "\n") =>
        Stl.Read(new MemoryStream(Encoding.ASCII.GetBytes(string.Join(end, lines) + end)));

    private static void AssertRefusedAtLine(Result<TriangleMesh> read, int line)
    {
        Assert.False(read.IsSuccess);
        Assert.Equal(new DiagnosticCode("exchange.malformed"), read.Error!.Code);
        Assert.True(read.Error.TryGetValue("line", out double at), read.Error.Message);
        Assert.Equal(line, at);
        Assert.Contains($"line {line}", read.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void The_box_reads_whole()
    {
        Result<TriangleMesh> read = ReadText(BoxText());
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Empty(read.Diagnostics);
        Assert.Equal(12, read.Value.TriangleCount);
        Assert.Equal(8, read.Value.PointCount);
    }

    [Theory]
    [InlineData("   vertex 10 1,5 0")]       // request 50's example: a decimal comma, which OCCT read as 1 then stopped
    [InlineData("   vertex 10 20 1,5")]      // a comma in the last number, which OCCT read as the corner (10, 20, 1)
    [InlineData("   vertex abc 0 0")]        // a word
    [InlineData("   vertex abc 10 20 0")]    // a word before three numbers, which OCCT skipped
    [InlineData("   vertex 10 20 0 abc")]    // a fourth word
    [InlineData("   vertex 10 20")]          // a line cut short
    [InlineData("   vertex")]
    [InlineData("   10 20 0")]               // no keyword
    [InlineData("   vertex 10mm 20 0")]
    public void A_vertex_line_that_isnt_three_numbers_is_refused_naming_it(string bad)
    {
        // In the fifth triangle, which OCCT read as 4 of the 12 and called a success
        List<string> lines = BoxText();
        int line = 4 + 7 * 4 + 1; // the fifth triangle's second corner, from 1
        lines[line - 1] = bad;
        AssertRefusedAtLine(ReadText(lines), line);
    }

    [Fact]
    public void A_bad_vertex_in_a_second_solid_is_refused_naming_its_line()
    {
        // Two boxes in two solid blocks, "abc" in the second's first vertex: OCCT read the first box alone, saying nothing
        List<string> lines = [.. BoxText("one"), .. BoxText("two")];
        int line = BoxText().Count + 4;
        lines[line - 1] = "   vertex abc 0 0";
        AssertRefusedAtLine(ReadText(lines), line);
        // and the two read whole
        Result<TriangleMesh> whole = ReadText([.. BoxText("one"), .. BoxText("two")]);
        Assert.True(whole.IsSuccess);
        Assert.Equal(24, whole.Value.TriangleCount);
    }

    [Fact]
    public void Line_numbers_count_crlf_line_ends_and_blank_lines()
    {
        // Windows line ends, a blank line between two facets and two between the solids: the lines are counted as an
        // editor counts them
        List<string> lines = [.. BoxText("one")];
        lines.Insert(8, "");
        lines.AddRange(["", "  "]);
        int second = lines.Count;
        lines.AddRange(BoxText("two"));
        Assert.True(ReadText(lines, "\r\n").IsSuccess, ReadText(lines, "\r\n").Error?.Message);
        lines[second + 3] = "   vertex 0 0 1,5";
        AssertRefusedAtLine(ReadText(lines, "\r\n"), second + 4);
    }

    [Theory]
    [InlineData(2, "outer loop")]    // the line after "facet normal"
    [InlineData(1, "facet")]
    [InlineData(6, "endloop")]       // a fourth vertex where "endloop" is due: a polygon, whose fourth corner OCCT dropped
    [InlineData(7, "endfacet")]
    public void A_facet_without_its_lines_is_refused_naming_the_line(int offset, string said)
    {
        List<string> lines = BoxText();
        int line = 1 + 7 * 2 + offset; // in the third triangle
        lines[line - 1] = offset == 6 ? "   vertex 1 2 3" : "   something else";
        Result<TriangleMesh> read = ReadText(lines);
        AssertRefusedAtLine(read, line);
        Assert.Contains(said, read.Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Text_that_ends_inside_a_facet_is_refused()
    {
        List<string> lines = BoxText();
        int last = 1 + 7 * 5 + 4; // the sixth triangle's second corner
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(Encoding.ASCII.GetBytes(string.Join("\n", lines.Take(last)))));
        AssertRefusedAtLine(read, last + 1);
    }

    [Fact]
    public void Text_that_ends_without_endsolid_is_read_with_a_warning_naming_its_last_line()
    {
        List<string> lines = BoxText();
        lines.RemoveAt(lines.Count - 1);
        Result<TriangleMesh> read = ReadText(lines);
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(12, read.Value.TriangleCount);
        Diagnostic warned = Assert.Single(read.Diagnostics);
        Assert.Equal(ExchangeDiagnostics.Unterminated, warned.Code);
        Assert.True(warned.TryGetValue("line", out double line));
        Assert.Equal(lines.Count, line);
    }

    [Fact]
    public void Binary_data_that_ends_before_its_count_is_refused_naming_the_first_missing_triangle()
    {
        var stl = new MemoryStream();
        Assert.True(Stl.Write(Fixtures.Box().Mesh().Value.ToTriangleMesh()!, stl, new StlWriteOptions { Producer = "" }).IsSuccess);
        byte[] whole = stl.ToArray();
        whole[0] = 0xFF; // a header byte above '~', so it is probed as binary, as such data usually is
        byte[] cut = whole[..(84 + 50 * 7 + 20)];
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(cut));
        Assert.False(read.IsSuccess);
        Assert.Equal(new DiagnosticCode("exchange.malformed"), read.Error!.Code);
        Assert.True(read.Error.TryGetValue("triangle", out double triangle), read.Error.Message);
        Assert.Equal(8, triangle);
        Assert.True(Stl.Read(new MemoryStream(whole)).IsSuccess);
    }

    // ---- triangles left out at import are said (decision 2814) ----

    [Fact]
    public void A_triangle_with_two_corners_at_one_point_is_left_out_and_said()
    {
        // The box's text with a sliver added as triangle 6 (from 1): two of its corners are one point
        List<string> lines = BoxText();
        lines.InsertRange(1 + 7 * 5, [" facet normal 0 0 0", "  outer loop", "   vertex 10 20 0", "   vertex 10 20 0", "   vertex 0 0 0", "  endloop", " endfacet"]);
        Result<TriangleMesh> read = ReadText(lines);
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(12, read.Value.TriangleCount);
        Diagnostic warned = Assert.Single(read.Diagnostics);
        Assert.Equal(ExchangeDiagnostics.TrianglesDropped, warned.Code);
        Assert.True(warned.TryGetValue("triangle", out double triangle));
        Assert.Equal(6, triangle);
        Assert.True(warned.TryGetValue("count", out double count));
        Assert.Equal(1, count);
        Assert.Contains("triangle 6", warned.Message, StringComparison.Ordinal);
        Assert.Equal(0, OpenEdges(read.Value.Triangles.ToArray())); // the box is closed without it
    }

    [Fact]
    public void Many_left_out_name_the_first_ten()
    {
        var data = new byte[84 + 50 * 13];
        BinaryPrimitives.WriteUInt32LittleEndian(data.AsSpan(80), 13);
        for (int t = 0; t < 13; t++)
        {
            // triangle 1 (from 1) whole, the others each with corners 2 and 3 at one point
            float[] corners = t == 0 ? [0, 0, 0, 1, 0, 0, 0, 1, 0] : [0, 0, t, 1, 0, t, 1, 0, t];
            for (int k = 0; k < 9; k++)
            {
                BinaryPrimitives.WriteSingleLittleEndian(data.AsSpan(84 + 50 * t + 12 + 4 * k), corners[k]);
            }
        }

        Result<TriangleMesh> read = Stl.Read(new MemoryStream(data));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(1, read.Value.TriangleCount);
        Diagnostic warned = Assert.Single(read.Diagnostics);
        Assert.True(warned.TryGetValue("count", out double count));
        Assert.Equal(12, count);
        Assert.True(warned.TryGetValue("triangle", out double first));
        Assert.Equal(2, first);
        Assert.Contains("2, 3, 4, 5, 6, 7, 8, 9, 10, 11, …", warned.Message, StringComparison.Ordinal);
    }

    // ---- a STEP length unit with an empty name (request 51) ----

    [Fact]
    public void A_STEP_unit_converted_without_a_name_is_kept_and_said_with_its_size()
    {
        var stream = new MemoryStream();
        Assert.True(Step.Write(Fixtures.Box(), stream, new StepWriteOptions { FileUnit = LengthUnit.Inch }).IsSuccess);
        string text = Encoding.ASCII.GetString(stream.ToArray());
        var inch = new System.Text.RegularExpressions.Regex(@"(CONVERSION_BASED_UNIT\s*\(\s*)'INCH'");
        Assert.Single(inch.Matches(text));
        string unnamed = inch.Replace(text, "$1''");

        Result<ModelNode> read = Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(unnamed)));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(Fixtures.Box().IntegrateVolume().Value, read.Value.ToShape().Value.IntegrateVolume().Value, 1e-6); // converted, rightly
        Assert.Equal(new[] { "" }, read.Value.FileUnits.ToArray());
        Assert.DoesNotContain(read.Diagnostics, d => d.Code == ExchangeDiagnostics.UnitMissing);
        Diagnostic warned = Assert.Single(read.Diagnostics, d => d.Code == ExchangeDiagnostics.UnitUnnamed);
        Assert.True(warned.TryGetValue("millimetres", out double size));
        Assert.Equal(25.4, size, 1e-12);
        Assert.Contains("no name", warned.Message, StringComparison.Ordinal);
    }

    // ---- the fix round (decision 2816) ----

    public static TheoryData<double, string> FarCoordinates()
    {
        var data = new TheoryData<double, string>();
        foreach (double x in new[] { 1e39, 1e300, 2e9, -2e9 })
        {
            foreach (string writer in new[] { "stl", "stl text", "stl of a model", "3mf", "obj", "glb", "gltf" })
            {
                data.Add(x, writer);
            }
        }

        return data;
    }

    private static Result Write(string writer, TriangleMesh mesh, Stream stream) => writer switch
    {
        "stl" => Stl.Write(mesh, stream),
        "stl text" => Stl.Write(mesh, stream, new StlWriteOptions { Ascii = true }),
        "stl of a model" => Stl.Write(ModelNode.Part(mesh), stream),
        "3mf" => ThreeMf.Write(ModelNode.Part(mesh), stream),
        "obj" => Obj.Write(ModelNode.Part(mesh), stream),
        "glb" => Gltf.Write(ModelNode.Part(mesh), stream, new GltfWriteOptions { Binary = true, Unit = LengthUnit.Meter }),
        _ => Gltf.Write(ModelNode.Part(mesh), stream, new GltfWriteOptions { Unit = LengthUnit.Meter }),
    };

    [Theory]
    [MemberData(nameof(FarCoordinates))]
    public void Every_writer_refuses_a_coordinate_past_what_Kerf_reads_back_naming_the_point(double x, string writer)
    {
        // 1e39 is past single precision (written as Infinity), 1e300 threw from glTF's JSON writer, and 2e9 was written
        // in a file Stl.Read then refused
        var mesh = new TriangleMesh([0, 0, 0, x, 0, 0, 0, 1, 0], [0, 1, 2]);
        var stream = new MemoryStream();
        Result written = Write(writer, mesh, stream);
        Assert.False(written.IsSuccess);
        Assert.Equal(ExchangeDiagnostics.OutOfRange, written.Error!.Code);
        Assert.True(written.Error.TryGetValue("point", out double point), written.Error.Message);
        Assert.Equal(1, point);
        Assert.True(written.Error.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(Stl.MaxCoordinate, limit);
        Assert.Equal(0, stream.Length);
    }

    [Fact]
    public void A_coordinate_at_the_limit_is_written_and_read_back()
    {
        var mesh = new TriangleMesh([0, 0, 0, Stl.MaxCoordinate, 0, 0, 0, 1, 0], [0, 1, 2]);
        var stream = new MemoryStream();
        Assert.True(Stl.Write(mesh, stream).IsSuccess);
        Assert.True(Stl.Read(new MemoryStream(stream.ToArray())).IsSuccess);
        // The limit is in the file's unit: a 3MF in micrometres holds a thousand times the millimetres
        var far = new TriangleMesh([0, 0, 0, 2e6, 0, 0, 0, 1, 0], [0, 1, 2]);
        Assert.True(ThreeMf.Write(ModelNode.Part(far), new MemoryStream()).IsSuccess);
        Result micrometres = ThreeMf.Write(ModelNode.Part(far), new MemoryStream(), new ThreeMfWriteOptions { FileUnit = LengthUnit.Micrometer });
        Assert.Equal(ExchangeDiagnostics.OutOfRange, micrometres.Error!.Code);
        // A shape far out is refused too, by its bounds
        Shape box = Fixtures.Box().Located(new Placement(Transform3D.Translation(new Vector3D(3e9, 0, 0))));
        Assert.Equal(ExchangeDiagnostics.OutOfRange, ThreeMf.Write(ModelNode.Part(box), new MemoryStream()).Error!.Code);
    }

    [Fact]
    public void The_largest_coordinate_is_one_number()
    {
        Assert.Equal(Stl.MaxCoordinate, TriangleMesh.Make([0, 0, 0, 1e9, 0, 0, 0, 1, 0], [0, 1, 2]).Value.PointAt(1).X);
        Assert.Equal(ExchangeDiagnostics.OutOfRange, TriangleMesh.Make([0, 0, 0, 1.0000001e9, 0, 0, 0, 1, 0], [0, 1, 2]).Error!.Code);
    }

    [Fact]
    public void Make_drops_what_no_file_can_hold_and_says_so_with_the_readers_codes()
    {
        // Triangle 2 (from 1) repeats an index; triangle 3 has two corners of equal numbers, -0 and 0 alike
        Result<TriangleMesh> made = TriangleMesh.Make([0, 0, 0, 10, 0, 0, 0, 10, 0, -0.0, 0, 0], [0, 1, 2, 1, 1, 2, 3, 0, 2, 0, 2, 1]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(new[] { 0, 1, 2, 0, 2, 1 }, made.Value.Triangles.ToArray());
        Assert.Equal(4, made.Value.PointCount); // points kept as given
        Diagnostic warned = Assert.Single(made.Diagnostics);
        Assert.Equal(ExchangeDiagnostics.TrianglesDropped, warned.Code);
        Assert.True(warned.TryGetValue("triangle", out double first));
        Assert.Equal(2, first);
        Assert.True(warned.TryGetValue("count", out double count));
        Assert.Equal(2, count);
        Assert.Contains("(2, 3)", warned.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Make_fails_with_a_code_where_the_data_is_wrong()
    {
        Result<TriangleMesh> nan = TriangleMesh.Make([0, 0, 0, 1, double.NaN, 0, 0, 1, 0], [0, 1, 2]);
        Assert.Equal(ExchangeDiagnostics.NotFinite, nan.Error!.Code);
        Assert.True(nan.Error.TryGetValue("point", out double point));
        Assert.Equal(1, point);
        Result<TriangleMesh> index = TriangleMesh.Make([0, 0, 0, 1, 0, 0, 0, 1, 0], [0, 1, 2, 0, 1, 7]);
        Assert.Equal(new DiagnosticCode("exchange.malformed"), index.Error!.Code);
        Assert.True(index.Error.TryGetValue("triangle", out double triangle));
        Assert.Equal(2, triangle);
        Assert.Equal(new DiagnosticCode("exchange.malformed"), TriangleMesh.Make([0, 0, 0, 1], [0, 1, 2]).Error!.Code);
        Result<TriangleMesh> none = TriangleMesh.Make([0, 0, 0, 1, 0, 0], [0, 0, 1, 1, 1, 0]);
        Assert.Contains("Every one of the 2 triangles", none.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(new DiagnosticCode("exchange.malformed"), TriangleMesh.Make([0, 0, 0], []).Error!.Code);
    }

    // The box's binary STL, its header's count as given
    private static byte[] BoxBinary(uint? count = null)
    {
        var stream = new MemoryStream();
        Assert.True(Stl.Write(Fixtures.Box().Mesh().Value.ToTriangleMesh()!, stream, new StlWriteOptions { Producer = "" }).IsSuccess);
        byte[] data = stream.ToArray();
        data[0] = 0xFF; // probed as binary, as such data usually is
        if (count is { } c)
        {
            BinaryPrimitives.WriteUInt32LittleEndian(data.AsSpan(80), c);
        }

        return data;
    }

    [Fact]
    public void A_binary_count_one_short_reads_its_count_and_says_the_triangle_left()
    {
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(BoxBinary(11)));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(11, read.Value.TriangleCount);
        Diagnostic warned = Assert.Single(read.Diagnostics);
        Assert.Equal(ExchangeDiagnostics.TrailingData, warned.Code);
        Assert.True(warned.TryGetValue("bytes", out double bytes));
        Assert.Equal(50, bytes);
        Assert.Contains("1 triangle's worth", warned.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_binary_count_of_none_over_triangles_is_refused_saying_so()
    {
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(BoxBinary(0)));
        Assert.False(read.IsSuccess);
        Assert.Contains("counts no triangles, but 600 bytes follow it", read.Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Junk_after_a_whole_binary_file_is_said_not_read_as_a_header()
    {
        byte[] whole = BoxBinary();
        byte[] junk = [.. whole, .. Enumerable.Range(0, 100).Select(i => (byte)((i * 37 + 11) % 256))];
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(junk));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(12, read.Value.TriangleCount);
        Diagnostic warned = Assert.Single(read.Diagnostics);
        Assert.Equal(ExchangeDiagnostics.TrailingData, warned.Code);
        Assert.Contains("100 bytes after the 12 triangles", warned.Message, StringComparison.Ordinal);
        // A second binary file after the first, whole, is read as before
        Result<TriangleMesh> two = Stl.Read(new MemoryStream([.. whole, .. whole]));
        Assert.True(two.IsSuccess, two.Error?.Message);
        Assert.Equal(24, two.Value.TriangleCount);
        Assert.Empty(two.Diagnostics);
    }

    [Fact]
    public void Text_cut_after_endloop_is_refused_naming_the_line()
    {
        List<string> lines = BoxText();
        int endloop = 1 + 7 * 4 + 6; // the fifth triangle's endloop
        AssertRefusedAtLine(ReadText(lines.Take(endloop)), endloop + 1);
    }

    [Fact]
    public void A_dos_end_of_file_mark_after_endsolid_is_the_end()
    {
        byte[] text = Encoding.ASCII.GetBytes(string.Join("\r\n", BoxText()) + "\r\n\x1a");
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(text));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(12, read.Value.TriangleCount);
        Assert.Empty(read.Diagnostics);
    }

    [Fact]
    public void Minus_zero_and_zero_are_one_point()
    {
        // OpenSCAD writes -0: the box's origin corner written so in two of its triangles
        List<string> lines = [.. BoxText().Select((l, i) => i is 3 or 10 ? l.Replace("vertex 0 0 0", "vertex -0 0 -0", StringComparison.Ordinal) : l)];
        Assert.Contains("vertex -0 0 -0", string.Join("\n", lines), StringComparison.Ordinal);
        Result<TriangleMesh> read = ReadText(lines);
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(8, read.Value.PointCount);
        Assert.Equal(12, read.Value.TriangleCount);
        Assert.Empty(read.Diagnostics);
        Assert.Equal(0, OpenEdges(read.Value.Triangles.ToArray()));
    }

    [Fact]
    public void When_every_triangle_is_dropped_the_failure_says_so()
    {
        Result<TriangleMesh> read = ReadText(["solid s", "facet normal 0 0 0", "outer loop", "vertex 0 0 0", "vertex 0 0 0", "vertex 1 0 0", "endloop", "endfacet", "endsolid s"]);
        Assert.False(read.IsSuccess);
        Assert.Contains("The STL data's one triangle has two corners at one point", read.Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Each_unnamed_unit_is_said_with_its_own_size()
    {
        // A pair of parts, each in a unit converted without a name: one an inch's, the other a foot's
        var stream = new MemoryStream();
        Assert.True(Step.Write(ModelNode.Assembly([ModelNode.Part(Fixtures.Box(), "left"), ModelNode.Part(Fixtures.Cylinder(), "right")], "pair"), stream).IsSuccess);
        string text = Encoding.ASCII.GetString(stream.ToArray());
        var units = System.Text.RegularExpressions.Regex.Matches(text, @"#(\d+)\s*=\s*\(\s*LENGTH_UNIT\s*\(\s*\)[^;]*SI_UNIT\s*\(\s*\.MILLI\.\s*,\s*\.METRE\.\s*\)\s*\)\s*;");
        Assert.True(units.Count >= 3, $"{units.Count} length units");
        foreach ((System.Text.RegularExpressions.Match unit, double size, int id) in new[] { (units[^1], 304.8, 9100), (units[^2], 25.4, 9000) })
        {
            string id0 = unit.Groups[1].Value;
            string replaced = FormattableString.Invariant(
                $"#{id0} = ( CONVERSION_BASED_UNIT('',#{id + 2}) LENGTH_UNIT() NAMED_UNIT(#{id + 1}) );\n#{id + 1} = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n#{id + 2} = LENGTH_MEASURE_WITH_UNIT({size},#{id + 3});\n#{id + 3} = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );");
            text = text.Remove(unit.Index, unit.Length).Insert(unit.Index, replaced);
        }

        Result<ModelNode> read = Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)));
        Assert.True(read.IsSuccess, read.Error?.Message);
        List<Diagnostic> unnamed = [.. read.Diagnostics.Where(d => d.Code == ExchangeDiagnostics.UnitUnnamed)];
        Assert.Equal(2, unnamed.Count);
        var sizes = unnamed.Select(d => d.TryGetValue("millimetres", out double mm) ? mm : double.NaN).Order().ToList();
        Assert.Equal(25.4, sizes[0], 1e-9);
        Assert.Equal(304.8, sizes[1], 1e-9);
        Assert.All(unnamed, d => Assert.Single(new[] { "'left'", "'right'", "'pair'" }, n => d.Message.Contains(n, StringComparison.Ordinal)));
        Assert.Contains("of 304.8 mm", unnamed.Single(d => d.Message.Contains("304.8", StringComparison.Ordinal)).Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_glTF_primitive_of_points_or_lines_is_said_not_read()
    {
        // One mesh of two primitives on three points: a triangle, and the points themselves (mode 0)
        byte[] buffer = new byte[36];
        float[] p = [0, 0, 0, 1, 0, 0, 0, 1, 0];
        for (int i = 0; i < 9; i++)
        {
            BinaryPrimitives.WriteSingleLittleEndian(buffer.AsSpan(4 * i), p[i]);
        }

        string json = "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0}],"
                      + "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}},{\"attributes\":{\"POSITION\":0},\"mode\":0}]}],"
                      + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\",\"min\":[0,0,0],\"max\":[1,1,0]}],"
                      + "\"bufferViews\":[{\"buffer\":0,\"byteLength\":36}],"
                      + $"\"buffers\":[{{\"byteLength\":36,\"uri\":\"data:application/octet-stream;base64,{Convert.ToBase64String(buffer)}\"}}]}}";
        Result<ModelNode> read = Gltf.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Diagnostic warned = Assert.Single(read.Diagnostics, d => d.Code == ExchangeDiagnostics.PrimitiveSkipped);
        Assert.True(warned.TryGetValue("primitive", out double primitive));
        Assert.Equal(1, primitive);
        Assert.Contains("points", warned.Message, StringComparison.Ordinal);
    }
}
