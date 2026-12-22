// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Exchange;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Swarf's requests 39 and 40 (decisions 2707 and 2708): a binary STL is read as binary whatever its first bytes, a
/// number that isn't finite is refused with a code, and a STEP file written in inches holds inches, and says so when read.
/// </summary>
public class MeshFileTruthTests
{
    // A cube of side 2n with an n by n grid of squares 2 wide on each face, two triangles each, as binary STL: a header of
    // zeros, zero normals and even whole coordinates (2 is 0x40000000), so no byte of the first 134 is above '~' (request 39)
    private static byte[] GridCube(int n)
    {
        int count = 6 * 2 * n * n;
        var data = new byte[84 + 50 * count];
        BinaryPrimitives.WriteUInt32LittleEndian(data.AsSpan(80), (uint)count);
        int at = 84;
        void Corner(int k, float x, float y, float z)
        {
            BinaryPrimitives.WriteSingleLittleEndian(data.AsSpan(at + 12 + 12 * k), x);
            BinaryPrimitives.WriteSingleLittleEndian(data.AsSpan(at + 16 + 12 * k), y);
            BinaryPrimitives.WriteSingleLittleEndian(data.AsSpan(at + 20 + 12 * k), z);
        }

        const float step = 2f;
        for (int face = 0; face < 6; face++)
        {
            int axis = face / 2;
            float level = face % 2 == 0 ? 0f : 2f * n;
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++)
                {
                    (float, float, float) P(int a, int b)
                    {
                        float u = a * step, v = b * step;
                        return axis switch { 0 => (level, u, v), 1 => (v, level, u), _ => (u, v, level) };
                    }

                    // Wound to face out: the far face one way, the near face the other
                    var quad = face % 2 == 0 ? new[] { P(i, j), P(i, j + 1), P(i + 1, j + 1), P(i + 1, j) } : new[] { P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1) };
                    foreach (int[] t in new[] { new[] { 0, 1, 2 }, new[] { 0, 2, 3 } })
                    {
                        for (int k = 0; k < 3; k++)
                        {
                            Corner(k, quad[t[k]].Item1, quad[t[k]].Item2, quad[t[k]].Item3);
                        }

                        at += 50;
                    }
                }
            }
        }

        return data;
    }

    [Theory]
    [InlineData(30)]   // 10,800 triangles, which read as none
    [InlineData(128)]  // 196,608
    [InlineData(129)]  // 199,692
    [InlineData(31)]   // 11,532, which read
    public void A_binary_STL_is_read_as_binary_by_its_length(int n)
    {
        byte[] data = GridCube(n);
        Assert.DoesNotContain(data.Take(134), b => b > (byte)'~');
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(data));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(12 * n * n, read.Value.TriangleCount);
        Assert.Equal(6 * n * n + 2, read.Value.PointCount); // the grid's points, joined where the faces meet
    }

    [Fact]
    public void A_binary_STL_whose_header_begins_solid_is_read_as_binary()
    {
        byte[] data = GridCube(30);
        Encoding.ASCII.GetBytes("solid but binary").CopyTo(data, 0);
        Assert.Equal(10_800, Stl.Read(new MemoryStream(data)).Value.TriangleCount);
    }

    [Theory]
    [InlineData(float.NaN, 0)]
    [InlineData(float.PositiveInfinity, 1)]
    [InlineData(float.NegativeInfinity, 2)]
    public void A_corner_that_isnt_finite_is_refused_with_a_code(float bad, int corner)
    {
        byte[] data = GridCube(30);
        BinaryPrimitives.WriteSingleLittleEndian(data.AsSpan(84 + 50 * 7 + 12 + 12 * corner + 4), bad);
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(data));
        Assert.False(read.IsSuccess);
        Assert.Equal(ExchangeDiagnostics.NotFinite, read.Error!.Code);
        Assert.True(read.Error.TryGetValue("triangle", out double triangle));
        Assert.Equal(8, triangle); // from 1, as the message counts
    }

    [Theory]
    [InlineData("nan")]
    [InlineData("inf")]
    [InlineData("1e999")]
    public void A_text_corner_that_isnt_finite_is_refused_with_a_code(string bad)
    {
        string text = "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n"
                      + $"facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 {bad}\nvertex 1 1 0\nendloop\nendfacet\nendsolid t\n";
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)));
        Assert.False(read.IsSuccess);
        Assert.Equal(ExchangeDiagnostics.NotFinite, read.Error!.Code);
        Assert.True(read.Error.TryGetValue("triangle", out double triangle));
        Assert.Equal(2, triangle);
    }

    [Theory]
    [InlineData(3e38f)]
    [InlineData(-2e9f)]
    public void A_corner_past_the_largest_coordinate_is_refused_with_a_code(float huge)
    {
        // Finite, but a triangle's normal, worked out in single precision, overflows: it threw from the mesh's normals
        byte[] data = GridCube(30);
        BinaryPrimitives.WriteSingleLittleEndian(data.AsSpan(84 + 50 * 7 + 12 + 4), huge);
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(data));
        Assert.False(read.IsSuccess);
        Assert.Equal(ExchangeDiagnostics.OutOfRange, read.Error!.Code);
        Assert.True(read.Error.TryGetValue("triangle", out double triangle));
        Assert.Equal(8, triangle);
        Assert.True(read.Error.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(Stl.MaxCoordinate, limit);
    }

    [Fact]
    public void A_text_corner_past_the_largest_coordinate_is_refused_with_a_code()
    {
        string text = "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1e39 0\nendloop\nendfacet\nendsolid t\n";
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)));
        Assert.Equal(ExchangeDiagnostics.OutOfRange, read.Error!.Code);
    }

    [Fact]
    public void Text_read_as_binary_fails_with_a_code()
    {
        // Text whose length and header count agree is read as binary: its letters as floats are garbage, some huge, and
        // it must fail with a code, never throw
        var text = new StringBuilder();
        while (text.Length < 84 + 50 * 40)
        {
            text.Append("facet normal 0 0 1 outer loop vertex 17 23 5 vertex 18 23 5 vertex 17 24 5 endloop endfacet ");
        }

        byte[] data = Encoding.ASCII.GetBytes(text.ToString()[..(84 + 50 * 40)]);
        BinaryPrimitives.WriteUInt32LittleEndian(data.AsSpan(80), 40);
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(data));
        Assert.False(read.IsSuccess);
        Assert.Contains(read.Error!.Code, new[] { ExchangeDiagnostics.OutOfRange, ExchangeDiagnostics.NotFinite, new DiagnosticCode("exchange.malformed") });
    }

    // A STEP assembly of two parts, and its length units' entity numbers and its contexts' unit lists
    private static string TwoParts() => Encoding.ASCII.GetString(Written(ModelNode.Assembly([ModelNode.Part(Fixtures.Box(), "block"),
                                                                                              ModelNode.Part(Fixtures.Cylinder(), "peg")], "pair")));

    private static byte[] Written(ModelNode model)
    {
        var stream = new MemoryStream();
        Assert.True(Step.Write(model, stream).IsSuccess);
        return stream.ToArray();
    }

    private static Result<ModelNode> Read(string text) => Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)));

    private static List<Match> LengthUnits(string text) =>
        [.. Regex.Matches(text, @"#(\d+)\s*=\s*\(\s*LENGTH_UNIT\s*\(\s*\)[^;]*SI_UNIT\s*\(\s*\.MILLI\.\s*,\s*\.METRE\.\s*\)").Cast<Match>()];

    [Fact]
    public void A_part_or_assembly_in_another_unit_than_the_rest_is_warned_of()
    {
        string text = TwoParts();
        Result<ModelNode> plain = Read(text);
        Assert.Empty(plain.Diagnostics);
        List<Match> units = LengthUnits(text);
        Assert.True(units.Count >= 3, $"{units.Count} length units: the assembly's and each part's");

        // Each length unit made metres in its turn, the assembly's among them, whose placements are lengths too: every one
        // leaves the representations in two units, said
        foreach (Match u in units)
        {
            Result<ModelNode> read = Read(text.Remove(u.Index, u.Length).Insert(u.Index, u.Value.Replace(".MILLI.", "$", StringComparison.Ordinal)));
            Assert.True(read.Diagnostics.Any(d => d.Code == ExchangeDiagnostics.UnitsMixed), $"#{u.Groups[1].Value} made metres: {string.Join("; ", read.Diagnostics)}");
            Assert.Equal(2, read.Value.FileUnits.Length);
        }
    }

    [Fact]
    public void A_part_or_assembly_that_declares_no_unit_is_warned_of_by_name()
    {
        string text = TwoParts();
        // Each context's length unit taken out of its list in its turn: every one is warned of, naming what it shapes, the
        // others' unit still listed
        var ids = LengthUnits(text).Select(u => u.Groups[1].Value).ToHashSet(StringComparer.Ordinal);
        var lists = Regex.Matches(text, @"GLOBAL_UNIT_ASSIGNED_CONTEXT\s*\(\s*\(([^)]*)\)").Cast<Match>().ToList();
        Assert.True(lists.Count >= 3, $"{lists.Count} contexts");
        var named = new List<string>();
        foreach (Match list in lists)
        {
            string[] refs = list.Groups[1].Value.Split(',', StringSplitOptions.TrimEntries);
            string kept = string.Join(",", refs.Where(r => !ids.Contains(r.TrimStart('#'))));
            Assert.NotEqual(list.Groups[1].Value.Length, kept.Length);
            Group group = list.Groups[1];
            Result<ModelNode> read = Read(text.Remove(group.Index, group.Length).Insert(group.Index, kept));
            Diagnostic warned = Assert.Single(read.Diagnostics, d => d.Code == ExchangeDiagnostics.UnitMissing);
            Assert.Contains("read as millimetres", warned.Message, StringComparison.Ordinal);
            Assert.Contains(read.Value.FileUnits, u => u.Contains("metre", StringComparison.OrdinalIgnoreCase));
            named.AddRange(new[] { "block", "peg", "pair" }.Where(n => warned.Message.Contains($"'{n}'", StringComparison.Ordinal)));
        }

        Assert.Equal(["block", "pair", "peg"], named.Distinct().Order(StringComparer.Ordinal));
    }

    // One triangle of the corners given, x, y, z each, as binary STL
    private static byte[] OneTriangle(params float[] corners)
    {
        var data = new byte[84 + 50];
        BinaryPrimitives.WriteUInt32LittleEndian(data.AsSpan(80), 1);
        for (int k = 0; k < 9; k++)
        {
            BinaryPrimitives.WriteSingleLittleEndian(data.AsSpan(84 + 12 + 4 * k), corners[k]);
        }

        return data;
    }

    private static byte[] RightTriangle(float s) => OneTriangle(0, 0, 0, s, 0, 0, 0, s, 0);

    [Theory]
    [InlineData(5e9f)]
    [InlineData(1e10f)]
    [InlineData(1e15f)]
    [InlineData(-9e14f)]
    public void A_triangle_past_a_thousand_kilometres_is_refused_with_a_code(float s)
    {
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(RightTriangle(s)));
        Assert.Equal(ExchangeDiagnostics.OutOfRange, read.Error!.Code);
    }

    [Theory]
    [InlineData(2e8f, LengthUnit.Meter)]   // 2e11 mm: the normal's square overflowed single precision from about 4e9
    [InlineData(9e8f, LengthUnit.Foot)]    // 2.7e11 mm
    [InlineData(9e8f, LengthUnit.Millimeter)]
    public void A_large_triangle_within_the_limit_reads_with_a_unit_normal(float s, LengthUnit unit)
    {
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(RightTriangle(s)), new StlReadOptions { Unit = unit });
        Assert.True(read.IsSuccess, read.Error?.Message);
        // The mesh's face, meshed: its normals worked out from its triangles (decision 2708)
        ReadOnlySpan<float> n = Mesher.Mesh(read.Value.ToFace()).Value.Normals.Span;
        for (int i = 0; i < 3; i++)
        {
            Assert.Equal(0, n[3 * i], 6);
            Assert.Equal(0, n[3 * i + 1], 6);
            Assert.Equal(1, Math.Abs(n[3 * i + 2]), 6);
        }
    }

    [Fact]
    public void A_triangle_of_no_area_reads()
    {
        // Three corners on a line, apart, so the reader keeps the triangle: its normal has no length
        Result<TriangleMesh> read = Stl.Read(new MemoryStream(OneTriangle(0, 0, 0, 1, 0, 0, 2, 0, 0)));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(1, read.Value.TriangleCount);
    }

    [Theory]
    [InlineData(LengthUnit.Millimeter, "millimeter")]
    [InlineData(LengthUnit.Micrometer, "micron")]
    [InlineData(LengthUnit.Centimeter, "centimeter")]
    [InlineData(LengthUnit.Meter, "meter")]
    [InlineData(LengthUnit.Inch, "inch")]
    [InlineData(LengthUnit.Foot, "foot")]
    public void Every_file_unit_is_one_3MF_names(LengthUnit unit, string name)
    {
        // The writer falls back to millimetres for a unit 3MF has no name for; every LengthUnit has one, so none falls
        // back, and an undefined one is refused as an argument
        Assert.Equal(6, Enum.GetValues<LengthUnit>().Length);
        var stream = new MemoryStream();
        Assert.True(ThreeMf.Write(ModelNode.Part(Fixtures.Box()), stream, new ThreeMfWriteOptions { FileUnit = unit }).IsSuccess);
        using var zip = new System.IO.Compression.ZipArchive(new MemoryStream(stream.ToArray()));
        using var model = new StreamReader(zip.GetEntry("3D/3dmodel.model")!.Open());
        Assert.Contains($"unit=\"{name}\"", model.ReadToEnd(), StringComparison.Ordinal);
        Assert.ThrowsAny<ArgumentException>(() => ThreeMf.Write(ModelNode.Part(Fixtures.Box()), new MemoryStream(), new ThreeMfWriteOptions { FileUnit = (LengthUnit)99 }));
    }

    private static string StepText(StepWriteOptions options)
    {
        var stream = new MemoryStream();
        Assert.True(Step.Write(Fixtures.Box(), stream, options).IsSuccess);
        return Encoding.ASCII.GetString(stream.ToArray());
    }

    [Fact]
    public void A_STEP_file_written_in_inches_holds_inches()
    {
        // The box's millimetres converted (request 40): written in inches, read back as the same millimetres
        string text = StepText(new StepWriteOptions { Unit = LengthUnit.Millimeter, FileUnit = LengthUnit.Inch });
        Assert.Contains("INCH", text, StringComparison.Ordinal);
        Result<ModelNode> read = Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(Fixtures.Box().IntegrateVolume().Value, read.Value.ToShape().Value.IntegrateVolume().Value, 1e-6);
        Assert.Equal(["INCH"], read.Value.FileUnits.Select(u => u.ToUpperInvariant()));
        Assert.Empty(read.Diagnostics);

        // The box's far corner is 0.3937… inches from the origin along one axis, not 10
        double tenMillimetres = 10 / 25.4;
        Assert.Contains(tenMillimetres.ToString("0.0000", CultureInfo.InvariantCulture), text, StringComparison.Ordinal);
    }

    [Fact]
    public void A_STEP_file_in_millimetres_says_so()
    {
        string text = StepText(StepWriteOptions.Default);
        Result<ModelNode> read = Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)));
        Assert.Single(read.Value.FileUnits);
        Assert.Contains("metre", read.Value.FileUnits[0], StringComparison.OrdinalIgnoreCase);
        Assert.Empty(read.Diagnostics);
    }
}
