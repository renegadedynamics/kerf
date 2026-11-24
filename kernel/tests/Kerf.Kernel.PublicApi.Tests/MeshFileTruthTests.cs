// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using Kerf.Exchange;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Swarf's requests 39 and 40 (decisions 4704 and 4705): a binary STL is read as binary whatever its first bytes, a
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
        Result<ShapeMesh> read = Stl.Read(new MemoryStream(data));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(12 * n * n, read.Value.TriangleCount);
        Assert.Equal(6 * n * n + 2, read.Value.NodeCount); // the grid's points, joined where the faces meet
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
        Result<ShapeMesh> read = Stl.Read(new MemoryStream(data));
        Assert.False(read.IsSuccess);
        Assert.Equal(Stl.NotFinite, read.Error!.Code);
        Assert.True(read.Error.TryGetValue("triangle", out double triangle));
        Assert.Equal(7, triangle);
    }

    [Theory]
    [InlineData("nan")]
    [InlineData("inf")]
    [InlineData("1e999")]
    public void A_text_corner_that_isnt_finite_is_refused_with_a_code(string bad)
    {
        string text = "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n"
                      + $"facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 {bad}\nvertex 1 1 0\nendloop\nendfacet\nendsolid t\n";
        Result<ShapeMesh> read = Stl.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)));
        Assert.False(read.IsSuccess);
        Assert.Equal(Stl.NotFinite, read.Error!.Code);
        Assert.True(read.Error.TryGetValue("triangle", out double triangle));
        Assert.Equal(1, triangle);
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
        string text = StepText(new StepWriteOptions { Unit = LengthUnit.Millimetre, FileUnit = LengthUnit.Inch });
        Assert.Contains("INCH", text, StringComparison.Ordinal);
        Result<ModelNode> read = Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(Fixtures.Box().IntegrateVolume(), read.Value.ToShape().IntegrateVolume(), 1e-6);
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
