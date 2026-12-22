// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.IO.Compression;
using System.Reflection;
using System.Text;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// HLR's data model against native OCCT: tools/hlrrec (data.cpp) records, with Kerf.Modeling's OCCT V8_0_1 (HLR is not
/// bound), HLRTopoBRep's outlining (the internal outlines, outlines and isolines of each face, the splits of the edges,
/// every new edge's vertices, parameters, pcurve and points), HLRBRep_Data after <c>Update</c> (each edge's flags,
/// vertices, min-max box, status and projected curve; each face's flags, size, wires and boxes), and the hider's walk
/// over the data without hiding (the edges each hiding face may hide, their interferences with its boundary sorted and
/// merged by HLRBRep_EdgeIList, the vertex lists, the hiding levels and the classifications): on a cylinder, a torus,
/// a box, a sphere and a cone in seven views and a perspective, and on the hlr group's shapes in the views their
/// tests use. <see cref="HlrDataRecorder"/> makes the same calls on the port; the texts are compared case by case.
/// </summary>
public class HLRBRepDataNativeTests
{
    // Kerf's differences from native's recording, each written down by the hash of its text (KnownDifferences,
    // decision 2994), with its cause
    private static readonly Dictionary<string, string> Known = new(StringComparer.Ordinal)
    {
        // 173 lines of the case differ, 694 values in all, each by at most 960 units in the last place (its bits written
        // in hex); the first, whole: case hlrdata bspline-clone2 axo, line 38: native spl 0 0 c01c000000000000
        // 407d100000000000 4043000000000000 3e7ad8a287dbf60d 1 c01c000000000000 407d100000000000 403f8000000003e5
        // 3e7ad7f29abcaf48 c044c00000000000 c0418000000001f2 c044c00000000000 c0418000000001f2 1 c044c00000000000
        // c0418000000001f2 404c800000000000 4022000000000000 404a73d70a3d71de 4022000000000000 40494000000001f2
        // 4022000000000000 c01c000000000000 407d100000000000 4043000000000000 c01c000000000000 407d100000000000
        // 4040f3d70a3d71de c01c000000000000 407d100000000000 403f8000000003e4 port spl 0 0 c01c000000000000
        // 407d100000000000 4043000000000000 3e7ad8a287dbf60d 1 c01c000000000000 407d100000000000 403f8000000003e6
        // 3e7ad7f29abcaf48 c044c00000000000 c0418000000001f3 c044c00000000000 c0418000000001f3 1 c044c00000000000
        // c0418000000001f3 404c800000000000 4022000000000000 404a73d70a3d71de 4022000000000000 40494000000001f3
        // 4022000000000000 c01c000000000000 407d100000000000 4043000000000000 c01c000000000000 407d100000000000
        // 4040f3d70a3d71de c01c000000000000 407d100000000000 403f8000000003e6
        ["24E908F2275D2E5D"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case hlrdata bspline-clone2 axo, line 38:",
        // The one B-spline face of bug32747 has its type, 6 (GeomAbs_BSplineSurface), where 8.0.1 gave 10 (OtherSurface);
        // every other value of the case, its hiding's included, is native's to the bit. The whole difference: case
        // hlrdata bug32747 front, line 52: native fdata 1 1 0 0 0 1 0 1 1 0 0 0 0 0 0 10 4d03f03322c7ba80 33d6bf95 port
        // fdata 1 1 0 0 0 1 0 1 1 0 0 0 0 0 0 6 4d03f03322c7ba80 33d6bf95
        ["9382EBF99E07112D"] = "upstream's ec0167b409 (lane HLR, decisions.d/hlr.md): a B-spline face keeps its type: case hlrdata bug32747 front, line 52:",
    };

    private static readonly Lazy<Dictionary<string, List<string>>> theRecording = new(Load);

    private static string Metadata(string theKey) =>
        typeof(HLRBRepDataNativeTests).Assembly.GetCustomAttributes<AssemblyMetadataAttribute>()
            .Single(a => a.Key == theKey).Value.InThisCheckout()!;

    private static Dictionary<string, List<string>> Load()
    {
        using Stream aRes = typeof(HLRBRepDataNativeTests).Assembly.GetManifestResourceStream("HLRBRep.hlrdata.txt.gz")
                            ?? throw new InvalidOperationException("HLRBRep.hlrdata.txt.gz");
        using GZipStream aGz = new(aRes, CompressionMode.Decompress);
        using StreamReader aReader = new(aGz, Encoding.ASCII);
        return BlendFuncNativeTests.Split(aReader.ReadToEnd());
    }

    private static void Compare(string thePortText, int theExpectedCases)
    {
        Dictionary<string, List<string>> aPort = BlendFuncNativeTests.Split(thePortText);
        Dictionary<string, List<string>> aNative = theRecording.Value;
        Assert.Equal(theExpectedCases, aPort.Count);
        List<string> aDiffs = [];
        foreach ((string aKey, List<string> aPortLines) in aPort)
        {
            Assert.True(aNative.TryGetValue(aKey, out List<string>? aNativeLines), aKey);
            // every line that differs, so that a known difference is written down whole (decision 2994)
            int n = Math.Max(aNativeLines!.Count, aPortLines.Count);
            var aCase = new StringBuilder();
            for (int i = 0; i < n; i++)
            {
                string aN = i < aNativeLines.Count ? aNativeLines[i] : "<none>";
                string aP = i < aPortLines.Count ? aPortLines[i] : "<none>";
                if (aN != aP)
                {
                    aCase.Append(aCase.Length == 0 ? $"{aKey}, line {i + 1}:" : $"\nline {i + 1}:").Append($"\n native {aN}\n port   {aP}");
                }
            }
            if (aCase.Length > 0)
            {
                aDiffs.Add(aCase.ToString());
            }
        }

        KnownDifferences.Check(null, aDiffs, Known, k => aPort.Keys.Any(c => k.Contains($": {c},", StringComparison.Ordinal)));
    }

    [Fact]
    public void Recording_HasEveryCase()
    {
        Assert.Equal(52, theRecording.Value.Count);
        Assert.DoesNotContain(theRecording.Value.Values, l => l.Contains("exception"));
    }

    [Fact]
    public void Primitives_MatchNativeBitForBit()
    {
        HlrDataRecorder aRec = new(Metadata("OcctTestDataDir"));
        aRec.RecPrimitives();
        Compare(aRec.Text, 40);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(6)]
    public void BSplineClone_MatchesNativeBitForBit(int theView)
    {
        HlrDataRecorder aRec = new(Metadata("OcctTestDataDir"));
        aRec.RecBSplineClone(theView);
        Compare(aRec.Text, 1);
    }

    [Fact]
    public void OtherShapes_MatchNativeBitForBit()
    {
        HlrDataRecorder aRec = new(Metadata("OcctTestDataDir"));
        aRec.RecOthers();
        Compare(aRec.Text, 5);
    }
}
