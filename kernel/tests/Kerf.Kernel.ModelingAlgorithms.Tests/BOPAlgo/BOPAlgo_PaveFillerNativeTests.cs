// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Topology;
using System.Globalization;
using System.IO.Compression;
using System.Text;
using Kerf.Kernel.TestHarness;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The data structure after BOPAlgo_PaveFiller against native OCCT's, recorded once by tools/pfrec (decision 785) on
/// the boolean group's simple scripts (every tenth also with a fuzzy value), on primitive solids at pseudo-random
/// placements and on data/occ shapes against moved copies, a box and each other, each filled in the default
/// (destructive) mode and non-destructively.
/// </summary>
/// <remarks>
/// The recording holds each case's arguments as BRep text, which both sides read back before filling, so both fill the
/// same bits. Native's dump (<see cref="PaveFillerDump"/>, written the same way by the recorder) is compared line by
/// line with the port's. The non-destructive mode is run on frozen arguments (frozen implies locked, and the filler
/// turns non-destructive by itself, decision 577), and on every fourth case also on unfrozen arguments with
/// <c>SetNonDestructive(true)</c>.
/// </remarks>
public class BOPAlgo_PaveFillerNativeTests(ITestOutputHelper output)
{
    // Kerf's differences from native's recording, each written down by the hash of its text (KnownDifferences,
    // decision 2994), with its cause
    private static readonly Dictionary<string, string> Known = new(StringComparer.Ordinal)
    {
        // case 262 bopfuse_simple/ZA4 mode 0 line 279: native ee 4 38 51 7 4014f1a69bbef6d8 4014f1a6f1d13730 r2:
        // 3fd76cf2d45bcc9c 3fd76cf8d75c84d3 vp 4014f1a6c638d053 3fd76cf5d0b09a6a port ee 4 38 51 7 4014f1a69bbef6d8
        // 4014f1a6f1d13730 r2: 3fd76cf2d45bcc9d 3fd76cf8d75c84d3 vp 4014f1a6c638d053 3fd76cf5d0b09a6a
        ["02C1C66390FFE276"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case 262 bopfuse_simple/ZA4 mode 0 line 279:",
        // case 262 bopfuse_simple/ZA4 mode 1 line 285: native ee 4 38 53 7 4014f1a69bbef6d8 4014f1a6f1d13730 r2:
        // 3fd76cf2d45bcc9c 3fd76cf8d75c84d3 vp 4014f1a6c638d053 3fd76cf5d0b09a6a port ee 4 38 53 7 4014f1a69bbef6d8
        // 4014f1a6f1d13730 r2: 3fd76cf2d45bcc9d 3fd76cf8d75c84d3 vp 4014f1a6c638d053 3fd76cf5d0b09a6a
        ["3387C529DA03680D"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case 262 bopfuse_simple/ZA4 mode 1 line 285:",
        // case 274 bopfuse_simple/ZB6 mode 0 line 256: native ee 8 37 52 7 4014f1a69bbef6d8 4014f1a6f1d13730 r2:
        // 3fd76cf2d45bcc9c 3fd76cf8d75c84d3 vp 4014f1a6c638d053 3fd76cf5d0b09a6a port ee 8 37 52 7 4014f1a69bbef6d8
        // 4014f1a6f1d13730 r2: 3fd76cf2d45bcc9d 3fd76cf8d75c84d3 vp 4014f1a6c638d053 3fd76cf5d0b09a6a
        ["1B7054B5C5BA7ECD"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case 274 bopfuse_simple/ZB6 mode 0 line 256:",
        // case 274 bopfuse_simple/ZB6 mode 1 line 258: native ee 8 37 53 7 4014f1a69bbef6d8 4014f1a6f1d13730 r2:
        // 3fd76cf2d45bcc9c 3fd76cf8d75c84d3 vp 4014f1a6c638d053 3fd76cf5d0b09a6a port ee 8 37 53 7 4014f1a69bbef6d8
        // 4014f1a6f1d13730 r2: 3fd76cf2d45bcc9d 3fd76cf8d75c84d3 vp 4014f1a6c638d053 3fd76cf5d0b09a6a
        ["8D202D8FEA1F9496"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case 274 bopfuse_simple/ZB6 mode 1 line 258:",
        // case 350 bopfuse_simple/ZJ3 mode 0 line 52: native ee 6 19 22 7 400c39107c887e5a 400c39111517a2c9 r2:
        // 401c0d3909cda4bb 401c0d3912ce8e34 vp 400c3910c8d0162c 401c0d390e4e1a23 port ee 6 19 22 7 400c39107c887e28
        // 400c39111517a2fd r2: 401c0d3909cda4bb 401c0d3912ce8e34 vp 400c3910c8d0162c 401c0d390e4e1a23
        ["DDE1A4C5591740F2"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case 350 bopfuse_simple/ZJ3 mode 0 line 52:",
        // case 350 bopfuse_simple/ZJ3 mode 1 line 52: native ee 6 19 22 7 400c39107c887e5a 400c39111517a2c9 r2:
        // 401c0d3909cda4bb 401c0d3912ce8e34 vp 400c3910c8d0162c 401c0d390e4e1a23 port ee 6 19 22 7 400c39107c887e28
        // 400c39111517a2fd r2: 401c0d3909cda4bb 401c0d3912ce8e34 vp 400c3910c8d0162c 401c0d390e4e1a23
        ["9C8AC37CBFC2351A"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case 350 bopfuse_simple/ZJ3 mode 1 line 52:",
        // case 440 occ/CrankArm.brep-shift mode 0 line 1864: native c 3e8243b5a37ca1a7 3e88f9b24a2bcd79 tv b 3fa4dbe78fd571c4
        // 3ff1862c4d08fbfd 4065e62110dbab9e 3fda967ebbfb7f80 c058bf9a5248527c 4065356e885fb12d 402222f42749ef7b
        // c058bf9a5248527c pbs [-1 1046 695 3fdc66c66efcf0d3 693 3fe14c287c11820f] port c 3e8243b5a37ca1a7 3e88f9b24a2bcd79 tv
        // b 3fa4dbe78fd571c4 3ff1862c4d090366 4065e62110dbab9e 3fda967ebbfb7f80 c058bf9a5248527c 4065356e885fb0a6
        // 402222f42749f3cf c058bf9a5248527c pbs [-1 1046 695 3fdc66c66efcf0d3 693 3fe14c287c11820f]
        ["9F902A3C908F40F5"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case 440 occ/CrankArm.brep-shift mode 0 line 1864:",
        // case 440 occ/CrankArm.brep-shift mode 1 line 1749: native c 3e8243b5a37ca1a7 3e88f9b24a2bcd79 tv b 3fa4dbe78fd571c4
        // 3ff1862c4d08fbfd 4065e62110dbab9e 3fda967ebbfb7f80 c058bf9a5248527c 4065356e885fb12d 402222f42749ef7b
        // c058bf9a5248527c pbs [-1 1046 695 3fdc66c66efcf0d3 693 3fe14c287c11820f] port c 3e8243b5a37ca1a7 3e88f9b24a2bcd79 tv
        // b 3fa4dbe78fd571c4 3ff1862c4d090366 4065e62110dbab9e 3fda967ebbfb7f80 c058bf9a5248527c 4065356e885fb0a6
        // 402222f42749f3cf c058bf9a5248527c pbs [-1 1046 695 3fdc66c66efcf0d3 693 3fe14c287c11820f]
        ["BB6AAF033A42D2AE"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case 440 occ/CrankArm.brep-shift mode 1 line 1749:",
        // case 441 occ/CrankArm.brep-box mode 0 line 584: native c 3e88f9b24a2bcd79 3e900a2c97435337 tv b 40ba85166b950945
        // 40ba8c4c5ba9a023 405c2f085fa6086c 400c52306e0e9000 c05bee41c99cfe5a 405c2f085fa6086c c00d5d5036a86000
        // c05bee41c99cfe5a pbs [-1 433 382 40ba871db648334b 383 40ba8a2f22eefe79] port c 3e88f9b24a2bcd79 3e900a2c97435337 tv
        // b 40ba85166b950943 40ba8c4c5ba9a023 405c2f085fa6086c 400c52306e0ea000 c05bee41c99cfe5a 405c2f085fa6086c
        // c00d5d5036a86000 c05bee41c99cfe5a pbs [-1 433 382 40ba871db648334b 383 40ba8a2f22eefe79]
        ["B55842EC4C5B2A3A"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case 441 occ/CrankArm.brep-box mode 0 line 584:",
        // case 441 occ/CrankArm.brep-box mode 1 line 568: native c 3e88f9b24a2bcd79 3e900a2c97435337 tv b 40ba85166b950945
        // 40ba8c4c5ba9a023 405c2f085fa6086c 400c52306e0e9000 c05bee41c99cfe5a 405c2f085fa6086c c00d5d5036a86000
        // c05bee41c99cfe5a pbs [-1 433 382 40ba871db648334b 383 40ba8a2f22eefe79] port c 3e88f9b24a2bcd79 3e900a2c97435337 tv
        // b 40ba85166b950943 40ba8c4c5ba9a023 405c2f085fa6086c 400c52306e0ea000 c05bee41c99cfe5a 405c2f085fa6086c
        // c00d5d5036a86000 c05bee41c99cfe5a pbs [-1 433 382 40ba871db648334b 383 40ba8a2f22eefe79]
        ["79BAD940C9BD039B"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): case 441 occ/CrankArm.brep-box mode 1 line 568:",
        // case 454 occ/Pump_Nut.brep-turn mode 0 line 1800: pave block 149's end vertex 483 becomes 484 at 4.27 for 4.44: an
        // edge/face touch native's curve/surface extrema missed (lane GCS's nearer pairs) splits the edge there
        ["FDE1E7B662F35533"] = "lane GCS's nearer pairs (fix/extcs-far-feet): case 454 occ/Pump_Nut.brep-turn mode 0 line 1800:",
        // case 454 occ/Pump_Nut.brep-turn mode 1 line 1752: the same as mode 0's
        ["23BC1B3D8FF83975"] = "lane GCS's nearer pairs (fix/extcs-far-feet): case 454 occ/Pump_Nut.brep-turn mode 1 line 1752:",
        // case 451 occ/Ball.brep-turn mode 0 line 271:: the curve/surface extrema's nearer pair (lane GCS)
        ["C371FE417E4D6440"] = "lane GCS's nearer pairs (fix/extcs-far-feet): case 451 occ/Ball.brep-turn mode 0 line 271:",
        // case 451 occ/Ball.brep-turn mode 1 line 271:: the curve/surface extrema's nearer pair (lane GCS)
        ["6E41E9E59904B9A1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): case 451 occ/Ball.brep-turn mode 1 line 271:",
        // case 425 random/box-cone-1 mode 0 line 59: native s 55 7 0 sub tol 3e825deafba5e6a2 p bfe56001cb47d2e6 3feccc1f28494e7f
        // bfdc747d4c2c5c9c port s 55 7 0 sub tol 3e8262f819128994 p bfe56001cb47d2e6 3feccc1f28494e7f bfdc747d4c2c5c9c: the end
        // vertex of a section edge OCCT states 1.36844e-7 and which lies 1.36854e-7 from the plane; the edge (line 77) and the
        // curve (line 179) state 1.36991e-7 too (Case_425_differs_in_one_section_edges_tolerance_alone)
        ["5B94A4415FC661E9"] = "lane KMU's covered section tolerances (fix/understated-made-tolerances): case 425 random/box-cone-1 mode 0 line 59:",
        // case 425 random/box-cone-1 mode 1 line 59: native s 55 7 0 sub tol 3e825deafba5e6a2 p bfe56001cb47d2e6 3feccc1f28494e7f
        // bfdc747d4c2c5c9c port s 55 7 0 sub tol 3e8262f819128994 p bfe56001cb47d2e6 3feccc1f28494e7f bfdc747d4c2c5c9c: the end
        // vertex of a section edge OCCT states 1.36844e-7 and which lies 1.36854e-7 from the plane; the edge (line 77) and the
        // curve (line 179) state 1.36991e-7 too (Case_425_differs_in_one_section_edges_tolerance_alone)
        ["C96CA36A89C0BDC0"] = "lane KMU's covered section tolerances (fix/understated-made-tolerances): case 425 random/box-cone-1 mode 1 line 59:",
    };

    internal sealed record Case(int Id, string Name, string ShapesText, double Fuzzy, string[] Native);

    internal static readonly Lazy<List<Case>> Cases = new(ReadCases);

    private static List<Case> ReadCases()
    {
        using Stream aRes = typeof(BOPAlgo_PaveFillerNativeTests).Assembly
                                .GetManifestResourceStream("BOPAlgo.PaveFillerRecordings.txt.gz")!;
        using GZipStream aZip = new(aRes, CompressionMode.Decompress);
        using StreamReader aReader = new(aZip, Encoding.Latin1);
        string aText = aReader.ReadToEnd();
        List<Case> aCases = [];
        int aPos = 0;
        string NextLine()
        {
            int anEnd = aText.IndexOf('\n', aPos);
            string aLine = aText[aPos..anEnd];
            aPos = anEnd + 1;
            return aLine;
        }
        while (aPos < aText.Length)
        {
            string[] aHead = NextLine().Split(' ');
            Assert.Equal("case", aHead[0]);
            string aShapesLine = NextLine();
            Assert.StartsWith("shapes ", aShapesLine);
            int aLength = int.Parse(aShapesLine[7..], CultureInfo.InvariantCulture);
            string aShapes = aText.Substring(aPos, aLength);
            aPos += aLength + 1;
            double aFuzzy = 0.0;
            if (aText.AsSpan(aPos).StartsWith("fuzzy "))
            {
                aFuzzy = BitConverter.Int64BitsToDouble(long.Parse(NextLine()[6..], NumberStyles.HexNumber, CultureInfo.InvariantCulture));
            }
            string[] aModes = new string[2];
            for (int m = 0; m < 2; ++m)
            {
                Assert.Equal("mode " + m, NextLine());
                StringBuilder aB = new();
                for (string aLine = NextLine(); aLine != "end"; aLine = NextLine())
                {
                    aB.Append(aLine).Append('\n');
                }
                aModes[m] = aB.ToString();
            }
            aCases.Add(new Case(int.Parse(aHead[1], CultureInfo.InvariantCulture), aHead[2], aShapes, aFuzzy, aModes));
        }
        return aCases;
    }

    internal static NCollection_List<Shape> Arguments(Case theCase, bool theFreeze)
    {
        // BRepTools.Read publishes frozen shapes; the destructive mode runs on an unfrozen exact copy
        BrepTools.Read(out Shape aShape, new StringReader(theCase.ShapesText));
        if (!theFreeze)
        {
            aShape = TestCopies.ExactCopyForWrite(aShape, out _);
        }
        NCollection_List<Shape> aLS = new();
        for (Iterator anIt = new(aShape); anIt.More(); anIt.Next())
        {
            Shape anArg = anIt.Value();
            aLS.Append(anArg);
        }
        return aLS;
    }

    private static string Alerts(Report theReport, Gravity theGravity)
    {
        StringBuilder aB = new();
        foreach (Alert anAlert in theReport.GetAlerts(theGravity))
        {
            aB.Append(' ').Append(anAlert.GetMessageKey());
        }
        return aB.ToString();
    }

    /// <summary>The port's record of a run, as the recorder writes native's.</summary>
    internal static string Run(NCollection_List<Shape> theArgs, bool theNonDestructive, bool theParallel = false,
                               double theFuzzy = 0.0)
    {
        PaveFiller aPF = new();
        aPF.SetArguments(theArgs);
        aPF.SetNonDestructive(theNonDestructive);
        aPF.SetRunParallel(theParallel);
        if (theFuzzy > 0.0)
        {
            aPF.SetFuzzyValue(theFuzzy);
        }
        try
        {
            aPF.Perform();
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return "throws\n";
        }
        string anOutcome = "errors" + Alerts(aPF.GetReport(), Gravity.Fail) + "\nwarnings"
                           + Alerts(aPF.GetReport(), Gravity.Warning) + "\n";
        return anOutcome + (aPF.PDS() is { } aDS ? PaveFillerDump.Write(aDS) : "");
    }

    // Cases whose records differ from native's by rounding where Kerf's answer is the right one, with the most each number may
    // move. bopfuse_simple/ZN2: one of the cones' apexes lies on the other, and the trigonometric quartic there,
    // 256 x^4 + 192 x^2 - 1.4e-14, has roots +/-8.6e-9; native finds 8.6e-9 and 0, Kerf both (decision 2197), which moves the
    // two section curves' points and p-curves by 3e-13 at most, as far from the cones as native's.
    private static readonly Dictionary<int, double> s_roundedAway = new() { [389] = 1e-12 };

    /// <summary>The port's record is native's, or differs only where <see cref="s_roundedAway"/> allows.</summary>
    private static bool IsNative(Case theCase, int theMode, string thePort)
    {
        string aNative = theCase.Native[theMode];
        if (aNative == thePort)
        {
            return true;
        }
        if (!s_roundedAway.TryGetValue(theCase.Id, out double aReach))
        {
            return false;
        }
        string[] aN = aNative.Split('\n'), aP = thePort.Split('\n');
        if (aN.Length != aP.Length)
        {
            return false;
        }
        for (int i = 0; i < aN.Length; ++i)
        {
            string[] aTN = aN[i].Split(' '), aTP = aP[i].Split(' ');
            if (aTN.Length != aTP.Length)
            {
                return false;
            }
            for (int j = 0; j < aTN.Length; ++j)
            {
                if (aTN[j] == aTP[j])
                {
                    continue;
                }
                if (aTN[j].Length != 16 || aTP[j].Length != 16
                    || !long.TryParse(aTN[j], NumberStyles.HexNumber, CultureInfo.InvariantCulture, out long aBN)
                    || !long.TryParse(aTP[j], NumberStyles.HexNumber, CultureInfo.InvariantCulture, out long aBP)
                    || Math.Abs(BitConverter.Int64BitsToDouble(aBN) - BitConverter.Int64BitsToDouble(aBP)) > aReach)
                {
                    return false;
                }
            }
        }
        return true;
    }

    private static string FirstDifference(string theNative, string thePort)
    {
        string[] aN = theNative.Split('\n'), aP = thePort.Split('\n');
        for (int i = 0; i < Math.Max(aN.Length, aP.Length); ++i)
        {
            string aLN = i < aN.Length ? aN[i] : "<end>", aLP = i < aP.Length ? aP[i] : "<end>";
            if (aLN != aLP)
            {
                return $"line {i + 1}:\n    native {aLN}\n    port   {aLP}";
            }
        }
        return "";
    }

    [Fact]
    public void DataStructure_AsNative()
    {
        List<Case> aCases = Cases.Value;
        int aRuns = 0, anIdentical = 0;
        List<string> aDiffs = [];
        foreach (Case aCase in aCases)
        {
            for (int m = 0; m < 2; ++m)
            {
                string aPort = Run(Arguments(aCase, m == 1), false, false, aCase.Fuzzy);
                ++aRuns;
                if (IsNative(aCase, m, aPort))
                {
                    ++anIdentical;
                }
                else
                {
                    aDiffs.Add($"case {aCase.Id} {aCase.Name} mode {m} {FirstDifference(aCase.Native[m], aPort)}");
                }
                if (m == 1 && aCase.Id % 4 == 0)
                {
                    // unfrozen arguments, the mode set explicitly: the same result
                    Assert.Equal(aPort, Run(Arguments(aCase, false), true, false, aCase.Fuzzy));
                }
            }
        }
        output.WriteLine($"{anIdentical} of {aRuns} runs identical to native ({aCases.Count} cases)");
        foreach (string aD in aDiffs)
        {
            output.WriteLine(aD);
        }
        KnownDifferences.Check(output, aDiffs, Known);
    }

    /// <summary>
    /// Case 425's difference is one section edge's tolerance, on its curve, on the edge and on the end vertex it raises: those
    /// three figures differ from native's and nothing else in the record, and with the section's tolerance stated as OCCT's
    /// search finds it the whole record is native's.
    /// </summary>
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    public void Case_425_differs_in_one_section_edges_tolerance_alone(int theMode)
    {
        Case aCase = Cases.Value.Single(c => c.Id == 425);
        using (global::Kerf.Engine.Approximation.SameParameterDeviation.NativeScope())
        {
            Assert.Equal(aCase.Native[theMode], Run(Arguments(aCase, theMode == 1), false, false, aCase.Fuzzy));
        }
        string[] aN = aCase.Native[theMode].Split('\n'), aP = Run(Arguments(aCase, theMode == 1), false, false, aCase.Fuzzy).Split('\n');
        Assert.Equal(aN.Length, aP.Length);
        List<string> aMoved = [];
        for (int i = 0; i < aN.Length; ++i)
        {
            string[] aTN = aN[i].Split(' '), aTP = aP[i].Split(' ');
            Assert.Equal(aTN.Length, aTP.Length);
            for (int j = 0; j < aTN.Length; ++j)
            {
                if (aTN[j] != aTP[j])
                {
                    aMoved.Add($"{i + 1}: {aTN[j]} {aTP[j]}");
                }
            }
        }
        Assert.Equal(["59: 3e825deafba5e6a2 3e8262f819128994", "77: 3e825deafaabf911 3e8262f818189c03", "179: 3e825deafaabf911 3e8262f818189c03"],
                     aMoved);
    }

    private static string Text(NCollection_List<Shape> theArgs)
    {
        StringBuilder aB = new();
        foreach (Shape aS in theArgs)
        {
            using StringWriter aW = new();
            BrepTools.Write(aS, aW);
            aB.Append(aW.ToString());
        }
        return aB.ToString();
    }

    /// <summary>
    /// Serial = parallel (decision 580): every recorded case filled with the parallel flag, serially and at two
    /// degrees of parallelism (2 and the processor count), gives the serial run's record, which is native's.
    /// </summary>
    [Fact]
    public void SerialEqualsParallel()
    {
        List<string> aDiffs = [];
        foreach (Case aCase in Cases.Value)
        {
            string aReference = DeterminismHarness.AssertSerialEqualsParallel(
                () => Run(Arguments(aCase, false), false, true, aCase.Fuzzy), 1, 2, Environment.ProcessorCount);
            if (!IsNative(aCase, 0, aReference))
            {
                aDiffs.Add($"case {aCase.Id} {aCase.Name} mode 0 {FirstDifference(aCase.Native[0], aReference)}");
            }
        }
        KnownDifferences.Check(output, aDiffs, Known, k => k.Contains(" mode 0 ", StringComparison.Ordinal));
    }

    /// <summary>
    /// Non-destructive mode writes nothing into the arguments: unfrozen arguments with <c>SetNonDestructive(true)</c>
    /// keep their BRep text, and frozen ones (which throw at any write) give native's non-destructive record.
    /// </summary>
    [Fact]
    public void NonDestructive_ArgumentsUnchanged()
    {
        List<string> aDiffs = [];
        foreach (Case aCase in Cases.Value)
        {
            NCollection_List<Shape> anArgs = Arguments(aCase, false);
            string aBefore = Text(anArgs);
            string aPort = Run(anArgs, true, false, aCase.Fuzzy);
            if (!IsNative(aCase, 1, aPort))
            {
                aDiffs.Add($"case {aCase.Id} {aCase.Name} mode 1 {FirstDifference(aCase.Native[1], aPort)}");
            }
            Assert.Equal(aBefore, Text(anArgs));
        }
        KnownDifferences.Check(output, aDiffs, Known, k => k.Contains(" mode 1 ", StringComparison.Ordinal));
    }

    /// <summary>The destructive mode does write into unfrozen arguments where native does (tolerances, p-curves).</summary>
    [Fact]
    public void Destructive_WritesUnfrozenArguments()
    {
        int aChanged = 0;
        foreach (Case aCase in Cases.Value.Take(100))
        {
            NCollection_List<Shape> anArgs = Arguments(aCase, false);
            string aBefore = Text(anArgs);
            Run(anArgs, false, false, aCase.Fuzzy);
            aChanged += aBefore != Text(anArgs) ? 1 : 0;
        }
        output.WriteLine($"{aChanged} of 100 cases changed their arguments in the destructive mode");
        Assert.True(aChanged > 0);
    }

    /// <summary>
    /// A debugging aid, idle unless <c>PFREC_CASE</c> (case ids, comma-separated) and <c>PFREC_OUT</c> (a directory) are
    /// set: writes native's and the port's records of those cases, both modes, for a diff.
    /// </summary>
    [Fact]
    public void Debug_WriteCase()
    {
        string? anId = Environment.GetEnvironmentVariable("PFREC_CASE");
        string? aDir = Environment.GetEnvironmentVariable("PFREC_OUT");
        if (anId is null || aDir is null)
        {
            return;
        }
        foreach (string aOne in anId.Split(','))
        {
            Case aCase = Cases.Value.Single(c => c.Id == int.Parse(aOne, CultureInfo.InvariantCulture));
            for (int m = 0; m < 2; ++m)
            {
                File.WriteAllText(Path.Combine(aDir, $"c{aOne}m{m}.native.txt"), aCase.Native[m]);
                File.WriteAllText(Path.Combine(aDir, $"c{aOne}m{m}.port.txt"), Run(Arguments(aCase, m == 1), false, false, aCase.Fuzzy));
            }
        }
    }
}
