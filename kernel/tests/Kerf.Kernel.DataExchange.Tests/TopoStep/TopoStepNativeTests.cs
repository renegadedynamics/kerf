// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Exchange.Step.Data;
using Kerf.Engine.Exchange.Step.Parser;
using Kerf.Engine.Topology.Tools;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.DataExchange.Tests.TopoStep;

/// <summary>
/// StepToTopoDS and TopoDSToStep against native OCCT's (tools/toporec, unit 8E): every shape representation item of
/// the corpus's STEP files translated into a BRep (its text hashed), and data/occ's shapes converted into STEP entities
/// (their written lines hashed), with the default factors and with inches and degrees.
/// </summary>
[Collection(ProcessWideMessages.Name)]
public sealed class TopoStepNativeTests(ITestOutputHelper output)
{
    private sealed record Block(string Name, bool ReadFail, List<string> Lines);

    private static List<Block> Recording(string theResource)
    {
        using StreamReader aReader = StepDataDump.Resource(theResource);
        var aBlocks = new List<Block>();
        for (string? aLine = aReader.ReadLine(); aLine is not null; aLine = aReader.ReadLine())
        {
            if (aLine.StartsWith("FILE ", StringComparison.Ordinal))
            {
                aBlocks.Add(new Block(aLine[5..], false, []));
            }
            else if (aLine == "READFAIL")
            {
                aBlocks[^1] = aBlocks[^1] with { ReadFail = true };
            }
            else
            {
                aBlocks[^1].Lines.Add(aLine);
            }
        }

        return aBlocks;
    }

    /// <summary>The differences between native's lines and the port's, keyed by the line's head (its first fields).</summary>
    private static IEnumerable<(string Native, string Port)> Diffs(List<string> theNative, List<string> thePort)
    {
        for (int i = 0; i < Math.Max(theNative.Count, thePort.Count); i++)
        {
            string aN = i < theNative.Count ? theNative[i] : "(none)", aP = i < thePort.Count ? thePort[i] : "(none)";
            if (aN != aP)
            {
                yield return (aN, aP);
            }
        }
    }

    // A conversion in inches and degrees ("C op i in count hash ...") whose text writes a cone, with native's count
    private static bool IsConeInDegrees(string theNative, string thePort, List<string> theDump)
    {
        string[] aN = theNative.Split(' '), aP = thePort.Split(' ');
        if (aN.Length < 6 || aP.Length < 6 || aP[3] != "in" || aN[4] != aP[4] || aN[1] != aP[1] || aN[2] != aP[2])
        {
            return false;
        }
        int aStart = theDump.IndexOf($"C {aP[1]} {aP[2]} in");
        if (aStart < 0)
        {
            return false;
        }
        for (int i = aStart + 1; i < theDump.Count && !theDump[i].StartsWith("C ", StringComparison.Ordinal); i++)
        {
            if (theDump[i].Contains("CONICAL_SURFACE(", StringComparison.Ordinal))
            {
                return true;
            }
        }
        return false;
    }

    // Where the port's texts of a differing file go, for diagnosis (compare with toporec's dump)
    private static string KeepDir()
    {
        string aDir = Path.Combine(Path.GetTempPath(), "toporec-port");
        Directory.CreateDirectory(aDir);
        return aDir;
    }

    private static string Safe(string theName) => theName.Replace('/', '_').Replace(':', '_');

    /// <summary>
    /// The items whose BRep differs from native's, each attributed. (tr9_r1001-ec.stp's solid #12 was, until
    /// ShapeFix_EdgeProjAux put its reversed pcurves into the edge as OCCT does, decision 1263.) Decision 3135: a face one
    /// of whose bounds refers to an entity that isn't in the file is left out, where native makes it of the bounds left
    /// (bug33665.step's #17, whose bound #18 was removed, its whole plane; bug32314_corrupted.stp's #393024, whose loop
    /// is missing an edge).
    /// </summary>
    private static readonly HashSet<string> KnownDifferences = ["testdata/step/bug33665.step 15", "testdata/step/bug32314_corrupted.stp 3510"];

    [Fact]
    public void StepToTopoDS_translates_the_corpus_as_native()
    {
        // The healing at poles and seams as OCCT 8.0.1 has it, so that the native recordings replay (Kerf decisions 2424, 2425,
        // 83701 to 83704). So this doesn't test what a read does with a seam or a vertex loop: Modeling's StepCutBallsTests do
        using IDisposable aNativeHealing = global::Kerf.Engine.Healing.Analysis.NativeHealingAtPoles.Scope();
        StepProtocol aProtocol = TopoStepRecorder.Protocol();
        global::Kerf.Engine.Healing.ShapeAlgo.Init(); // as STEPControl_Controller does natively
        List<Block> aBlocks = Recording("TopoStep.toporec-s2t.txt.gz");
        Assert.Equal(338, aBlocks.Count);
        int aRun = 0, aItems = 0, aSame = 0, aAttributed = 0, aRewound = 0, aRestated = 0;
        var aDiffs = new List<string>();
        foreach (Block aBlock in aBlocks)
        {
            string? aPath = StepFileDump.CorpusPath(aBlock.Name);
            if (aPath is null)
            {
                continue;
            }

            var aModel = new StepModel();
            aModel.SetProtocol(aProtocol);
            int aStatus;
            using (FileStream aStream = File.OpenRead(aPath))
            {
                aStatus = StepFileReader.Read(aPath, aStream, aModel, aProtocol);
            }

            Assert.Equal(aBlock.ReadFail, aStatus != 0);
            if (aStatus != 0)
            {
                continue;
            }

            var aTexts = new Dictionary<int, string>();
            List<string> aPort = TopoStepRecorder.ModelLines(aModel, aTexts);
            aItems += aBlock.Lines.Count;
            var aFileDiffs = Diffs(aBlock.Lines, aPort).ToList();
            HashSet<string>? aRestatedLines = null;
            if (aFileDiffs.Count > 0)
            {
                // Decision 98101: the file translated again with the healing's SameParameter stated as OCCT states it
                using IDisposable aNativeStatement = global::Kerf.Engine.Healing.Fixes.NativeSameParameterStatement.Scope();
                var aRestatedModel = new StepModel();
                aRestatedModel.SetProtocol(aProtocol);
                using (FileStream aStream = File.OpenRead(aPath))
                {
                    StepFileReader.Read(aPath, aStream, aRestatedModel, aProtocol);
                }
                aRestatedLines = [.. TopoStepRecorder.ModelLines(aRestatedModel, new Dictionary<int, string>())];
            }
            aSame += aBlock.Lines.Count - aFileDiffs.Count;
            foreach (var (aN, aP) in aFileDiffs)
            {
                string[] aParts = aP.Split(' ');
                if (aParts.Length > 1 && KnownDifferences.Contains(aBlock.Name + " " + aParts[1]) && aN.Split(' ')[1] == aParts[1])
                {
                    aAttributed++;
                    continue;
                }

                // A strip's and a fan's triangles are wound as their lists are, where OCCT 8.0.1 winds them the other
                // way (decision 2309): such an item is native's once its complex faces' triangles are turned back
                string[] aNative = aN.Split(' ');
                if (aParts.Length == aNative.Length && aParts.Length > 4 && int.TryParse(aParts[1], out int anItem)
                    && aNative.Where((f, k) => k != 3).SequenceEqual(aParts.Where((f, k) => k != 3))
                    && aTexts.TryGetValue(anItem, out string? aPortText)
                    && TopoStepRecorder.WoundAsNative(aModel.Value(anItem)!, aPortText) == aNative[3] + " " + aNative[4])
                {
                    aRewound++;
                    continue;
                }

                if (aRestatedLines is not null && aRestatedLines.Contains(aN))
                {
                    aRestated++;
                    continue;
                }

                aDiffs.Add($"{aBlock.Name}\n  native: {aN}\n  port:   {aP}");
                if (aParts.Length > 1 && int.TryParse(aParts[1], out int aNum) && aTexts.TryGetValue(aNum, out string? aText))
                {
                    File.WriteAllText(Path.Combine(KeepDir(), Safe(aBlock.Name) + "." + aNum + ".brep"), aText);
                }
            }

            aRun++;
        }

        output.WriteLine($"{aRun} of {aBlocks.Count} files compared, {aItems} items, {aSame} identical, {aAttributed} attributed, "
                         + $"{aRewound} native's but for the winding of strips and fans, {aRestated} native's with OCCT's statement of "
                         + $"SameParameter, {aDiffs.Count} different");
        foreach (string aDiff in aDiffs.Take(60))
        {
            output.WriteLine(aDiff);
        }

        Assert.Empty(aDiffs);
        Assert.Equal(aRun == aBlocks.Count ? KnownDifferences.Count : aAttributed, aAttributed);
        Assert.Equal(aRun == aBlocks.Count ? RewoundItems : aRewound, aRewound);
        // Decision 98101: the healing states the curves it keeps by their measure on every knot span, so the items whose
        // translation carries such tolerances, or curves the healing chose by them, differ; each is native's with OCCT's
        // statement
        Assert.Equal(aRun == aBlocks.Count ? RestatedItems : aRestated, aRestated);
    }

    // The corpus's items that are native's only with OCCT's statement of SameParameter (decision 98101)
    private const int RestatedItems = 84;

    // The corpus's items with complex triangulated faces or surface sets, in five of its files (decision 2309)
    private const int RewoundItems = 626;

    /// <summary>
    /// The corpus's complex triangulated faces and surface sets that carry normals (decision 2309): how many of their
    /// strips' and fans' triangles turn the way their nodes' normals point, and how many against. A cube tessellated by
    /// CATIA and two of NIST's test models turn with them, every triangle; one file of annotations, its writer unnamed,
    /// turns against them, every triangle. As OCCT 8.0.1 winds them the two counts of each file change places.
    /// </summary>
    [Theory]
    [InlineData("testdata/step/bug33638.stp", 12, 0)]
    [InlineData("testdata/step/bug29241.stp", 909, 0)]
    [InlineData("testdata/step/nist_ftc_08_asme1_ap242-2.stp", 3370, 0)]
    [InlineData("testdata/step/bug32745_pmi1.stp", 0, 520)]
    public void Strips_and_fans_of_the_corpus_turn_the_way_their_normals_point(string theName, int theWith, int theAgainst)
    {
        string? aPath = StepFileDump.CorpusPath(theName);
        if (aPath is null)
        {
            return; // OCCT's dataset not fetched
        }

        StepProtocol aProtocol = TopoStepRecorder.Protocol();
        var aModel = new StepModel();
        aModel.SetProtocol(aProtocol);
        using (FileStream aStream = File.OpenRead(aPath))
        {
            Assert.Equal(0, StepFileReader.Read(aPath, aStream, aModel, aProtocol));
        }

        Assert.Equal((theWith, theAgainst), TopoStepRecorder.Windings(aModel));
    }

    [Fact]
    public void TopoDSToStep_converts_the_shapes_as_native()
    {
        global::Kerf.Engine.Healing.ShapeAlgo.Init();
        List<Block> aBlocks = Recording("TopoStep.toporec-t2s.txt.gz");
        int aRun = 0, aConv = 0, aSame = 0, anIntended = 0;
        var aDiffs = new List<string>();
        foreach (Block aBlock in aBlocks)
        {
            string? aPath = StepFileDump.CorpusPath(aBlock.Name);
            if (aPath is null)
            {
                continue;
            }

            bool isRead = BrepTools.Read(out Shape aShape, aPath);
            Assert.Equal(aBlock.ReadFail, !isRead);
            if (!isRead)
            {
                continue;
            }

            var aDump = new List<string>();
            List<string> aPort = TopoStepRecorder.ShapeLines(aShape, aDump);
            aConv += aBlock.Lines.Count;
            var aFileDiffs = Diffs(aBlock.Lines, aPort).ToList();
            if (aFileDiffs.Count > 0)
            {
                // Plan 3.2's third level (occt-issues.md, GeomToStep_MakeConicalSurface; Kerf decision 1510): with
                // degrees, OCCT wrote cones' semi-angles in radians, the port in degrees. A conversion in inches and
                // degrees that writes a cone, with as many entities as native's, is taken as intended (GeomToStepTests
                // checks a cone's semi-angle read back in either unit).
                int aBefore = aFileDiffs.Count;
                aFileDiffs = aFileDiffs.Where(d => !IsConeInDegrees(d.Native, d.Port, aDump)).ToList();
                // Decision 1962: native's faceted B-rep of a solid reads the tessellated shell it has just found to be
                // null (EXC); the port's writes the faceted B-rep
                aFileDiffs = aFileDiffs.Where(d => !(d.Native.StartsWith("C fb-solid ", StringComparison.Ordinal) && d.Native.EndsWith(" EXC", StringComparison.Ordinal)
                                                     && d.Port.Contains(" #1 = FACETED_BREP(", StringComparison.Ordinal))).ToList();
                anIntended += aBefore - aFileDiffs.Count;
            }
            aSame += aBlock.Lines.Count - aFileDiffs.Count;
            foreach (var (aN, aP) in aFileDiffs)
            {
                aDiffs.Add($"{aBlock.Name}\n  native: {aN}\n  port:   {aP}");
            }

            if (aFileDiffs.Count > 0)
            {
                File.WriteAllLines(Path.Combine(KeepDir(), Safe(aBlock.Name) + ".txt"), aDump);
            }

            aRun++;
        }

        output.WriteLine($"{aRun} of {aBlocks.Count} shapes compared, {aConv} conversions, {aSame} identical (with {anIntended} "
                         + $"cones' semi-angles in degrees and faceted solids native couldn't write), {aDiffs.Count} different");
        foreach (string aDiff in aDiffs.Take(60))
        {
            output.WriteLine(aDiff);
        }

        Assert.True(aRun >= 30, "data/occ's shapes");
        Assert.Empty(aDiffs);
    }
}
