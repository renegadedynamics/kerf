// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Kernel.DrawLite;
using Xunit.Abstractions;

namespace Kerf.Kernel.DrawLite.Tests;

/// <summary>
/// Unit 7G's offset and draft commands (BRepTest_FeatureCommands' 3D offset commands, BRepTest_DraftAngleCommands,
/// the rolling ball and <c>nproject</c>) on OCCT's corpus: the cases that use them, runnable after the unit and not
/// before, run as OCCT's harness runs them and judged by OCCT's log check.
/// </summary>
public class DrawOffsetDraftCorpusTests(ITestOutputHelper output) : ICorpusTest
{
    private static string TestsDirectory => Path.Combine(DrawResourcesTests.OcctSourceDirectory, "tests");

    /// <summary>The Draw commands of unit 7G.</summary>
    internal static readonly string[] Unit7GCommands =
    [
        "thickshell", "mkoffsetshape", "offsetshape", "offsetcompshape", "offsetparameter", "offsetload", "offsetonface",
        "offsetperform", "offsetshapesimple", "depouille", "ndepouille", "draft", "rollingball", "brollingball",
        "trollingball", "nproject",
    ];

    /// <summary>Draw-lite before unit 7G: without its commands.</summary>
    internal static void Before7G(DrawInterpreter theInterpreter)
    {
        foreach (string aCommand in Unit7GCommands)
        {
            if (theInterpreter.Eval($"info commands {aCommand}").Length > 0)
            {
                theInterpreter.Eval($"rename {aCommand} {{}}");
            }
        }
    }

    private static DrawInterpreter NewInterpreter()
    {
        var anInterpreter = new DrawInterpreter();
        anInterpreter.LoadDrawResources(DrawResourcesTests.ResourcesDirectory);
        return anInterpreter;
    }

    private static IEnumerable<DrawCaseScan> Using7G => SharedCorpus.Scans.Where(s => Unit7GCommands.Any(s.Commands.Contains));

    // a case fails only for an attributed reason
    private static void Check(DrawCaseRun theRun)
        => Assert.True(!theRun.Status.StartsWith("FAILED", StringComparison.Ordinal) || KnownFailures.ContainsKey(theRun.Case.Id)
                       || DrawBooleanCorpusTests.KnownFailures.Contains(theRun.Case.Id)
                       || DrawFilletCorpusTests.KnownFailures.ContainsKey(theRun.Case.Id), $"{theRun.Case.Id}: {theRun.Status}");

    /// <summary>The cases the corpus test runs, those only 7G made runnable, a row each in DrawOffsetDraftCorpusShard*Tests (decision 2082).</summary>
    public static CorpusPlan Corpus { get; } = new(24, () => SharedCorpus.NewlyRunnable(Using7G, Before7G, "OCCTNET_7G_FILTER"), Check);

    [Fact]
    public void Corpus_cases_using_the_offset_and_draft_commands_of_7G_run()
    {
        Assert.True(Directory.Exists(TestsDirectory), $"No OCCT source at {TestsDirectory}: run tools/get-occt.ps1");
        DrawInterpreter aBefore = NewInterpreter();
        Before7G(aBefore);

        List<DrawCaseScan> aScans = [.. Using7G];
        List<DrawTestCase> aRunnable = aScans.Where(s => s.IsRunnable).Select(s => s.Case).ToList();
        var aRunnableBefore = new HashSet<string>(SharedCorpus.RunnableWith(aScans.Select(s => s.Case), aBefore)
                                                        .Select(c => c.Id), StringComparer.Ordinal);
        List<DrawTestCase> aNew = aRunnable.Where(c => !aRunnableBefore.Contains(c.Id)).ToList();
        output.WriteLine($"{aScans.Count} cases use the commands of 7G; runnable before 7G: {aRunnableBefore.Count}, after: {aRunnable.Count}, newly: {aNew.Count}");

        // OCCTNET_7G_FILTER: only the cases whose id contains it (and their logs with OCCTNET_7G_LOG)
        string? aFilter = Environment.GetEnvironmentVariable("OCCTNET_7G_FILTER");
        bool isFiltered = !string.IsNullOrEmpty(aFilter);
        if (isFiltered)
        {
            aNew = aNew.Where(c => c.Id.Contains(aFilter!, StringComparison.Ordinal)).ToList();
        }

        Assert.Equal(aNew, Corpus.Cases);
        List<DrawCaseRun> aRuns = [.. SharedCorpus.RunAll(aNew)];
        aRuns.Sort((x, y) => StringComparer.Ordinal.Compare(x.Case.Id, y.Case.Id));
        output.WriteLine("after 7G: " + string.Join(", ", aRuns.GroupBy(r => r.Status.Split(' ')[0])
                                                              .OrderBy(g => g.Key, StringComparer.Ordinal)
                                                              .Select(g => $"{g.Key} {g.Count()}")));
        output.WriteLine("with data: " + aRuns.Count(r => !r.Status.StartsWith("SKIPPED", StringComparison.Ordinal)));
        foreach (DrawCaseRun aRun in aRuns)
        {
            if (aRun.Status == "OK" || aRun.Status.StartsWith("SKIPPED", StringComparison.Ordinal))
            {
                continue;
            }
            output.WriteLine($"  {aRun.Case.Id}: {aRun.Status}");
            if (!aRun.Passed)
            {
                string[] aLines = aRun.Log.Split('\n');
                string? aLine = aLines.FirstOrDefault(l => l.Contains("rror", StringComparison.Ordinal)
                                                           || l.Contains("xception", StringComparison.Ordinal)
                                                           || l.Contains("Faulty", StringComparison.Ordinal));
                output.WriteLine($"      {aLine ?? aLines.Reverse().Skip(1).FirstOrDefault()}");
                if (Environment.GetEnvironmentVariable("OCCTNET_7G_LOG") is not null)
                {
                    output.WriteLine(aRun.Log);
                }
            }
        }

        output.WriteLine("Commands the other cases using 7G's commands miss (cases):");
        foreach (var aGroup in aScans.Where(s => !s.IsRunnable).SelectMany(s => s.Missing).GroupBy(c => c)
                                     .OrderByDescending(g => g.Count()).Take(15))
        {
            output.WriteLine($"  {aGroup.Key,-20} {aGroup.Count()}");
        }

        if (isFiltered)
        {
            return;
        }

        // unit 7G: 1,687 newly runnable (471 with data): OK 405, BAD 63 (OCCT's TODOs), SKIPPED 1,216 (data not public),
        // FAILED 3, attributed (KnownFailures); 67 cases using the commands still miss others (the viewer, IGES, the
        // feature commands of 7I, blend). With 7I's feature commands merged: 1,696 newly runnable, OK 414, FAILED 3 as before.
        // Unit 7Y: bug5805_3 and _4 pass (decision 1101): OK 416, FAILED 1. Unit 7Q2's view commands: 2 more, SKIPPED
        // (data not public). With 7N3's fillet commands (blend): 1,713 newly runnable, OK 425, FAILED 7 (six draft/angle
        // cases drafting a reconstructed fillet, attributed in DrawFilletCorpusTests.KnownFailures). With unit 8W's exec:
        // 1,714 (bugs/modalg_2/bug22864_1, SKIPPED: data not public). With the straight mitre (decision 5301): OK 422, nine
        // of the cases its mitres move were OK by OCCT's figures (the other eight were OCCT's TODOs), attributed in KnownFailures
        Assert.Equal(1714, aNew.Count);
        Assert.Equal(422, aRuns.Count(r => r.Status.StartsWith("OK", StringComparison.Ordinal)));
        Assert.All(aRuns, Check);
    }

    /// <summary>The corpus cases that fail for an attributed reason (see docs/occt-issues.md, unit 7G).</summary>
    internal static readonly Dictionary<string, string> KnownFailures = new(StringComparer.Ordinal)
    {
        // the progress indicator's output (XProgress), which Draw-lite's commands don't make (decision 954)
        ["bugs/modalg_7/bug32330"] = "progress",
        // Mitred offsets of curved faces are the straight mitre (decision 5301; the owner's decision 9 of 5 December 2026):
        // these cases' figures are OCCT's, which carried each face on round its own curve, or OCCT's broken results; Draw-lite
        // runs the engine unchecked, where the public API checks and refuses what isn't right
        ["offset/faces_type_i/L5"] = "straight mitre (decision 5301, the owner's decision 9): OCCT's figure carries the face on round its own curve: 347.429051, worked out independently, for OCCT's 352.331",
        ["offset/faces_type_i/L3"] = "straight mitre (decision 5301, the owner's decision 9): OCCT's figure carries the face on round its own curve: 330.761 for OCCT's 340.505 (the same prism as L5, two sides open; not worked out independently)",
        ["offset/faces_type_i/F6"] = "straight mitre (decision 5301, the owner's decision 9): OCCT's figure carries the face on round its own curve: 911.719 for OCCT's 925.617 (a pipe of a circle along a Bezier, an end open; not worked out independently)",
        ["offset/faces_type_i/K2"] = "straight mitre (decision 5301): a horn torus' sector, sides open, 2027.71 for OCCT's 838.074; not worked out independently",
        ["offset/faces_type_i/D4"] = "straight mitre (decision 5301): a horn torus' sector, a side open, 2339.6 for OCCT's TODO of 0; not worked out independently",
        ["offset/faces_type_i/J7"] = "straight mitre (decision 5301): a cone's sector, its sides open, 1566.87 and faulty faces for OCCT's TODO of 0",
        ["offset/faces_type_i/C1"] = "straight mitre (decision 5301): a sphere's sector, a side open: not built (OCCT built a faulty shape, its TODO)",
        ["offset/faces_type_i/F1"] = "straight mitre (decision 5301): a revolved profile's quarter eroded, sides open: not built",
        ["offset/faces_type_i/F5"] = "straight mitre (decision 5301): a revolved profile's three quarters eroded, sides open: not built",
        ["offset/shape_type_i/A5"] = "straight mitre (decision 5301): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (result.invalid or offset.mitre-not-straight)",
        ["offset/shape_type_i/A7"] = "straight mitre (decision 5301): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (result.invalid or offset.mitre-not-straight)",
        ["offset/shape_type_i/A9"] = "straight mitre (decision 5301): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (result.invalid or offset.mitre-not-straight)",
        ["offset/shape_type_i/B2"] = "straight mitre (decision 5301): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (result.invalid or offset.mitre-not-straight)",
        ["offset/shape_type_i/B6"] = "straight mitre (decision 5301): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (result.invalid or offset.mitre-not-straight)",
        ["offset/shape_type_i/B8"] = "straight mitre (decision 5301): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (result.invalid or offset.mitre-not-straight)",
        ["offset/shape_type_i/C7"] = "straight mitre (decision 5301): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (result.invalid or offset.mitre-not-straight)",
        ["offset/shape_type_i/D4"] = "straight mitre (decision 5303): a sphere carried on towards its axis; the public API refuses it (offset.mitre-not-straight), where it built OCCT's curved mitre: straight 16962.7932, OCCT 16962.8",
    };
}
