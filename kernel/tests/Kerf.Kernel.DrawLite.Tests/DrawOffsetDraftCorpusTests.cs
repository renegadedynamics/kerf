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
                       || DrawFilletCorpusTests.IsAttributed(theRun), $"{theRun.Case.Id}: {theRun.Status}");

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
        // 1,714 (bugs/modalg_2/bug22864_1, SKIPPED: data not public). With the straight mitre (decision 2893), the engine strict:
        // OK 425, seventeen of the cases its mitres move attributed in KnownFailures (OCCT's broken results or TODOs, refusals);
        // with integration's volumes (aebc79038: offset/faces_type_i/F6 measured as its precise figure, 911.732): OK 426.
        // A thick solid that came out as its input refused (decision 98501): OK 404, the 22 cases that held OCCT's input given
        // back, and 14 TODOs that now fail as not done, attributed in KnownFailures (GaveItsInput); offset/faces_type_i/C3
        // now matches its TODO (BAD). offset/shape/A1 stays OK, the 5 mm wall as an intended difference (DrawCorpus), made at
        // the part's own fit (decision 97811) as before, and again with closer pipes wherever that gives the part back (98502)
        Assert.Equal(1714, aNew.Count);
        Assert.Equal(404, aRuns.Count(r => r.Status.StartsWith("OK", StringComparison.Ordinal)));
        Assert.All(aRuns, Check);
    }

    /// <summary>The corpus cases that fail for an attributed reason (see docs/occt-issues.md, unit 7G).</summary>
    internal static readonly Dictionary<string, string> KnownFailures = new(StringComparer.Ordinal)
    {
        // the progress indicator's output (XProgress), which Draw-lite's commands don't make (decision 954)
        ["bugs/modalg_7/bug32330"] = "progress",
        // Mitred offsets of curved faces are the straight mitre (decision 2893; the owner's decision 9 of 5 December 2026), and
        // the engine is strict (review 2 of fix/straight-mitre: no switch keeps OCCT's figures for OCCT's corpus): a face that
        // can't be carried on straight exactly is refused (StraightNotExactException, decision 2898), never carried on round
        // its own curve. These cases' figures are OCCT's broken results or TODOs, or refusals; Draw-lite runs the engine
        // unchecked, where the public API checks and refuses what isn't right. (L5 and L3 come out the straight mitre, 347.43
        // and 330.762, exact by review 1's figures, and pass as decision 1784's intended difference; K2, F5 and shape_type_i/D4
        // pass by OCCT's own figures, F5 its broken result, the input's own volume, which the public API refuses; F3, C6, C8 and
        // E8 pass)
        ["offset/faces_type_i/D4"] = "OCCT's TODO (no result): Kerf's torus of MakeTorus(10, 10, 0, 45) has 2 faces, not the face s_2 of OCCT's, so the script opens another face; 2339.6 is not a thick solid of it; the public API refuses the mitred thick solid (offset.miter-not-straight)",
        ["offset/faces_type_i/J7"] = "OCCT's TODO (no result): 1566.87 is the input cone sector's own volume, its faces faulty, two of negative area; the exact thick +1 with both sides open is 826.0442869 (review 1); the public API refuses it (kerf.invalid-result)",
        ["offset/faces_type_i/C1"] = "OCCT's TODO class: a sphere's sector, a side open, mitred: not built (error); the public API refuses it (offset.miter-not-straight)",
        ["offset/shape_type_i/A5"] = "straight mitre (decision 2893): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (kerf.invalid-result or offset.miter-not-straight)",
        ["offset/shape_type_i/A7"] = "straight mitre (decision 2893): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (kerf.invalid-result or offset.miter-not-straight)",
        ["offset/shape_type_i/B2"] = "straight mitre (decision 2893): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (kerf.invalid-result or offset.miter-not-straight)",
        ["offset/shape_type_i/B6"] = "straight mitre (decision 2893): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (kerf.invalid-result or offset.miter-not-straight)",
        ["offset/shape_type_i/B8"] = "straight mitre (decision 2893): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (kerf.invalid-result or offset.miter-not-straight)",
        ["offset/shape_type_i/C7"] = "straight mitre (decision 2893): OCCT's figure is its own broken result; the public API refuses it, as it refused it before (kerf.invalid-result or offset.miter-not-straight)",
        ["offset/faces_type_i/F1"] = "not built (the offset not done), where OCCT's figure 4385.14 is its broken result, the input's own volume; the public API refuses it (offset.miter-not-straight)",
        // (now BAD, its TODO met: the input given back is refused, decision 98501)
        ["offset/faces_type_i/C3"] = "OCCT's TODO (no result): a sphere's sector, two sides open, +1: 10466.5 is the input's own volume, a broken result; the public API refuses it (offset.miter-not-straight)",
        ["offset/shape_type_i/F6"] = "OCCT's TODO (no result): a cone's sector offset +1: 2632.75 with a face of no area, a broken result; the public API fails it (offset.failed)",
        ["offset/bugs/bug26030"] = "refused (decision 2898): a loft's offset +1 mitred whose face has no exact straight continuation (StraightNotExactException), where OCCT's TODO couldn't build it either",
        ["bugs/modalg_7/bug31845_1"] = "refused (decision 2898): an offset +0.2 mitred (`offsetload a 0.2`, nothing open) whose freeform face has no exact straight continuation (StraightNotExactException); OCCT's figure carried it on round its own curve",
        ["bugs/modalg_7/bug31845_f"] = "refused (decision 2898): a thick solid +0.001 mitred (two faces open) whose freeform face has no exact straight continuation (StraightNotExactException); OCCT's figure carried it on round its own curve",
        ["bugs/modalg_7/bug31845_i"] = "refused (decision 2898): a thick solid +0.001 mitred (two faces open) whose freeform face has no exact straight continuation (StraightNotExactException); OCCT's figure carried it on round its own curve",
        // A thick solid that came out as its input is refused (decision 98501): OCCT's 3D offset gave the input back, with as many
        // faces and the same volume (every one of the corpus's 38 such runs measured equal), and reported success; these scripts held
        // that figure, or OCCT's TODO for another failure. Draw-lite now says ERROR. offsetperform operation not done.
        ["bugs/modalg_2/bug427_6"] = GaveItsInputArea,
        ["bugs/modalg_2/bug5805_3"] = GaveItsInputArea,
        ["bugs/modalg_2/bug5805_4"] = GaveItsInputArea,
        ["bugs/modalg_7/bug25939"] = GaveItsInputNoFigure,
        ["bugs/modalg_8/bug31601"] = GaveItsInputNoFigure,
        ["offset/bugs/bug5806"] = GaveItsInputArea,
        ["offset/compshape/A1"] = GaveItsInput,
        ["offset/compshape/A4"] = GaveItsInput,
        ["offset/faces_type_i/B4"] = GaveItsInput,
        ["offset/faces_type_i/B5"] = GaveItsInput,
        ["offset/faces_type_i/C2"] = GaveItsInput,
        ["offset/faces_type_i/D1"] = GaveItsInput,
        ["offset/faces_type_i/E8"] = GaveItsInput,
        ["offset/faces_type_i/E9"] = GaveItsInput,
        ["offset/faces_type_i/F3"] = GaveItsInput,
        ["offset/faces_type_i/F4"] = GaveItsInput,
        ["offset/faces_type_i/F5"] = GaveItsInput,
        ["offset/faces_type_i/I5"] = GaveItsInput,
        ["offset/faces_type_i/J5"] = GaveItsInput,
        ["offset/faces_type_i/K6"] = GaveItsInput,
        ["offset/faces_type_i/M6"] = GaveItsInput,
        ["offset/faces_type_i/M8"] = GaveItsInput,
        ["bugs/modalg_2/bug5805_18"] = GaveItsInputTodo,
        ["bugs/modalg_2/bug5805_19"] = GaveItsInputTodo,
        ["bugs/modalg_2/bug5805_20"] = GaveItsInputTodo,
        ["bugs/modalg_2/bug5805_42"] = GaveItsInputTodo,
        ["bugs/modalg_2/bug5805_43"] = GaveItsInputTodo,
        ["bugs/modalg_2/bug5805_44"] = GaveItsInputTodo,
        ["offset/faces_type_i/A9"] = GaveItsInputTodo,
        ["offset/faces_type_i/B3"] = GaveItsInputTodo,
        ["offset/faces_type_i/B6"] = GaveItsInputTodo,
        ["offset/faces_type_i/C5"] = GaveItsInputTodo,
        ["offset/faces_type_i/C9"] = GaveItsInputTodo,
        ["offset/faces_type_i/E7"] = GaveItsInputTodo,
        ["offset/faces_type_i/F2"] = GaveItsInputTodo,
        ["offset/faces_type_i/N1"] = GaveItsInputTodo,
    };

    // Decision 98501's attributions
    private const string GaveItsInput = "the input given back refused (decision 98501): OCCT's figure is the input's own volume, reported a success";
    private const string GaveItsInputNoFigure = "the input given back refused (decision 98501): the script pins no figure (checkview only); Kerf gave the input back, reported a success";
    private const string GaveItsInputArea = "the input given back refused (decision 98501): OCCT's figure is the input's own area (and face count), reported a success";
    private const string GaveItsInputTodo = "the input given back refused (decision 98501): OCCT gave the input back under a TODO for another failure; now not done";
}
