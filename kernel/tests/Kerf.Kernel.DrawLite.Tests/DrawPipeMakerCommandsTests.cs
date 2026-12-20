// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Kernel.DrawLite;
using Xunit.Abstractions;

namespace Kerf.Kernel.DrawLite.Tests;

/// <summary>
/// Unit 5S1's <c>pipe</c> (BRepTest_SweepCommands.cxx, BRepOffsetAPI_MakePipe) and the corpus's cases that use it.
/// BRepFill_Sweep is unit 5S2's (decision 933): every runnable corpus case passes, or is a known problem of OCCT's.
/// </summary>
public class DrawPipeMakerCommandsTests(ITestOutputHelper output) : ICorpusTest
{
    private static string TestsDirectory => Path.Combine(DrawResourcesTests.OcctSourceDirectory, "tests");

    /// <summary>Draw-lite before unit 5S1: without <c>pipe</c>.</summary>
    internal static void Before5S1(DrawInterpreter theInterpreter) => theInterpreter.Eval("rename pipe {}");

    private static DrawInterpreter NewInterpreter()
    {
        var anInterpreter = new DrawInterpreter();
        anInterpreter.LoadDrawResources(DrawResourcesTests.ResourcesDirectory);
        return anInterpreter;
    }

    [Fact]
    public void Pipe_prints_its_help_checks_its_arguments_and_sweeps()
    {
        var i = new DrawInterpreter(new StringWriter { NewLine = "\n" });
        Assert.StartsWith("pipe result Wire_spine Profile [Mode [Approx]]\n", i.Eval("pipe"), StringComparison.Ordinal);
        Assert.ThrowsAny<DrawException>(() => i.Eval("pipe r"));
        Assert.ThrowsAny<DrawException>(() => i.Eval("pipe r nospine noprofile"));

        i.Eval("polyline sp 0 0 0 0 0 10 3 0 15");
        i.Eval("circle c 0 0 0 1");
        i.Eval("mkedge e c");
        i.Eval("wire w e");
        foreach (string aMode in new[] { "", " 0", " 1", " 2", " 2 1" })
        {
            Assert.Equal("", i.Eval("pipe r sp w" + aMode));
            Assert.Contains("This shape seems to be valid", i.Eval("checkshape r"), StringComparison.Ordinal);
        }
    }

    private static IEnumerable<DrawCaseScan> UsingPipe => SharedCorpus.Scans.Where(s => s.Commands.Contains("pipe"));

    // every runnable case passes, or is a known problem of OCCT's, or has no data, or is one of the offset corpus's attributed
    // failures (none now: offset/faces_type_i/F6, a pipe offset with mitred joins, passes at its precise figure)
    private static void Check(DrawCaseRun theRun)
        => Assert.True(theRun.Status.StartsWith("OK", StringComparison.Ordinal) || theRun.Status.StartsWith("SKIPPED", StringComparison.Ordinal)
                       || theRun.Status.StartsWith("BAD", StringComparison.Ordinal) || DrawOffsetDraftCorpusTests.KnownFailures.ContainsKey(theRun.Case.Id),
                       $"{theRun.Case.Id}: {theRun.Status}");

    /// <summary>The cases the corpus test runs, a row each in DrawPipeMakerCommandsShard*Tests (decision 2082).</summary>
    public static CorpusPlan Corpus { get; } = new(4, () => UsingPipe.Where(s => s.IsRunnable).Select(s => s.Case), Check);

    [Fact]
    public void Corpus_cases_using_pipe_run_before_and_after_5S1()
    {
        Assert.True(Directory.Exists(TestsDirectory), $"No OCCT source at {TestsDirectory}: run tools/get-occt.ps1");
        DrawInterpreter aBefore = NewInterpreter();
        Before5S1(aBefore);

        List<DrawCaseScan> aScans = [.. UsingPipe];
        List<DrawTestCase> aRunnable = aScans.Where(s => s.IsRunnable).Select(s => s.Case).ToList();
        List<DrawTestCase> aRunnableBefore = SharedCorpus.RunnableWith(aScans.Select(s => s.Case), aBefore);
        output.WriteLine($"{aScans.Count} cases use pipe; runnable before 5S1: {aRunnableBefore.Count}, after: {aRunnable.Count}");

        Assert.Equal(aRunnable, Corpus.Cases);
        var aRuns = SharedCorpus.RunAll(aRunnable)
                                .OrderBy(r => r.Case.Id, StringComparer.Ordinal)
                                .ToList();
        output.WriteLine("after 5S1: " + string.Join(", ", aRuns.GroupBy(r => r.Status.Split(' ')[0])
                                                                .OrderBy(g => g.Key, StringComparer.Ordinal)
                                                                .Select(g => $"{g.Key} {g.Count()}")));
        foreach (DrawCaseRun aRun in aRuns)
        {
            output.WriteLine($"  {aRun.Case.Id}: {aRun.Status}");
        }
        output.WriteLine("Commands the other cases using pipe miss (cases):");
        foreach (var aGroup in aScans.Where(s => !s.IsRunnable).SelectMany(s => s.Missing).GroupBy(c => c)
                                     .OrderByDescending(g => g.Count()).Take(15))
        {
            output.WriteLine($"  {aGroup.Key,-20} {aGroup.Count()}");
        }

        Assert.Empty(aRunnableBefore);
        Assert.NotEmpty(aRunnable);
        // After 5S2: OK 53, BAD 1 (pipe/standard/B1, OCCT's own TODO OCC22741: faulty shapes), SKIPPED 4 (data files
        // missing); none failing. After 6L (the Boolean commands its scripts call): 61 runnable, OK 56. With procedures
        // counted only once called (open question 29): 103 runnable, OK 69, BAD 4, SKIPPED 30. With unit 7W's commands
        // (three more cases using them): 106 runnable, OK 71, BAD 4, SKIPPED 31. With unit 7C's healing commands
        // (bugs/modalg_7/bug30140 calls offsetcurve): 107 runnable, OK 72. With unit 7G's offset and draft commands: 141
        // runnable, OK 103, BAD 7, SKIPPED 31. With unit 7N3's fillet and chamfer commands: 159 runnable, OK 121. With the
        // straight mitre (decision 2893): OK 120, offset/faces_type_i/F6 attributed in DrawOffsetDraftCorpusTests.KnownFailures;
        // with integration's volumes (aebc79038), F6 measured as its precise figure: OK 121. A thick solid that came out as its
        // input refused (decision 98501): OK 118, bugs/modalg_2/bug427_6 and offset/faces_type_i/M6 and M8, whose figures were
        // their inputs' own, attributed in DrawOffsetDraftCorpusTests.KnownFailures
        Assert.All(aRuns, Check);
        Assert.Equal(118, aRuns.Count(r => r.Status.StartsWith("OK", StringComparison.Ordinal)));
    }
}
