// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using System.Diagnostics;
using System.Reflection;
using Kerf.Kernel.DrawLite;
using Kerf.Kernel.Tests;
using Xunit.Abstractions;

namespace Kerf.Kernel.DrawLite.Tests;

/// <summary>
/// OCCT's corpus as the corpus tests share it (decision 2082): one scan of every case with all of Draw-lite's commands,
/// and each case run once with the default settings however many tests run it. Both are what each test computed on its
/// own before: the scan is a function of the case and the interpreter's commands, and a run of the case's script in a new
/// interpreter.
/// </summary>
/// <remarks>
/// Each value is computed once, by whichever test asks first; a test asking for a run another test is computing waits
/// for it (<see cref="Lazy{T}"/>'s thread-safe mode), so no case runs twice and none waits for anything but a run in
/// progress. A run is kept for the rest of the test process.
/// </remarks>
internal static class SharedCorpus
{
    public static string TestsDirectory => Path.Combine(DrawResourcesTests.OcctSourceDirectory, "tests");

    /// <summary>Whether OCCT's source, with its tests directory, is there (tools/get-occt.ps1).</summary>
    public static bool Exists => Directory.Exists(TestsDirectory);

    private static readonly Lazy<DrawCorpus> s_corpus = new(() => new DrawCorpus(TestsDirectory));

    /// <summary>The corpus with the default settings.</summary>
    public static DrawCorpus Corpus => s_corpus.Value;

    /// <summary>A new interpreter with the DrawResources loaded: every command of Draw-lite.</summary>
    public static DrawInterpreter NewInterpreter()
    {
        var anInterpreter = new DrawInterpreter();
        anInterpreter.LoadDrawResources(DrawResourcesTests.ResourcesDirectory);
        return anInterpreter;
    }

    private static readonly Lazy<IReadOnlyList<DrawCaseScan>> s_scans = new(() =>
    {
        DrawInterpreter anInterpreter = NewInterpreter();
        return Corpus.Cases().AsParallel().AsOrdered().Select(c => Corpus.Scan(c, anInterpreter)).ToList();
    });

    /// <summary>
    /// Every case of the corpus scanned with all of Draw-lite's commands, in the corpus's order (as
    /// <c>Corpus.Cases().AsParallel().AsOrdered().Select(c => Corpus.Scan(c, NewInterpreter()))</c>).
    /// </summary>
    public static IReadOnlyList<DrawCaseScan> Scans => s_scans.Value;

    /// <summary>
    /// The cases runnable with the interpreter's commands (those whose scan by <paramref name="theCorpus"/>, the shared
    /// corpus by default, misses none), in the order given: scanned side by side.
    /// </summary>
    public static List<DrawTestCase> RunnableWith(IEnumerable<DrawTestCase> theCases, DrawInterpreter theInterpreter, DrawCorpus? theCorpus = null)
    {
        DrawCorpus aCorpus = theCorpus ?? Corpus;
        return [.. theCases.AsParallel().AsOrdered().Where(c => aCorpus.Scan(c, theInterpreter).IsRunnable)];
    }

    /// <summary>
    /// The runnable cases of the scans that weren't runnable before a unit (<paramref name="theBefore"/> takes its commands
    /// out of a new interpreter), in order; with <paramref name="theFilterVariable"/> set, only those whose id contains its value.
    /// </summary>
    public static List<DrawTestCase> NewlyRunnable(IEnumerable<DrawCaseScan> theScans, Action<DrawInterpreter> theBefore, string? theFilterVariable = null)
    {
        List<DrawCaseScan> aScans = [.. theScans];
        DrawInterpreter aBefore = NewInterpreter();
        theBefore(aBefore);
        var aRunnableBefore = new HashSet<string>(RunnableWith(aScans.Select(s => s.Case), aBefore).Select(c => c.Id), StringComparer.Ordinal);
        string? aFilter = theFilterVariable is null ? null : Environment.GetEnvironmentVariable(theFilterVariable);
        return [.. aScans.Where(s => s.IsRunnable && !aRunnableBefore.Contains(s.Case.Id)).Select(s => s.Case)
                         .Where(c => string.IsNullOrEmpty(aFilter) || c.Id.Contains(aFilter, StringComparison.Ordinal))];
    }

    private static readonly ConcurrentDictionary<string, Lazy<(DrawCaseRun Run, TimeSpan Time, AssuranceGate.Audit? Audit)>> s_runs = new(StringComparer.Ordinal);

    /// <summary>
    /// The case run as the corpus tests run it: <see cref="DrawCorpus.RunAndCheck"/> with OCCT's resources, the corpus's
    /// data path, <see cref="DrawCorpusTests.CorpusTimeLimitSeconds"/> and no setup; with the time it took (the assurance
    /// audit's own time not counted: <see cref="Audited"/>).
    /// </summary>
    public static (DrawCaseRun Run, TimeSpan Time) Timed(DrawTestCase theCase)
    {
        (DrawCaseRun aRun, TimeSpan aTime, _) = Audited(theCase);
        return (aRun, aTime);
    }

    /// <summary>
    /// The case run (<see cref="Timed"/>) with its assurance audit (decision 99301): every result the case binds to a
    /// variable, each edge on a face given its figure as it is bound (<see cref="DrawInterpreter.ShapeBound"/>; the case's
    /// time limit moved on by the audit's time). Null where the gate is off (<c>KERF_ASSURANCE_GATE=0</c>) or the case ran in
    /// a process of its own (one that reads the process's memory, decision 1699): not audited, which the shard row's output
    /// says ("not made").
    /// </summary>
    public static (DrawCaseRun Run, TimeSpan Time, AssuranceGate.Audit? Audit) Audited(DrawTestCase theCase)
        => s_runs.GetOrAdd(theCase.Id, _ => new Lazy<(DrawCaseRun, TimeSpan, AssuranceGate.Audit?)>(() =>
        {
            var aClock = Stopwatch.StartNew();
            AssuranceGate.Audit? anAudit = AssuranceGate.IsOn ? new AssuranceGate.Audit(theCase.Id, () => aClock.Elapsed, AssuranceGate.RowsOf(theCase.Id)) : null;
            bool isAttached = false;
            DrawCaseRun aRun = Corpus.RunAndCheck(theCase, DrawResourcesTests.ResourcesDirectory, DrawCorpusTests.DataPath,
                                                  TimeSpan.FromSeconds(DrawCorpusTests.CorpusTimeLimitSeconds), null,
                                                  anAudit is null ? null : anInterpreter =>
                                                  {
                                                      isAttached = true;
                                                      anInterpreter.ShapeBound = (i, aName, aShape) =>
                                                      {
                                                          TimeSpan aSpent = anAudit.Observe(i.CurrentCommand ?? "", aName, aShape);
                                                          if (i.Deadline is { } aDeadline)
                                                          {
                                                              i.Deadline = aDeadline + aSpent;
                                                          }
                                                      };
                                                  });
            TimeSpan aTime = aClock.Elapsed - (anAudit?.Time ?? TimeSpan.Zero);
            anAudit = isAttached ? anAudit : null;
            Written(aRun, aTime, anAudit);
            return (aRun, aTime, anAudit);
        })).Value;

    /// <summary>
    /// The assurance gate's verdict on the case's run (decision 99301): null where the audit wasn't made, or where each
    /// understatement it found is covered by a ledger row (matched one to one, by its middle), no row whose edge it audited is
    /// left unmatched, and its skips are within the pinned counts; otherwise what to put right. A row whose edge wasn't
    /// audited (past the allowance) is never "gone", nor is any where the case was stopped at its time limit.
    /// </summary>
    public static string? AssuranceFailure(DrawTestCase theCase)
    {
        (DrawCaseRun aRun, _, AssuranceGate.Audit? anAudit) = Audited(theCase);
        if (anAudit is null)
        {
            return null;
        }

        bool isStopped = aRun.Log.Contains("Process killed by elapsed limit", StringComparison.Ordinal);
        return AssuranceGate.Failure(anAudit, theGoneCounts: !isStopped) is { } aFailure ? $"{theCase.Id}: {aFailure}" : null;
    }

    private static readonly object s_written = new();

    // KERF_ASSURANCE_OUT names a directory: each case's audit (cases.tsv) and the understatements it found (found.tsv), to
    // measure the gate's cost and to rebuild the ledger from
    private static void Written(DrawCaseRun theRun, TimeSpan theTime, AssuranceGate.Audit? theAudit)
    {
        if (Environment.GetEnvironmentVariable("KERF_ASSURANCE_OUT") is not { Length: > 0 } aDirectory)
        {
            return;
        }

        lock (s_written)
        {
            Directory.CreateDirectory(aDirectory);
            string aCases = Path.Combine(aDirectory, "cases.tsv"), aFound = Path.Combine(aDirectory, "found.tsv");
            if (!File.Exists(aCases))
            {
                File.WriteAllText(aCases, "case\tstatus\trun ms\taudit ms\tresults\tedges\tproved\tunderstated\tunaudited\tskipped\tflagged\tover budget\tnear\n");
            }

            if (!File.Exists(aFound))
            {
                File.WriteAllText(aFound, AssuranceGate.Header + "\n");
            }

            File.AppendAllText(aCases, string.Join('\t', theRun.Case.Id, theRun.Status.Split(' ')[0],
                                                   ((long)theTime.TotalMilliseconds).ToString(System.Globalization.CultureInfo.InvariantCulture),
                                                   theAudit is null ? "-" : ((long)theAudit.Time.TotalMilliseconds).ToString(System.Globalization.CultureInfo.InvariantCulture),
                                                   theAudit?.Results.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "-",
                                                   theAudit?.Edges.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "-",
                                                   theAudit?.Proved.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "-",
                                                   theAudit?.Found.Count.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "-",
                                                   theAudit?.Unaudited.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "-",
                                                   theAudit is null ? "-" : string.Join("; ", theAudit.Skipped.Select(k => $"{k.Value}: {k.Key}")),
                                                   theAudit?.Flagged.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "-",
                                                   theAudit?.OverBudget.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "-",
                                                   theAudit?.Near.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "-") + "\n");
            if (theAudit is { Found.Count: > 0 })
            {
                File.AppendAllLines(aFound, theAudit.Found.Select(f => f.ToRow()));
            }

            if (theAudit is { Skipped.Count: > 0 })
            {
                File.AppendAllLines(Path.Combine(aDirectory, "skipped.tsv"),
                                    theAudit.Skipped.Select(k => string.Join('\t', theRun.Case.Id, k.Key, k.Value.ToString(System.Globalization.CultureInfo.InvariantCulture))));
            }

            if (theAudit is { Slow.Count: > 0 })
            {
                File.AppendAllLines(Path.Combine(aDirectory, "slow.tsv"),
                                    theAudit.Slow.Select(e => string.Join('\t', theRun.Case.Id, e.Command, e.Variable, e.Edge,
                                                                          ((long)e.Time.TotalMilliseconds).ToString(System.Globalization.CultureInfo.InvariantCulture), e.Basis, e.Reason)));
            }
        }
    }

    /// <summary>The case run as the corpus tests run it (<see cref="Timed"/>).</summary>
    public static DrawCaseRun Run(DrawTestCase theCase) => Timed(theCase).Run;

    /// <summary>
    /// The cases run (<see cref="Run"/>), in the order given: first those no test has started, here, then the others,
    /// waiting for those still running elsewhere.
    /// </summary>
    public static List<DrawCaseRun> RunAll(IEnumerable<DrawTestCase> theCases)
    {
        List<DrawTestCase> aCases = [.. theCases];
        foreach (DrawTestCase aCase in aCases.Where(c => !s_runs.ContainsKey(c.Id)))
        {
            Run(aCase);
        }

        List<DrawCaseRun> aRuns = [.. aCases.Select(Run)];
        // The assurance gate (decision 99301): an understatement the ledger doesn't hold fails the test that ran the case
        List<string> aFailures = [.. aCases.Select(AssuranceFailure).OfType<string>()];
        Assert.True(aFailures.Count == 0, "The assurance gate: " + string.Join("\n", aFailures));
        return aRuns;
    }
}

/// <summary>
/// The cases a corpus test runs, split into <see cref="Shards"/> classes of <see cref="CorpusShardTests{TTest, TShard}"/>
/// so that xUnit, which runs a class's tests one after another, runs them side by side (decision 2082): case <c>i</c> of
/// <see cref="Cases"/> is a row of shard <c>i % Shards</c>.
/// </summary>
/// <param name="theShards">The number of shard classes.</param>
/// <param name="theSelect">The cases, in the test's order: computed once, when first needed.</param>
/// <param name="theCheck">What the test asks of each case's run on its own, if anything.</param>
public sealed class CorpusPlan(int theShards, Func<IEnumerable<DrawTestCase>> theSelect, Action<DrawCaseRun>? theCheck = null)
{
    private readonly Lazy<IReadOnlyList<DrawTestCase>> myCases = new(() => SharedCorpus.Exists ? [.. theSelect()] : []);

    public int Shards { get; } = theShards;

    /// <summary>The cases, in the test's order (none without OCCT's source).</summary>
    public IReadOnlyList<DrawTestCase> Cases => myCases.Value;

    /// <summary>The cases of one shard.</summary>
    public IEnumerable<DrawTestCase> Shard(int theIndex) => Cases.Where((_, i) => i % Shards == theIndex);

    /// <summary>The test's check of one case's run (nothing, if it asks nothing of each case alone).</summary>
    public void Check(DrawCaseRun theRun) => theCheck?.Invoke(theRun);
}

/// <summary>A corpus test whose cases run in shard classes as well (<see cref="CorpusShardTests{TTest, TShard}"/>).</summary>
public interface ICorpusTest
{
    static abstract CorpusPlan Corpus { get; }
}

/// <summary>The index of a shard class: <c>Shard0</c>, <c>Shard1</c>… (CorpusShards.cs).</summary>
public interface IShardIndex
{
    static abstract int Index { get; }
}

/// <summary>
/// One shard of a corpus test: a row per case, each run (<see cref="SharedCorpus.Timed"/>) and given the test's check of
/// a single case. The test itself keeps its checks of all its cases together, on the same runs.
/// </summary>
public abstract class CorpusShardTests<TTest, TShard>(ITestOutputHelper theOutput) where TTest : ICorpusTest where TShard : IShardIndex
{
    /// <summary>The shard's cases, by id.</summary>
    public static TheoryData<string> Cases => [.. TTest.Corpus.Shard(TShard.Index).Select(c => c.Id)];

    [Theory]
    [MemberData(nameof(Cases))]
    public void Case_runs(string theId)
    {
        DrawTestCase aCase = TTest.Corpus.Cases.Single(c => c.Id == theId);
        (DrawCaseRun aRun, TimeSpan aTime, AssuranceGate.Audit? anAudit) = SharedCorpus.Audited(aCase);
        theOutput.WriteLine($"{aRun.Status} ({aTime.TotalSeconds:F1} s)");
        theOutput.WriteLine("assurance audit: " + (anAudit?.Summary() ?? (AssuranceGate.IsOn ? "not made (the case ran in a process of its own)" : "off")));
        if (!aRun.Passed)
        {
            theOutput.WriteLine(aRun.Log);
        }

        TTest.Corpus.Check(aRun);
        // The assurance gate (decision 99301)
        Assert.Null(SharedCorpus.AssuranceFailure(aCase));
    }
}

/// <summary>Every corpus test's shard classes are there, each once: every case of its plan is a row of one shard.</summary>
public class CorpusShardsTests
{
    [Fact]
    public void Each_corpus_test_has_one_class_per_shard()
    {
        Type[] aTypes = typeof(CorpusShardsTests).Assembly.GetTypes();
        var aShards = aTypes.Where(t => !t.IsAbstract && t.BaseType is { IsGenericType: true } b
                                        && b.GetGenericTypeDefinition() == typeof(CorpusShardTests<,>))
                            .Select(t => t.BaseType!.GetGenericArguments())
                            .Select(a => (Test: a[0], Index: (int)Static(a[1], nameof(IShardIndex.Index))))
                            .ToList();
        List<Type> aTests = [.. aTypes.Where(t => t.GetInterfaces().Contains(typeof(ICorpusTest)))];
        Assert.NotEmpty(aTests);
        Assert.Equal(aTests.Order(Comparer<Type>.Create((x, y) => string.CompareOrdinal(x.Name, y.Name))),
                     aShards.Select(s => s.Test).Distinct().Order(Comparer<Type>.Create((x, y) => string.CompareOrdinal(x.Name, y.Name))));
        foreach (Type aTest in aTests)
        {
            var aPlan = (CorpusPlan)Static(aTest, nameof(ICorpusTest.Corpus));
            Assert.Equal(Enumerable.Range(0, aPlan.Shards), aShards.Where(s => s.Test == aTest).Select(s => s.Index).Order());
        }
    }

    private static object Static(Type theType, string theName)
        => theType.GetProperty(theName, BindingFlags.Public | BindingFlags.Static)!.GetValue(null)!;
}
