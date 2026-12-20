// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Kernel.DrawLite;
using Kerf.Kernel.Tests;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.DrawLite.Tests;

/// <summary>
/// Decision 99301: the corpus audit gate (<see cref="AssuranceGate"/>, run on every case the corpus tests run through
/// <see cref="SharedCorpus"/>) and its ledger, <c>assurance-understated.tsv</c>, which only shrinks. Both sides: an edge whose
/// tolerance is set under its distance from its faces fails the gate, and the same Boolean left alone passes; the ledger
/// covers what it lists, also where indices shift or a tolerance is raised honestly, but not a distance grown.
/// </summary>
public class AssuranceGateTests(ITestOutputHelper output)
{
    /// <summary>
    /// The ledger's rows when this was last lowered: the ledger only shrinks, so a change that adds a row must raise this,
    /// in view of its review. Lower it as rows go.
    /// </summary>
    internal const int PinnedRows = 4571;

    [Fact]
    public void The_ledger_reads_holds_only_understatements_once_each_and_only_shrinks()
    {
        IReadOnlyList<AssuranceGate.Understatement> aRows = AssuranceGate.Ledger;
        output.WriteLine($"{aRows.Count} rows, {aRows.Select(r => r.Case).Distinct().Count()} cases");
        Assert.True(aRows.Count <= PinnedRows, $"{AssuranceGate.LedgerName} has {aRows.Count} rows, more than the {PinnedRows} pinned: it only shrinks");
        Assert.All(aRows, r => Assert.True(r.Found > r.Stated && r.Stated >= 0 && r.Basis is "AtLeast" or "Measured", r.ToRow()));
        Assert.Equal(aRows.Count, aRows.Select(r => (r.Case, r.Command, r.Variable, r.Edge)).Distinct().Count());
        // in order, so that a change to it reads as the rows it adds or takes out
        Assert.Equal(aRows.Select(r => r.ToRow()),
                     aRows.OrderBy(r => r.Case, StringComparer.Ordinal).ThenBy(r => r.Variable, StringComparer.Ordinal).ThenBy(r => r.Edge)
                          .ThenBy(r => r.Command, StringComparer.Ordinal).Select(r => r.ToRow()));
    }

    // Two crossed cylinders fused: fitted section edges (EdgeFiguresTests' Crossed), in Draw's words
    private const string Fuse = "pcylinder a 5 20; ttranslate a 0 0 -10; pcylinder b 3 20; trotate b 0 0 0 1 0 0 -90; ttranslate b 1.3 -10 0.4; bfuse r a b";

    private static (AssuranceGate.Audit Audit, List<string> Commands) Run(string theScript)
    {
        DrawInterpreter anInterpreter = SharedCorpus.NewInterpreter();
        var anAudit = new AssuranceGate.Audit("test/gate/" + theScript.Length);
        var aCommands = new List<string>();
        anInterpreter.ShapeBound = (i, aName, aShape) =>
        {
            aCommands.Add($"{i.CurrentCommand} {aName}");
            anAudit.Observe(i.CurrentCommand ?? "", aName, aShape);
        };
        anInterpreter.Eval(theScript);
        return (anAudit, aCommands);
    }

    [Fact]
    public void A_Booleans_honest_section_edges_pass_the_gate()
    {
        (AssuranceGate.Audit anAudit, List<string> aCommands) = Run(Fuse);
        output.WriteLine(anAudit.Summary());
        output.WriteLine(string.Join(", ", aCommands));
        // every binding seen, with the command that made it
        Assert.Contains("bfuse r", aCommands);
        Assert.Contains("pcylinder a", aCommands);
        Assert.True(anAudit.Edges > 0 && anAudit.Proved > 0 && anAudit.Results >= 3);
        // the screen flags none of the honest edges, and an audit without a time allowance leaves none
        Assert.Equal(0, anAudit.Flagged);
        Assert.True(anAudit.IsComplete);
        Assert.Empty(anAudit.Found);
        Assert.Null(AssuranceGate.Failure(anAudit, []));
    }

    [Fact]
    public void A_tolerance_set_under_the_section_edges_distance_fails_the_gate_and_a_ledger_row_covers_it()
    {
        // settolerance works on a copy and rebinds r (DrawShapeRebind): the change is a result, observed
        (AssuranceGate.Audit anAudit, List<string> aCommands) = Run(Fuse + "; settolerance r e 1e-13");
        output.WriteLine(anAudit.Summary());
        Assert.Contains("settolerance r", aCommands);
        Assert.NotEmpty(anAudit.Found);
        // each found by the screen first: audited whatever the time allowance
        Assert.True(anAudit.Flagged >= anAudit.Found.Count, $"{anAudit.Flagged} flagged");
        foreach (AssuranceGate.Understatement u in anAudit.Found)
        {
            output.WriteLine($"{u.ToRow()} x{u.Ratio:G4}");
            Assert.Equal("settolerance", u.Command);
            // the fixer keeps a tolerance at the kernel's confusion at least: 1e-7, under the fitted edges' distances
            Assert.Equal(1e-7, u.Stated, 1e-20);
            Assert.True(u.Found > 1e-7 * (1 + 1e-6));
        }

        string? aFailure = AssuranceGate.Failure(anAudit, []);
        output.WriteLine(aFailure);
        Assert.NotNull(aFailure);
        Assert.Contains("not in assurance-understated.tsv", aFailure, StringComparison.Ordinal);

        // the found rows as a ledger cover the audit exactly
        IReadOnlyList<AssuranceGate.Understatement> aLedger = AssuranceGate.Read([AssuranceGate.Header, .. anAudit.Found.Select(f => f.ToRow())]);
        Assert.Null(AssuranceGate.Failure(anAudit, aLedger));

        // a row of an edge the audit audited and found within its tolerance is gone: the ledger is to shrink
        int anHonest = Enumerable.Range(1, 200).First(k => anAudit.WasAudited("bfuse", "r", k) && !anAudit.Found.Any(f => f.Edge == k));
        AssuranceGate.Understatement aStale = aLedger[0] with { Command = "bfuse", Edge = anHonest, At = new Point3D(1e6, 0, 0) };
        string? aGone = AssuranceGate.Failure(anAudit, [.. aLedger, aStale]);
        Assert.NotNull(aGone);
        Assert.Contains("no longer found", aGone, StringComparison.Ordinal);
        // unless the run was stopped part way; and a row of an edge not audited (past the allowance, another variable) isn't
        Assert.Null(AssuranceGate.Failure(anAudit, [.. aLedger, aStale], theGoneCounts: false));
        Assert.Null(AssuranceGate.Failure(anAudit, [.. aLedger, aStale with { Variable = "unaudited" }]));
    }

    [Fact]
    public void A_row_covers_its_edge_where_indices_shift_or_the_tolerance_is_raised_but_not_where_the_distance_grew()
    {
        var aRow = new AssuranceGate.Understatement("g/r/c", "bfuse", "r", 7, new Point3D(10, 20, 30), 1e-7, 3e-7, "AtLeast");
        // the same
        Assert.True(aRow.Covers(aRow));
        // indices shifted (healing that splits an edge before it), the same middle
        Assert.True(aRow.Covers(aRow with { Edge = 9 }));
        // another edge, elsewhere
        Assert.False(aRow.Covers(aRow with { Edge = 9, At = new Point3D(10, 20, 31) }));
        // a tolerance raised honestly (lane SFX) or a distance found smaller: the ratio falls
        Assert.True(aRow.Covers(aRow with { Stated = 2e-7 }));
        Assert.True(aRow.Covers(aRow with { Found = 2e-7, Basis = "Measured" }));
        // a distance found larger (a denser measure, lane MSR): a finding, not covered
        Assert.False(aRow.Covers(aRow with { Found = 3.1e-7 }));
        // another case, variable or command (a variable a shape-fix command rebinds holds another result)
        Assert.False(aRow.Covers(aRow with { Case = "g/r/d" }));
        Assert.False(aRow.Covers(aRow with { Variable = "s" }));
        Assert.False(aRow.Covers(aRow with { Command = "fixshape" }));
        // a row reads back as written
        Assert.Equal(aRow, AssuranceGate.Understatement.FromRow(aRow.ToRow()));
    }

    [Fact]
    public void An_edge_met_again_with_the_same_faces_is_audited_once()
    {
        (AssuranceGate.Audit anAudit, _) = Run(Fuse + "; explode r f; copy r r2");
        output.WriteLine(anAudit.Summary());
        (AssuranceGate.Audit aFuseOnly, _) = Run(Fuse);
        // the faces exploded and the copy hold the same edges with the same faces: nothing more to audit
        Assert.Equal(aFuseOnly.Edges, anAudit.Edges);
        Assert.Equal(0, anAudit.Unaudited);
        Assert.True(anAudit.IsComplete);
    }

    /// <summary>
    /// Opt-in (<c>KERF_ASSURANCE_CASES</c>: case ids, comma-separated): the cases run as the corpus tests run them, each
    /// audit's counts, slow edges and understatements printed, with the gate's verdict. To see what a case costs or finds.
    /// </summary>
    [Fact]
    public void Named_cases_audited()
    {
        if (Environment.GetEnvironmentVariable("KERF_ASSURANCE_CASES") is not { Length: > 0 } aNames || !SharedCorpus.Exists)
        {
            output.WriteLine("opt-in: KERF_ASSURANCE_CASES=group/grid/case,...");
            return;
        }

        foreach (string anId in aNames.Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
        {
            DrawTestCase aCase = SharedCorpus.Scans.Select(s => s.Case).Single(c => c.Id == anId);
            (DrawCaseRun aRun, TimeSpan aTime, AssuranceGate.Audit? anAudit) = SharedCorpus.Audited(aCase);
            output.WriteLine($"{anId}: {aRun.Status} ({aTime.TotalSeconds:F1} s); audit: {anAudit?.Summary() ?? "not made"}");
            foreach (var e in anAudit?.Slow ?? [])
            {
                output.WriteLine($"  slow: {e.Command} {e.Variable} edge {e.Edge}: {e.Time.TotalMilliseconds:F0} ms, {e.Basis} {e.Reason}");
            }

            // the worst few measured again, independently (KERF_ASSURANCE_SPOT=n): brute force on 40,000 even parameters of each
            // curve on a face, the largest refined; confirmed where it passes the stated tolerance too
            int aSpot = int.TryParse(Environment.GetEnvironmentVariable("KERF_ASSURANCE_SPOT"), out int n) ? n : 0;
            var aWorst = new HashSet<int>(Enumerable.Range(0, anAudit?.Found.Count ?? 0).OrderByDescending(k => anAudit!.Found[k].Ratio).Take(aSpot));
            for (int k = 0; k < (anAudit?.Found.Count ?? 0); k++)
            {
                AssuranceGate.Understatement u = anAudit!.Found[k];
                string aCheck = "";
                if (aWorst.Contains(k))
                {
                    double aBrute = anAudit.FoundEdges[k].Faces.Max(f => Brute(anAudit.FoundEdges[k].Edge, f));
                    aCheck = $"\tbrute {aBrute:R} ({(aBrute > u.Stated ? "confirmed" : "NOT CONFIRMED")})";
                }

                output.WriteLine($"  {u.ToRow()}\tx{u.Ratio:G4}{aCheck}");
            }

            output.WriteLine("  verdict: " + (SharedCorpus.AssuranceFailure(aCase) ?? "passes"));
        }
    }

    [Fact]
    public void Past_the_time_allowance_unflagged_edges_are_counted_and_flagged_ones_still_audited()
    {
        // a run clock that says the case took no time: the allowance is the floor alone, spent at once by the Boolean's edges
        DrawInterpreter anInterpreter = SharedCorpus.NewInterpreter();
        var anAudit = new AssuranceGate.Audit("test/gate/allowance", () => TimeSpan.Zero);
        anInterpreter.ShapeBound = (i, aName, aShape) => anAudit.Observe(i.CurrentCommand ?? "", aName, aShape);
        anInterpreter.Eval(Fuse + "; settolerance r e 1e-13");
        output.WriteLine(anAudit.Summary());
        if (AssuranceGate.IsFull)
        {
            return;
        }

        Assert.True(anAudit.OverBudget > 0, "nothing left past the allowance");
        Assert.False(anAudit.IsComplete);
        // the understated edges, flagged by the screen, are found all the same
        Assert.NotEmpty(anAudit.Found);
        Assert.True(anAudit.Flagged >= anAudit.Found.Count);
    }

    // The independent dense measure of the spot check: |C(t) − S(c(t))| at 40,000 even parameters of each curve on the face (a
    // seam's two), the largest refined by golden section between its neighbours: other code than EdgeFigures' proof and
    // SameParameterDeviation's knot-span measure
    internal static double Brute(Edge theEdge, Face theFace)
    {
        if (!theEdge.TryGetCurve(out Curve3D? aCurve, out Interval aRange) || !theFace.TryGetSurface(out Surface? aSurface))
        {
            return double.NaN;
        }

        double aLargest = 0;
        foreach (Edge aSide in theEdge.IsSeam(theFace) ? [theEdge, theEdge.Reversed()] : new[] { theEdge })
        {
            if (aSide.CurveOnFace(theFace) is not { IsSuccess: true, Value: { } anOn })
            {
                continue;
            }

            double F(double t)
            {
                Point2D uv = anOn.Curve.Evaluate(t);
                return aCurve.Evaluate(t).DistanceTo(aSurface.Evaluate(uv.X, uv.Y));
            }

            const int aCount = 40000;
            int anAt = 0;
            double aBest = -1;
            for (int i = 0; i <= aCount; i++)
            {
                double d = F(aRange.At((double)i / aCount));
                if (d > aBest)
                {
                    (aBest, anAt) = (d, i);
                }
            }

            double lo = aRange.At(Math.Max(0, anAt - 1) / (double)aCount), hi = aRange.At(Math.Min(aCount, anAt + 1) / (double)aCount);
            for (int step = 0; step < 80; step++)
            {
                double m1 = lo + ((hi - lo) * 0.382), m2 = lo + ((hi - lo) * 0.618);
                if (F(m1) > F(m2))
                {
                    hi = m2;
                }
                else
                {
                    lo = m1;
                }
            }

            aLargest = Math.Max(aLargest, Math.Max(aBest, F(0.5 * (lo + hi))));
        }

        return aLargest;
    }
}
