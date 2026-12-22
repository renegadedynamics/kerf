using Kerf.Sketching.Diagnostics;
using Kerf.Sketching.Solving;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Unit 17F: rows that share a first term (every side equal to the first, every radius equal to the first's) taken by
/// the diagnostics' first basis as a chain of differences. The chain spans what the rows span, so the rank and the free
/// coordinates are the rows' own; the shared term cancels exactly, so each difference reads only its own row's other
/// variables and the one before's. Written fresh.
/// </summary>
public class SpreadRowsTests
{
    [Fact]
    public void Rows_sharing_a_first_term_are_chained_and_the_shared_term_cancels()
    {
        // Rows in id order: e1 = |a| − |b|, e2 = |a| − |c|, len = |a| − 10, all with |a| first: e2 − e1 = |b| − |c| reads b
        // and c (8 variables), len − e2 = |c| − 10 reads c alone; h = b's y difference shares nothing
        var system = new SketchSystem(new ConstrainedSketch()
            .Line("a", new(0, 0), new(10, 0)).Line("b", new(0, 2), new(11, 2)).Line("c", new(0, 4), new(9, 4))
            .Equal("e1", "a", "b").Equal("e2", "a", "c").Horizontal("h", "b").Length("len", "a", 10));
        var spread = SpreadRows.For(system.Rows, system.VariableCount, null);
        Assert.True(spread.Any);
        Assert.Equal([-1, 0, -1, 1], spread.Previous);
        Assert.Equal([4, 5, 6, 7, 8, 9, 10, 11], spread.Variables[1]);
        Assert.Equal([8, 9, 10, 11], spread.Variables[3]);
        Assert.Equal([5, 7], spread.Variables[2]);

        // Kept while the rows group as they did, worked out afresh when they don't
        Assert.Same(spread, SpreadRows.For(system.Rows, system.VariableCount, spread));
        var other = new SketchSystem(new ConstrainedSketch().Line("a", new(0, 0), new(10, 0)).Line("b", new(0, 2), new(11, 2)).Line("c", new(0, 4), new(9, 4))
            .Equal("e1", "a", "b").Equal("e2", "b", "c").Horizontal("h", "b").Length("len", "a", 10));
        Assert.NotSame(spread, SpreadRows.For(other.Rows, other.VariableCount, spread));
    }

    public static TheoryData<string, int> Sketches => new()
    {
        { "profile", 12 }, { "profile", 52 }, { "profile", 200 }, { "chain", 50 }, { "chain", 200 }, { "grid", 200 },
    };

    [Theory]
    [MemberData(nameof(Sketches))]
    public void The_chain_spans_what_the_rows_span(string family, int size)
    {
        // Solved, and freed as the drag frame frees it: the rank and every coordinate's part in the complement the same
        var solved = Solved(TimingSketches.Make(family, size)).Sketch;
        foreach (var sketch in new[] { solved, TimingSketches.Drag(family, size, solved).Free })
        {
            var system = new SketchSystem(sketch);
            int n = system.VariableCount, m = system.Rows.Length;
            var r = new double[m];
            var dense = new double[m * n];
            SketchSolver.Evaluate(system, system.Start, r, dense);
            var vars = system.Rows.Select(row => Equations.Variables(row)).ToArray();
            const double tolerance = 1e-9;
            var rows = new RowBasis(n, tolerance);
            foreach (int i in RowOrdering.MinimumDegree(n, vars))
                Assert.True(rows.Offer(vars[i], [.. vars[i].Select(v => dense[i * n + v])]));
            var spread = SpreadRows.For(system.Rows, n, null);
            Assert.True(spread.Any);
            var chain = new RowBasis(n, tolerance);
            foreach (int i in spread.Order)
            {
                int before = spread.Previous[i];
                double[] values = [.. spread.Variables[i].Select(v => dense[i * n + v] - (before < 0 ? 0 : dense[before * n + v]))];
                Assert.True(chain.Offer(spread.Variables[i], values));
            }

            Assert.Equal(rows.Rank, chain.Rank);
            double[] a = rows.ComplementNorms(), b = chain.ComplementNorms();
            for (int j = 0; j < n; j++)
                Near(a[j], b[j], 1e-9);
        }
    }

    [Fact]
    public void The_profile_freed_has_one_freedom_and_grows_from_its_anchor()
    {
        // With its side driven the sides are free to grow together, the radii held at 2: one freedom. The first side,
        // anchored at its start and level, grows along its length; the last arc, of fixed radius, tangent to it at the
        // anchor and to the last side, whose direction the turns fix, can't move; every other entity can
        var solved = Solved(TimingSketches.Make("profile", 200)).Sketch;
        var free = Solved(solved.AsDriven("side"));
        Assert.Equal(1, free.DegreesOfFreedom);
        Assert.Equal(199, free.FreeEntities.Length);
        Assert.DoesNotContain(free.FreeEntities, f => f.Id == "arc99");
        Assert.Equal(["line0.end.x"], free.FreeEntities.Single(f => f.Id == "line0").Coordinates.AsEnumerable());
        Assert.Empty(free.Diagnostics);
    }

    [Fact]
    public void A_group_with_a_redundant_row_is_named_from_the_rows_themselves()
    {
        // A second 'line1 equal to line0' in the profile's group of sides: its difference with the first is zero, so the
        // rows themselves are taken, and 'es1b', after 'es1' by id, is named
        var result = TimingSketches.Make("profile", 52).Equal("es1b", "line0", "line1").Solve();
        Assert.True(result.IsSuccess);
        Assert.Equal(0, result.Value.DegreesOfFreedom);
        var issue = Assert.Single(result.Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Redundant, issue.Code);
        Assert.Equal(["es1b", "es1"], issue.Ids.AsEnumerable());
    }
}
