namespace Kerf.Sketching.Tests;

/// <summary>
/// Unit 17F: the search for a conflict runs over the few constraints the failed solve left unsatisfied (and their
/// neighbours, ring by ring) before it runs over every one, and builds each subset at once. The sets it names are the
/// ones the search over every constraint names (main's, recorded on 17E's code), and what it costs is held to a few times
/// the failing solve's own allocation, where it was 40 to 240 times on large sketches. Allocation, not time, so the tests
/// hold on a loaded machine. Written fresh.
/// </summary>
public class ConflictSearchTests
{
    private static Diagnostic Conflict(Result<SketchSolution> result)
    {
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, result.Error!.Code);
        Assert.True(result.TryGetInvalid(out var last));
        return last.Diagnostics[^1];
    }

    public static TheoryData<string, string[], int> Large => new()
    {
        // The chain's middle length is 10 + 100 % 3 = 11: 12 can't hold with it
        { "chain", ["extra", "len100"], 4 },
        // The profile's sides are all equal to the first, 10 long: line 5 can't be 11
        { "profile", ["es5", "extra", "side"], 6 },
        // Cell 5's bottom is 8 + 5 % 3 = 10 wide; its top can't be 20, with the cell's joints, horizontals and verticals
        { "grid", ["extra", "h5", "ht5", "k5a", "k5b", "k5c", "k5d", "vr5", "w5"], 25 },
    };

    private static ConstrainedSketch WithConflict(string family) => family switch
    {
        "chain" => TimingSketches.Make("chain", 200).Length("extra", "l100", 12),
        "profile" => TimingSketches.Make("profile", 200).Length("extra", "line5", 11),
        _ => TimingSketches.Make("grid", 200).Length("extra", "t5", 20),
    };

    [Theory]
    [MemberData(nameof(Large))]
    public void A_conflict_in_a_200_entity_sketch_is_found_cheaply(string family, string[] expected, int times)
    {
        // Measured on 17E's code: the diagnostics of the failure allocated 61, 148 and 282 MB (43, 78 and 237 times the
        // failing solve); 17F's: 3.4, 7.8 and 21 MB. The bound leaves room, and catches the search over every constraint
        // coming back
        var sketch = WithConflict(family);
        var bare = new SketchSolveOptions { Diagnose = false };
        sketch.Solve();
        long before = GC.GetAllocatedBytesForCurrentThread();
        var failure = sketch.Solve(bare);
        long solving = GC.GetAllocatedBytesForCurrentThread() - before;
        before = GC.GetAllocatedBytesForCurrentThread();
        var issue = Conflict(sketch.Solve());
        long both = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.False(failure.IsSuccess);
        Assert.Equal(expected, issue.Ids.Order(StringComparer.Ordinal));
        Assert.True(both - solving < times * solving, $"the diagnostics allocated {both - solving} bytes, the failing solve {solving}");
    }

    [Fact]
    public void Of_two_conflicts_the_one_the_search_over_every_constraint_names_is_named()
    {
        // The rectangle's right side 25 where its height is 20, and its top 41 where its width is 40: two conflicts. The
        // search over every constraint names the first in the order of ids; so does the search over the few, whose
        // candidates hold both
        var issue = Conflict(ClassicSketches.RectangleSketch().Length("rh", "right", 25).Length("bw", "top", 41).Solve());
        Assert.Equal(["c1", "c2", "c3", "c4", "h1", "h2", "height", "rh", "v2"], issue.Ids.Order(StringComparer.Ordinal));
        Assert.Equal("height", issue.Ids[0]);

        // Two cells of the grid too wide at the top: cell 30's set comes first by id ('extra2', with 'hb30', … 'w30')
        var grid = Conflict(TimingSketches.Make("grid", 200).Length("extra", "t5", 20).Length("extra2", "t30", 3).Solve());
        Assert.Equal(["extra2", "hb30", "k30a", "k30b", "k30c", "k30d", "vl30", "vr30", "w30"], grid.Ids.Order(StringComparer.Ordinal));
    }

    [Fact]
    public void A_set_found_among_the_few_that_isn_t_certified_sends_the_search_over_every_constraint()
    {
        // The slot's top start and bottom start 30 apart, where the centres are 40 apart: among the constraints left
        // unsatisfied, the search finds seven that the solver doesn't meet from the drawing but that no certificate shows
        // can't hold ('j3' missing); the search over every constraint then finds the eight it found before, a minimum of
        // their residuals
        var issue = Conflict(ClassicSketches.SlotSketch().Distance("dd", "top.start", "bottom.start", 30).Solve());
        Assert.Equal(["centres", "dd", "j2", "j3", "j4", "radius", "same", "t2"], issue.Ids.Order(StringComparer.Ordinal));
        Assert.Contains("can't all hold near the drawing", issue.Message);
    }

    [Fact]
    public void The_17B_conflicts_are_named_as_before()
    {
        // The messages main's code gave, word for word
        Assert.Equal("The constraints 'h1', 'tilt' and 'v1' conflict: they can't all hold. Where 'h1' and 'v1' hold, 'tilt' is 6.599 mm from holding "
                     + "and can't be brought nearer without breaking them; remove or change one of them.",
                     Conflict(ClassicSketches.RectangleSketch().Angle("tilt", "bottom", "left", Angle.FromDegrees(-80)).Solve()).Message);
        Assert.Equal("The constraints 'e2', 'e3', 'extra', 'fillet', 'j3', 'j4', 'j5', 'j6', 't4', 't5', 'vl', 'vr' and 'width' conflict: they can't all "
                     + "hold near the drawing. The nearest they come leaves 'fillet' 0.1176 mm from holding; remove or change one of them.",
                     Conflict(ClassicSketches.RoundedRectangle().Length("extra", "top", 49).Solve()).Message);
    }
}
