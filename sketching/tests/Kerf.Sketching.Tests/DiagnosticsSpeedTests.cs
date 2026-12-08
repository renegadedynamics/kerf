using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Unit 17E: large sketches diagnosed correctly and cheaply. Swarf's chain of lines (each joined to the next, a length and
/// a horizontal each, the first start fixed) at 10, 50 and 200 lines, solved, re-solved and dragged with its degrees of
/// freedom right; and the diagnostics' allocation held to a fraction of the solve's, where 17B's dense basis took 18 times
/// it at 200 lines. Allocation, not time, so the test holds on a loaded machine. Written fresh.
/// </summary>
public class DiagnosticsSpeedTests
{
    // n lines along the x axis, drawn roughly, each 10 long and horizontal, joined end to start, the first start fixed
    private static ConstrainedSketch Chain(int n)
    {
        var s = new ConstrainedSketch();
        for (int i = 0; i < n; i++)
            s = s.Line($"l{i}", new(10 * i + 0.1 * (i % 3), 0.2 * (i % 2)), new(10 * i + 10.2, 0.1 * (i % 4)));
        for (int i = 0; i < n; i++)
        {
            if (i > 0)
                s = s.Coincident($"j{i}", $"l{i - 1}.end", $"l{i}.start");
            s = s.Length($"len{i}", $"l{i}", 10).Horizontal($"h{i}", $"l{i}");
        }

        return s.Fix("o", "l0.start");
    }

    [Theory]
    [InlineData(10)]
    [InlineData(50)]
    [InlineData(200)]
    public void Swarf_s_chain_solves_re_solves_and_drags_with_its_freedom_right(int n)
    {
        // 4n coordinates; 2(n − 1) joints, n lengths, n horizontals, 2 for the fix: 4n equations, no freedom
        var solved = Solved(Chain(n));
        Assert.Equal(0, solved.DegreesOfFreedom);
        Assert.Empty(solved.Diagnostics);
        At(solved, $"l{n - 1}.end", 10 * n, 0);

        // A length changed: everything after it moves along by 2.5
        var changed = Solved(solved.Sketch.WithValue($"len{n / 2}", 12.5));
        Assert.Equal(0, changed.DegreesOfFreedom);
        At(changed, $"l{n - 1}.end", 10 * n + 2.5, 0);

        // Unfixed and dragged: the chain slides and rises whole, x and y free everywhere (2 freedoms), in the frame itself
        var free = solved.Sketch.Remove("o");
        var at = free.Position($"l{n - 1}.end");
        var frame = free.Solve(new SketchSolveOptions { Drags = [new SketchDrag($"l{n - 1}.end", new(at.X + 0.375, at.Y - 0.25))] });
        Assert.True(frame.IsSuccess);
        Assert.Equal(2, frame.Value.DegreesOfFreedom);
        Assert.Equal(n, frame.Value.FreeEntities.Length);
        Assert.All(frame.Value.FreeEntities, f => Assert.Equal(4, f.Coordinates.Length));
        At(frame.Value, "l0.start", 0.375, -0.25);

        // Without the diagnostics: the same numbers, no freedom counted
        var bare = free.Solve(new SketchSolveOptions { Drags = [new SketchDrag($"l{n - 1}.end", new(at.X + 0.375, at.Y - 0.25))], Diagnose = false });
        Assert.Equal(-1, bare.Value.DegreesOfFreedom);
        Assert.Empty(bare.Value.FreeEntities);
        Assert.Equal(Bits(frame.Value), Bits(bare.Value));
    }

    public static TheoryData<string> Large => ["swarf chain", "chain", "grid", "profile"];

    private static ConstrainedSketch MakeLarge(string name) => name == "swarf chain" ? Chain(200) : TimingSketches.Make(name, 200);

    [Theory]
    [MemberData(nameof(Large))]
    public void Diagnosing_a_200_entity_sketch_allocates_less_than_solving_it(string name)
    {
        // Measured on 17E's code, re-solving after a dimension change: the diagnostics allocate 0.44 to 0.77 times what the
        // solve does (17B's dense basis: 17 times, 18 MB, for the chain of 200 lines); the bound leaves room, and catches a
        // dense step coming back
        var (id, value) = name == "swarf chain" ? ("len100", 12.5) : TimingSketches.Change(name, 200);
        var sketch = Solved(MakeLarge(name)).Sketch.WithValue(id, value);
        var bare = new SketchSolveOptions { Diagnose = false };
        sketch.Solve();
        sketch.Solve(bare);
        long before = GC.GetAllocatedBytesForCurrentThread();
        var solved = sketch.Solve(bare);
        long solving = GC.GetAllocatedBytesForCurrentThread() - before;
        before = GC.GetAllocatedBytesForCurrentThread();
        var diagnosed = sketch.Solve();
        long both = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.True(diagnosed.IsSuccess && solved.IsSuccess);
        Assert.Equal(0, diagnosed.Value.DegreesOfFreedom);
        Assert.True(both - solving < solving, $"the diagnostics allocated {both - solving} bytes, the solve {solving}");
    }
}
