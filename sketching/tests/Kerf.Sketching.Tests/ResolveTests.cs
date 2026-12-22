using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Re-solving from a previous solution (unit 17C; sketching/docs/dragging.md): the structure a solve keeps for the next
/// (<c>SolveStructure</c>) changes what it costs, never what it gives. Each warm solve, which reuses it, is compared by bits
/// with a cold one, from a sketch built afresh with the same positions, which works everything out again.
/// </summary>
public class ResolveTests
{
    public static TheoryData<string, int> Cases()
    {
        var data = new TheoryData<string, int>();
        foreach (string family in TimingSketches.Families)
        {
            foreach (int size in TimingSketches.Sizes)
                data.Add(family, size);
        }

        return data;
    }

    // The sketch built afresh (its own structure, nothing kept) with every entity where it is in 'at'
    private static ConstrainedSketch Afresh(ConstrainedSketch fresh, ConstrainedSketch at)
    {
        foreach (var e in at.Entities)
        {
            if (e is SketchCircle circle)
                fresh = fresh.WithRadius(e.Id, circle.Radius);
            for (int i = 0; i < e.PointNames.Length; i++)
                fresh = fresh.WithPoint(e.PointNames[i].Length == 0 ? e.Id : e.Id + "." + e.PointNames[i], e.PointAt(i));
        }

        return fresh;
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void A_re_solve_after_a_dimension_changes_gives_the_bits_of_a_solve_from_scratch(string family, int size)
    {
        var sketch = TimingSketches.Make(family, size);
        var solved = Solved(sketch);
        var (id, value) = TimingSketches.Change(family, size);
        var warm = solved.Sketch.WithValue(id, value);
        var cold = Afresh(TimingSketches.Make(family, size), solved.Sketch).WithValue(id, value);

        // The warm sketch shares the structure of the first solve, pattern and all; the cold one starts with nothing
        Assert.Same(sketch.Structure, warm.Structure);
        var kept = warm.Structure.Kept(dragged: false);
        Assert.NotNull(kept);
        Assert.Null(cold.Structure.Kept(dragged: false));

        long[] warmBits = Bits(Solved(warm));
        Assert.Same(kept, warm.Structure.Kept(dragged: false));
        Assert.Equal(Bits(Solved(cold)), warmBits);
        Assert.NotSame(kept, cold.Structure.Kept(dragged: false));
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void Drag_frames_give_the_bits_of_solves_from_scratch(string family, int size)
    {
        var solved = Solved(TimingSketches.Make(family, size));
        var (free, point, target) = TimingSketches.Drag(family, size, solved.Sketch);
        var frame = free;
        for (int i = 0; i < 4; i++)
        {
            var options = new SketchSolveOptions { Drags = [new(point, new(target.X + 0.25 * i, target.Y + 0.125 * i))] };
            var cold = Afresh(TimingSketches.Drag(family, size, Solved(TimingSketches.Make(family, size)).Sketch).Free, frame);
            var warm = frame.Solve(options);
            Assert.True(warm.IsSuccess, warm.IsSuccess ? "" : warm.Error!.ToString());
            Assert.Equal(Bits(cold.Solve(options).Value), Bits(warm.Value));
            frame = warm.Value.Sketch;
        }
    }

    [Fact]
    public void A_point_moved_and_re_solved_gives_the_bits_of_a_solve_from_scratch()
    {
        var sketch = ClassicSketches.RoundedRectangle().Remove("anchor");
        var solved = Solved(sketch);
        var moved = solved.Sketch.WithPoint("bl.center", new(6, 4.5));
        Assert.Same(sketch.Structure, moved.Structure);
        var cold = Afresh(ClassicSketches.RoundedRectangle().Remove("anchor"), moved);
        Assert.Equal(Bits(Solved(cold)), Bits(Solved(moved)));
    }

    [Fact]
    public void A_kept_pattern_that_no_longer_fits_is_worked_out_again()
    {
        // Dragging one point, then another: the drag's pattern differs, and the second is worked out afresh, giving the
        // bits of a cold solve
        var solved = Solved(ClassicSketches.RectangleSketch().Remove("height"));
        var first = solved.Sketch.Solve(new SketchSolveOptions { Drags = [new("top.start", new(41, 25))] }).Value;
        var firstPattern = first.Sketch.Structure.Kept(dragged: true);
        var options = new SketchSolveOptions { Drags = [new("left.start", new(-1, 26))] };
        var second = first.Sketch.Solve(options).Value;
        Assert.NotSame(firstPattern, second.Sketch.Structure.Kept(dragged: true));
        var cold = Afresh(ClassicSketches.RectangleSketch().Remove("height"), first.Sketch);
        Assert.Equal(Bits(cold.Solve(options).Value), Bits(second));
    }

    [Fact]
    public void A_dimension_made_driven_doesn_t_share_the_structure()
    {
        var sketch = ClassicSketches.RectangleSketch();
        Assert.Same(sketch.Structure, sketch.WithValue("width", 45).Structure);
        Assert.Same(sketch.Structure, sketch.WithPoint("top.end", new(2, 22)).Structure);
        Assert.NotSame(sketch.Structure, sketch.AsDriven("width").Structure);
        Assert.NotSame(sketch.Structure, sketch.Remove("origin").Structure);
    }

    [Fact]
    public void Solves_sharing_a_structure_on_two_threads_give_the_same_bits()
    {
        var sketch = TimingSketches.Make("profile", 50);
        var solved = Solved(sketch);
        long[] expected = Bits(Solved(Afresh(TimingSketches.Make("profile", 50), solved.Sketch).WithValue("side", 10.5)));
        var results = new long[2][];
        var threads = Enumerable.Range(0, 2).Select(t => new Thread(() =>
        {
            for (int i = 0; i < 5; i++)
                results[t] = Bits(Solved(solved.Sketch.WithValue("side", 10.5)));
        })).ToArray();
        foreach (var thread in threads)
            thread.Start();
        foreach (var thread in threads)
            thread.Join();
        Assert.Equal(expected, results[0]);
        Assert.Equal(expected, results[1]);
    }
}
