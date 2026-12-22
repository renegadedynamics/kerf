using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// The timing sketches (unit 17C; <see cref="TimingSketches"/>) solve to the geometry their constraints say, worked by
/// hand; their re-solves and drag frames succeed; and their solved bits are those recorded, which the browser check
/// (interpreted and AOT) compares with too.
/// </summary>
public class TimingSketchTests
{
    public static TheoryData<string, int> Cases => ResolveTests.Cases();

    [Theory]
    [InlineData(10)]
    [InlineData(50)]
    [InlineData(200)]
    public void The_chain_is_a_staircase_of_its_lengths_at_0_and_60_degrees(int n)
    {
        var s = Solved(TimingSketches.Chain(n));
        double x = 0, y = 0, h = Math.Sqrt(3) / 2;
        for (int i = 0; i < n; i++)
        {
            double length = 10 + (i % 4 == 3 ? i - 1 : i) % 3;
            At(s, $"l{i}.start", x, y, 1e-9);
            x += i % 2 == 0 ? length : 0.5 * length;
            y += i % 2 == 0 ? 0 : h * length;
            At(s, $"l{i}.end", x, y, 1e-9);
        }
    }

    [Theory]
    [InlineData(2)]
    [InlineData(10)]
    [InlineData(40)]
    public void The_grid_s_cells_are_where_and_what_size_they_are_dimensioned(int cells)
    {
        var s = Solved(TimingSketches.Grid(cells));
        for (int j = 0; j < cells; j++)
        {
            double x0 = 14 * (j % 8), y0 = 10 * (j / 8), w = 8 + j % 3, h = 5 + j % 2;
            At(s, $"b{j}.start", x0, y0, 1e-9);
            At(s, $"r{j}.start", x0 + w, y0, 1e-9);
            At(s, $"t{j}.start", x0 + w, y0 + h, 1e-9);
            At(s, $"l{j}.start", x0, y0 + h, 1e-9);
            At(s, $"c{j}.center", x0 + 4, y0 + 2.5, 1e-9);
            Near(1.5, ((SketchCircle)s.Entity($"c{j}")).Radius, 1e-9);
        }
    }

    [Theory]
    [InlineData(6)]
    [InlineData(26)]
    [InlineData(100)]
    public void The_profile_is_a_regular_rounded_star(int corners)
    {
        var s = Solved(TimingSketches.Profile(corners));
        At(s, "line0.start", 0, 0, 1e-12);
        for (int i = 0; i < corners; i++)
        {
            // Every side 10, the two left to the closure too; every arc radius 2, sweeping its corner's turn
            Near(10, ((SketchLine)s.Entity($"line{i}")).Length, 1e-9);
            var arc = (SketchArc)s.Entity($"arc{i}");
            Near(2, arc.Radius, 1e-9);
            Near(i % 2 == 0 ? TimingSketches.Left(corners) : TimingSketches.Right, arc.SweepAngle.Degrees, 1e-9);
        }

        // Each pair of corners turns the profile by 720°/corners, so the start of line 2k is the start of line 0 turned
        // by k·720°/corners about the profile's centre, and all of them are as far from the centre
        double ax = s.Position("line0.start").X, ay = s.Position("line0.start").Y;
        double cx = 0, cy = 0;
        for (int i = 0; i < corners; i += 2)
        {
            cx += s.Position($"line{i}.start").X;
            cy += s.Position($"line{i}.start").Y;
        }

        cx /= corners / 2;
        cy /= corners / 2;
        double radius = Math.Sqrt((ax - cx) * (ax - cx) + (ay - cy) * (ay - cy));
        for (int i = 0; i < corners; i += 2)
        {
            var p = s.Position($"line{i}.start");
            Near(radius, Math.Sqrt((p.X - cx) * (p.X - cx) + (p.Y - cy) * (p.Y - cy)), 1e-9);
        }
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void The_re_solve_and_the_drag_frame_succeed(string family, int size)
    {
        var solved = Solved(TimingSketches.Make(family, size));
        var (id, value) = TimingSketches.Change(family, size);
        var changed = Solved(solved.Sketch.WithValue(id, value));
        Near(value, changed.Measure(id).Number(), 1e-9);

        var (free, point, target) = TimingSketches.Drag(family, size, solved.Sketch);
        var frame = free.Solve(new SketchSolveOptions { Drags = [new(point, target)] });
        Assert.True(frame.IsSuccess, frame.IsSuccess ? "" : frame.Error!.ToString());
        Assert.True(frame.Value.MaximumResidual <= ConstrainedSketch.Tolerance);
        if (family != "profile")
            At(frame.Value, point, target.X, target.Y, 1e-9);   // the chain and the grid can reach it; the profile only scales
    }

    // The solved bits' hashes, from scratch, after the dimension change, and of the drag frame, recorded on Windows x64
    // (RyuJIT); the browser check prints the same
    public static TheoryData<string, int, string, string, string> Recorded => new()
    {
        { "chain", 10, "0da7bb6331d76d32", "5aa62e3e4b4e36ff", "39be29faa64ab311" },
        { "chain", 50, "5439fe7513b02a59", "a7d086e0ead2197b", "8548286ab5e134c8" },
        { "chain", 200, "bdaf320d50083246", "cdd2b356e1cb7294", "4c49d90140223a72" },
        { "grid", 10, "f7e380e3773ab168", "ee8c8459e7346cec", "413004a02958c64c" },
        { "grid", 50, "a7da25ae9df95173", "4e2ab83e0506e2fc", "ec6cdaa2c1a287a9" },
        { "grid", 200, "fb538651688a7fb6", "0fd55d59f3558480", "5851e9d14b1c9a75" },
        { "profile", 10, "ca9273b4a9dc26d5", "77519eb3f9eae263", "3c3104eab3f2a352" },
        { "profile", 50, "da1faec508d8ff2e", "57bd788b5073bd9f", "3b3bd002a33acc68" },
        { "profile", 200, "2e8306d371e3fdd9", "e1c86950d2e028f6", "ac9aa273ff620464" },
    };

    [Theory]
    [MemberData(nameof(Recorded))]
    public void The_solved_bits_are_those_recorded(string family, int size, string scratch, string resolve, string drag)
    {
        var (s, r, d) = Hashes(family, size);
        Assert.Equal((scratch, resolve, drag), (s, r, d));
    }

    /// <summary>The three hashes of a timing sketch: solved from scratch, re-solved after its dimension change, its drag frame.</summary>
    internal static (string Scratch, string Resolve, string Drag) Hashes(string family, int size)
    {
        var solved = Solved(TimingSketches.Make(family, size));
        var (id, value) = TimingSketches.Change(family, size);
        var changed = Solved(solved.Sketch.WithValue(id, value));
        var (free, point, target) = TimingSketches.Drag(family, size, solved.Sketch);
        var frame = free.Solve(new SketchSolveOptions { Drags = [new(point, target)] }).Value;
        return (DeterminismTests.Hash(Bits(solved)), DeterminismTests.Hash(Bits(changed)), DeterminismTests.Hash(Bits(frame)));
    }
}
