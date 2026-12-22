using Kerf.Sketching.Diagnostics;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Swarf's request 24: with <see cref="SketchSolveOptions.AlternativeSolutionDistance"/>, a solved sketch whose equations can't rule
/// out another answer within the distance says so (<c>sketching.other-answer-near</c>), with how far the other answer is
/// where it can be found; one whose answers are further apart says nothing; and where it can't be judged, it says that,
/// never "far". Written fresh.
/// </summary>
public class OtherAnswerTests
{
    // A hole of radius 3, 'apart' mm from the start of a fixed edge along x and 5 mm from the edge: its centre is on a
    // circle about the edge's start and on a line 5 above the edge, two answers ±√(apart² − 25) along x
    private static ConstrainedSketch Hole(double fromStart, double drawnX) => new ConstrainedSketch()
        .Line("edge", new(0, 0), new(60, 0)).Fix("fe", "edge")
        .Circle("hole", new(drawnX, 5.2), 3).Radius("r", "hole", 3)
        .Distance("d1", "hole.center", "edge.start", fromStart).Distance("d2", "hole.center", "edge", 5);

    private static Result<SketchSolution> Solve(ConstrainedSketch sketch, double within) =>
        sketch.Solve(new SketchSolveOptions { AlternativeSolutionDistance = within });

    [Fact]
    public void The_request_s_hole_is_warned_of_with_its_other_answer_found()
    {
        // 5.000001 from the start: the answers are 2·√(5.000001² − 25) = 0.006325 mm apart
        var result = Solve(Hole(5.000001, 0.5), 0.01);
        Assert.True(result.IsSuccess);
        var issue = Assert.Single(result.Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.OtherAnswerNear, issue.Code);
        Assert.Equal(Severity.Warning, issue.Severity);
        Assert.True(issue.TryGetValue(SketchValues.Within, out double within));
        Assert.Equal(0.01, within);
        Assert.True(issue.TryGetValue(SketchValues.Apart, out double apart));
        Near(2 * Math.Sqrt(5.000001 * 5.000001 - 25), apart, 1e-6);
        Assert.True(issue.TryGetValue(SketchValues.Found, out double found));
        Assert.Equal(1, found);
        Assert.Contains("d1", issue.Ids);
        Assert.Contains("d2", issue.Ids);
        Assert.Contains("hole", issue.Ids);
        Assert.Contains("found by solving from there", issue.Message);
    }

    [Theory]
    [InlineData(5.00001)]   // 0.02 apart
    [InlineData(5.1)]
    [InlineData(6.0)]
    public void Answers_further_apart_than_asked_say_nothing(double fromStart)
    {
        var result = Solve(Hole(fromStart, 1), 0.01);
        Assert.True(result.IsSuccess);
        Assert.Empty(result.Value.Diagnostics);
    }

    [Fact]
    public void With_the_option_off_nothing_is_said_and_the_numbers_are_the_same()
    {
        var off = Hole(5.000001, 0.5).Solve();
        var on = Solve(Hole(5.000001, 0.5), 0.01);
        Assert.Empty(off.Value.Diagnostics);
        Assert.Equal(Bits(off.Value), Bits(on.Value));
    }

    [Fact]
    public void Exactly_touching_is_left_to_the_ambiguous_warning()
    {
        // From exactly 5: the circle touches the line, 17F's case; not said twice
        var result = Solve(Hole(5, 0), 0.01);
        Assert.True(result.IsSuccess);
        Assert.DoesNotContain(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.OtherAnswerNear);
        Assert.Contains(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.Ambiguous);
    }

    [Fact]
    public void A_hair_off_touching_is_left_to_the_ambiguous_warning()
    {
        // 17F's triangle of sides 10, 5 and 5.0000001, its third corner a hair off flat: the two answers (up and down)
        // are about 0.002 mm apart, which 17F already warns of; not said twice
        var sketch = new ConstrainedSketch()
            .Line("ab", new(0, 0), new(10, 0)).Line("bc", new(10, 0), new(5, 0.7)).Line("ca", new(5, 0.7), new(0, 0))
            .Coincident("k1", "ab.end", "bc.start").Coincident("k2", "bc.end", "ca.start").Coincident("k3", "ca.end", "ab.start")
            .Fix("o", "ab").Length("lb", "bc", 5).Length("lc", "ca", 5.0000001);
        var result = Solve(sketch, 0.01);
        Assert.True(result.IsSuccess);
        Assert.Contains(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.Ambiguous);
        Assert.DoesNotContain(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.OtherAnswerNear);
    }

    [Fact]
    public void Linear_equations_have_one_answer_and_say_nothing()
    {
        // A rectangle of fixed sides: every row linear in what moves
        var result = Solve(new ConstrainedSketch().Point("p", new(1, 1)).Point("q", new(5, 2)).HorizontalDistance("h", "p", "q", 4)
            .Fix("f", "p").VerticalDistance("v", "p", "q", 1), 0.01);
        Assert.Empty(result.Value.Diagnostics);
    }

    [Fact]
    public void A_length_the_distance_could_bring_to_zero_can_t_be_judged()
    {
        // The hole's centre 6 mm from the edge's start, asked about 6.5 mm: the distance row divides by a length that could
        // reach zero within it, so its curvature there has no bound
        var issue = Assert.Single(Solve(Hole(6, 1), 6.5).Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.OtherAnswerNear, issue.Code);
        Assert.Contains("can't be judged", issue.Message);
        Assert.Equal(["d1"], issue.Ids.AsEnumerable());
        Assert.False(issue.TryGetValue(SketchValues.Apart, out _));
    }

    [Fact]
    public void The_curvature_is_bounded_over_the_whole_distance_not_at_the_answer()
    {
        // 5.5 mm from the edge's start, asked about 2.5 mm: the least singular value, 0.3015, is more than the distance row's
        // curvature at the answer allows (2.5/(2·5.5) = 0.227) but not what it may reach within 2.5 mm (2.5/(2·3) = 0.417).
        // So nothing is ruled out; the one other answer, 4.583 mm away, is found and said as only that
        var issue = Assert.Single(Solve(Hole(5.5, 2), 2.5).Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.OtherAnswerNear, issue.Code);
        Assert.True(issue.TryGetValue(SketchValues.Apart, out double apart));
        Near(2 * Math.Sqrt(5.5 * 5.5 - 25), apart, 1e-6);
        Assert.True(issue.TryGetValue(SketchValues.Found, out double found));
        Assert.Equal(1, found);
        Assert.Contains("found one other answer", issue.Message);
        Assert.Contains("there may be others", issue.Message);

        // And at 2 mm the bound over the ball (2/(2·3.5) = 0.286) is under it: none within
        Assert.Empty(Solve(Hole(5.5, 2), 2).Value.Diagnostics);
    }

    [Fact]
    public void With_freedoms_no_other_sheet_comes_within_the_distance_at_three_halves()
    {
        // The radius free: one freedom. 5.00001 mm from the start (least singular value 0.001414), L about 0.2. Asked about
        // 0.006: with no freedoms L·d/2 = 0.0006 passes; with freedoms L·3d/2 = 0.0018 doesn't (L·d = 0.0012 would have);
        // asked about 0.004, L·3d/2 = 0.0012 passes, and no other sheet of answers comes within it
        Assert.Empty(Solve(Hole(5.00001, 1), 0.006).Value.Diagnostics);
        var free = Solve(Hole(5.00001, 1).Remove("r"), 0.006).Value;
        Assert.Equal(1, free.DegreesOfFreedom);
        Assert.Contains(free.Diagnostics, i => i.Code == SketchingDiagnostics.OtherAnswerNear);
        Assert.Empty(Solve(Hole(5.00001, 1).Remove("r"), 0.004).Value.Diagnostics);
    }

    // A line from a fixed start to an end held by linear distances from a fixed point: the line can move as far as any
    // bound over the ball knows, so a point-from-line or an offset row reading it has curvature there
    private static ConstrainedSketch MovingLine() => new ConstrainedSketch().Point("q", new(0, 0)).Fix("fq", "q")
        .Line("l", new(0, 0), new(10, 0.5)).Fix("fs", "l.start")
        .HorizontalDistance("hx", "q", "l.end", 10).VerticalDistance("vy", "q", "l.end", 1);

    [Fact]
    public void A_point_on_a_line_that_moves_is_judged_by_the_line_s_curvature()
    {
        // Every other row is linear: only 'on''s bound (≈ 1.2 over 3 mm) stands between the count and silence
        var sketch = MovingLine().Point("p", new(5, 0.6)).On("on", "p", "l").HorizontalDistance("hp", "q", "p", 5);
        var issue = Assert.Single(Solve(sketch, 3).Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.OtherAnswerNear, issue.Code);
        Assert.Contains("on", issue.Ids);
        Assert.Empty(Solve(sketch, 0.1).Value.Diagnostics);
    }

    [Fact]
    public void An_offset_of_a_line_that_moves_is_judged_by_its_normal_s_curvature()
    {
        // The copy 8 to the left of a line that moves: only the offset's unit terms have curvature
        double nx = -1 / Math.Sqrt(101), ny = 10 / Math.Sqrt(101);
        var sketch = MovingLine().Line("c", new(8 * nx + 0.1, 8 * ny), new(10 + 8 * nx, 1 + 8 * ny - 0.1)).Offset("o", "c", "l", 8);
        var issue = Assert.Single(Solve(sketch, 3).Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.OtherAnswerNear, issue.Code);
        Assert.Empty(Solve(sketch, 0.1).Value.Diagnostics);
    }

    [Fact]
    public void The_answer_met_within_the_tolerance_is_allowed_for()
    {
        // L over a radius R as a distance row 5 from its fixed end has it, 1/(5 − R); asked about 0.01, no freedoms
        static double L(double radius) => 1 / (5 - radius);
        double exact = OtherAnswers.Threshold(L, 0.01, 0, false);
        Near(0.5 * 0.01 / 4.99, exact, 1e-15);

        // A residual of 10⁻⁷ mm puts the exact answer up to ε = 2·10⁻⁷/0.001002 ≈ 0.0002 away: the threshold rises by
        // about L·ε, so a least singular value of 0.00103 proves nothing more
        double met = OtherAnswers.Threshold(L, 0.01, 1e-7, false);
        Assert.True(met > 0.00103 && exact < 0.00103, $"{met:R} and {exact:R}");

        // Exactly L over the ball of radius d + ε, times d/2 + ε: the ball grows with ε as well as the threshold
        double epsilon = 2e-7 / exact;
        Near(L(0.01 + epsilon) * (0.005 + epsilon), met, 1e-18);

        // With freedoms it is three times as strict; and where the
        // residual is too large for Kantorovich's theorem to place the exact answer, nothing is proved
        Near(3 * exact, OtherAnswers.Threshold(L, 0.01, 0, true), 1e-15);
        Assert.True(double.IsNaN(OtherAnswers.Threshold(L, 0.01, 1e-3, false)));
    }

    // The hole of the request on an edge moved 10 along x, solved, and its system and diagnostics' context: the answer met,
    // for Check to be given as it is or off by a known amount
    private static (SketchDiagnostics.Context Context, double[] X, Solving.SketchSystem System) Met(double fromStart)
    {
        var sketch = new ConstrainedSketch().Line("edge", new(10, 0), new(70, 0)).Fix("fe", "edge")
            .Circle("hole", new(10.5, 5.2), 3).Radius("r", "hole", 3)
            .Distance("d1", "hole.center", "edge.start", fromStart).Distance("d2", "hole.center", "edge", 5);
        var system = new Solving.SketchSystem(Solved(sketch).Sketch);
        return (new SketchDiagnostics.Context(system), (double[])system.Start.Clone(), system);
    }

    [Fact]
    public void Check_places_the_exact_answer_from_the_answer_met()
    {
        // 5.00001 from the start: least singular value 0.0014142. Asked about 0.01403, the threshold with the answer exact is
        // 0.0014069, half a per cent under it: silent
        var (context, x, system) = Met(5.00001);
        Assert.Null(OtherAnswers.Check(context, x, 0.01403, []));

        // The hole's centre 6·10⁻⁸ mm up, within the tolerance: the residual, about 8.5·10⁻⁸, puts the exact answer up to
        // ε ≈ 1.2·10⁻⁴ away, which raises the threshold past it: nothing is proved
        var off = (double[])x.Clone();
        off[system.Offset("hole") + 1] += 6e-8;
        Assert.NotNull(OtherAnswers.Check(context, off, 0.01403, []));

        // The edge's fixed start 6·10⁻⁸ up instead: a held variable, set back where its fix holds it (−Constant/D0, its
        // anchor) before anything is worked out, so nothing changes
        var held = (double[])x.Clone();
        held[system.Offset("edge") + 1] += 6e-8;
        Assert.Null(OtherAnswers.Check(context, held, 0.01403, []));
    }

    [Fact]
    public void A_point_on_a_spline_or_an_ellipse_can_t_be_judged()
    {
        var spline = Solve(new ConstrainedSketch().Spline("s", [new(0, 0), new(5, 5), new(10, 0), new(15, 5)]).Fix("fs", "s")
            .Point("p", new(7, 2.6)).On("on", "p", "s").HorizontalDistance("h", "s.start", "p", 7), 0.01);
        var issue = Assert.Single(spline.Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.OtherAnswerNear, issue.Code);
        Assert.Contains("spline", issue.Message);
        Assert.Contains("on", issue.Ids);

        var ellipse = Solve(new ConstrainedSketch().Ellipse("e", new(0, 0), new(5, 0), 3).Fix("fe", "e")
            .Point("p", new(3, 2.3)).On("on", "p", "e").HorizontalDistance("h", "e.center", "p", 3), 0.01);
        Assert.Contains(ellipse.Diagnostics, i => i.Code == SketchingDiagnostics.OtherAnswerNear && i.Message.Contains("ellipse"));
    }

    [Fact]
    public void The_count_allows_for_the_factor_s_rounding()
    {
        // 100 independent rows, J·Jᵀ = I: every singular value is 1. Shifted by 1 − 10⁻¹⁰, every pivot is 10⁻¹⁰, but the
        // factor's rounding could be 4m²·u·101 ≈ 4.5 × 10⁻¹⁰, so the count can't say none is under: no factor
        int[][] variables = [.. Enumerable.Range(0, 100).Select(i => new[] { i })];
        double[][] values = [.. Enumerable.Range(0, 100).Select(_ => new[] { 1.0 })];
        Assert.Null(GramFactor.Factor(100, variables, values, 1 - 1e-10, true, out _));
        Assert.NotNull(GramFactor.Factor(100, variables, values, 1 - 1e-8, true, out _));
    }

    [Fact]
    public void A_factor_that_grows_too_much_is_no_factor()
    {
        // J·Jᵀ − 1·I = [[1e-10, 1], [1, 1]] (rows (√(1 + 1e-10), 0) and (1, 1)): unpivoted, its first pivot is 1e-10 and
        // its factor grows to 1e10, whose signs can't be read, so it rules nothing out
        int[][] variables = [[0, 1], [0, 1]];
        double[][] values = [[Math.Sqrt(1 + 1e-10), 0], [1, 1]];
        Assert.Null(GramFactor.Factor(2, variables, values, 1, false, out _));
        Assert.NotNull(GramFactor.Factor(2, variables, values, 0, false, out _));
    }

    [Fact]
    public void A_sketch_with_freedoms_left_is_judged_by_its_sheet()
    {
        // The hole's radius free: one freedom, which doesn't make the answers nearer; near ones still said
        var near = Solve(Hole(5.000001, 0.5).Remove("r"), 0.01);
        Assert.Equal(1, near.Value.DegreesOfFreedom);
        Assert.Contains(near.Value.Diagnostics, i => i.Code == SketchingDiagnostics.OtherAnswerNear);

        var far = Solve(Hole(6, 1).Remove("r"), 0.01);
        Assert.Empty(far.Value.Diagnostics);
    }

    [Fact]
    public void A_drag_frame_is_judged_too()
    {
        var frame = Hole(5.000001, 0.5).Solve(new SketchSolveOptions { AlternativeSolutionDistance = 0.01, Drags = [new("hole.center", new(1, 6))] });
        Assert.True(frame.IsSuccess);
        Assert.Contains(frame.Value.Diagnostics, i => i.Code == SketchingDiagnostics.OtherAnswerNear);
    }

    [Fact]
    public void A_distance_that_isn_t_a_finite_length_is_refused()
    {
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Hole(6, 1).Solve(new SketchSolveOptions { AlternativeSolutionDistance = -1 }));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Hole(6, 1).Solve(new SketchSolveOptions { AlternativeSolutionDistance = double.NaN }));
    }

    [Fact]
    public void The_classic_sketches_have_no_near_answers()
    {
        (string, ConstrainedSketch)[] all = [("rectangle", ClassicSketches.RectangleSketch()), ("slot", ClassicSketches.SlotSketch()),
            ("slot of curves", ClassicSketches.SlotSketch(true)), ("L bracket", ClassicSketches.LBracket()), ("hexagon", ClassicSketches.Hexagon()),
            ("rounded rectangle", ClassicSketches.RoundedRectangle()), ("rounded rectangle of curves", ClassicSketches.RoundedRectangle(true))];
        foreach (var (name, sketch) in all)
        {
            var result = Solve(sketch, 0.01);
            Assert.True(result.IsSuccess, name);
            Assert.DoesNotContain(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.OtherAnswerNear);
        }
    }

    [Fact]
    public void The_small_timing_sketches_have_no_near_answers_and_the_large_flexible_ones_are_not_ruled_out()
    {
        foreach (string family in TimingSketches.Families)
        {
            var result = Solve(TimingSketches.Make(family, 10), 0.01);
            Assert.True(result.IsSuccess, family);
            Assert.DoesNotContain(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.OtherAnswerNear);
        }

        // A chain of 50 lines has a least singular value of 0.0011 where 0.0034 is needed: its weak direction barely bends
        // its equations, but that isn't proved, so it is said
        var chain = Solve(TimingSketches.Make("chain", 50), 0.01);
        Assert.Contains(chain.Value.Diagnostics, i => i.Code == SketchingDiagnostics.OtherAnswerNear && i.Message.Contains("can't rule out"));
    }
}
