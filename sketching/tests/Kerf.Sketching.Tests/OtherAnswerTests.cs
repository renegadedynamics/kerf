using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Swarf's request 24: with <see cref="SketchSolveOptions.OtherAnswerWithin"/>, a solved sketch whose equations can't rule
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
        sketch.Solve(new SketchSolveOptions { OtherAnswerWithin = within });

    [Fact]
    public void The_request_s_hole_is_warned_of_with_its_other_answer_found()
    {
        // 5.000001 from the start: the answers are 2·√(5.000001² − 25) = 0.006325 mm apart
        var result = Solve(Hole(5.000001, 0.5), 0.01);
        Assert.True(result.IsSuccess);
        var issue = Assert.Single(result.Value.Issues);
        Assert.Equal(SketchCodes.OtherAnswerNear, issue.Code);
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
        Assert.Empty(result.Value.Issues);
    }

    [Fact]
    public void With_the_option_off_nothing_is_said_and_the_numbers_are_the_same()
    {
        var off = Hole(5.000001, 0.5).Solve();
        var on = Solve(Hole(5.000001, 0.5), 0.01);
        Assert.Empty(off.Value.Issues);
        Assert.Equal(Bits(off.Value), Bits(on.Value));
    }

    [Fact]
    public void Exactly_touching_is_left_to_the_ambiguous_warning()
    {
        // From exactly 5: the circle touches the line, 17F's case; not said twice
        var result = Solve(Hole(5, 0), 0.01);
        Assert.True(result.IsSuccess);
        Assert.DoesNotContain(result.Value.Issues, i => i.Code == SketchCodes.OtherAnswerNear);
        Assert.Contains(result.Value.Issues, i => i.Code == SketchCodes.Ambiguous);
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
        Assert.Contains(result.Value.Issues, i => i.Code == SketchCodes.Ambiguous);
        Assert.DoesNotContain(result.Value.Issues, i => i.Code == SketchCodes.OtherAnswerNear);
    }

    [Fact]
    public void Linear_equations_have_one_answer_and_say_nothing()
    {
        // A rectangle of fixed sides: every row linear in what moves
        var result = Solve(new ConstrainedSketch().Point("p", new(1, 1)).Point("q", new(5, 2)).HorizontalDistance("h", "p", "q", 4)
            .Fix("f", "p").VerticalDistance("v", "p", "q", 1), 0.01);
        Assert.Empty(result.Value.Issues);
    }

    [Fact]
    public void A_sketch_with_features_shorter_than_four_times_the_distance_can_t_be_judged()
    {
        // A hole of radius 3 on the same edge, asked about 2 mm: its lengths (5 mm) are under four times that
        var result = Solve(Hole(6, 1), 2);
        var issue = Assert.Single(result.Value.Issues);
        Assert.Equal(SketchCodes.OtherAnswerNear, issue.Code);
        Assert.Contains("can't be judged", issue.Message);
        Assert.False(issue.TryGetValue(SketchValues.Apart, out _));
    }

    [Fact]
    public void A_sketch_with_freedoms_left_is_judged_by_its_sheet()
    {
        // The hole's radius free: one freedom, which doesn't make the answers nearer; near ones still said
        var near = Solve(Hole(5.000001, 0.5).Remove("r"), 0.01);
        Assert.Equal(1, near.Value.DegreesOfFreedom);
        Assert.Contains(near.Value.Issues, i => i.Code == SketchCodes.OtherAnswerNear);

        var far = Solve(Hole(6, 1).Remove("r"), 0.01);
        Assert.Empty(far.Value.Issues);
    }

    [Fact]
    public void A_drag_frame_is_judged_too()
    {
        var frame = Hole(5.000001, 0.5).Solve(new SketchSolveOptions { OtherAnswerWithin = 0.01, Drag = [new("hole.center", new(1, 6))] });
        Assert.True(frame.IsSuccess);
        Assert.Contains(frame.Value.Issues, i => i.Code == SketchCodes.OtherAnswerNear);
    }

    [Fact]
    public void A_distance_that_isn_t_a_finite_length_is_refused()
    {
        Assert.Throws<ArgumentOutOfRangeException>(() => Hole(6, 1).Solve(new SketchSolveOptions { OtherAnswerWithin = -1 }));
        Assert.Throws<ArgumentOutOfRangeException>(() => Hole(6, 1).Solve(new SketchSolveOptions { OtherAnswerWithin = double.NaN }));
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
            Assert.DoesNotContain(result.Value.Issues, i => i.Code == SketchCodes.OtherAnswerNear);
        }
    }

    [Fact]
    public void The_timing_sketches_have_no_near_answers()
    {
        foreach (string family in TimingSketches.Families)
        {
            foreach (int size in new[] { 10, 50 })
            {
                var result = Solve(TimingSketches.Make(family, size), 0.01);
                Assert.True(result.IsSuccess, family + size);
                Assert.DoesNotContain(result.Value.Issues, i => i.Code == SketchCodes.OtherAnswerNear);
            }
        }
    }
}
