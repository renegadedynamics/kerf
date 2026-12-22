using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Dragging (unit 17C; sketching/docs/dragging.md), against geometry worked by hand: the dragged point goes as near its
/// target as the constraints allow, then the rest moves as little as it can from where it was.
/// </summary>
public class DraggingTests
{
    private static SketchSolution Dragged(ConstrainedSketch sketch, params (string Point, Point2D Target)[] drags)
    {
        var result = sketch.Solve(new SketchSolveOptions { Drags = [.. drags.Select(d => new SketchDrag(d.Point, d.Target))] });
        Assert.True(result.IsSuccess, result.IsSuccess ? "" : result.Error!.ToString());
        Assert.True(result.Value.MaximumResidual <= ConstrainedSketch.Tolerance);
        return result.Value;
    }

    // A circle of radius 5 about the origin, fixed, with a point on it at (5, 0)
    private static ConstrainedSketch PointOnCircle() =>
        new ConstrainedSketch().Circle("c", new(0, 0), 5).Fix("fixed", "c").Point("p", new(5, 0)).On("on", "p", "c");

    [Theory]
    [InlineData(-20, 15, -4, 3)]            // far outside: 25 from the centre, more than twice the radius
    [InlineData(1, 1, 3.5355339059327378, 3.5355339059327378)]   // inside: 5·(1, 1)/√2
    [InlineData(0, 7, 0, 5)]                // a quarter turn round
    [InlineData(-30, -1, -4.997224534895771, -0.16657415116319237)]   // nearly opposite where it is: 5·(−30, −1)/√901
    public void A_point_on_a_fixed_circle_lands_at_the_circle_s_nearest_point_to_the_target(double tx, double ty, double x, double y)
    {
        var s = Dragged(PointOnCircle(), ("p", new(tx, ty)));
        At(s, "p", x, y, 1e-12);
        At(s, "c.center", 0, 0, 1e-15);
        Near(5, ((SketchCircle)s.Entity("c")).Radius, 1e-15);
    }

    [Fact]
    public void A_line_of_fixed_length_turns_about_its_fixed_end_to_point_at_a_far_target()
    {
        var sketch = new ConstrainedSketch().Line("l", new(0, 0), new(10, 0)).Fix("pin", "l.start").Length("len", "l", 10);
        var s = Dragged(sketch, ("l.end", new(30, 40)));
        At(s, "l.end", 6, 8, 1e-12);
        At(s, "l.start", 0, 0, 1e-15);
    }

    // A rectangle 40 × 20, its lower left corner fixed, its sides horizontal and vertical, solved
    private static ConstrainedSketch Rectangle() => new ConstrainedSketch()
        .Line("bottom", new(0, 0), new(40, 0)).Line("right", new(40, 0), new(40, 20))
        .Line("top", new(40, 20), new(0, 20)).Line("left", new(0, 20), new(0, 0))
        .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
        .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
        .Horizontal("h1", "bottom").Horizontal("h2", "top").Vertical("v1", "left").Vertical("v2", "right")
        .Fix("origin", "bottom.start", new(0, 0));

    [Fact]
    public void A_rectangle_s_free_corner_dragged_changes_only_its_free_lengths()
    {
        var s = Dragged(Rectangle(), ("right.end", new(50, 30)));
        At(s, "right.end", 50, 30, 1e-12);
        At(s, "top.start", 50, 30, 1e-12);
        At(s, "bottom.end", 50, 0, 1e-12);
        At(s, "right.start", 50, 0, 1e-12);
        At(s, "top.end", 0, 30, 1e-12);
        At(s, "left.start", 0, 30, 1e-12);
        At(s, "bottom.start", 0, 0, 1e-15);
        At(s, "left.end", 0, 0, 1e-12);
    }

    [Fact]
    public void A_rectangle_with_its_width_dimensioned_lets_the_corner_go_only_up()
    {
        var s = Dragged(Rectangle().Length("width", "bottom", 40), ("right.end", new(50, 30)));
        At(s, "right.end", 40, 30, 1e-12);
        At(s, "top.end", 0, 30, 1e-12);
        At(s, "bottom.end", 40, 0, 1e-12);
    }

    [Fact]
    public void A_point_the_constraints_hold_stays_put_and_the_solve_succeeds()
    {
        var fixedPoint = new ConstrainedSketch().Point("p", new(1, 2)).Fix("f", "p").Point("q", new(5, 5));
        var s = Dragged(fixedPoint, ("p", new(10, -3)));
        At(s, "p", 1, 2, 1e-15);
        At(s, "q", 5, 5, 0);

        // A fully constrained rectangle: nothing moves
        var full = Solved(Rectangle().Length("width", "bottom", 40).Length("height", "left", 20));
        var still = Dragged(full.Sketch, ("top.end", new(-7, 33)));
        foreach (string point in new[] { "bottom.start", "bottom.end", "right.end", "top.end" })
            At(still, point, full.Position(point).X, full.Position(point).Y, 1e-12);
    }

    [Fact]
    public void A_free_point_goes_to_its_target_and_nothing_else_moves()
    {
        var sketch = Solved(Rectangle().Length("width", "bottom", 40).Length("height", "left", 20)).Sketch.Point("free", new(3, 3));
        var s = Dragged(sketch, ("free", new(-12.5, 7.25)));
        At(s, "free", -12.5, 7.25, 1e-12);
        var before = Solved(sketch);
        foreach (var e in before.Entities.Where(e => e.Id != "free"))
            Assert.Equal(e, s.Entity(e.Id));
    }

    [Fact]
    public void The_rest_moves_as_little_as_it_can()
    {
        // A line of length 10, free to move and turn: its end reaches the target, and its start goes to the nearest point to
        // where it was, (0, 0), on the circle of radius 10 about the target
        var sketch = new ConstrainedSketch().Line("l", new(0, 0), new(10, 0)).Length("len", "l", 10);
        var s = Dragged(sketch, ("l.end", new(20, 0)));
        At(s, "l.end", 20, 0, 1e-12);
        At(s, "l.start", 10, 0, 1e-12);

        var turned = Dragged(sketch, ("l.end", new(10, 5)));
        double k = 10 / Math.Sqrt(125);
        At(turned, "l.end", 10, 5, 1e-12);
        At(turned, "l.start", 10 - 10 * k, 5 - 5 * k, 1e-12);
    }

    [Fact]
    public void Two_points_dragged_at_once_each_reach_their_target_when_they_can()
    {
        var s = Dragged(Rectangle(), ("right.end", new(30, 10)), ("top.end", new(0, 10)));
        At(s, "right.end", 30, 10, 1e-12);
        At(s, "top.end", 0, 10, 1e-12);
    }

    [Fact]
    public void Two_pulls_that_can_t_both_be_met_meet_halfway()
    {
        // Both ends of a line of length 10 pulled 30 apart along x: the line lies between, centred, so each end is 10 short
        var sketch = new ConstrainedSketch().Line("l", new(0, 0), new(10, 0)).Length("len", "l", 10);
        var s = Dragged(sketch, ("l.start", new(-15, 0)), ("l.end", new(15, 0)));
        At(s, "l.start", -5, 0, 1e-12);
        At(s, "l.end", 5, 0, 1e-12);
    }

    [Fact]
    public void With_no_drags_it_is_the_plain_solve_bit_for_bit()
    {
        var sketch = ClassicSketches.RoundedRectangle();
        Assert.Equal(Bits(Solved(sketch)), Bits(Dragged(sketch)));
        var result = sketch.Solve(new SketchSolveOptions { Drags = default });
        Assert.Equal(Bits(Solved(sketch)), Bits(result.Value));
    }

    [Fact]
    public void A_drag_from_a_rough_drawing_solves_it_too()
    {
        var s = Dragged(ClassicSketches.RectangleSketch().Remove("origin"), ("top.end", new(-5, 30)));
        At(s, "top.end", -5, 30, 1e-12);
        Near(40, ((SketchLine)s.Entity("bottom")).Length, 1e-12);
        Near(20, ((SketchLine)s.Entity("left")).Length, 1e-12);
    }

    [Fact]
    public void Dragging_frame_by_frame_follows_the_cursor()
    {
        // The end of a pinned line of length 10 dragged round a quarter turn in twenty frames, each from the last
        var sketch = new ConstrainedSketch().Line("l", new(0, 0), new(10, 0)).Fix("pin", "l.start").Length("len", "l", 10);
        var frame = Solved(sketch);
        for (int i = 1; i <= 20; i++)
        {
            double t = i / 20.0 * Math.PI / 2;
            frame = Dragged(frame.Sketch, ("l.end", new(15 * Math.Cos(t), 15 * Math.Sin(t))));
            At(frame, "l.end", 10 * Math.Cos(t), 10 * Math.Sin(t), 1e-12);
        }
    }

    [Fact]
    public void A_drag_never_makes_a_sketch_fail_but_a_conflict_still_does()
    {
        var conflict = Rectangle().Length("w1", "bottom", 40).Length("w2", "top", 30);
        var result = conflict.Solve(new SketchSolveOptions { Drags = [new("right.end", new(45, 25))] });
        Assert.False(result.IsSuccess);
        Assert.True(result.TryGetInvalid(out var solution));
        Assert.True(conflict.Solve().TryGetInvalid(out var plain));
        Assert.Equal(plain.Residuals.Select(r => r.Id), solution.Residuals.Select(r => r.Id));
    }

    public static TheoryData<string> Misuses => ["no such point", "an entity, not a point", "a target not finite", "a point dragged twice", "a null drag", "null options"];

    [Theory]
    [MemberData(nameof(Misuses))]
    public void Misuse_throws_an_argument_exception(string name)
    {
        var sketch = Rectangle();
        static SketchSolveOptions Drag(params SketchDrag[] drags) => new() { Drags = [.. drags] };
        Action misuse = name switch
        {
            "no such point" => () => sketch.Solve(Drag(new SketchDrag("nowhere", new(0, 0)))),
            "an entity, not a point" => () => sketch.Solve(Drag(new SketchDrag("bottom", new(0, 0)))),
            "a target not finite" => () => sketch.Solve(Drag(new SketchDrag("top.end", new(double.NaN, 0)))),
            "a point dragged twice" => () => sketch.Solve(Drag(new("top.end", new(1, 0)), new("top.end", new(2, 0)))),
            "a null drag" => () => sketch.Solve(Drag(null!)),
            _ => () => sketch.Solve(null!),
        };
        var e = Record.Exception(misuse);
        Assert.True(e is ArgumentException, $"{name}: {e?.GetType().Name ?? "nothing"} thrown");
        Assert.False(string.IsNullOrWhiteSpace(e!.Message));
    }
}
