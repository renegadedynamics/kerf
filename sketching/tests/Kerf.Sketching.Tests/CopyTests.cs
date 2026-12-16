using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Swarf's request 36: an entity held as a moved, turned or offset image of another, in the solve (Translated, Rotated,
/// Offset). A copy takes exactly its own freedoms, so it adds none; its constraint is counted, judged redundant and
/// reported as any constraint is; what can't be said by a row (an offset past its original's centre) fails loudly. The
/// request's worked examples come first. The freedoms are worked by hand in each comment. Written fresh.
/// </summary>
public class CopyTests
{
    // A step line 10 long along x, fixed: 4 coordinates, 4 rows
    private static ConstrainedSketch Step(ConstrainedSketch sketch, double dx = 10, double dy = 0) =>
        sketch.Line("step", new(0, -20), new(dx, -20 + dy)).Fix("fs", "step");

    [Fact]
    public void A_free_hole_copied_twice_along_a_fixed_step_keeps_its_three_freedoms_and_a_dimension_on_the_copy_places_it()
    {
        // The request's example: 'hole' free (3), 'copy' 3 coordinates and 3 rows, 'step' fixed: 3 freedoms
        var sketch = Step(new ConstrainedSketch().Circle("hole", new(0, 0), 3).Circle("copy", new(18, 1), 2))
            .Translated("t1", "copy", "hole", "step", 2);
        var free = Solved(sketch);
        Assert.Equal(3, free.DegreesOfFreedom);
        Assert.Empty(free.Diagnostics);
        At(free, "copy.center", free.Position("hole.center").X + 20, free.Position("hole.center").Y);
        Near(((SketchCircle)free.Entity("hole")).Radius, ((SketchCircle)free.Entity("copy")).Radius);
        Assert.Contains(free.FreeEntities, f => f.Id == "copy");

        // A distance of 5 from the copy's centre to a fixed edge at x = 50 fixes the hole's x at 25 less than the edge's, in
        // one solve: 2 freedoms
        var placed = Solved(sketch.Line("edge", new(50, -50), new(50, 50)).Fix("fe", "edge").Distance("d", "copy.center", "edge", 5));
        Assert.Equal(2, placed.DegreesOfFreedom);
        Near(25, placed.Position("hole.center").X);
        Near(45, placed.Position("copy.center").X);
        Assert.Empty(placed.Diagnostics);
    }

    // A hole of radius 3 on the fixed line y = 0, x free (1 freedom), copied along a fixed step 10 along x
    private static ConstrainedSketch HoleOnALine(double x) => Step(new ConstrainedSketch()
            .Line("axis", new(-100, 0), new(100, 0)).Fix("fa", "axis")
            .Circle("hole", new(x, 0.5), 3).On("on", "hole.center", "axis").Radius("r", "hole", 3)
            .Circle("c1", new(x + 9, -0.5), 3))
        .Translated("t1", "c1", "hole", "step", 1);

    [Fact]
    public void A_distance_between_a_hole_and_its_copy_is_redundant_and_the_hole_keeps_its_freedom()
    {
        // The request's first case Swarf refuses: the distance is always 10, so it follows from t1 (and the fixed step);
        // 1 freedom still, where a fixed copy pinned the hole and said none
        var solution = Solved(HoleOnALine(3).Distance("z", "hole.center", "c1.center", 10));
        Assert.Equal(1, solution.DegreesOfFreedom);
        var redundant = Assert.Single(solution.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Redundant, redundant.Code);
        Assert.Equal("z", redundant.Ids[0]);
        Assert.Contains("t1", redundant.Ids);
    }

    [Fact]
    public void A_second_copy_held_on_a_fixed_line_places_the_hole_with_no_freedom_left()
    {
        // The request's second case: copies 10 and 20 along, copy 2 on x = 25: hole.x = 5 the one answer, 0 freedoms, nothing
        // redundant, where a fixed copy left one freedom and a redundancy
        var solution = Solved(HoleOnALine(4).Circle("c2", new(23, 0), 3).Translated("t2", "c2", "hole", "step", 2)
            .Line("far", new(25, -50), new(25, 50)).Fix("ff", "far").On("o2", "c2.center", "far"));
        Assert.Equal(0, solution.DegreesOfFreedom);
        Assert.Empty(solution.Diagnostics);
        At(solution, "hole.center", 5, 0);
        At(solution, "c2.center", 25, 0);
    }

    [Fact]
    public void A_row_of_holes_dimensioned_from_both_edges_sets_its_spacing_in_one_solve()
    {
        // The everyday case: a plate's near edge at x = 0 and far edge at x = 100, fixed. Four holes in a row: the first
        // 10 from the near edge, the last copy 10 from the far one; the step's start fixed, horizontal, its length free.
        // hole 3 (centre on the fixed axis 1 + its x 1 + radius 1 dimensioned) and the step 1 (its length): 0 freedoms
        var sketch = new ConstrainedSketch()
            .Line("near", new(0, -50), new(0, 50)).Fix("fn", "near")
            .Line("far", new(100, -50), new(100, 50)).Fix("ff", "far")
            .Line("axis", new(-10, 20), new(110, 20)).Fix("fa", "axis")
            .Line("step", new(0, -20), new(25, -20)).Fix("fs", "step.start").Horizontal("hs", "step")
            .Circle("hole", new(12, 21), 2).On("on", "hole.center", "axis").Radius("r", "hole", 2)
            .Distance("dn", "hole.center", "near", 10);
        for (int k = 1; k <= 3; k++)
            sketch = sketch.Circle($"c{k}", new(12 + 25 * k, 20), 2).Translated($"t{k}", $"c{k}", "hole", "step", k);
        var solution = Solved(sketch.Distance("df", "c3.center", "far", 10));
        Assert.Equal(0, solution.DegreesOfFreedom);
        Assert.Empty(solution.Diagnostics);
        Near(80.0 / 3, ((SketchLine)solution.Entity("step")).Length, 1e-9);
        At(solution, "c3.center", 90, 20);
        At(solution, "c1.center", 10 + 80.0 / 3, 20);
    }

    // Each kind of entity, drawn, with a copy drawn a little off where it belongs
    public static TheoryData<string> Kinds() => ["point", "line", "circle", "arc", "ellipse", "ellipse-arc", "spline1", "spline3"];

    private static ConstrainedSketch Draw(ConstrainedSketch s, string kind, string id, double dx, double dy) => kind switch
    {
        "point" => s.Point(id, new(1 + dx, 2 + dy)),
        "line" => s.Line(id, new(1 + dx, 2 + dy), new(7 + dx, 5 + dy)),
        "circle" => s.Circle(id, new(1 + dx, 2 + dy), 2.5),
        "arc" => s.Arc(id, new(1 + dx, 2 + dy), new(4 + dx, 2 + dy), new(1 + dx, 5 + dy)),
        "ellipse" => s.Ellipse(id, new(1 + dx, 2 + dy), new(5 + dx, 3 + dy), 2),
        "ellipse-arc" => s.EllipseArc(id, new(1 + dx, 2 + dy), new(5 + dx, 2 + dy), 2, new(5 + dx, 2 + dy), new(1 + dx, 4 + dy)),
        "spline1" => s.Spline(id, [new(1 + dx, 2 + dy), new(3 + dx, 5 + dy), new(6 + dx, 4 + dy)], 1),
        _ => s.Spline(id, [new(1 + dx, 2 + dy), new(3 + dx, 5 + dy), new(6 + dx, 4 + dy), new(8 + dx, 1 + dy)]),
    };

    private static void Matches(SketchSolution solution, string copy, string original, Func<Point2D, Point2D> map, double scalarShift = 0)
    {
        var c = solution.Entity(copy);
        var o = solution.Entity(original);
        for (int i = 0; i < o.PointNames.Length; i++)
        {
            var expected = map(o.PointAt(i));
            var actual = c.PointAt(i);
            Assert.True(Math.Abs(expected.X - actual.X) <= 1e-9 && Math.Abs(expected.Y - actual.Y) <= 1e-9,
                        $"{copy}'s point {i} is ({actual.X:R}, {actual.Y:R}), not ({expected.X:R}, {expected.Y:R})");
        }

        if (o.ScalarCount > 0)
            Near(o.Scalar - scalarShift, c.Scalar);
    }

    [Theory]
    [MemberData(nameof(Kinds))]
    public void A_moved_copy_of_each_kind_adds_no_freedom_and_lies_where_it_should(string kind)
    {
        foreach (int k in new[] { 1, 2, -1, -3 })
        {
            var alone = Draw(Step(new ConstrainedSketch(), 10, 4), kind, "a", 0, 0);
            var with = Draw(alone, kind, "b", 10 * k + 0.3, 4 * k - 0.2).Translated("t", "b", "a", "step", k);
            var before = Solved(alone);
            var after = Solved(with);
            Assert.Equal(before.DegreesOfFreedom, after.DegreesOfFreedom);
            Assert.DoesNotContain(after.Diagnostics, i => i.Code == SketchingDiagnostics.Redundant);
            Matches(after, "b", "a", p => new Point2D(p.X + 10 * k, p.Y + 4 * k));
        }
    }

    [Theory]
    [MemberData(nameof(Kinds))]
    public void A_turned_copy_of_each_kind_adds_no_freedom_and_lies_where_it_should(string kind)
    {
        foreach (var (degrees, k) in new[] { (90.0, 1), (30.0, 2), (45.0, -1), (-90.0, 3), (400.0, 1) })
        {
            var alone = Draw(new ConstrainedSketch().Point("o", new(-2, -1)).Fix("fo", "o"), kind, "a", 0, 0);
            var (cos, sin) = (Math.Cos(degrees * k * Math.PI / 180), Math.Sin(degrees * k * Math.PI / 180));
            Point2D Turn(Point2D p) => new(-2 + cos * (p.X + 2) - sin * (p.Y + 1), -1 + sin * (p.X + 2) + cos * (p.Y + 1));
            var with = Draw(alone, kind, "b", 0.1, -0.1).Rotated("r", "b", "a", "o", Angle.FromDegrees(degrees), k);
            // A copy drawn a turn away from its place is a long way from it: draw each copy point near where it belongs
            var drawn = Solved(alone);
            foreach (var name in drawn.Entity("a").PointNames.ToArray().Select((n, i) => (n, i)))
            {
                var at = Turn(drawn.Entity("a").PointAt(name.i));
                with = with.WithPoint(name.n.Length == 0 ? "b" : "b." + name.n, new(at.X + 0.05, at.Y - 0.05));
            }

            var after = Solved(with);
            Assert.Equal(drawn.DegreesOfFreedom, after.DegreesOfFreedom);
            Assert.DoesNotContain(after.Diagnostics, i => i.Code == SketchingDiagnostics.Redundant);
            Matches(after, "b", "a", Turn);
        }
    }

    [Fact]
    public void A_copy_of_a_copy_is_where_two_steps_put_it()
    {
        var chained = Solved(Step(new ConstrainedSketch()).Circle("hole", new(0, 0), 3).Circle("c1", new(10, 0), 3).Circle("c2", new(20, 1), 3)
            .Translated("t1", "c1", "hole", "step", 1).Translated("t2", "c2", "c1", "step", 1).Fix("fh", "hole"));
        Assert.Equal(0, chained.DegreesOfFreedom);
        At(chained, "c2.center", 20, 0);

        // Turned, then moved: a copy of a turned copy
        var mixed = Solved(Step(new ConstrainedSketch()).Point("o", new(0, 0)).Fix("fo", "o").Point("p", new(5, 0)).Fix("fp", "p")
            .Point("q", new(0, 5)).Rotated("r", "q", "p", "o", Angle.FromDegrees(90), 1).Point("s", new(10, 5)).Translated("t", "s", "q", "step", 1));
        At(mixed, "s", 10, 5);
        Assert.Equal(0, mixed.DegreesOfFreedom);
    }

    [Fact]
    public void Dimensioning_a_turned_copy_s_angle_from_its_original_is_reported_never_ignored()
    {
        // The turn is a fixed value: an angle between the original and its copy that disagrees with it conflicts, naming
        // the Rotated; one that agrees follows from it and is redundant
        ConstrainedSketch Lines() => new ConstrainedSketch().Point("o", new(0, 0)).Fix("fo", "o")
            .Line("a", new(1, 0), new(5, 0)).Line("b", new(0, 1), new(0, 5)).Rotated("r", "b", "a", "o", Angle.FromDegrees(90), 1);
        var disagrees = Lines().Angle("x", "a", "b", Angle.FromDegrees(60)).Solve();
        Assert.False(disagrees.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, disagrees.Error!.Code);
        Assert.Contains("r", disagrees.Error.Ids);
        Assert.Contains("x", disagrees.Error.Ids);

        var agrees = Solved(Lines().Angle("x", "a", "b", Angle.FromDegrees(90)));
        var redundant = Assert.Single(agrees.Diagnostics, i => i.Code == SketchingDiagnostics.Redundant);
        Assert.Equal("x", redundant.Ids[0]);
        Assert.Contains("r", redundant.Ids);

        // And WithValue changes the turn, which the solve then meets
        var turned = Solved(Lines().WithValue("r", Angle.FromDegrees(45)));
        var b = (SketchLine)turned.Entity("b");
        var a = (SketchLine)turned.Entity("a");
        Near(a.Start.X * Math.Sqrt(0.5) - a.Start.Y * Math.Sqrt(0.5), b.Start.X);
    }

    [Fact]
    public void A_copy_held_to_its_source_fails_loudly()
    {
        // A fixed step: the copy can't be on its original. Not converged, the coincidence and the copy named, with the two as
        // the fewest the solver can't meet (without the step's fix they would collapse the step, which the search counts as
        // failing, so no conflict among them is certified)
        var fixedStep = Step(new ConstrainedSketch()).Circle("hole", new(0, 0), 3).Circle("c", new(10, 0), 3)
            .Translated("t", "c", "hole", "step", 1).Coincident("k", "c.center", "hole.center").Solve();
        Assert.False(fixedStep.IsSuccess);
        Assert.Equal(SketchingDiagnostics.NotConverged, fixedStep.Error!.Code);
        Assert.Contains("t", fixedStep.Error.Ids);
        Assert.Contains("k", fixedStep.Error.Ids);
        Assert.Contains(fixedStep.Diagnostics, i => i.Code == SketchingDiagnostics.SuspectedConflict && i.Ids.Contains("t"));

        // A free step's length: the step collapses
        var freeStep = new ConstrainedSketch().Line("step", new(0, -20), new(10, -20)).Fix("fs", "step.start").Circle("hole", new(0, 0), 3)
            .Circle("c", new(10, 0), 3).Translated("t", "c", "hole", "step", 1).Coincident("k", "c.center", "hole.center").Solve();
        Assert.False(freeStep.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Degenerate, freeStep.Error!.Code);
        Assert.Contains("step", freeStep.Error.Ids);
    }

    [Fact]
    public void Fixing_a_copy_away_from_where_its_original_puts_it_conflicts_naming_the_copy_s_constraint()
    {
        var result = Step(new ConstrainedSketch()).Circle("hole", new(0, 0), 3).Fix("fh", "hole").Circle("c", new(12, 0), 3)
            .Fix("fc", "c").Translated("t", "c", "hole", "step", 1).Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, result.Error!.Code);
        Assert.Contains("t", result.Error.Ids);
    }

    [Fact]
    public void Dragging_a_copy_moves_its_original()
    {
        var sketch = Step(new ConstrainedSketch()).Circle("hole", new(0, 0), 3).Radius("r", "hole", 3).Circle("c", new(10, 0), 3)
            .Translated("t", "c", "hole", "step", 1);
        var frame = sketch.Solve(new SketchSolveOptions { Drags = [new("c.center", new(30, 7))] });
        Assert.True(frame.IsSuccess);
        At(frame.Value, "c.center", 30, 7, 1e-6);
        At(frame.Value, "hole.center", 20, 7, 1e-6);
    }

    [Fact]
    public void The_same_sketch_built_in_any_order_solves_to_the_same_bits()
    {
        var one = Solved(Step(new ConstrainedSketch()).Circle("hole", new(0, 0), 3).Circle("c", new(10, 1), 2).Point("o", new(-5, 0))
            .Translated("t", "c", "hole", "step", 1).Arc("a", new(0, 0), new(4, 0), new(0, 4)).Arc("b", new(0, 0), new(0, 4), new(-4, 0))
            .Rotated("r", "b", "a", "o", Angle.FromDegrees(90), 1).Circle("ring", new(10, 0), 3).Offset("f", "ring", "c", -1).Line("l", new(0, 30), new(10, 30)).Line("m", new(0, 32), new(10, 32))
            .Offset("g", "m", "l", 2));
        var two = Solved(new ConstrainedSketch().Line("m", new(0, 32), new(10, 32)).Line("l", new(0, 30), new(10, 30)).Offset("g", "m", "l", 2)
            .Arc("b", new(0, 0), new(0, 4), new(-4, 0)).Arc("a", new(0, 0), new(4, 0), new(0, 4)).Point("o", new(-5, 0))
            .Circle("c", new(10, 1), 2).Circle("hole", new(0, 0), 3).Line("step", new(0, -20), new(10, -20)).Fix("fs", "step")
            .Rotated("r", "b", "a", "o", Angle.FromDegrees(90), 1).Circle("ring", new(10, 0), 3).Offset("f", "ring", "c", -1).Translated("t", "c", "hole", "step", 1));
        Assert.Equal(Bits(one), Bits(two));
    }

    // ---- Offsets ----

    [Theory]
    [InlineData(2.0)]
    [InlineData(-2.0)]
    [InlineData(0.0)]
    public void A_line_s_offset_is_parallel_at_the_distance_to_its_left(double d)
    {
        // A line from (0, 0) to (10, 0), fixed: its left is +y
        var solution = Solved(new ConstrainedSketch().Line("l", new(0, 0), new(10, 0)).Fix("f", "l").Line("c", new(0.5, d + 0.3), new(9, d - 0.2))
            .Offset("o", "c", "l", d));
        Assert.Equal(0, solution.DegreesOfFreedom);
        At(solution, "c.start", 0, d);
        At(solution, "c.end", 10, d);
    }

    [Theory]
    [InlineData(5.0)]
    [InlineData(-5.0)]
    public void A_slanted_line_s_offset_moves_along_its_left_normal(double d)
    {
        // From (0, 0) to (3, 4): its left normal is (−0.8, 0.6)
        var solution = Solved(new ConstrainedSketch().Line("l", new(0, 0), new(3, 4)).Fix("f", "l").Line("c", new(-0.8 * d + 0.2, 0.6 * d), new(3 - 0.8 * d, 4 + 0.6 * d - 0.3))
            .Offset("o", "c", "l", d));
        At(solution, "c.start", -0.8 * d, 0.6 * d);
        At(solution, "c.end", 3 - 0.8 * d, 4 + 0.6 * d);
    }

    [Theory]
    [InlineData(1.5)]
    [InlineData(-2.0)]
    [InlineData(0.0)]
    public void A_circle_s_or_arc_s_offset_is_concentric_its_radius_less_the_distance(double d)
    {
        var circle = Solved(new ConstrainedSketch().Circle("k", new(1, 1), 4).Fix("f", "k").Circle("c", new(1.2, 0.9), 3).Offset("o", "c", "k", d));
        Assert.Equal(0, circle.DegreesOfFreedom);
        Near(4 - d, ((SketchCircle)circle.Entity("c")).Radius);
        At(circle, "c.center", 1, 1);

        var arc = Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(4, 0), new(0, 4)).Fix("f", "a")
            .Arc("c", new(0.1, 0), new(4 - d, 0.2), new(0, 4 - d)).Offset("o", "c", "a", d));
        Assert.Equal(0, arc.DegreesOfFreedom);
        Assert.Empty(arc.Diagnostics);
        At(arc, "c.start", 4 - d, 0);
        At(arc, "c.end", 0, 4 - d);
    }

    [Theory]
    [InlineData(3.0)]
    [InlineData(4.0)]
    public void An_offset_reaching_an_arc_s_or_circle_s_centre_fails_naming_the_offset_and_its_copy(double d)
    {
        // Past the centre the rows still hold (the copy's points through the centre and out the other side): the check
        // after the solve says so
        var arc = new ConstrainedSketch().Arc("a", new(0, 0), new(3, 0), new(0, 3)).Fix("f", "a")
            .Arc("c", new(0, 0), new(1, 0), new(0, 1)).Offset("o", "c", "a", d).Solve();
        Assert.False(arc.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Degenerate, arc.Error!.Code);
        Assert.Equal(["o", "c", "a"], arc.Error.Ids.AsEnumerable());
        Assert.Contains("would pass through the centre", arc.Error.Message);

        var circle = new ConstrainedSketch().Circle("k", new(0, 0), 3).Fix("f", "k").Circle("c", new(0, 0), 1).Offset("o", "c", "k", d).Solve();
        Assert.False(circle.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Degenerate, circle.Error!.Code);
        Assert.Equal(["o", "c", "k"], circle.Error.Ids.AsEnumerable());

        // Just inside, it holds
        Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(3, 0), new(0, 3)).Fix("f", "a")
            .Arc("c", new(0, 0), new(0.01, 0), new(0, 0.01)).Offset("o", "c", "a", 2.99));
    }

    [Fact]
    public void The_search_for_a_conflict_counts_an_offset_past_the_centre_as_failing()
    {
        // An arc drawn of radius 5, its copy offset 4 inwards drawn of radius 1; the arc dimensioned 3 and the copy 1.5
        var result = new ConstrainedSketch().Point("o", new(0, 0)).Fix("fo", "o").Arc("a", new(0, 0), new(5, 0), new(0, 5))
            .Coincident("k", "a.center", "o").Radius("r", "a", 3).Arc("c", new(0, 0), new(1, 0), new(0, 1)).Offset("off", "c", "a", 4)
            .Radius("rc", "c", 1.5).Solve();
        // Not converged. A radius of 3 can't be offset 4 inwards, whatever the copy's radius: the search counts the subset of
        // those two, whose solve passes the centre, as failing, and names them, the fewest. Counted as holding, the three
        // together were certified instead, a set one larger than needed
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.NotConverged, result.Error!.Code);
        var suspected = Assert.Single(result.Diagnostics, i => i.Code == SketchingDiagnostics.SuspectedConflict);
        Assert.Equal(["off", "r"], suspected.Ids.AsEnumerable());
    }

    [Fact]
    public void A_drag_shrinking_an_arc_past_its_offset_fails_rather_than_turning_the_copy_inside_out()
    {
        var sketch = new ConstrainedSketch().Point("o", new(0, 0)).Fix("fo", "o").Arc("a", new(0, 0), new(5, 0), new(0, 5))
            .Coincident("k", "a.center", "o").Arc("c", new(0, 0), new(3, 0), new(0, 3)).Offset("off", "c", "a", 2);
        Solved(sketch);
        var frame = sketch.Solve(new SketchSolveOptions { Drags = [new("a.start", new(0.5, 0)), new("a.end", new(0, 0.5))] });
        Assert.False(frame.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Degenerate, frame.Error!.Code);
        Assert.Equal("off", frame.Error.Ids[0]);
        Assert.Equal("c", frame.Error.Ids[1]);
        Assert.DoesNotContain(frame.Diagnostics, i => i.Code == SketchingDiagnostics.Flipped);
    }

    // A slot, counter-clockwise: bottom, right end, top, left end, joined smoothly
    private static ConstrainedSketch Slot() => new ConstrainedSketch()
        .Line("bottom", new(0, 0), new(20, 0)).Arc("right", new(20, 5), new(20, 0), new(20, 10))
        .Line("top", new(20, 10), new(0, 10)).Arc("left", new(0, 5), new(0, 10), new(0, 0))
        .Coincident("j1", "bottom.end", "right.start").Coincident("j2", "right.end", "top.start")
        .Coincident("j3", "top.end", "left.start").Coincident("j4", "left.end", "bottom.start")
        .Tangent("t1", "bottom.end", "right.start").Tangent("t2", "right.end", "top.start")
        .Tangent("t3", "top.end", "left.start").Tangent("t4", "left.end", "bottom.start")
        .Horizontal("h", "bottom").Fix("fb", "bottom.start").Length("lb", "bottom", 20);

    [Theory]
    [InlineData(1.0)]
    [InlineData(-1.5)]
    public void A_smooth_loop_s_offset_adds_no_freedom_needs_no_joins_and_its_copies_meet(double d)
    {
        var slot = Solved(Slot());
        var sketch = Slot()
            .Line("b2", new(0, d), new(20, d)).Arc("r2", new(20, 5), new(20, d), new(20, 10 - d))
            .Line("t2c", new(20, 10 - d), new(0, 10 - d)).Arc("l2", new(0, 5), new(0, 10 - d), new(0, d))
            .Offset("ob", "b2", "bottom", d).Offset("or", "r2", "right", d).Offset("ot", "t2c", "top", d).Offset("ol", "l2", "left", d);
        var solution = Solved(sketch);
        Assert.Equal(slot.DegreesOfFreedom, solution.DegreesOfFreedom);
        Assert.Empty(solution.Diagnostics);
        At(solution, "b2.end", solution.Position("r2.start").X, solution.Position("r2.start").Y);
        At(solution, "r2.end", solution.Position("t2c.start").X, solution.Position("t2c.start").Y);
        At(solution, "t2c.end", solution.Position("l2.start").X, solution.Position("l2.start").Y);
        At(solution, "l2.end", solution.Position("b2.start").X, solution.Position("b2.start").Y);
        Near(5 - d, ((SketchArc)solution.Entity("r2")).Radius);
    }

    [Fact]
    public void A_rectangle_s_outward_offset_meets_at_its_corners_with_joins_and_adds_no_freedom()
    {
        // A fixed 20 × 10 rectangle, counter-clockwise; offset by −2 (to the right: outwards), each copy's ends meeting
        // the next copy's: 4 lines × 2 rows plus the 4 corners' 2 each take the copies' 16 coordinates
        var rectangle = new ConstrainedSketch()
            .Line("s0", new(0, 0), new(20, 0)).Line("s1", new(20, 0), new(20, 10)).Line("s2", new(20, 10), new(0, 10)).Line("s3", new(0, 10), new(0, 0))
            .Fix("f0", "s0").Fix("f1", "s1").Fix("f2", "s2").Fix("f3", "s3");
        var offsets = rectangle
            .Line("c0", new(-1, -2), new(21, -2)).Line("c1", new(22, -1), new(22, 11)).Line("c2", new(21, 12), new(-1, 12)).Line("c3", new(-2, 11), new(-2, -1));
        for (int i = 0; i < 4; i++)
            offsets = offsets.Offset($"o{i}", $"c{i}", $"s{i}", -2, SketchOffsetEnds.BothMeet);
        var loose = Solved(offsets);
        Assert.Equal(8, loose.DegreesOfFreedom);   // each end free along its line until joined

        for (int i = 0; i < 4; i++)
            offsets = offsets.Coincident($"k{i}", $"c{i}.end", $"c{(i + 1) % 4}.start");
        var joined = Solved(offsets);
        Assert.Equal(0, joined.DegreesOfFreedom);
        Assert.Empty(joined.Diagnostics);
        At(joined, "c0.start", -2, -2);
        At(joined, "c1.start", 22, -2);
        At(joined, "c2.start", 22, 12);
        At(joined, "c3.start", -2, 12);
    }

    [Fact]
    public void An_arc_s_offset_whose_ends_meet_holds_them_on_its_circle()
    {
        var solution = Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(4, 0), new(0, 4)).Fix("f", "a")
            .Arc("c", new(0, 0), new(3, 0.5), new(0.5, 3)).Offset("o", "c", "a", 1, SketchOffsetEnds.BothMeet));
        Assert.Equal(2, solution.DegreesOfFreedom);
        Near(3, SketchEntity.Distance(solution.Position("c.start"), new(0, 0)));
        Near(3, SketchEntity.Distance(solution.Position("c.end"), new(0, 0)));
    }

    private struct DenseSink(int n) : Solving.IHessianSink
    {
        public double[,] H { get; } = new double[n, n];

        public readonly void Add(int a, int b, double value)
        {
            H[a, b] += value;
            if (a != b)
                H[b, a] += value;
        }
    }

    [Theory]
    [InlineData(1.0, 0.0)]
    [InlineData(0.0, -1.0)]
    [InlineData(0.6, 0.8)]
    public void The_unit_term_s_derivatives_are_its_own(double wx, double wy)
    {
        // The offset's new term, c·dot(w, B − A)/|B − A|: its gradient and Hessian against central differences
        var row = new Solving.Row(0, Solving.Term.Unit(0, 2, 1.7, wx, wy));
        double[] x = [0.3, -0.4, 2.9, 1.6];
        var sink = new DenseSink(4);
        Solving.Equations.AddHessian(row, 1, x, ref sink);
        const double h = 1e-6;
        for (int j = 0; j < 4; j++)
        {
            var plus = (double[])x.Clone();
            var minus = (double[])x.Clone();
            plus[j] += h;
            minus[j] -= h;
            var gp = new double[4];
            var gm = new double[4];
            Solving.Equations.Evaluate(row, plus, gp);
            Solving.Equations.Evaluate(row, minus, gm);
            var g = new double[4];
            Solving.Equations.Evaluate(row, x, g);
            Near((Solving.Equations.Evaluate(row, plus, []) - Solving.Equations.Evaluate(row, minus, [])) / (2 * h), g[j], 1e-7);
            for (int i = 0; i < 4; i++)
                Near((gp[i] - gm[i]) / (2 * h), sink.H[i, j], 1e-6);
        }
    }

    // ---- Misuse ----

    [Fact]
    public void Misuse_is_refused_saying_why()
    {
        var s = Step(new ConstrainedSketch()).Circle("a", new(0, 0), 3).Circle("b", new(10, 0), 3).Line("l", new(0, 5), new(5, 5))
            .Spline("s1", [new(0, 0), new(1, 1), new(2, 0), new(3, 1)]).Spline("s2", [new(0, 0), new(1, 1), new(2, 0), new(3, 1)], 2)
            .Ellipse("e1", new(0, 0), new(4, 0), 2).Ellipse("e2", new(0, 9), new(4, 9), 2).Point("p", new(0, 0)).Point("q", new(1, 0));

        KerfAssert.Throws<ArgumentOutOfRangeException>(() => s.Translated("t", "b", "a", "step", 0));
        Assert.Contains("itself", KerfAssert.Throws<ArgumentException>(() => s.Translated("t", "a", "a", "step", 1)).Message);
        Assert.Contains("same kind", KerfAssert.Throws<ArgumentException>(() => s.Translated("t", "l", "a", "step", 1)).Message);
        Assert.Contains("degrees", KerfAssert.Throws<ArgumentException>(() => s.Translated("t", "s2", "s1", "step", 1)).Message);
        Assert.Contains("a line", KerfAssert.Throws<ArgumentException>(() => s.Translated("t", "b", "a", "a", 1)).Message);
        KerfAssert.Throws<ArgumentException>(() => s.Rotated("r", "b", "a", "l", Angle.FromDegrees(90), 1));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => s.Rotated("r", "b", "a", "p", Angle.FromDegrees(double.NaN), 1));   // the Angle refuses it
        Assert.Contains("whole number of turns", KerfAssert.Throws<ArgumentOutOfRangeException>(() => s.Rotated("r", "b", "a", "p", Angle.FromDegrees(360), 1)).Message);
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => s.Rotated("r", "b", "a", "p", Angle.FromDegrees(120), 3));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => s.Rotated("r", "b", "a", "p", Angle.FromDegrees(90), 1).WithValue("r", Angle.FromDegrees(-360)));
        Assert.Contains("neither", KerfAssert.Throws<ArgumentException>(() => s.Offset("o", "e2", "e1", 1)).Message);
        KerfAssert.Throws<ArgumentException>(() => s.Offset("o", "q", "p", 1));
        Assert.Contains("no ends", KerfAssert.Throws<ArgumentException>(() => s.Offset("o", "b", "a", 1, SketchOffsetEnds.BothMeet)).Message);
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => s.Offset("o", "b", "a", double.PositiveInfinity));
        Assert.Contains("reference", KerfAssert.Throws<ArgumentException>(() => s.Reference("b").Translated("t", "b", "a", "step", 1)).Message);

        var copied = s.Translated("t", "b", "a", "step", 1);
        Assert.Contains("already a copy", KerfAssert.Throws<ArgumentException>(() => copied.Translated("t2", "b", "a", "step", 2)).Message);
        Assert.Contains("its own original", KerfAssert.Throws<ArgumentException>(() => copied.Translated("t2", "a", "b", "step", -1)).Message);
        Assert.Contains("copy", KerfAssert.Throws<ArgumentException>(() => copied.Reference("b")).Message);
        KerfAssert.Throws<ArgumentException>(() => copied.WithValue("t", 2));
        KerfAssert.Throws<ArgumentException>(() => copied.Remove("step"));

    }

    [Fact]
    public void A_turn_and_an_offset_take_a_new_value_but_are_never_driven_or_measured()
    {
        var s = new ConstrainedSketch().Point("p", new(0, 0)).Circle("a", new(5, 0), 1).Circle("b", new(0, 5), 1).Circle("c", new(5, 0), 2)
            .Rotated("r", "b", "a", "p", Angle.FromDegrees(90), 1).Offset("o", "c", "a", -1);
        Assert.Equal(30, s.WithValue("r", Angle.FromDegrees(30)).Constraint("r").Angle!.Value.Degrees);
        Assert.Equal(-3, s.WithValue("o", -3).Constraint("o").Distance);
        KerfAssert.Throws<ArgumentException>(() => s.AsDriven("r"));
        KerfAssert.Throws<ArgumentException>(() => s.AsDriven("o"));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => s.WithValue("o", double.NaN));
        Assert.False(s.Constraint("r").IsDimension);
        Assert.True(s.Constraint("r").IsCopy);
        Assert.Equal(1, s.Constraint("r").Multiplier);
        var solution = Solved(s);
        KerfAssert.Throws<ArgumentException>(() => solution.Measure("o").Number());
        Assert.Empty(solution.DrivenValues);
    }
}
