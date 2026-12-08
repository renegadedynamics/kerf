using Kerf.Sketching.Diagnostics;
using Kerf.Sketching.Solving;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// 17B's diagnostics (sketching/docs/diagnostics.md), each on small sketches written for these tests, with the expected
/// numbers worked by hand in the comments: the degrees of freedom and what is free, redundant constraints, conflicting
/// ones, a solve that doesn't converge, flips, driven dimensions; and every diagnostic the same, ids, order and bits,
/// whatever order the sketch was built in.
/// </summary>
public class DiagnosticsTests
{
    private static SketchSolution Failed(Result<SketchSolution> result, DiagnosticCode code)
    {
        Assert.False(result.IsSuccess);
        Assert.Equal(code, result.Error!.Code);
        Assert.True(result.TryGetInvalid(out var last));
        // The solution's issues are the result's diagnostics: the error last, after a not-converged one's suspected set
        Assert.Equal(result.Diagnostics, last.Diagnostics);
        var issue = Assert.Single(last.Diagnostics, i => i.IsError);
        Assert.Same(result.Error, issue);
        Assert.Same(issue, last.Diagnostics[^1]);
        Assert.All(last.Diagnostics, i => Assert.True(i.IsError || i.Code == SketchingDiagnostics.SuspectedConflict, i.ToString()));
        return last;
    }

    // ---- Degrees of freedom and what is free ----

    [Fact]
    public void The_rectangle_is_fully_constrained()
    {
        // 4 lines, 16 coordinates; 4 coincidences (8), 2 horizontal, 2 vertical, 2 lengths, a fixed point (2): 16, independent
        var result = ClassicSketches.RectangleSketch().Solve();
        Assert.True(result.IsSuccess);
        Assert.Equal(0, result.Value.DegreesOfFreedom);
        Assert.True(result.Value.IsFullyConstrained);
        Assert.Empty(result.Value.FreeEntities);
        Assert.Empty(result.Value.Diagnostics);
        Assert.Empty(result.Diagnostics);
    }

    [Fact]
    public void The_rectangle_without_its_height_has_one_freedom_and_its_left_right_and_top_are_free()
    {
        // Without 'height' the rectangle can grow upwards: one freedom. The bottom stays (fixed corner, its length and level);
        // the top moves up and down whole, and the left's start and the right's end go with it: their y, nothing else
        var solution = Solved(ClassicSketches.RectangleSketch().Remove("height"));
        Assert.Equal(1, solution.DegreesOfFreedom);
        Assert.False(solution.IsFullyConstrained);
        Assert.Equal(["left", "right", "top"], solution.FreeEntities.Select(f => f.Id));
        Assert.Equal(["left.start.y"], solution.FreeEntities[0].Coordinates.AsEnumerable());
        Assert.Equal(["right.end.y"], solution.FreeEntities[1].Coordinates.AsEnumerable());
        Assert.Equal(["top.start.y", "top.end.y"], solution.FreeEntities[2].Coordinates.AsEnumerable());
        Assert.Empty(solution.Diagnostics);
    }

    [Fact]
    public void An_under_constrained_triangle_names_the_corner_that_can_swing()
    {
        // ab fixed at A, level, 10 long; bc 8 long: C can still swing about B. 12 coordinates less 6 (coincidences), 2 (fix),
        // 1 (level), 2 (lengths): one freedom, moving bc's end and ca's start, which are C
        var solution = Solved(new ConstrainedSketch()
            .Line("ab", new(0, 0), new(10, 0)).Line("bc", new(10, 0), new(5, 6)).Line("ca", new(5, 6), new(0, 0))
            .Coincident("k1", "ab.end", "bc.start").Coincident("k2", "bc.end", "ca.start").Coincident("k3", "ca.end", "ab.start")
            .Fix("o", "ab.start").Horizontal("h", "ab").Length("la", "ab", 10).Length("lb", "bc", 8));
        Assert.Equal(1, solution.DegreesOfFreedom);
        Assert.Equal(["bc", "ca"], solution.FreeEntities.Select(f => f.Id));
        Assert.Equal(["bc.end.x", "bc.end.y"], solution.FreeEntities[0].Coordinates.AsEnumerable());
        Assert.Equal(["ca.start.x", "ca.start.y"], solution.FreeEntities[1].Coordinates.AsEnumerable());
    }

    [Fact]
    public void Rigid_motions_count_as_freedoms()
    {
        // A triangle of three lengths with nothing fixed: 12 − 6 − 3 = 3, two translations and a rotation; everything moves
        var triangle = Solved(new ConstrainedSketch()
            .Line("ab", new(0, 0), new(4, 0)).Line("bc", new(4, 0), new(0, 3)).Line("ca", new(0, 3), new(0, 0))
            .Coincident("k1", "ab.end", "bc.start").Coincident("k2", "bc.end", "ca.start").Coincident("k3", "ca.end", "ab.start")
            .Length("la", "ab", 4).Length("lb", "bc", 5).Length("lc", "ca", 3));
        Assert.Equal(3, triangle.DegreesOfFreedom);
        Assert.Equal(["ab", "bc", "ca"], triangle.FreeEntities.Select(f => f.Id));
        Assert.All(triangle.FreeEntities, f => Assert.Equal(4, f.Coordinates.Length));

        // A lone point, line and circle: 2 + 4 + 3, every coordinate named, the radius as "rim.radius"
        var loose = Solved(new ConstrainedSketch().Point("p", new(1, 2)).Line("l", new(0, 0), new(5, 1)).Circle("rim", new(3, 3), 2));
        Assert.Equal(9, loose.DegreesOfFreedom);
        Assert.Equal(["l", "p", "rim"], loose.FreeEntities.Select(f => f.Id));
        Assert.Equal(["p.x", "p.y"], loose.FreeEntities[1].Coordinates.AsEnumerable());
        Assert.Equal(["rim.center.x", "rim.center.y", "rim.radius"], loose.FreeEntities[2].Coordinates.AsEnumerable());
    }

    [Fact]
    public void An_arc_has_five_freedoms_and_the_classic_sketches_none()
    {
        // Centre, start and end (6) less its equal radii (1)
        Assert.Equal(5, Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(5, 0), new(0, 5))).DegreesOfFreedom);
        foreach (var sketch in new[] { ClassicSketches.SlotSketch(), ClassicSketches.LBracket(), ClassicSketches.Hexagon(), ClassicSketches.RoundedRectangle() })
        {
            var result = sketch.Solve();
            Assert.True(result.IsSuccess);
            Assert.Equal(0, result.Value.DegreesOfFreedom);
            Assert.Empty(result.Value.Diagnostics);
        }
    }

    // ---- Redundant constraints ----

    [Fact]
    public void A_third_equal_length_that_follows_from_two_others_is_redundant_and_the_sketch_still_solves()
    {
        // |a| = |b| and |b| = |c| give |a| = |c|: e3's row is e1's plus e2's. Three free lines, 12 coordinates, rank 2: 10
        var result = new ConstrainedSketch().Line("a", new(0, 0), new(10, 0)).Line("b", new(0, 2), new(11, 2)).Line("c", new(0, 4), new(9, 4))
            .Equal("e1", "a", "b").Equal("e2", "b", "c").Equal("e3", "a", "c").Solve();
        Assert.True(result.IsSuccess);
        var issue = Assert.Single(result.Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Redundant, issue.Code);
        Assert.Equal(Severity.Warning, issue.Severity);
        Assert.Equal(["e3", "e1", "e2"], issue.Ids.AsEnumerable());
        Assert.Equal("'e3' is redundant: it follows from 'e1' and 'e2'. The sketch is solved; remove 'e3' or make it a driven dimension.", issue.Message);
        var warning = Assert.Single(result.Diagnostics);
        Assert.False(warning.IsError);
        Assert.Equal(issue.Message, warning.Message);
        Assert.Equal(10, result.Value.DegreesOfFreedom);
        Near(((SketchLine)result.Value.Entity("a")).Length, ((SketchLine)result.Value.Entity("c")).Length, 1e-9);
    }

    [Fact]
    public void Of_a_dependent_set_the_last_by_id_is_named()
    {
        // A diagonal of √2000 with the width 40 and height 20: one of them is redundant. The rows are taken in id order
        // (c1…c4, diag, h1, h2, height, origin, v1, v2, width), so 'width', the last, is named, although 'diag' was added last
        var result = ClassicSketches.RectangleSketch().Distance("diag", "bottom.start", "top.start", Math.Sqrt(2000)).Solve();
        Assert.True(result.IsSuccess);
        var issue = Assert.Single(result.Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Redundant, issue.Code);
        Assert.Equal("width", issue.Ids[0]);
        Assert.Contains("diag", issue.Ids);
        Assert.Contains("height", issue.Ids);
        Assert.Equal(0, result.Value.DegreesOfFreedom);
    }

    [Fact]
    public void A_constraint_partly_implied_is_partly_redundant()
    {
        // A point on a fixed horizontal line at y = 2, then fixed at (3, 2): the fix's y follows from the line
        var result = new ConstrainedSketch().Line("rail", new(0, 2), new(10, 2)).Point("p", new(3, 2.5))
            .Fix("f", "rail").On("on", "p", "rail").Fix("pin", "p", new(3, 2)).Solve();
        Assert.True(result.IsSuccess);
        var issue = Assert.Single(result.Value.Diagnostics);
        Assert.Equal(["pin", "f", "on"], issue.Ids.AsEnumerable());
        Assert.StartsWith("'pin' is partly redundant (1 of its 2 equations): it follows from 'f' and 'on'.", issue.Message);
    }

    // ---- Driven dimensions ----

    [Fact]
    public void A_driven_dimension_is_measured_and_never_over_constrains()
    {
        // The rectangle is fully constrained; a driven length of its right side and a driven diagonal add no equation:
        // no redundancy, no conflict, and they measure 20 and √(40² + 20²) = √2000
        var result = ClassicSketches.RectangleSketch().Length("rh", "right").Distance("diag", "bottom.start", "top.start").Solve();
        Assert.True(result.IsSuccess);
        Assert.Empty(result.Value.Diagnostics);
        Assert.Equal(0, result.Value.DegreesOfFreedom);
        Assert.Equal(["rh", "diag"], result.Value.DrivenValues.Select(d => d.Id));
        Near(20, result.Value.DrivenValues[0].Number(), 1e-9);
        Near(Math.Sqrt(2000), result.Value.DrivenValues[1].Number(), 1e-9);

        // A driven dimension that disagrees with the sketch measures what is there; driving, it conflicts
        var wrong = ClassicSketches.RectangleSketch().Length("rh", "right");
        Assert.True(wrong.Solve().IsSuccess);
        Failed(wrong.WithValue("rh", 25).Solve(), SketchingDiagnostics.Conflicting);
    }

    // ---- Conflicting constraints ----

    [Theory]
    [InlineData(-80)]
    [InlineData(80)]
    public void The_rectangle_with_an_80_degree_angle_conflicts_naming_the_angle_and_what_it_clashes_with(double degrees)
    {
        // Bottom horizontal and left vertical are 90° apart; 80° can't hold with both. Where h1 and v1 alone hold (nearest the
        // drawing: the bottom 38 long, level), the angle row is |u|·sin(φ − θ) = 38·sin 10° = 6.599 mm (φ = −90°, θ = ∓80°,
        // and at +80° it is 38·sin 170°, the same), and no motion keeping them changes the angle between the lines
        var last = Failed(ClassicSketches.RectangleSketch().Angle("tilt", "bottom", "left", Angle.FromDegrees(degrees)).Solve(), SketchingDiagnostics.Conflicting);
        var issue = last.Diagnostics[^1];
        Assert.Equal(["tilt", "h1", "v1"], issue.Ids.AsEnumerable());
        Assert.Equal("The constraints 'h1', 'tilt' and 'v1' conflict: they can't all hold. Where 'h1' and 'v1' hold, 'tilt' is 6.599 mm from "
                     + "holding and can't be brought nearer without breaking them; remove or change one of them.", issue.Message);
        Assert.True(last.MaximumResidual > ConstrainedSketch.Tolerance);
    }

    [Fact]
    public void A_conflict_that_collapses_a_line_is_named_as_the_conflict()
    {
        // 17A's gap: horizontal, vertical and at 80° can all be met by collapsing a line (the angle's terms are taken as zero
        // there), so 17A reported 'degenerate'. Where 'h' and 'v' hold (the bottom 30 long), 'tilt' is 30·sin 10° = 5.209 mm off
        var sketch = new ConstrainedSketch().Line("bottom", new(0, 0), new(30, 1)).Line("left", new(1, 20), new(0, 0))
            .Coincident("corner", "left.end", "bottom.start").Fix("pin", "bottom.start")
            .Horizontal("h", "bottom").Vertical("v", "left").Angle("tilt", "bottom", "left", Angle.FromDegrees(-80));
        Assert.Equal(SketchingDiagnostics.Degenerate, SketchSolver.Solve(sketch, DiagnosticsDepth.Light).Error!.Code);
        var issue = Failed(sketch.Solve(), SketchingDiagnostics.Conflicting).Diagnostics[^1];
        Assert.Equal(["tilt", "h", "v"], issue.Ids.AsEnumerable());
        Assert.Contains("'tilt' is 5.209 mm from holding", issue.Message);
    }

    [Fact]
    public void Two_constraints_can_conflict_alone()
    {
        // The rectangle without its height, with its top fixed where drawn, (39, 19) to (1, 21): it can't be horizontal.
        // Where the fix holds, h2 = 21 − 19 = 2 mm
        var issue = Failed(ClassicSketches.RectangleSketch().Remove("height").Fix("pin", "top").Solve(), SketchingDiagnostics.Conflicting).Diagnostics[^1];
        Assert.Equal(["h2", "pin"], issue.Ids.AsEnumerable());
        Assert.Contains("Where 'pin' holds, 'h2' is 2 mm from holding and can't be brought nearer without breaking it", issue.Message);
    }

    [Fact]
    public void Lengths_that_can_t_make_a_triangle_conflict()
    {
        // 3 + 4 < 10: the loop can't close. The nearest it comes is the three sides in a line, 3 mm short, spread evenly over
        // the six equations along the line (three lengths, three coincidences): 0.5 mm each
        var sketch = new ConstrainedSketch()
            .Line("ab", new(0, 0), new(4, 0)).Line("bc", new(4, 0), new(1, 3)).Line("ca", new(1, 3), new(0, 0))
            .Coincident("k1", "ab.end", "bc.start").Coincident("k2", "bc.end", "ca.start").Coincident("k3", "ca.end", "ab.start")
            .Fix("o", "ab.start").Horizontal("h", "ab").Length("la", "ab", 10).Length("lb", "bc", 3).Length("lc", "ca", 4);
        var issue = Failed(sketch.Solve(), SketchingDiagnostics.Conflicting).Diagnostics[^1];
        Assert.Equal(["k1", "k2", "k3", "la", "lb", "lc"], issue.Ids.Order(StringComparer.Ordinal));
        Assert.StartsWith("The constraints 'k1', 'k2', 'k3', 'la', 'lb' and 'lc' conflict: they can't all hold near the drawing.", issue.Message);
        Assert.Contains("0.5 mm from holding", issue.Message);
    }

    [Fact]
    public void A_length_too_short_for_the_rounded_rectangle_conflicts()
    {
        // Its top must be 60 − 5 − 5 = 50 long: 49 can't hold. The smallest clash found takes the width, the two vertical
        // sides, the top's arcs at their radius, and the joints and tangencies between them
        var issue = Failed(ClassicSketches.RoundedRectangle().Length("extra", "top", 49).Solve(), SketchingDiagnostics.Conflicting).Diagnostics[^1];
        Assert.Contains("extra", issue.Ids);
        Assert.Contains("width", issue.Ids);
        Assert.Contains("fillet", issue.Ids);
        Assert.DoesNotContain("height", issue.Ids);
        Assert.DoesNotContain("anchor", issue.Ids);
    }

    [Fact]
    public void A_length_asked_to_be_zero_is_still_degenerate_not_a_conflict()
    {
        // Nothing conflicts: one constraint alone asks for the collapse
        var result = new ConstrainedSketch().Line("l", new(0, 0), new(5, 1)).Length("len", "l", 0).Solve();
        Assert.Equal(SketchingDiagnostics.Degenerate, result.Error!.Code);
    }

    // ---- Not converged ----

    [Fact]
    public void A_solve_stuck_at_a_saddle_is_not_converged_not_a_conflict()
    {
        // P drawn exactly between A and B (10 apart), 6 from each: the solutions are (5, ±√11), but from y = 0 nothing in the
        // equations points up or down. The solve stops where the four rows (two distances, the two fixes along x) share the
        // shortfall of 6 + 6 − 10 = 2 evenly: 0.5 mm each. The second-order test finds a saddle (moving P up lowers the
        // residuals), so it is reported as not converged, the four named as the fewest the solver can't meet
        var last = Failed(new ConstrainedSketch().Point("a", new(0, 0)).Point("b", new(10, 0)).Point("p", new(5, 0))
            .Fix("fa", "a").Fix("fb", "b").Distance("da", "a", "p", 6).Distance("db", "b", "p", 6).Solve(), SketchingDiagnostics.NotConverged);
        var issue = last.Diagnostics[^1];
        Assert.Equal(["da", "db", "fa", "fb"], issue.Ids.Order(StringComparer.Ordinal));
        Assert.StartsWith("The sketch didn't converge: after ", issue.Message);
        // The four rows are short by 0.5 mm each, equal only to within rounding, so which three come first isn't asserted
        Assert.Matches(@"the furthest '(da|db|fa|fb)' \(0\.5 mm\), '(da|db|fa|fb)' \(0\.5 mm\), '(da|db|fa|fb)' \(0\.5 mm\) and 1 more\.$", issue.Message);
        // The fewest the solver can't meet are a warning of their own (Swarf's request 28), not words added to the error
        var suspected = last.Diagnostics[0];
        Assert.Equal(SketchingDiagnostics.SuspectedConflict, suspected.Code);
        Assert.Equal(["da", "db", "fa", "fb"], suspected.Ids.AsEnumerable());
        Assert.StartsWith("'da', 'db', 'fa' and 'fb' are the fewest constraints the solver can't meet together, but no conflict among them is certain",
                          suspected.Message);
        Near(0.5, last.MaximumResidual, 1e-6);
    }

    [Fact]
    public void An_arc_drawn_on_the_wrong_side_of_its_only_solution_doesn_t_converge()
    {
        // The arc must start at the line's end, tangent to it, and end at (5, −5): its centre is (0, −5). Drawn above the line,
        // its equal radii pull the centre up and away (|S − c| − |E − c| rises towards −5 as the centre goes up), so the
        // solve never reaches it: not converged, and not a conflict
        var result = new ConstrainedSketch().Line("l", new(-10, 0), new(0, 0)).Arc("a", new(0, 4), new(0, 0), new(4, 4))
            .Fix("fl", "l").Coincident("j", "l.end", "a.start").Tangent("t", "l.end", "a.start").Fix("fe", "a.end", new(5, -5)).Solve();
        var last = Failed(result, SketchingDiagnostics.NotConverged);
        Assert.Equal(SketchingDiagnostics.SuspectedConflict, last.Diagnostics[0].Code);
        Assert.Contains("no conflict among them is certain", last.Diagnostics[0].Message);
    }

    // ---- Flips ----

    [Fact]
    public void A_triangle_solved_mirrored_warns_naming_its_lines()
    {
        // ab fixed, bc 9 long, the angle from ab to ca 120°: C is on the ray from A at −60°, below ab, where it was drawn
        // above: every corner turns the other way
        var result = new ConstrainedSketch().Line("ab", new(0, 0), new(10, 0)).Line("bc", new(10, 0), new(4, 6)).Line("ca", new(4, 6), new(0, 0))
            .Coincident("k1", "ab.end", "bc.start").Coincident("k2", "bc.end", "ca.start").Coincident("k3", "ca.end", "ab.start")
            .Fix("o", "ab").Length("lb", "bc", 9).Angle("turn", "ab", "ca", Angle.FromDegrees(120)).Solve();
        Assert.True(result.IsSuccess);
        Assert.True(result.Value.Position("bc.end").Y < 0);
        var issue = Assert.Single(result.Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Flipped, issue.Code);
        Assert.Equal(Severity.Warning, issue.Severity);
        Assert.Equal(["ab", "bc", "ca", "k1", "k2", "k3"], issue.Ids.AsEnumerable());
        Assert.Contains("the corner where 'k1' joins 'ab' and 'bc' turns the other way", issue.Message);
        Assert.Equal(issue.Message, Assert.Single(result.Diagnostics).Message);
    }

    [Fact]
    public void An_arc_solved_bulging_the_other_way_warns()
    {
        // Ends fixed at (−5, 0) and (5, 0), the centre on y = −2, drawn at (0, 2): the counter-clockwise sweep goes from
        // 2·atan2(5, 2) = 136.4° (centre above) to 360° − 136.4° = 223.6° (centre below)
        var result = new ConstrainedSketch().Arc("a", new(0, 2), new(-5, 0), new(5, 0)).Line("m", new(-5, -2), new(5, -2))
            .Fix("fm", "m").Fix("s", "a.start").Fix("e", "a.end").On("on", "a.center", "m").Solve();
        Assert.True(result.IsSuccess);
        var issue = Assert.Single(result.Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Flipped, issue.Code);
        Assert.Equal(["a"], issue.Ids.AsEnumerable());
        Assert.Equal("The solution differs from the drawing: 'a' bulges the other way (it sweeps 223.6°, drawn 136.4°). "
                     + "Check it is the shape meant, or redraw it nearer.", issue.Message);
    }

    [Fact]
    public void A_tangency_solved_on_the_other_side_warns()
    {
        // The line runs +x into the arc's start; drawn, the centre is above, so the arc carries on smoothly. The centre fixed
        // at (0, −5) puts the arc's tangent at its start along −x: a cusp. The sweeps are 90° both, so no bulge flips
        var result = new ConstrainedSketch().Line("l", new(-10, 0), new(0, 0)).Arc("a", new(0, 4), new(0, 0), new(4, 4))
            .Fix("fc", "a.center", new(0, -5)).Fix("fs", "a.start", new(0, 0)).SweepAngle("sw", "a", Angle.FromDegrees(90))
            .Coincident("j", "l.end", "a.start").Tangent("t", "l.end", "a.start").Length("len", "l", 10).Solve();
        Assert.True(result.IsSuccess);
        Assert.Equal(0, result.Value.DegreesOfFreedom);
        var issue = Assert.Single(result.Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Flipped, issue.Code);
        Assert.Equal(["l", "a", "t"], issue.Ids.AsEnumerable());
        Assert.Contains("'t' joins 'l' and 'a' on the other side", issue.Message);
        At(result.Value, "l.start", -10, 0);
    }

    [Fact]
    public void A_line_solved_reversed_warns()
    {
        // Horizontal from the origin, its end below a point fixed at x = −7: drawn running +x, solved running −x
        var result = new ConstrainedSketch().Line("l", new(0, 0), new(10, 0.5)).Point("p", new(-7, 4))
            .Fix("o", "l.start").Fix("fp", "p").Horizontal("h", "l").Vertical("v", "l.end", "p").Solve();
        Assert.True(result.IsSuccess);
        var issue = Assert.Single(result.Value.Diagnostics);
        Assert.Equal(["l", "h"], issue.Ids.AsEnumerable());
        Assert.Contains("'l' runs the other way ('h')", issue.Message);
    }

    // ---- Depth (for dragging) ----

    [Fact]
    public void A_light_solve_skips_only_the_search_and_none_skips_everything()
    {
        // Unit 17E: the free coordinates are cheap now, so a drag frame (light) has them
        var open = ClassicSketches.RectangleSketch().Remove("height");
        var light = SketchSolver.Solve(open, DiagnosticsDepth.Light).Value;
        Assert.Equal(1, light.DegreesOfFreedom);
        Assert.Equal(Solved(open).FreeEntities.SelectMany(f => f.Coordinates), light.FreeEntities.SelectMany(f => f.Coordinates));
        Assert.NotEmpty(light.FreeEntities);
        var none = SketchSolver.Solve(open, DiagnosticsDepth.None).Value;
        Assert.Equal(-1, none.DegreesOfFreedom);
        Assert.Equal(Bits(Solved(open)), Bits(light));
        Assert.Equal(Bits(Solved(open)), Bits(none));
    }

    // ---- Determinism ----

    public static TheoryData<string> Cases => ["open rectangle", "redundant", "conflict", "triangle conflict", "not converged", "mirrored", "arc", "tangency"];

    private static (Func<ConstrainedSketch, ConstrainedSketch>[] Entities, Func<ConstrainedSketch, ConstrainedSketch>[] Constraints) Steps(string name)
    {
        switch (name)
        {
            case "open rectangle":
            case "conflict":
            {
                var (entities, constraints) = ClassicSketches.Rectangle();
                return name == "conflict"
                    ? (entities, [.. constraints, s => s.Angle("tilt", "bottom", "left", Angle.FromDegrees(-80))])
                    : (entities, [.. constraints.Where((_, i) => i != 9)]);   // without 'height'
            }

            case "redundant":
                return ([s => s.Line("a", new(0, 0), new(10, 0)), s => s.Line("b", new(0, 2), new(11, 2)), s => s.Line("c", new(0, 4), new(9, 4))],
                        [s => s.Equal("e1", "a", "b"), s => s.Equal("e2", "b", "c"), s => s.Equal("e3", "a", "c"), s => s.Fix("f", "a.start")]);
            case "triangle conflict":
                return ([s => s.Line("ab", new(0, 0), new(4, 0)), s => s.Line("bc", new(4, 0), new(1, 3)), s => s.Line("ca", new(1, 3), new(0, 0))],
                        [s => s.Coincident("k1", "ab.end", "bc.start"), s => s.Coincident("k2", "bc.end", "ca.start"), s => s.Coincident("k3", "ca.end", "ab.start"),
                         s => s.Fix("o", "ab.start"), s => s.Horizontal("h", "ab"), s => s.Length("la", "ab", 10), s => s.Length("lb", "bc", 3), s => s.Length("lc", "ca", 4)]);
            case "not converged":
                return ([s => s.Point("a", new(0, 0)), s => s.Point("b", new(10, 0)), s => s.Point("p", new(5, 0))],
                        [s => s.Fix("fa", "a"), s => s.Fix("fb", "b"), s => s.Distance("da", "a", "p", 6), s => s.Distance("db", "b", "p", 6)]);
            case "mirrored":
                return ([s => s.Line("ab", new(0, 0), new(10, 0)), s => s.Line("bc", new(10, 0), new(4, 6)), s => s.Line("ca", new(4, 6), new(0, 0))],
                        [s => s.Coincident("k1", "ab.end", "bc.start"), s => s.Coincident("k2", "bc.end", "ca.start"), s => s.Coincident("k3", "ca.end", "ab.start"),
                         s => s.Fix("o", "ab"), s => s.Length("lb", "bc", 9), s => s.Angle("turn", "ab", "ca", Angle.FromDegrees(120))]);
            case "arc":
                return ([s => s.Arc("a", new(0, 2), new(-5, 0), new(5, 0)), s => s.Line("m", new(-5, -2), new(5, -2))],
                        [s => s.Fix("fm", "m"), s => s.Fix("s", "a.start"), s => s.Fix("e", "a.end"), s => s.On("on", "a.center", "m")]);
            default:
                return ([s => s.Line("l", new(-10, 0), new(0, 0)), s => s.Arc("a", new(0, 4), new(0, 0), new(4, 4))],
                        [s => s.Fix("fc", "a.center", new(0, -5)), s => s.Fix("fs", "a.start", new(0, 0)), s => s.SweepAngle("sw", "a", Angle.FromDegrees(90)),
                         s => s.Coincident("j", "l.end", "a.start"), s => s.Tangent("t", "l.end", "a.start"), s => s.Length("len", "l", 10)]);
        }
    }

    // Everything the diagnostics give, as text and bits
    private static string Fingerprint(Result<SketchSolution> result)
    {
        var s = result.IsSuccess ? result.Value : (result.TryGetInvalid(out var v) ? v : throw new InvalidOperationException());
        var parts = new List<string> { result.IsSuccess ? "ok" : result.Error!.Code.Value, s.DegreesOfFreedom.ToString(System.Globalization.CultureInfo.InvariantCulture) };
        parts.AddRange(result.Diagnostics.Select(d => d.ToString()));
        parts.AddRange(s.Diagnostics.Select(i => $"{i.Severity} {i.Code} {i.Message} [{string.Join(",", i.Ids)}]"));
        parts.AddRange(s.FreeEntities.Select(f => $"{f.Id}: {string.Join(",", f.Coordinates)}"));
        parts.AddRange(Bits(s).Select(b => b.ToString(System.Globalization.CultureInfo.InvariantCulture)));
        return string.Join("\n", parts);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void Every_diagnostic_is_the_same_in_any_order_of_building(string name)
    {
        var (entities, constraints) = Steps(name);
        string expected = Fingerprint(ClassicSketches.Build([.. entities, .. constraints]).Solve());
        var random = new Random(31201);
        var orders = new List<Func<ConstrainedSketch, ConstrainedSketch>[]>();
        orders.Add([.. entities.Reverse(), .. constraints.Reverse()]);
        for (int i = 0; i < 4; i++)
            orders.Add([.. entities.OrderBy(_ => random.Next()), .. constraints.OrderBy(_ => random.Next())]);
        foreach (var order in orders)
            Assert.Equal(expected, Fingerprint(ClassicSketches.Build(order).Solve()));
    }

    [Fact]
    public void Diagnostics_on_two_threads_at_once_are_the_same()
    {
        var sketch = ClassicSketches.RectangleSketch().Angle("tilt", "bottom", "left", Angle.FromDegrees(-80));
        string expected = Fingerprint(sketch.Solve());
        var results = new string[2];
        var threads = Enumerable.Range(0, 2).Select(t => new Thread(() =>
        {
            string last = "";
            for (int i = 0; i < 10; i++)
                last = Fingerprint(sketch.Solve());
            results[t] = last;
        })).ToList();
        threads.ForEach(t => t.Start());
        threads.ForEach(t => t.Join());
        Assert.Equal(expected, results[0]);
        Assert.Equal(expected, results[1]);
    }

    [Fact]
    public void The_smallest_eigenvalue_is_found()
    {
        // [[2, 1], [1, 2]] has 1 and 3; [[0, 1], [1, 0]] has −1 and 1, which no pivot of its zero diagonal shows
        Near(1, SketchDiagnostics.SmallestEigenvalue(new double[,] { { 2, 1 }, { 1, 2 } }), 1e-14);
        Near(-1, SketchDiagnostics.SmallestEigenvalue(new double[,] { { 0, 1 }, { 1, 0 } }), 1e-14);
        Near(-2, SketchDiagnostics.SmallestEigenvalue(new double[,] { { 1, 0, 0 }, { 0, -2, 0 }, { 0, 0, 5 } }), 0);
    }
}
