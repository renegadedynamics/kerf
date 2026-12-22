using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Unit 17E: tangency between curves that share a point, written at that point, so the degrees of freedom and redundancy
/// are right whichever way a maker writes it; the other places an equation's root is double or a kink; and the side
/// drawn kept. The expected numbers are worked by hand in the comments. Written fresh.
/// </summary>
public class TangencyTests
{
    // Swarf's slot from its feedback on preview 2: two lines and two arcs joined end to end, the top horizontal and 20
    // long, the right radius 5, the left centre fixed; tangent as curves or at the joints' ends
    private static ConstrainedSketch SwarfSlot(bool curves, bool equal)
    {
        var s = new ConstrainedSketch()
            .Line("top", new(0, 5), new(20, 5.5)).Line("bottom", new(20, -5), new(0, -4.5))
            .Arc("right", new(20, 0), new(20, -5), new(20, 5.5)).Arc("left", new(0, 0), new(0, 5), new(0, -4.5))
            .Coincident("c1", "top.end", "right.end").Coincident("c2", "right.start", "bottom.start")
            .Coincident("c3", "bottom.end", "left.end").Coincident("c4", "left.start", "top.start");
        s = curves
            ? s.Tangent("t1", "top", "right").Tangent("t2", "right", "bottom").Tangent("t3", "bottom", "left").Tangent("t4", "left", "top")
            : s.Tangent("t1", "top.end", "right.end").Tangent("t2", "right.start", "bottom.start").Tangent("t3", "bottom.end", "left.end").Tangent("t4", "left.start", "top.start");
        s = s.Horizontal("h", "top").Length("len", "top", 20).Radius("r", "right", 5).Fix("o", "left.center");
        return equal ? s.Equal("eq", "left", "right") : s;
    }

    [Theory]
    [InlineData(true, true, 0)]
    [InlineData(true, false, 1)]
    [InlineData(false, true, 0)]
    [InlineData(false, false, 1)]
    public void Swarf_s_slot_has_the_freedom_it_should_however_its_tangency_is_written(bool curves, bool equal, int freedom)
    {
        // 4 lines' and arcs' 20 coordinates; the arcs' own equations 2, the joints 8, the tangencies 4, h, len, r 3, the fix
        // 2: 19 equations, 1 freedom (the left radius, the bottom tilting to follow); with Equal, none. Preview 2 counted 5
        // and 4 with the tangencies as curves, each tangency "redundant"
        var solved = Solved(SwarfSlot(curves, equal));
        Assert.Equal(freedom, solved.DegreesOfFreedom);
        Assert.Empty(solved.Diagnostics);
        if (!equal)
            return;
        At(solved, "top.start", 0, 5);
        At(solved, "top.end", 20, 5);
        At(solved, "bottom.start", 20, -5);
        At(solved, "bottom.end", 0, -5);
        At(solved, "right.center", 20, 0);
    }

    [Fact]
    public void Swarf_s_slot_solves_to_the_same_shape_both_ways()
    {
        var curves = Solved(SwarfSlot(curves: true, equal: false));
        var ends = Solved(SwarfSlot(curves: false, equal: false));
        foreach (string p in new[] { "top.start", "top.end", "bottom.start", "bottom.end", "left.center", "right.center" })
        {
            var e = ends.Position(p);
            At(curves, p, e.X, e.Y, 1e-9);
        }
    }

    // ---- The classic sketches, both ways ----

    public static TheoryData<string, bool> Classics => new()
    {
        { "rectangle", false }, { "slot", false }, { "slot", true }, { "L bracket", false }, { "hexagon", false },
        { "rounded rectangle", false }, { "rounded rectangle", true },
    };

    private static ConstrainedSketch Classic(string name, bool curves) => name switch
    {
        "rectangle" => ClassicSketches.RectangleSketch(),
        "slot" => ClassicSketches.SlotSketch(curves),
        "L bracket" => ClassicSketches.LBracket(),
        "hexagon" => ClassicSketches.Hexagon(),
        _ => ClassicSketches.RoundedRectangle(curves),
    };

    // A dimension each can do without, leaving one freedom
    private static string Spare(string name) => name switch
    {
        "rectangle" => "height",
        "slot" => "centres",
        "L bracket" => "foot",
        "hexagon" => "size",
        _ => "width",
    };

    [Theory]
    [MemberData(nameof(Classics))]
    public void Each_classic_sketch_is_fully_constrained_with_no_warning_and_one_dimension_less_leaves_one_freedom(string name, bool curves)
    {
        // The rectangle, L bracket and hexagon have no tangency, so one way only; the slot and the rounded rectangle are
        // written with their tangencies at the joints' ends (as 17A–17D's tests have them) and as curves
        var sketch = Classic(name, curves);
        var solved = Solved(sketch);
        Assert.Equal(0, solved.DegreesOfFreedom);
        Assert.Empty(solved.Diagnostics);
        var open = Solved(sketch.Remove(Spare(name)));
        Assert.Equal(1, open.DegreesOfFreedom);
        Assert.Empty(open.Diagnostics);
    }

    [Theory]
    [InlineData("slot")]
    [InlineData("rounded rectangle")]
    public void A_classic_sketch_with_its_tangencies_as_curves_solves_to_the_same_shape(string name)
    {
        var ends = Solved(Classic(name, curves: false));
        var curves = Solved(Classic(name, curves: true));
        foreach (var e in ends.Entities)
        {
            foreach (string point in e.PointNames)
            {
                string reference = point.Length == 0 ? e.Id : e.Id + "." + point;
                var p = ends.Position(reference);
                At(curves, reference, p.X, p.Y, 1e-9);
            }
        }
    }

    // ---- Where an equation's root is double, or a kink ----

    [Fact]
    public void A_point_held_on_a_line_and_a_circle_that_are_tangent_is_the_touching_point()
    {
        // The line y = 0 fixed; p on it, 12 along from its start at x = −10, so at (2, 0); p on the circle, of radius 5,
        // tangent to the line from above: the centre (2, 5). The tangency is written at p, the line perpendicular to the
        // radius to p, a simple root; as a distance its root is double where p already lies on both, and p could stand
        // ~10⁻⁴ mm from where the curves touch with every residual within the tolerance
        var solved = Solved(new ConstrainedSketch().Line("l", new(-10, 0), new(10, 0)).Fix("fl", "l")
            .Circle("k", new(2.3, 5.2), 4.9).Point("p", new(2.1, 0.1))
            .On("o1", "p", "l").On("o2", "p", "k").Tangent("t", "l", "k").Radius("rk", "k", 5).HorizontalDistance("hx", "l.start", "p", 12));
        Assert.Equal(0, solved.DegreesOfFreedom);
        Assert.Empty(solved.Diagnostics);
        At(solved, "p", 2, 0);
        At(solved, "k.center", 2, 5);
    }

    [Fact]
    public void A_line_whose_end_is_on_a_circle_tangent_to_it_touches_at_its_end()
    {
        // The line from (−10, 0), horizontal, 10 long: its end at (0, 0), on the circle of radius 5 tangent to it, whose
        // centre is so (0, 5); 7 coordinates, 7 equations
        var solved = Solved(new ConstrainedSketch().Line("l", new(-10, 0), new(0.2, 0.1)).Fix("fl", "l.start").Horizontal("hl", "l")
            .Length("len", "l", 10).Circle("k", new(0.3, 5), 5).On("o", "l.end", "k").Tangent("t", "l", "k").Radius("rk", "k", 5));
        Assert.Equal(0, solved.DegreesOfFreedom);
        Assert.Empty(solved.Diagnostics);
        At(solved, "k.center", 0, 5);
    }

    [Fact]
    public void Two_circles_with_a_point_on_both_touch_there()
    {
        // k1 fixed at the origin, radius 5; k2 of radius 3 level with it, tangent outside, p on both: k2's centre (8, 0) and
        // p (5, 0); 5 coordinates (k2's 3, p's 2), 5 equations
        var solved = Solved(new ConstrainedSketch().Circle("k1", new(0, 0), 5).Fix("f1", "k1").Circle("k2", new(8.2, 0.3), 3.1)
            .Point("p", new(5, 0.1)).On("o1", "p", "k1").On("o2", "p", "k2").Tangent("t", "k1", "k2").Radius("r2", "k2", 3)
            .VerticalDistance("vy", "k1.center", "k2.center", 0));
        Assert.Equal(0, solved.DegreesOfFreedom);
        Assert.Empty(solved.Diagnostics);
        At(solved, "k2.center", 8, 0);
        At(solved, "p", 5, 0);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Two_arcs_joined_at_an_end_and_tangent_have_no_freedom_either_way(bool curves)
    {
        // a1 fixed: centre the origin, from (5, 0) to (0, 5). a2 starts at a1's end, tangent outside it, radius 3: its centre
        // (0, 8); sweeping 90° counter-clockwise from its lowest point, it ends at (3, 8). 6 coordinates; its own equation,
        // the joint 2, the tangency, the radius and the sweep: 6
        var sketch = new ConstrainedSketch().Arc("a1", new(0, 0), new(5, 0), new(0, 5)).Fix("f1", "a1")
            .Arc("a2", new(0.1, 8.1), new(0.1, 5), new(3, 8.2)).Coincident("j", "a1.end", "a2.start")
            .Radius("r2", "a2", 3).SweepAngle("s2", "a2", Angle.FromDegrees(90));
        var solved = Solved(curves ? sketch.Tangent("t", "a1", "a2") : sketch.Tangent("t", "a1.end", "a2.start"));
        Assert.Equal(0, solved.DegreesOfFreedom);
        Assert.Empty(solved.Diagnostics);
        At(solved, "a2.center", 0, 8);
        At(solved, "a2.end", 3, 8);
    }

    [Fact]
    public void Equal_radii_of_joined_tangent_arcs_are_simple()
    {
        // As above with a2's radius equal to a1's (5) rather than dimensioned: centre (0, 10), end (5, 10)
        var solved = Solved(new ConstrainedSketch().Arc("a1", new(0, 0), new(5, 0), new(0, 5)).Fix("f1", "a1")
            .Arc("a2", new(0.1, 10.1), new(0.1, 5), new(5, 10.2)).Coincident("j", "a1.end", "a2.start").Tangent("t", "a1", "a2")
            .Equal("e", "a1", "a2").SweepAngle("s2", "a2", Angle.FromDegrees(90)));
        Assert.Equal(0, solved.DegreesOfFreedom);
        Assert.Empty(solved.Diagnostics);
        At(solved, "a2.center", 0, 10);
    }

    [Fact]
    public void A_distance_of_0_between_points_is_a_coincidence()
    {
        // |q − p| has a kink at 0, where its derivative is no use: preview 2 counted q free in x and y (1 freedom, of 2 it
        // took away). As a coincidence's two rows, q is held
        var solved = Solved(new ConstrainedSketch().Point("p", new(0, 0)).Point("q", new(0.1, 0.2)).Fix("fp", "p").Distance("d", "p", "q", 0));
        Assert.Equal(0, solved.DegreesOfFreedom);
        Assert.Empty(solved.Diagnostics);
        At(solved, "q", 0, 0);
    }

    [Fact]
    public void Collinear_lines_joined_end_to_end_are_partly_redundant_with_their_joint()
    {
        // Not a double root but a true overlap: b on a's line and its start at a's end, so one of the joint's two equations
        // (across the line) follows from Collinear's; named as 17B names it, the joint last by id
        var solved = Solved(new ConstrainedSketch().Line("a", new(0, 0), new(10, 0.1)).Line("b", new(10, 0), new(20, 0.3)).Fix("fa", "a")
            .Coincident("j", "a.end", "b.start").Collinear("col", "a", "b").Length("lb", "b", 10));
        Assert.Equal(0, solved.DegreesOfFreedom);
        var issue = Assert.Single(solved.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Redundant, issue.Code);
        Assert.Equal(["j", "col"], issue.Ids.AsEnumerable());
        Assert.Contains("partly redundant (1 of its 2 equations)", issue.Message);
    }

    // ---- Tangency with no point in common: the distance, whose rank is right ----

    private static ConstrainedSketch Triangle() => new ConstrainedSketch()
        .Line("a", new(0, 0), new(10, 0)).Line("b", new(10, 0), new(0, 10)).Line("c", new(0, 10), new(0, 0))
        .Fix("fa", "a").Fix("fb", "b").Fix("fc", "c").Circle("k", new(3, 3), 2.5).Tangent("t1", "a", "k").Tangent("t2", "b", "k").Tangent("t3", "c", "k");

    [Fact]
    public void A_circle_inscribed_in_a_triangle_is_held_by_its_three_tangencies()
    {
        // The right triangle (0, 0), (10, 0), (0, 10): its incircle has radius (10 + 10 − 10√2)/2 = 10 − 5√2 and centre
        // (r, r). Three distances of the centre from the sides, each with derivative −1 by the radius: independent
        double r = 10 - 5 * Math.Sqrt(2);
        var solved = Solved(Triangle());
        Assert.Equal(0, solved.DegreesOfFreedom);
        Assert.Empty(solved.Diagnostics);
        At(solved, "k.center", r, r);
        Near(r, ((SketchCircle)solved.Entity("k")).Radius);

        // Its radius dimensioned as well: one tangency follows, truly, and the last by id is named
        var more = Solved(Triangle().Radius("rk", "k", r));
        var issue = Assert.Single(more.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Redundant, issue.Code);
        Assert.Equal("t3", issue.Ids[0]);
    }

    [Fact]
    public void A_circle_of_fixed_radius_between_two_fixed_parallel_lines_slides_along_them()
    {
        // y = 0 and y = 10 fixed, the circle of radius 5 tangent to both: its centre at y = 5 and free along x (1 freedom);
        // with the radius fixed, the second tangency follows from the first (the centre 5 from both lines either way)
        var solved = Solved(new ConstrainedSketch().Line("lo", new(0, 0), new(20, 0)).Line("hi", new(0, 10), new(20, 10)).Fix("f1", "lo").Fix("f2", "hi")
            .Circle("k", new(5, 5.2), 4.8).Tangent("t1", "lo", "k").Tangent("t2", "hi", "k").Radius("rk", "k", 5));
        Assert.Equal(1, solved.DegreesOfFreedom);
        Assert.Equal(["k.center.x"], solved.FreeEntities.Single().Coordinates.AsEnumerable());
        var issue = Assert.Single(solved.Diagnostics);
        Assert.Equal(["t2", "f1", "f2", "rk", "t1"], issue.Ids.AsEnumerable());
    }

    // A fixed line along y = 0, a fixed circle of radius 5 standing on it at the origin, and a circle of radius 3 inside
    // that one, tangent to both: it touches both at the origin, where they touch each other
    private static ConstrainedSketch ThreeTouching() => new ConstrainedSketch().Line("l", new(-10, 0), new(10, 0)).Fix("fl", "l")
        .Circle("k1", new(0, 5), 5).Fix("f1", "k1").Circle("k2", new(0.2, 3.1), 2.9)
        .Tangent("t1", "l", "k2").Tangent("t2", "k1", "k2").Radius("r2", "k2", 3);

    [Fact]
    public void Tangencies_touching_at_one_point_no_point_holds_are_reported_ambiguous()
    {
        // k2's only position is centre (0, 3), but both distances have double roots there, and together their rows are
        // dependent (each the other's negative): the rank, judged to first order, can't be trusted, and the solve stops
        // with k2 ~10⁻⁴ mm off with every residual within the tolerance. Loud: a warning names both and the curves
        var result = ThreeTouching().Solve();
        Assert.True(result.IsSuccess);
        var issue = Assert.Single(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.Ambiguous);
        Assert.Equal(["t1", "t2", "k1", "k2", "l"], issue.Ids.AsEnumerable());
        Assert.Contains("'t1' and 't2' touch 'k2' at the same point", issue.Message);
        Assert.Contains(result.Diagnostics, d => d.Code == SketchingDiagnostics.Ambiguous);
    }

    [Fact]
    public void A_point_on_each_curve_where_they_touch_makes_it_exact()
    {
        // The warning's advice: a point on all three, so both tangencies are written at it, simple roots; k2 is then
        // exactly where it must be, and nothing is ambiguous (one of the six equations follows from the others: k1 is
        // tangent to the line at p already)
        var solved = Solved(ThreeTouching().Point("p", new(0.1, 0.1)).On("o1", "p", "l").On("o2", "p", "k1").On("o3", "p", "k2"));
        Assert.DoesNotContain(solved.Diagnostics, i => i.Code == SketchingDiagnostics.Ambiguous);
        Assert.Equal(0, solved.DegreesOfFreedom);
        At(solved, "k2.center", 0, 3);
        At(solved, "p", 0, 0);
    }

    // ---- The side drawn ----

    [Fact]
    public void A_tangency_written_at_a_shared_point_keeps_the_side_drawn()
    {
        // The line along y = 0 from (0, 0) to (10, 0), fixed; the arc starts at its end, drawn with its centre above. Fixing
        // the centre below makes every equation hold (the line still perpendicular to the radius at the joint), but not the
        // tangency as written: as curves it keeps the side drawn (decision 2486), so the solve fails naming it
        var result = new ConstrainedSketch().Line("l", new(0, 0), new(10, 0)).Fix("fl", "l")
            .Arc("a", new(10, 5), new(10, 0), new(15, 5)).Coincident("j", "l.end", "a.start").Tangent("t", "l", "a")
            .Fix("fc", "a.center", new(10, -5)).Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Unsatisfied, result.Error!.Code);
        Assert.True(result.TryGetInvalid(out var failed));
        Assert.Equal(["t"], failed!.Diagnostics[^1].Ids.AsEnumerable());
        Assert.Contains("'t' touches on the other side of the line from the one drawn", result.Error.Message);
    }

    [Fact]
    public void Two_arcs_tangent_at_a_shared_point_stay_outside_each_other_as_drawn()
    {
        // a2 drawn outside a1 at their joint (0, 5); its centre fixed at (0, 2) puts it inside a1, touching there
        var result = new ConstrainedSketch().Arc("a1", new(0, 0), new(5, 0), new(0, 5)).Fix("f1", "a1")
            .Arc("a2", new(0.1, 8.1), new(0.1, 5), new(3, 8.2)).Coincident("j", "a1.end", "a2.start").Tangent("t", "a1", "a2")
            .Fix("fc", "a2.center", new(0, 2)).Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Unsatisfied, result.Error!.Code);
        Assert.Contains("'t' touches with one inside the other, drawn outside each other", result.Error.Message);
    }

    [Fact]
    public void The_rectangle_with_an_80_degree_angle_still_conflicts_naming_the_angle_first()
    {
        var result = ClassicSketches.RectangleSketch().Angle("a", "bottom", "left", Angle.FromDegrees(80)).Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, result.Error!.Code);
        Assert.True(result.TryGetInvalid(out var failed));
        Assert.Equal(["a", "h1", "v1"], failed!.Diagnostics[^1].Ids.AsEnumerable());
    }
}
