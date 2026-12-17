using Kerf.Modeling;
using static Kerf.Modeling.Operations;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Splines (unit 19D2; sketching/docs/model.md and equations.md), against numbers worked by hand in the comments: the
/// curve itself, its freedoms, each constraint that takes it, dragging, the diagnostics, and a profile with a spline side
/// made into a face and extruded. Written fresh.
/// </summary>
public class SplineTests
{
    // A cubic of five control points, two spans, knots 0, 0, 0, 0, 1, 2, 2, 2, 2. Its x are 15 times the Greville abscissae
    // (the means of each control point's three inner knots: 0, 1/3, 1, 5/3, 2), so x(t) = 15t exactly
    private static readonly Point2D[] Greville = [new(0, 0), new(5, 10), new(15, -5), new(25, 8), new(30, 0)];

    // ---- The curve ----

    [Fact]
    public void A_spline_has_clamped_uniform_knots_and_names_its_control_points()
    {
        var spline = (SketchSpline)new ConstrainedSketch().Spline("s", Greville).Entity("s");
        Assert.Equal(3, spline.Degree);
        Assert.Equal(2, spline.Spans);
        Assert.Equal([0, 0, 0, 0, 1, 2, 2, 2, 2], spline.Knots.AsEnumerable());
        Assert.Equal(new Point2D(0, 0), spline.Start);
        Assert.Equal(new Point2D(30, 0), spline.End);
        var sketch = new ConstrainedSketch().Spline("s", Greville);
        Assert.Equal(new Point2D(5, 10), sketch.Position("s.p1"));
        Assert.Equal(new Point2D(25, 8), sketch.Position("s.p3"));
        Assert.Equal(new Point2D(30, 0), sketch.Position("s.end"));
        KerfAssert.Throws<ArgumentException>(() => sketch.Position("s.p4"));
        KerfAssert.Throws<ArgumentException>(() => sketch.Position("s.p0"));
    }

    [Fact]
    public void A_spline_evaluates_to_the_points_worked_by_hand()
    {
        // At t = 1, the knot between the spans, the cubic's basis is N₁ = 1/4, N₂ = 1/2, N₃ = 1/4 (Cox–de Boor by hand), so
        // C(1) = (5, 10)/4 + (15, −5)/2 + (25, 8)/4 = (15, 2); the ends are the end control points exactly
        var spline = (SketchSpline)new ConstrainedSketch().Spline("s", Greville).Entity("s");
        Assert.Equal(new Point2D(0, 0), spline.Evaluate(0));
        Assert.Equal(new Point2D(30, 0), spline.Evaluate(2));
        Near(15, spline.Evaluate(1).X, 1e-14);
        Near(2, spline.Evaluate(1).Y, 1e-14);
        Near(7.5, spline.Evaluate(0.5).X, 1e-14);   // x(t) = 15t
        Near(22.5, spline.Evaluate(1.5).X, 1e-14);

        // A quadratic of three points is one Bézier span: (0, 0), (10, 20), (20, 0) give x = 20t, y = 40t(1 − t)
        var parabola = (SketchSpline)new ConstrainedSketch().Spline("q", [new(0, 0), new(10, 20), new(20, 0)], degree: 2).Entity("q");
        Near(5, parabola.Evaluate(0.25).X, 1e-14);
        Near(7.5, parabola.Evaluate(0.25).Y, 1e-14);
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => parabola.Evaluate(1.5));
    }

    // ---- Freedoms ----

    [Fact]
    public void A_free_spline_has_two_freedoms_for_each_control_point_and_none_fixed()
    {
        // Five control points, ten coordinates, no rows: ten freedoms, every coordinate free
        var free = Solved(new ConstrainedSketch().Spline("s", Greville));
        Assert.Equal(10, free.DegreesOfFreedom);
        var entity = Assert.Single(free.FreeEntities);
        Assert.Equal("s", entity.Id);
        Assert.Equal(["s.start.x", "s.start.y", "s.p1.x", "s.p1.y", "s.p2.x", "s.p2.y", "s.p3.x", "s.p3.y", "s.end.x", "s.end.y"], entity.Coordinates.AsEnumerable());

        // Its start fixed: eight; fixed whole: none
        Assert.Equal(8, Solved(new ConstrainedSketch().Spline("s", Greville).Fix("f", "s.start")).DegreesOfFreedom);
        var held = Solved(new ConstrainedSketch().Spline("s", Greville).Fix("f", "s"));
        Assert.Equal(0, held.DegreesOfFreedom);
        Assert.Empty(held.FreeEntities);
    }

    // ---- Constraints ----

    [Fact]
    public void A_spline_s_end_coincident_with_a_line_s_end_meets_it()
    {
        // The line fixed, the spline's start pulled to its end, (10, 0), the rest of the spline as near as drawn as it can be:
        // only the start moves, by (0.5, −0.5)
        var s = Solved(new ConstrainedSketch().Line("l", new(0, 0), new(10, 0)).Fix("f", "l")
            .Spline("s", [new(10.5, -0.5), new(15, 5), new(20, 0), new(25, 5)]).Coincident("c", "l.end", "s.start"));
        At(s, "s.start", 10, 0, 1e-12);
        At(s, "s.p1", 15, 5, 1e-12);
        At(s, "s.end", 25, 5, 1e-12);
    }

    [Fact]
    public void A_spline_tangent_to_a_line_at_its_start_leaves_along_it()
    {
        // A fixed line from (−10, 0) to (0, 0); the spline's start joined to its end and tangent, its second control point 5
        // from its start: the first leg along the x axis, so p1 is (5, 0), the side it is drawn on. Two freedoms are left:
        // p2 and the end are fixed, so none
        var s = Solved(new ConstrainedSketch().Line("l", new(-10, 0), new(0, 0)).Fix("f", "l")
            .Spline("s", [new(0.2, 0.3), new(5, 1.5), new(10, 6), new(15, 5)])
            .Coincident("c", "s.start", "l.end").Tangent("t", "s.start", "l.end").Distance("d", "s.start", "s.p1", 5)
            .Fix("f2", "s.p2").Fix("f3", "s.end"));
        At(s, "s.start", 0, 0, 1e-12);
        At(s, "s.p1", 5, 0, 1e-12);
        Assert.Equal(0, s.DegreesOfFreedom);
        Assert.Empty(s.Diagnostics);
    }

    [Fact]
    public void A_spline_tangent_to_an_arc_at_its_end_leaves_along_the_arc_s_tangent()
    {
        // A fixed quarter arc of radius 10 from (10, 0) to (0, 10): its tangent at (0, 10) is horizontal, running to −x. The
        // spline's start joined there, its first leg 5 long: p1 is (−5, 10)
        var s = Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(10, 0), new(0, 10)).Fix("f", "a")
            .Spline("s", [new(0.3, 9.8), new(-4.5, 10.8), new(-10, 14), new(-15, 12)])
            .Coincident("c", "s.start", "a.end").Tangent("t", "a.end", "s.start").Distance("d", "s.start", "s.p1", 5)
            .Fix("f2", "s.p2").Fix("f3", "s.end"));
        At(s, "s.start", 0, 10, 1e-12);
        At(s, "s.p1", -5, 10, 1e-12);
        Assert.Equal(0, s.DegreesOfFreedom);
        Assert.Empty(s.Diagnostics);
    }

    [Fact]
    public void Two_splines_tangent_at_their_joint_share_its_direction()
    {
        // The first fixed, its last leg from (12, 4) to (20, 10), direction (0.8, 0.6); the second joined at (20, 10), its
        // first leg 4 long along it: (20, 10) + 4·(0.8, 0.6) = (23.2, 12.4)
        var s = Solved(new ConstrainedSketch()
            .Spline("s1", [new(0, 0), new(5, 6), new(12, 4), new(20, 10)]).Fix("f", "s1")
            .Spline("s2", [new(20.3, 9.6), new(23, 13), new(30, 11), new(35, 15)])
            .Coincident("c", "s1.end", "s2.start").Tangent("t", "s1.end", "s2.start").Distance("d", "s2.start", "s2.p1", 4)
            .Fix("f2", "s2.p2").Fix("f3", "s2.end"));
        At(s, "s2.start", 20, 10, 1e-12);
        At(s, "s2.p1", 23.2, 12.4, 1e-12);
        Assert.Equal(0, s.DegreesOfFreedom);
    }

    [Fact]
    public void A_point_on_a_spline_is_found_on_the_curve_at_its_parameter()
    {
        // The Greville spline fixed, x(t) = 15t; a point on it held at x = 15 by a fixed point straight above: t = 1, and
        // C(1) = (15, 2) (worked above). The point's two coordinates and its parameter, less two rows and one: no freedom
        var s = Solved(new ConstrainedSketch().Spline("s", Greville).Fix("f", "s").Point("q", new(15, 50)).Fix("fq", "q")
            .Point("p", new(14, 3)).On("on", "p", "s").Vertical("v", "p", "q"));
        At(s, "p", 15, 2, 1e-12);
        Assert.Equal(0, s.DegreesOfFreedom);
        Assert.Empty(s.Diagnostics);
    }

    [Fact]
    public void A_point_on_a_spline_and_nothing_else_slides_along_it_with_one_freedom()
    {
        // On a fixed spline: two coordinates and a parameter, less two rows: one freedom, the point's (the parameter is no
        // entity's). The solve puts it at the curve's nearest point to where it is drawn
        var s = Solved(new ConstrainedSketch().Spline("s", Greville).Fix("f", "s").Point("p", new(15, 4)).On("on", "p", "s"));
        Assert.Equal(1, s.DegreesOfFreedom);
        var free = Assert.Single(s.FreeEntities);
        Assert.Equal("p", free.Id);
        Assert.Equal(["p.x", "p.y"], free.Coordinates.AsEnumerable());
        var p = s.Position("p");
        var spline = (SketchSpline)s.Entity("s");
        var on = spline.Evaluate(p.X / 15);   // x(t) = 15t
        Near(on.Y, p.Y, 1e-9);
    }

    [Fact]
    public void A_point_on_a_spline_pulled_past_its_end_fails_as_unsatisfied()
    {
        // Held at x = 35, past the end at x = 30: its parameter would be 35/15 on the last span carried on, beyond the ends
        var result = new ConstrainedSketch().Spline("s", Greville).Fix("f", "s").Point("q", new(35, 50)).Fix("fq", "q")
            .Point("p", new(29, 1)).On("on", "p", "s").Vertical("v", "p", "q").Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Unsatisfied, result.Error!.Code);
        Assert.Contains("'on' has its point beyond the spline's ends", result.Error.Message);
    }

    [Fact]
    public void A_control_point_takes_any_point_constraint()
    {
        // p1 horizontal with the start and 8 to its right, p2 on a fixed line y = 5, p3 symmetric to p1 about x = 15
        var s = Solved(new ConstrainedSketch().Spline("s", [new(0, 0), new(7, 1), new(14, 4), new(23, 0.5), new(30, 0)])
            .Fix("f0", "s.start").Fix("f4", "s.end").Line("l", new(0, 5), new(30, 5)).Fix("fl", "l")
            .Horizontal("h", "s.start", "s.p1").HorizontalDistance("hd", "s.start", "s.p1", 8)
            .On("on", "s.p2", "l").Line("axis", new(15, -10), new(15, 10)).Fix("fa", "axis")
            .Symmetric("sym", "s.p1", "s.p3", "axis"));
        At(s, "s.p1", 8, 0, 1e-12);
        At(s, "s.p3", 22, 0, 1e-12);
        Near(5, s.Position("s.p2").Y, 1e-12);
    }

    // ---- Dragging ----

    [Fact]
    public void A_dragged_control_point_reaches_its_target_and_the_rest_stays()
    {
        var sketch = new ConstrainedSketch().Spline("s", Greville).Fix("f0", "s.start").Fix("f4", "s.end");
        var s = sketch.Solve(new SketchSolveOptions { Drags = [new SketchDrag("s.p2", new(17, 3))] });
        Assert.True(s.IsSuccess);
        At(s.Value, "s.p2", 17, 3, 1e-12);
        At(s.Value, "s.p1", 5, 10, 1e-12);
        At(s.Value, "s.p3", 25, 8, 1e-12);
        At(s.Value, "s.end", 30, 0, 1e-15);
    }

    [Fact]
    public void A_point_on_a_straight_spline_dragged_goes_to_the_curve_s_nearest_point_to_the_target()
    {
        // The spline straight along the x axis, x(t) = 15t, fixed; the point dragged to (12, 7) lands at (12, 0)
        Point2D[] straight = [new(0, 0), new(5, 0), new(15, 0), new(25, 0), new(30, 0)];
        var sketch = new ConstrainedSketch().Spline("s", straight).Fix("f", "s").Point("p", new(20, 0)).On("on", "p", "s");
        var s = sketch.Solve(new SketchSolveOptions { Drags = [new SketchDrag("p", new(12, 7))] });
        Assert.True(s.IsSuccess);
        At(s.Value, "p", 12, 0, 1e-12);
    }

    // ---- Diagnostics ----

    [Fact]
    public void A_tangent_that_follows_from_a_horizontal_leg_is_redundant()
    {
        // The line horizontal and fixed; 'h' makes the spline's first leg horizontal too, so 't' follows from it (and the
        // coincidence): 't', last by id after 'h', is named
        var result = new ConstrainedSketch().Line("l", new(-10, 0), new(0, 0)).Fix("f", "l")
            .Spline("s", [new(0, 0), new(5, 0.5), new(10, 6), new(15, 5)])
            .Coincident("c", "s.start", "l.end").Horizontal("h", "s.start", "s.p1").Tangent("t", "s.start", "l.end").Solve();
        Assert.True(result.IsSuccess);
        var issue = Assert.Single(result.Value.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Redundant, issue.Code);
        Assert.Equal("t", issue.Ids[0]);
        Assert.Contains("h", issue.Ids);
    }

    [Fact]
    public void A_tangent_to_a_horizontal_line_with_a_vertical_first_leg_conflicts_and_both_are_named()
    {
        // The leg 5 long, so it can't meet both by collapsing (without 'd' the solve does, and fails as degenerate: below)
        var result = new ConstrainedSketch().Line("l", new(-10, 0), new(0, 0)).Fix("f", "l")
            .Spline("s", [new(0, 0), new(5, 0.5), new(10, 6), new(15, 5)]).Fix("f2", "s.p2").Fix("f3", "s.end")
            .Coincident("c", "s.start", "l.end").Vertical("v", "s.start", "s.p1").Tangent("t", "s.start", "l.end")
            .Distance("d", "s.start", "s.p1", 5).Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, result.Error!.Code);
        Assert.True(result.TryGetInvalid(out var last));
        var issue = last.Diagnostics[^1];
        Assert.Contains("t", issue.Ids);
        Assert.Contains("v", issue.Ids);
    }

    [Fact]
    public void A_spline_whose_first_leg_collapses_is_degenerate()
    {
        var result = new ConstrainedSketch().Spline("s", Greville).Coincident("c", "s.start", "s.p1").Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Degenerate, result.Error!.Code);
        Assert.Contains("'s' is a spline whose first leg has no length", result.Error.Message);
    }

    [Fact]
    public void A_tangency_at_an_end_that_turns_into_a_cusp_is_a_flip()
    {
        // Drawn leaving the line's end onwards (+x), its second control point fixed behind it: a cusp, and a warning
        var result = new ConstrainedSketch().Line("l", new(-10, 0), new(0, 0)).Fix("f", "l")
            .Spline("s", [new(0, 0), new(5, 0.5), new(10, 6), new(15, 5)])
            .Coincident("c", "s.start", "l.end").Tangent("t", "s.start", "l.end").Fix("f1", "s.p1", new(-5, 0)).Solve();
        Assert.True(result.IsSuccess);
        var flip = Assert.Single(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.Flipped);
        Assert.Contains("'t' joins 's' and 'l' on the other side", flip.Message);
    }

    // ---- Misuse ----

    [Fact]
    public void What_a_spline_does_not_take_is_refused_with_why()
    {
        var sketch = new ConstrainedSketch().Spline("s", Greville).Line("l", new(0, 0), new(10, 0)).Arc("a", new(0, 0), new(5, 0), new(0, 5));
        Assert.Contains("only at its ends", KerfAssert.Throws<ArgumentException>(() => sketch.Tangent("t", "s", "l")).Message);
        Assert.Contains("only at its ends", KerfAssert.Throws<ArgumentException>(() => sketch.Tangent("t", "a", "s")).Message);
        Assert.Contains("isn't a line's, arc's, elliptical arc's or spline's start or end", KerfAssert.Throws<ArgumentException>(() => sketch.Tangent("t", "s.p1", "l.end")).Message);
        Assert.Contains("same spline", KerfAssert.Throws<ArgumentException>(() => sketch.Tangent("t", "s.start", "s.end")).Message);
        Assert.Contains("(a spline)", KerfAssert.Throws<ArgumentException>(() => sketch.Equal("e", "s", "l")).Message);
        Assert.Contains("(a spline)", KerfAssert.Throws<ArgumentException>(() => sketch.Midpoint("m", "l.start", "s")).Message);
        Assert.Contains("is a spline", KerfAssert.Throws<ArgumentException>(() => sketch.Length("len", "s", 3)).Message);
        Assert.Contains("is a spline", KerfAssert.Throws<ArgumentException>(() => sketch.Radius("r", "s", 3)).Message);
        Assert.Contains("is a spline", KerfAssert.Throws<ArgumentException>(() => sketch.Concentric("k", "s", "a")).Message);
        Assert.Contains("a spline, not a point", KerfAssert.Throws<ArgumentException>(() => sketch.Distance("d", "s", "l.start", 3)).Message);
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => sketch.Spline("bad", Greville, degree: 0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => sketch.Spline("bad", Greville, degree: 10));
        Assert.Contains("at least 4 control points", KerfAssert.Throws<ArgumentException>(() => sketch.Spline("bad", [new(0, 0), new(1, 1), new(2, 0)])).Message);
        KerfAssert.Throws<ArgumentException>(() => sketch.Spline("bad", [new(0, 0), new(double.NaN, 1), new(2, 0), new(3, 0)]));
    }

    // ---- Into a face and a solid ----

    [Fact]
    public void A_profile_with_a_spline_side_makes_a_face_and_extrudes_to_the_volume_integrated_by_hand()
    {
        // The top, from (40, 20) to (0, 20) with inner control points (40, 30), (0, 30), is one Bézier span:
        // x(t) = 40(1 − t)²(1 + 2t), y(t) = 20 + 30t(1 − t), so x′(t) = −240t(1 − t), and the area between it and its chord is
        // ∫₀¹ 30t(1 − t)·240t(1 − t) dt = 7200·∫₀¹ t²(1 − t)² dt = 7200/30 = 240 mm². With the rectangle's 800: 1040 mm², and
        // extruded 10 mm, 10,400 mm³
        var s = Solved(SplineSketches.Profile());
        Assert.Equal(0, s.DegreesOfFreedom);
        At(s, "top.start", 40, 20, 1e-12);
        At(s, "top.p1", 40, 30, 1e-12);
        At(s, "top.p2", 0, 30, 1e-12);
        At(s, "top.end", 0, 20, 1e-12);
        var face = FillOutline(s.Edges().Select(e => (Shape)e.Edge)).Value;
        Near(1040, face.Area, 1e-6);
        var solid = Extrude(face, 10).Value;
        Near(10400, solid.Volume, 1e-5);

        // The same spline built directly by Kerf.Modeling, from the same control points, knots and degree
        var top = new BSpline([new Point3D(40, 20, 0), new Point3D(40, 30, 0), new Point3D(0, 30, 0), new Point3D(0, 20, 0)],
                                   [0, 0, 0, 0, 1, 1, 1, 1], 3).Edge;
        var direct = FillOutline([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(40, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(40, 0, 0), new Point3D(40, 20, 0)).Value,
                               top, global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 20, 0), new Point3D(0, 0, 0)).Value]).Value;
        Near(Extrude(direct, 10).Value.Volume, solid.Volume, 1e-9);
    }

    [Fact]
    public void A_solved_spline_s_edge_is_the_kernel_s_b_spline_through_its_solved_ends()
    {
        var s = Solved(SplineSketches.OnSpline());
        var spline = (SketchSpline)s.Entity("s");
        var edge = s.Edge("s");
        var start = edge.PositionAt(0);
        var end = edge.PositionAt(1);
        Near(spline.Start.X, start.X, 1e-12);
        Near(spline.Start.Y, start.Y, 1e-12);
        Near(spline.End.X, end.X, 1e-12);
        Near(spline.End.Y, end.Y, 1e-12);
    }
}
