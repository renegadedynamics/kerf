using Kerf.Modeling;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Ellipses and elliptical arcs (unit 19D1): each constraint that takes them, alone and together, against geometry worked
/// by hand; their freedoms, redundancy and conflicts; dragging; and the edges, faces and solids made of them. Written
/// fresh.
/// </summary>
public class EllipseTests
{
    private static readonly double Root2 = Math.Sqrt(2);

    // The ellipse x²/100 + y²/16 = 1, fixed
    private static ConstrainedSketch FixedEllipse() =>
        new ConstrainedSketch().Ellipse("e", new(0, 0), new(10, 0), 4).Fix("fe", "e");

    // Its arc from (10, 0) counter-clockwise to (0, 4), fixed
    private static ConstrainedSketch FixedQuarter() =>
        new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(0, 4)).Fix("fe", "ea");

    private static void OnEllipse(SketchSolution s, string point, double a, double b, double tolerance = 1e-9)
    {
        var p = s.Position(point);
        Near(1, p.X * p.X / (a * a) + p.Y * p.Y / (b * b), tolerance);
    }

    private static bool Has(Result<SketchSolution> result, DiagnosticCode code) =>
        result.Diagnostics.Any(d => d.Code == code) || result.TryGetInvalid(out var s) && s.Diagnostics.Any(i => i.Code == code);

    // ---- The entities ----

    [Fact]
    public void An_ellipse_is_its_centre_its_major_axis_s_end_and_its_minor_radius()
    {
        var sketch = new ConstrainedSketch().Ellipse("e", new(1, 2), new(7, 10), 4)
                                            .EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(0, 4));
        var e = (SketchEllipse)sketch.Entity("e");
        Assert.Equal(new Point2D(1, 2), e.Center);
        Assert.Equal(new Point2D(7, 10), e.MajorAxisEnd);
        Assert.Equal(10, e.MajorRadius);
        Assert.Equal(4, e.MinorRadius);
        Assert.Equal(new Point2D(7, 10), sketch.Position("e.major"));
        var ea = (SketchEllipseArc)sketch.Entity("ea");
        Assert.Equal(new Point2D(0, 4), sketch.Position("ea.end"));
        Assert.Equal(10, ea.MajorRadius);
        Assert.Equal(4.5, ((SketchEllipse)sketch.WithMinorRadius("e", 4.5).Entity("e")).MinorRadius);
        Assert.Equal(new Point2D(3, 3), ((SketchEllipseArc)sketch.WithPoint("ea.start", new(3, 3)).Entity("ea")).Start);
    }

    [Fact]
    public void Misused_ellipses_throw()
    {
        var s = FixedEllipse().Circle("c", new(20, 0), 2).EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(0, 4));
        KerfAssert.Throws<ArgumentException>(() => s.Ellipse("bad", new(1, 1), new(1, 1), 2));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => s.Ellipse("bad", new(0, 0), new(1, 1), 0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => s.EllipseArc("bad", new(0, 0), new(1, 1), double.NaN, new(1, 1), new(0, 1)));
        KerfAssert.Throws<ArgumentException>(() => s.Point("p", new(1, 1)).On("on", "p", "e", withinEnds: true));
        KerfAssert.Throws<ArgumentException>(() => s.Point("p", new(1, 1)).Midpoint("m", "p", "e"));
        KerfAssert.Throws<ArgumentException>(() => s.Radius("r", "e", 3));
        KerfAssert.Throws<ArgumentException>(() => s.Equal("q", "e", "c"));
        KerfAssert.Throws<ArgumentException>(() => s.MajorRadius("r", "c", 3));
        KerfAssert.Throws<ArgumentException>(() => s.MinorRadius("r", "c"));
        KerfAssert.Throws<ArgumentException>(() => s.Line("l", new(0, 5), new(5, 5)).Tangent("t", "l.start", "ea.major"));
        KerfAssert.Throws<ArgumentException>(() => s.WithMinorRadius("c", 2));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => s.WithMinorRadius("e", -1));
        KerfAssert.Throws<ArgumentException>(() => s.SweepAngle("sw", "ea", Angle.FromDegrees(90)));
    }

    // ---- Freedoms ----

    [Fact]
    public void An_ellipse_has_five_freedoms_and_an_elliptical_arc_seven()
    {
        var ellipse = Solved(new ConstrainedSketch().Ellipse("e", new(0, 0), new(10, 0), 4));
        Assert.Equal(5, ellipse.DegreesOfFreedom);
        Assert.Equal(["e"], ellipse.FreeEntities.Select(f => f.Id));
        var arc = Solved(new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(0, 4)));
        Assert.Equal(7, arc.DegreesOfFreedom);
        var centred = Solved(new ConstrainedSketch().Ellipse("e", new(0, 0), new(10, 0), 4).Fix("o", "e.center"));
        Assert.Equal(3, centred.DegreesOfFreedom);
        Assert.False(centred.IsFullyConstrained);
    }

    [Fact]
    public void An_ellipse_drawn_roughly_is_fully_constrained_by_its_centre_axis_and_radii()
    {
        var sketch = new ConstrainedSketch().Ellipse("e", new(0.3, -0.2), new(9, 1.5), 3.5)
            .Fix("o", "e.center", new(0, 0)).Horizontal("h", "e").MajorRadius("a", "e", 10).MinorRadius("b", "e", 4);
        var s = Solved(sketch);
        At(s, "e.center", 0, 0);
        At(s, "e.major", 10, 0);
        Near(4, ((SketchEllipse)s.Entity("e")).MinorRadius);
        Assert.Equal(0, s.DegreesOfFreedom);
        Assert.True(s.IsFullyConstrained);
        Assert.Empty(s.FreeEntities);
        Assert.Empty(s.Diagnostics);
    }

    [Fact]
    public void A_fixed_elliptical_arc_has_no_freedom_left()
    {
        var s = Solved(FixedQuarter());
        Assert.Equal(0, s.DegreesOfFreedom);
        At(s, "ea.start", 10, 0, 1e-15);
        At(s, "ea.end", 0, 4, 1e-15);
        Assert.Empty(s.Diagnostics);
    }

    // ---- The major axis: Horizontal, Vertical, Angle, Symmetric ----

    [Fact]
    public void The_major_axis_turns_to_an_angle_from_a_line()
    {
        var sketch = new ConstrainedSketch().Line("ref", new(0, 0), new(10, 0)).Fix("fr", "ref")
            .Ellipse("e", new(20.5, 0.4), new(28, 5.5), 3).Fix("o", "e.center", new(20, 0))
            .Angle("ang", "ref", "e", Angle.FromDegrees(30)).MajorRadius("a", "e", 10).MinorRadius("b", "e", 4).Angle("measured", "ref", "e");
        var s = Solved(sketch);
        At(s, "e.major", 20 + 8.660254037844387, 5);
        Near(30, s.Measure("measured").Number(), 1e-9);
        Assert.Equal(0, s.DegreesOfFreedom);
    }

    [Fact]
    public void A_vertical_major_axis()
    {
        var s = Solved(new ConstrainedSketch().Ellipse("e", new(0, 0), new(1, 9), 4).Fix("o", "e.center").Vertical("v", "e").MajorRadius("a", "e", 10));
        At(s, "e.major", 0, 10);
    }

    [Fact]
    public void Points_mirrored_about_the_major_axis()
    {
        var s = Solved(FixedEllipse().Point("p", new(3, 2)).Point("q", new(3.5, -2.4)).Symmetric("s", "p", "q", "e"));
        At(s, "p", 3.25, 2.2);
        At(s, "q", 3.25, -2.2);
    }

    [Fact]
    public void Parallel_and_perpendicular_take_the_major_axis()
    {
        var s = Solved(FixedEllipse().Line("l", new(0, 6), new(9, 7)).Parallel("par", "e", "l").Fix("ls", "l.start")
                       .Ellipse("f", new(30, 0), new(31, 8), 2).Perpendicular("perp", "e", "f").Fix("fc", "f.center").MajorRadius("fa", "f", 5));
        Near(6, s.Position("l.end").Y);
        At(s, "f.major", 30, 5);
    }

    // ---- On ----

    [Fact]
    public void A_point_on_an_ellipse_at_a_given_x()
    {
        var s = Solved(FixedEllipse().Point("q", new(6, 0)).Fix("fq", "q").Point("p", new(5.5, 3.5))
                       .Vertical("v", "q", "p").On("on", "p", "e"));
        At(s, "p", 6, 3.2);
        Assert.Equal(0, s.DegreesOfFreedom);
    }

    [Fact]
    public void A_point_on_a_turned_ellipse()
    {
        // The ellipse at 30°, a point on it where its own frame has X = 6: (6, 3.2) turned by 30°
        var sketch = new ConstrainedSketch().Ellipse("e", new(0, 0), new(8.660254037844387, 5), 4).Fix("fe", "e")
            .Point("p", new(3.5, 5.8)).On("on", "p", "e");
        var s = Solved(sketch);
        var p = s.Position("p");
        double x = p.X * 0.8660254037844387 + p.Y * 0.5, y = -p.X * 0.5 + p.Y * 0.8660254037844387;
        Near(1, x * x / 100 + y * y / 16);
    }

    [Fact]
    public void On_an_elliptical_arc_within_its_ends_holds_and_fails_beyond_them()
    {
        var s = Solved(FixedQuarter().Point("p", new(9, 3)).On("on", "p", "ea", withinEnds: true));
        OnEllipse(s, "p", 10, 4);
        Assert.True(s.Position("p").X > 0 && s.Position("p").Y > 0);
        var beyond = FixedQuarter().Point("p", new(-9, -2)).On("on", "p", "ea", withinEnds: true).Solve();
        Assert.False(beyond.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Unsatisfied, beyond.Error!.Code);
    }

    [Fact]
    public void An_elliptical_arc_s_ends_go_onto_its_ellipse()
    {
        var s = Solved(new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10.3, 0.2), new(0.1, 4.4))
                       .Fix("o", "ea.center").Fix("m", "ea.major").MinorRadius("b", "ea", 4));
        OnEllipse(s, "ea.start", 10, 4);
        OnEllipse(s, "ea.end", 10, 4);
        Assert.Equal(2, s.DegreesOfFreedom);
    }

    // ---- Tangent ----

    [Fact]
    public void A_horizontal_line_tangent_to_an_ellipse_lies_on_its_minor_vertex()
    {
        var s = Solved(FixedEllipse().Line("l", new(-3, 4.6), new(5, 4.4)).Horizontal("h", "l").Tangent("t", "l", "e"));
        Near(4, s.Position("l.start").Y);
        Near(4, s.Position("l.end").Y);
    }

    [Fact]
    public void A_line_at_45_degrees_tangent_to_an_ellipse()
    {
        // y = x + c touches x²/a² + y²/b² = 1 where c² = a² + b²: c = √116
        var sketch = FixedEllipse().Line("ref", new(0, -20), new(10, -20)).Fix("fr", "ref")
            .Point("o", new(0, 0)).Fix("fo", "o")
            .Line("l", new(0.3, 10.6), new(8, 18)).Angle("ang", "ref", "l", Angle.FromDegrees(45)).Vertical("v", "o", "l.start").Tangent("t", "l", "e")
            .Length("len", "l", 10);
        var s = Solved(sketch);
        At(s, "l.start", 0, 10.770329614269007);
        Assert.Equal(0, s.DegreesOfFreedom);
    }

    [Fact]
    public void A_line_tangent_on_the_side_it_is_drawn()
    {
        var s = Solved(FixedEllipse().Line("l", new(-3, -4.6), new(5, -4.4)).Horizontal("h", "l").Tangent("t", "e", "l"));
        Near(-4, s.Position("l.start").Y);
    }

    // The arc's end at the parameter 60°, (5, 4·sin 60°); the ellipse's tangent there, counter-clockwise, (−10·sin 60°, 4·cos 60°)
    private static ConstrainedSketch LineFromTheArcsEnd() =>
        new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(5, 3.4641016151377544)).Fix("fe", "ea")
                               .Line("l", new(5.1, 3.4), new(-4, 6)).Coincident("c", "ea.end", "l.start").Length("len", "l", 10);

    [Fact]
    public void A_line_tangent_at_an_elliptical_arc_s_end()
    {
        var s = Solved(LineFromTheArcsEnd().Tangent("t", "ea.end", "l.start"));
        At(s, "l.start", 5.000000000000001, 3.4641016151377544);
        At(s, "l.end", -4.74354703692446, 5.714277416989803);
        Assert.Equal(0, s.DegreesOfFreedom);
        Assert.Empty(s.Diagnostics);
    }

    [Fact]
    public void Tangent_by_the_curves_with_a_shared_end_is_the_same_as_at_the_end()
    {
        var atEnds = Solved(LineFromTheArcsEnd().Tangent("t", "ea.end", "l.start"));
        var byCurves = Solved(LineFromTheArcsEnd().Tangent("t", "l", "ea"));
        At(byCurves, "l.end", -4.74354703692446, 5.714277416989803);
        Assert.Equal(atEnds.DegreesOfFreedom, byCurves.DegreesOfFreedom);
        Assert.Empty(byCurves.Diagnostics);
    }

    [Fact]
    public void A_circular_arc_tangent_at_an_elliptical_arc_s_end()
    {
        // At (10, 0) the ellipse's normal is along x: a circle of radius 3 tangent there, outside, is centred at (13, 0)
        var sketch = new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(0, -4), new(10, 0)).Fix("fe", "ea")
            .Arc("a", new(12.8, 0.3), new(10.1, 0.2), new(12.9, -2.8))
            .Coincident("c", "ea.end", "a.start").Tangent("t", "ea.end", "a.start").Radius("r", "a", 3).SweepAngle("sw", "a", Angle.FromDegrees(90));
        var s = Solved(sketch);
        At(s, "a.center", 13, 0);
        At(s, "a.end", 13, -3);
        Assert.Equal(0, s.DegreesOfFreedom);
    }

    [Fact]
    public void Two_elliptical_arcs_tangent_at_their_ends()
    {
        // A second ellipse, a = 4 along y, b = 2, its arc starting at the first's (10, 0): tangent there, outside, its
        // centre is 2 along x: (12, 0)
        var sketch = new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(0, -4), new(10, 0)).Fix("fe", "ea")
            .EllipseArc("eb", new(11.8, 0.3), new(11.7, 4.2), 2, new(10.1, 0.2), new(11.9, 3.9))
            .Coincident("c", "ea.end", "eb.start").Tangent("t", "ea.end", "eb.start")
            .Vertical("v", "eb").MajorRadius("a", "eb", 4).MinorRadius("b", "eb", 2).Horizontal("h", "eb.center", "ea.center");
        var s = Solved(sketch);
        At(s, "eb.center", 12, 0);
        At(s, "eb.major", 12, 4);
        At(s, "eb.start", 10, 0);
    }

    [Fact]
    public void An_ellipse_and_a_circle_tangent_at_a_point_on_both()
    {
        var sketch = FixedEllipse().Point("o", new(0, 0)).Fix("fo", "o")
            .Circle("c", new(12.7, 0.2), 3).Point("p", new(10.2, 0.1)).On("on1", "p", "e").On("on2", "p", "c")
            .Tangent("t", "e", "c").Horizontal("h", "o", "c.center").Radius("r", "c", 3);
        var s = Solved(sketch);
        At(s, "c.center", 13, 0);
        At(s, "p", 10, 0);
        Assert.Equal(0, s.DegreesOfFreedom);
    }

    [Fact]
    public void An_ellipse_tangent_to_a_circle_with_no_point_on_both_fails_saying_why()
    {
        var result = FixedEllipse().Circle("c", new(13, 0), 3).Tangent("t", "e", "c").Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Unsatisfied, result.Error!.Code);
        Assert.Contains("'t'", result.Error.Message, StringComparison.Ordinal);
        Assert.Contains("no point held on both", result.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void An_ellipse_and_a_circle_tangent_inside_at_a_point_on_both()
    {
        // The circle drawn inside the ellipse, touching it at (10, 0), where the ellipse curves with radius b²/a = 1.6: a
        // circle of radius 1.5 fits inside, its normal there the ellipse's
        var sketch = FixedEllipse().Circle("c", new(8.5, 0.1), 1.5).Point("p", new(9.9, 0.1))
            .On("on1", "p", "e").On("on2", "p", "c").Tangent("t", "e", "c").Radius("r", "c", 1.5)
            .Point("o", new(0, 0)).Fix("fo", "o").Horizontal("h", "o", "c.center");
        var s = Solved(sketch);
        At(s, "c.center", 8.5, 0);
        At(s, "p", 10, 0);
    }

    // ---- Concentric, Midpoint ----

    [Fact]
    public void A_circle_and_an_ellipse_concentric()
    {
        var s = Solved(FixedEllipse().Circle("c", new(0.4, -0.3), 2).Concentric("k", "e", "c")
                       .Ellipse("f", new(1, 1), new(4, 1), 1).Concentric("k2", "f", "e"));
        At(s, "c.center", 0, 0);
        At(s, "f.center", 0, 0);
        At(s, "f.major", 4, 1);   // only the centre is held: the axis's end stays where it was drawn
    }

    [Fact]
    public void The_middle_of_an_elliptical_arc_is_halfway_by_its_parameter()
    {
        var s = Solved(FixedQuarter().Point("p", new(6.5, 3.2)).Midpoint("m", "p", "ea"));
        At(s, "p", 7.071067811865475, 2.82842712474619);
        var half = Solved(new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(-10, 0)).Fix("fe", "ea")
                          .Point("p", new(0.5, 3.6)).Midpoint("m", "p", "ea"));
        At(half, "p", 0, 4);
    }

    [Fact]
    public void The_middle_found_at_the_opposite_point_fails()
    {
        var result = FixedQuarter().Point("p", new(-6.5, -3.2)).Midpoint("m", "p", "ea").Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Unsatisfied, result.Error!.Code);
    }

    // ---- Dimensions ----

    [Fact]
    public void Driven_radii_measure_the_ellipse()
    {
        var s = Solved(new ConstrainedSketch().Ellipse("e", new(0, 0), new(6, 8), 3).MajorRadius("a", "e").MinorRadius("b", "e"));
        Assert.Equal(["a", "b"], s.DrivenValues.Select(d => d.Id));
        Near(10, s.DrivenValues[0].Number());
        Near(3, s.DrivenValues[1].Number());
        Assert.Equal(10, s.Measure("a").Number());
        Assert.Equal(5, s.DegreesOfFreedom);
    }

    [Fact]
    public void A_new_value_for_a_radius_drives_it()
    {
        var sketch = new ConstrainedSketch().Ellipse("e", new(0, 0), new(10, 0), 4).Fix("o", "e.center").Horizontal("h", "e")
            .MajorRadius("a", "e", 10).MinorRadius("b", "e", 4);
        var s = Solved(Solved(sketch).Sketch.WithValue("a", 12).WithValue("b", 5));
        At(s, "e.major", 12, 0);
        Near(5, ((SketchEllipse)s.Entity("e")).MinorRadius);
        var driven = Solved(sketch.AsDriven("b"));
        Assert.Equal(1, driven.DegreesOfFreedom);
    }

    [Fact]
    public void A_minor_radius_made_the_larger_is_the_same_ellipse_turned_and_warned_of()
    {
        var sketch = new ConstrainedSketch().Ellipse("e", new(0, 0), new(10, 0), 4).Fix("o", "e.center").Horizontal("h", "e")
            .MajorRadius("a", "e", 10).MinorRadius("b", "e", 12);
        var result = sketch.Solve();
        Assert.True(result.IsSuccess);
        Assert.Contains(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.Flipped && i.Ids.Contains("e"));
        var face = Operations.FillOutline(result.Value.Edges().Select(e => (Shape)e.Edge)).Value;
        Near(376.99111843077515, face.Area, 1e-6);
        var bounds = face.Bounds().Value;
        Near(20, bounds.Maximum.X - bounds.Minimum.X, 1e-6);
        Near(24, bounds.Maximum.Y - bounds.Minimum.Y, 1e-6);
    }

    // ---- Redundant and conflicting ----

    [Fact]
    public void A_radius_of_a_fixed_ellipse_is_redundant()
    {
        var result = FixedEllipse().MajorRadius("zz", "e", 10).Solve();
        Assert.True(result.IsSuccess);
        var issue = Assert.Single(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.Redundant);
        Assert.Equal("zz", issue.Ids[0]);
        Assert.Contains("fe", issue.Ids);
    }

    [Fact]
    public void A_radius_a_fixed_ellipse_can_t_have_conflicts()
    {
        var result = FixedEllipse().MinorRadius("zz", "e", 5).Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, result.Error!.Code);
        Assert.True(result.TryGetInvalid(out var s));
        var issue = Assert.Single(s.Diagnostics, i => i.Code == SketchingDiagnostics.Conflicting);
        Assert.Equal(["fe", "zz"], issue.Ids.Order(StringComparer.Ordinal));
    }

    [Fact]
    public void A_tangent_line_held_off_a_fixed_ellipse_conflicts()
    {
        // A horizontal line at y = 4.5 can't be tangent to the fixed ellipse, whose top is at 4
        var result = FixedEllipse().Line("l", new(-3, 4.6), new(5, 4.4)).Horizontal("h", "l").Tangent("t", "l", "e")
            .Point("q", new(0, 4.5)).Fix("fq", "q").On("on", "q", "l").Solve();
        Assert.False(result.IsSuccess);
        Assert.True(Has(result, SketchingDiagnostics.Conflicting) || result.Error!.Code == SketchingDiagnostics.NotConverged, result.Error!.ToString());
    }

    // ---- Dragging ----

    private static SketchSolution Dragged(ConstrainedSketch sketch, string point, Point2D target)
    {
        var result = sketch.Solve(new SketchSolveOptions { Drags = [new SketchDrag(point, target)] });
        Assert.True(result.IsSuccess, result.IsSuccess ? "" : result.Error!.ToString());
        return result.Value;
    }

    [Fact]
    public void Dragging_the_major_axis_s_end_turns_and_stretches_the_ellipse()
    {
        var sketch = new ConstrainedSketch().Ellipse("e", new(0, 0), new(10, 0), 4).Fix("o", "e.center").MinorRadius("b", "e", 4);
        var s = Dragged(sketch, "e.major", new(0, 20));
        At(s, "e.major", 0, 20, 1e-12);
        At(s, "e.center", 0, 0, 1e-15);
        Near(4, ((SketchEllipse)s.Entity("e")).MinorRadius, 1e-12);
    }

    [Theory]
    [InlineData(30, 0, 10, 0)]
    [InlineData(0, 10, 0, 4)]
    [InlineData(0, -20, 0, -4)]
    public void A_point_on_a_fixed_ellipse_dragged_lands_at_its_nearest_point(double tx, double ty, double x, double y)
    {
        var s = Dragged(FixedEllipse().Point("p", new(10, 0)).On("on", "p", "e"), "p", new(tx, ty));
        At(s, "p", x, y, 1e-9);
    }

    [Fact]
    public void Dragging_an_elliptical_arc_s_end_keeps_it_on_the_ellipse()
    {
        var sketch = new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(0, 4))
            .Fix("o", "ea.center").Fix("m", "ea.major").MinorRadius("b", "ea", 4);
        var s = Dragged(sketch, "ea.end", new(0, 9));
        At(s, "ea.end", 0, 4, 1e-9);
        At(s, "ea.start", 10, 0, 1e-12);
    }

    // ---- Edges, faces and solids ----

    [Fact]
    public void A_turned_ellipse_extrudes_to_an_elliptical_cylinder_of_volume_pi_a_b_h()
    {
        var sketch = new ConstrainedSketch().Line("ref", new(0, 0), new(10, 0)).Fix("fr", "ref")
            .Ellipse("e", new(20.5, 0.4), new(28, 5.5), 3).Fix("o", "e.center", new(20, 0))
            .Angle("ang", "ref", "e", Angle.FromDegrees(30)).MajorRadius("a", "e", 10).MinorRadius("b", "e", 4);
        var s = Solved(sketch);
        var edge = s.Edge("e");
        Assert.Equal(GeometryKind.Ellipse, edge.GeometryKind);
        Near(0, edge.PositionAt(0).X - (20 + 8.660254037844387), 1e-9);
        var face = Operations.FillOutline([edge]).Value;
        Near(125.66370614359172, face.Area, 1e-9);
        var solid = Operations.Extrude(face, 5).Value;
        Near(628.3185307179587, solid.Volume, 1e-6);
    }

    [Fact]
    public void Half_an_ellipse_and_its_diameter_make_a_face_of_half_its_area()
    {
        var sketch = new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(-10, 0)).Fix("fe", "ea")
            .Line("d", new(-10.2, 0.1), new(9.8, -0.2)).Coincident("c1", "ea.end", "d.start").Coincident("c2", "d.end", "ea.start");
        var s = Solved(sketch);
        Assert.Equal(GeometryKind.Ellipse, s.Edge("ea").GeometryKind);
        var face = Operations.FillOutline(s.Edges().Select(e => (Shape)e.Edge)).Value;
        Near(62.83185307179586, face.Area, 1e-9);
        Near(314.1592653589793, Operations.Extrude(face, 5).Value.Volume, 1e-6);
    }

    [Fact]
    public void An_elliptical_slot_is_fully_constrained_and_extrudes()
    {
        var s = Solved(EllipticalSlot());
        Assert.Equal(0, s.DegreesOfFreedom);
        Assert.Empty(s.Diagnostics);
        At(s, "right.center", 20, 0);
        At(s, "top.start", 20, 5);
        At(s, "bottom.start", 0, -5);
        var face = Operations.FillOutline(s.Edges().Select(e => (Shape)e.Edge)).Value;
        Near(294.2477796076938, face.Area, 1e-9);
        Near(882.7433388230814, Operations.Extrude(face, 3).Value.Volume, 1e-6);
    }

    [Fact]
    public void A_line_from_a_point_tangent_to_a_turned_ellipse_touches_it_where_its_polar_meets_it()
    {
        // From the origin, the ellipse (a = 10, b = 4) at (20, 0) turned 30°: the touching points are where the origin's
        // polar, X·X₀/a² + Y·Y₀/b² = 1 in the ellipse's frame, meets it; the upper one, drawn
        var s = Solved(TangentToEllipse());
        At(s, "l.end", 23.485063832226757, 5.744562646538028);
        At(s, "p", 23.485063832226757, 5.744562646538028);
        Near(13.744945250253137, s.Measure("measured").Number(), 1e-9);
        Assert.Equal(0, s.DegreesOfFreedom);
        Assert.Empty(s.Diagnostics);
    }

    [Fact]
    public void An_ellipse_in_an_upright_plane_is_there_in_space()
    {
        var sketch = new ConstrainedSketch(Frame3D.XZ).Ellipse("e", new(0, 0), new(10, 0), 4).Fix("fe", "e");
        var s = Solved(sketch);
        var face = Operations.FillOutline([s.Edge("e")]).Value;
        Near(125.66370614359172, face.Area, 1e-9);
        var bounds = face.Bounds().Value;
        Near(20, bounds.Maximum.X - bounds.Minimum.X, 1e-6);
        Near(8, bounds.Maximum.Z - bounds.Minimum.Z, 1e-6);
        Near(0, bounds.Maximum.Y - bounds.Minimum.Y, 1e-6);
    }

    // ---- With splines and reference geometry (19D2's and 19D3's, met in the merge) ----

    [Fact]
    public void A_spline_s_start_tangent_at_an_elliptical_arc_s_end_leaves_along_the_ellipse_s_tangent()
    {
        // The arc of x²/100 + y²/16 = 1 ends at (5, 2√3), where its normal is (x/a², y/b²) = (0.05, √3/8) and its
        // counter-clockwise tangent the normal turned a quarter: the spline's first leg, 5 long, runs along it
        double y0 = 3.4641016151377544, nx = 5.0 / 100, ny = y0 / 16, n = Math.Sqrt(nx * nx + ny * ny);
        var sketch = new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(5, y0)).Fix("fe", "ea")
            .Spline("s", [new(5.1, 3.4), new(0.3, 4.4), new(-3, 6), new(-6, 5)])
            .Coincident("c", "ea.end", "s.start").Tangent("t", "ea.end", "s.start").Distance("leg", "s.start", "s.p1", 5)
            .Fix("f2", "s.p2").Fix("f3", "s.end");
        var s = Solved(sketch);
        At(s, "s.start", 5, y0);
        At(s, "s.p1", 5 - 5 * ny / n, y0 + 5 * nx / n);
        Assert.Equal(0, s.DegreesOfFreedom);
        Assert.Empty(s.Diagnostics);

        // Its start at the arc's start, (10, 0), where the tangent is vertical: the leg runs straight down the x = 10 line
        var atStart = Solved(new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(5, y0)).Fix("fe", "ea")
            .Spline("s", [new(10.2, 0.1), new(10.3, -3.8), new(13, -8), new(16, -9)])
            .Coincident("c", "ea.start", "s.start").Tangent("t", "s.start", "ea.start").Distance("leg", "s.start", "s.p1", 4)
            .Fix("f2", "s.p2").Fix("f3", "s.end"));
        At(atStart, "s.p1", 10, -4);
        Assert.Empty(atStart.Diagnostics);
    }

    [Fact]
    public void A_point_on_both_a_spline_and_an_ellipse_is_where_they_cross()
    {
        // A straight spline along y = 2 crosses x²/100 + y²/16 = 1 at x = ±10·√(1 − 4/16) = ±5√3; the point's parameter on
        // the spline is a variable after every entity's coordinates, the ellipse's minor radius among them
        var sketch = FixedEllipse().Spline("s", [new(-12, 2), new(-4, 2), new(4, 2), new(12, 2)]).Fix("fs", "s")
            .Point("p", new(8, 2.5)).On("k1", "p", "s").On("k2", "p", "e");
        var system = new Solving.SketchSystem(sketch);
        Assert.Equal(["k1"], system.Parameters);
        Assert.Equal(2 + 2 + 2 + 1 + 8, system.FirstParameter);   // e's centre, major and minor radius; p; s's four points
        var s = Solved(sketch);
        At(s, "p", 5 * Math.Sqrt(3), 2);
        Assert.Equal(0, s.DegreesOfFreedom);
    }

    [Fact]
    public void An_ellipse_made_reference_is_fixed_with_its_minor_radius_and_a_point_on_it_keeps_its_one_freedom()
    {
        var sketch = new ConstrainedSketch().Ellipse("e", new(0, 0), new(10, 0), 4).Reference("e")
            .Point("p", new(6, 3.4)).On("on", "p", "e").MinorRadius("b", "e").MajorRadius("a", "e");
        Assert.True(sketch.Entity("e").IsReference);
        KerfAssert.Throws<ArgumentException>(() => sketch.WithMinorRadius("e", 5));
        KerfAssert.Throws<ArgumentException>(() => sketch.WithPoint("e.major", new(12, 0)));
        var s = Solved(sketch);
        Assert.Equal(1, s.DegreesOfFreedom);
        Assert.Equal("p", Assert.Single(s.FreeEntities).Id);
        Assert.Same(sketch.Entity("e"), s.Entity("e"));
        OnEllipse(s, "p", 10, 4);
        Assert.Equal(4, s.Measure("b").Number());
        Assert.Equal(10, s.Measure("a").Number());
        Assert.DoesNotContain(s.Edges(), e => e.Id == "e");
        Assert.Contains(s.Edges(includeReferences: true), e => e.Id == "e");

        // Its fix's rows are its own, a Fix of it is redundant, and a drag of its axis's end leaves it
        var fixedToo = sketch.Fix("f", "e").Solve();
        Assert.True(fixedToo.IsSuccess);
        Assert.Equal("f", Assert.Single(fixedToo.Value.Diagnostics, i => i.Code == SketchingDiagnostics.Redundant).Ids[0]);
        var frame = s.Sketch.Solve(new SketchSolveOptions { Drags = [new SketchDrag("e.major", new Point2D(8, 6))] });
        Assert.True(frame.IsSuccess);
        Assert.Equal(new Point2D(10, 0), frame.Value.Position("e.major"));
    }

    [Fact]
    public void A_point_on_a_reference_elliptical_arc_within_its_ends()
    {
        var sketch = new ConstrainedSketch().EllipseArc("ea", new(0, 0), new(10, 0), 4, new(10, 0), new(0, 4)).Reference("ea")
            .Point("p", new(7.2, 2.9)).On("on", "p", "ea", withinEnds: true).HorizontalDistance("x", "ea.center", "p", 6);
        var s = Solved(sketch);
        At(s, "p", 6, 3.2);   // 4·√(1 − 36/100)
        Assert.Equal(0, s.DegreesOfFreedom);
        var beyond = sketch.WithPoint("p", new(6.1, -3)).Solve();   // drawn below, it lands at (6, −3.2), off the arc
        Assert.False(beyond.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Unsatisfied, beyond.Error!.Code);
    }

    [Fact]
    public void A_constraint_that_would_move_a_reference_ellipse_conflicts_with_it()
    {
        var reference = new ConstrainedSketch().Ellipse("e", new(0, 0), new(10, 0), 4).Reference("e");

        // Its minor radius, pinned as its points are
        var minor = reference.MinorRadius("b", "e", 5).Solve();
        Assert.False(minor.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, minor.Error!.Code);
        Assert.True(minor.TryGetInvalid(out var s));
        Assert.Equal(["b", "e"], s.Diagnostics[^1].Ids.ToArray());
        Assert.Equal(4, ((SketchEllipse)s.Entity("e")).MinorRadius);

        // Its major axis, made vertical
        var vertical = reference.Vertical("v", "e").Solve();
        Assert.Equal(SketchingDiagnostics.Conflicting, vertical.Error!.Code);
        Assert.True(vertical.TryGetInvalid(out var v));
        Assert.Equal(["v", "e"], v.Diagnostics[^1].Ids.ToArray());
        Assert.Equal(new Point2D(10, 0), v.Position("e.major"));
    }

    /// <summary>
    /// Two half-ellipses (a = 6 across, b = 5 up) joined by two lines tangent at their minor axes' ends, the centres 20
    /// apart: 20 × 10 + π·6·5 = 294.248 mm².
    /// </summary>
    internal static ConstrainedSketch EllipticalSlot() => new ConstrainedSketch()
        .EllipseArc("right", new(20.4, 0.3), new(26.2, 0.1), 4.8, new(20.2, -5.1), new(19.8, 5.2))
        .Line("top", new(19.8, 5.2), new(0.3, 4.8))
        .EllipseArc("left", new(0.2, -0.1), new(-5.7, 0.4), 5.3, new(0.3, 4.8), new(-0.2, -4.9))
        .Line("bottom", new(-0.2, -4.9), new(20.2, -5.1))
        .Coincident("c1", "bottom.end", "right.start").Tangent("t1", "bottom.end", "right.start")
        .Coincident("c2", "right.end", "top.start").Tangent("t2", "right.end", "top.start")
        .Coincident("c3", "top.end", "left.start").Tangent("t3", "top.end", "left.start")
        .Coincident("c4", "left.end", "bottom.start").Tangent("t4", "left.end", "bottom.start")
        .Horizontal("level", "bottom").Horizontal("hl", "left").Horizontal("hr", "right")
        .Fix("origin", "left.center", new(0, 0))
        .MajorRadius("al", "left", 6).MinorRadius("bl", "left", 5).MajorRadius("ar", "right", 6).MinorRadius("br", "right", 5)
        .Distance("centres", "left.center", "right.center", 20);

    /// <summary>A fully constrained ellipse at 30° with a line tangent to it from a fixed point: for the determinism hashes.</summary>
    internal static ConstrainedSketch TangentToEllipse() => new ConstrainedSketch()
        .Line("ref", new(0, 0), new(10, 0)).Fix("fr", "ref")
        .Ellipse("e", new(20.5, 0.4), new(28, 5.5), 3).Fix("o", "e.center", new(20, 0))
        .Angle("ang", "ref", "e", Angle.FromDegrees(30)).MajorRadius("a", "e", 10).MinorRadius("b", "e", 4)
        .Line("l", new(0.2, 0.1), new(16, 9)).Coincident("c", "ref.start", "l.start").Tangent("t", "l", "e")
        .Point("p", new(27, 8)).On("on", "p", "e").Distance("d", "l.end", "p", 0)
        .Angle("measured", "ref", "l");
}
