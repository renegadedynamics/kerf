using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Each kind of constraint on a small sketch, solved, against geometry worked by hand. Where the constraints leave freedom,
/// the expected positions are the nearest to the drawing, which for linear equations is exact (the minimum-norm move).
/// </summary>
public class ConstraintKindTests
{
    private static readonly double Root2 = Math.Sqrt(2);

    // A line from (0, 0) to (10, 0), fixed
    private static ConstrainedSketch BaseLine() => new ConstrainedSketch().Line("base", new(0, 0), new(10, 0)).Fix("fixed", "base");

    // ---- Coincident, On ----

    [Fact]
    public void Coincident_moves_two_free_points_to_their_middle()
    {
        var s = Solved(new ConstrainedSketch().Point("p", new(0, 0)).Point("q", new(1, 2)).Coincident("c", "p", "q"));
        At(s, "p", 0.5, 1);
        At(s, "q", 0.5, 1);
    }

    [Fact]
    public void On_a_line_puts_the_point_at_its_foot()
    {
        var s = Solved(BaseLine().Point("p", new(3, 4)).On("on", "p", "base"));
        At(s, "p", 3, 0);
        At(s, "base.end", 10, 0);
    }

    [Fact]
    public void On_a_line_s_infinite_line_beyond_its_ends()
    {
        var s = Solved(BaseLine().Point("p", new(14, 3)).On("on", "p", "base"));
        At(s, "p", 14, 0);
    }

    [Fact]
    public void On_a_circle_puts_the_point_on_it_along_its_radius()
    {
        var s = Solved(new ConstrainedSketch().Circle("c", new(0, 0), 5).Fix("fixed", "c").Point("p", new(6, 8)).On("on", "p", "c"));
        At(s, "p", 3, 4);
    }

    [Fact]
    public void On_an_arc_within_its_ends()
    {
        var s = Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(5, 0), new(0, 5)).Fix("fixed", "a")
                                              .Point("p", new(4, 4)).On("on", "p", "a", withinEnds: true));
        At(s, "p", 5 / Root2, 5 / Root2);
    }

    [Fact]
    public void On_a_line_within_its_ends_fails_when_the_point_ends_beyond_them()
    {
        var result = BaseLine().Point("p", new(14, 3)).On("on", "p", "base", withinEnds: true).Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Unsatisfied, result.Error!.Code);
        Assert.Contains("'on'", result.Error.Message);
        Assert.True(result.TryGetInvalid(out var invalid));
        Assert.Equal(["on"], invalid.Diagnostics.Single().Ids.AsEnumerable());
        At(invalid, "p", 14, 0);
    }

    [Fact]
    public void On_an_arc_within_its_ends_fails_on_the_rest_of_its_circle()
    {
        var result = new ConstrainedSketch().Arc("a", new(0, 0), new(5, 0), new(0, 5)).Fix("fixed", "a")
                                            .Point("p", new(-4, -4)).On("on", "p", "a", withinEnds: true).Solve();
        Assert.Equal(SketchingDiagnostics.Unsatisfied, result.Error!.Code);
    }

    // ---- Horizontal, vertical ----

    [Fact]
    public void Horizontal_and_vertical_lines()
    {
        var h = Solved(new ConstrainedSketch().Line("l", new(0, 0), new(10, 1)).Fix("f", "l.start").Horizontal("h", "l"));
        At(h, "l.end", 10, 0);
        var v = Solved(new ConstrainedSketch().Line("l", new(0, 0), new(1, 10)).Fix("f", "l.start").Vertical("v", "l"));
        At(v, "l.end", 0, 10);
    }

    [Fact]
    public void Horizontal_and_vertical_between_two_points()
    {
        var h = Solved(new ConstrainedSketch().Point("p", new(0, 0)).Point("q", new(5, 3)).Fix("f", "p").Horizontal("h", "p", "q"));
        At(h, "q", 5, 0);
        var v = Solved(new ConstrainedSketch().Point("p", new(0, 0)).Point("q", new(5, 3)).Fix("f", "p").Vertical("v", "p", "q"));
        At(v, "q", 0, 3);
    }

    // ---- Parallel, perpendicular, collinear ----

    [Fact]
    public void Parallel_either_way_round()
    {
        var s = Solved(BaseLine().Line("l", new(0, 5), new(10, 7)).Fix("f", "l.start").Length("len", "l", 10).Parallel("p", "base", "l"));
        At(s, "l.end", 10, 5);
        var opposite = Solved(BaseLine().Line("l", new(0, 5), new(-10, 7)).Fix("f", "l.start").Length("len", "l", 10).Parallel("p", "base", "l"));
        At(opposite, "l.end", -10, 5);
    }

    [Fact]
    public void Perpendicular()
    {
        var s = Solved(BaseLine().Line("l", new(3, 0), new(4, 6)).Fix("f", "l.start").Length("len", "l", 6).Perpendicular("p", "base", "l"));
        At(s, "l.end", 3, 6);
    }

    [Fact]
    public void Collinear()
    {
        var s = Solved(BaseLine().Line("l", new(12, 1), new(20, -1)).Collinear("c", "base", "l")
                                 .HorizontalDistance("gap", "base.end", "l.start", 2).Length("len", "l", 8));
        At(s, "l.start", 12, 0);
        At(s, "l.end", 20, 0);
    }

    // ---- Tangent ----

    [Fact]
    public void Tangent_line_and_circle_on_the_side_drawn()
    {
        var line = new ConstrainedSketch().Line("l", new(-10, 5), new(10, 5)).Fix("fl", "l");
        var above = Solved(line.Circle("c", new(0, 0), 4).Fix("fc", "c.center").Tangent("t", "l", "c"));
        Near(5, ((SketchCircle)above.Entity("c")).Radius);
        var below = Solved(line.Circle("c", new(0, 9), 3).Fix("fc", "c.center").Tangent("t", "c", "l"));
        Near(4, ((SketchCircle)below.Entity("c")).Radius);
    }

    [Fact]
    public void Tangent_line_and_arc()
    {
        var s = Solved(new ConstrainedSketch().Line("l", new(-10, 5), new(10, 5)).Fix("fl", "l")
                                              .Arc("a", new(0, 0), new(4, 0), new(-4, 0.5)).Fix("fc", "a.center").Tangent("t", "l", "a"));
        var arc = (SketchArc)s.Entity("a");
        Near(5, arc.Radius);
        Near(5, SketchDistance(arc.Center, arc.End));
    }

    [Fact]
    public void Tangent_circles_outside_and_inside_each_other()
    {
        var first = new ConstrainedSketch().Circle("c1", new(0, 0), 3).Fix("f1", "c1");
        var outside = Solved(first.Circle("c2", new(10, 0), 6).Fix("f2", "c2.center").Tangent("t", "c1", "c2"));
        Near(7, ((SketchCircle)outside.Entity("c2")).Radius);
        var inside = Solved(first.Circle("c2", new(1, 0), 5).Fix("f2", "c2.center").Tangent("t", "c1", "c2"));
        Near(4, ((SketchCircle)inside.Entity("c2")).Radius);
    }

    [Fact]
    public void Tangent_at_a_line_s_end_and_an_arc_s_end()
    {
        var s = Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(5, 0), new(0, 5)).Fix("fa", "a")
                                              .Line("l", new(0.5, 5.2), new(-9, 6)).Coincident("j", "l.start", "a.end")
                                              .Tangent("t", "l.start", "a.end").Length("len", "l", 10));
        At(s, "l.start", 0, 5);
        At(s, "l.end", -10, 5);
    }

    [Fact]
    public void Tangent_at_two_arcs_ends()
    {
        var s = Solved(new ConstrainedSketch().Arc("a1", new(0, 0), new(5, 0), new(0, 5)).Fix("fa", "a1")
                                              .Arc("a2", new(0.5, 8.2), new(0.3, 5.1), new(3.2, 8.4)).Coincident("j", "a2.start", "a1.end")
                                              .Tangent("t", "a1.end", "a2.start").Radius("r", "a2", 3).SweepAngle("sw", "a2", Angle.FromDegrees(90)));
        At(s, "a2.center", 0, 8);
        At(s, "a2.start", 0, 5);
        At(s, "a2.end", 3, 8);
    }

    // ---- Equal, concentric ----

    [Fact]
    public void Equal_lengths_and_radii()
    {
        var lines = Solved(BaseLine().Line("l", new(0, 5), new(7, 5)).Fix("f", "l.start").Horizontal("h", "l").Equal("e", "base", "l"));
        At(lines, "l.end", 10, 5);
        var circles = Solved(new ConstrainedSketch().Circle("c1", new(0, 0), 4).Fix("f1", "c1").Circle("c2", new(20, 0), 2)
                                                    .Fix("f2", "c2.center").Equal("e", "c1", "c2"));
        Near(4, ((SketchCircle)circles.Entity("c2")).Radius);
        var arc = Solved(new ConstrainedSketch().Circle("c1", new(0, 0), 4).Fix("f1", "c1").Arc("a", new(20, 0), new(22, 0), new(20, 2))
                                                .Fix("f2", "a.center").Horizontal("h", "a.center", "a.start").Equal("e", "a", "c1"));
        At(arc, "a.start", 24, 0);
        Near(4, ((SketchArc)arc.Entity("a")).Radius);
    }

    [Fact]
    public void Concentric()
    {
        var s = Solved(new ConstrainedSketch().Circle("c1", new(1, 2), 3).Fix("f", "c1").Circle("c2", new(3, 3), 5).Radius("r", "c2", 5)
                                              .Concentric("k", "c1", "c2"));
        At(s, "c2.center", 1, 2);
    }

    // ---- Midpoint, symmetric ----

    [Fact]
    public void Midpoint_of_a_line()
    {
        var s = Solved(new ConstrainedSketch().Line("l", new(0, 0), new(10, 4)).Fix("f", "l").Point("p", new(1, 1)).Midpoint("m", "p", "l"));
        At(s, "p", 5, 2);
    }

    [Theory]
    [InlineData(-5, 0, 1, 4, 0, 5)]                        // a half circle: the top
    [InlineData(0, -5, -3, 3, -3.5355339059327378, 3.5355339059327378)]   // 270°: at 135°
    [InlineData(0, 5, 4, 4, 3.5355339059327378, 3.5355339059327378)]      // 90°: at 45°
    public void Midpoint_of_an_arc(double endX, double endY, double drawnX, double drawnY, double x, double y)
    {
        var s = Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(5, 0), new(endX, endY)).Fix("f", "a")
                                              .Point("p", new(drawnX, drawnY)).Midpoint("m", "p", "a"));
        At(s, "p", x, y);
    }

    [Fact]
    public void Midpoint_of_an_arc_found_at_the_opposite_point_fails()
    {
        var result = new ConstrainedSketch().Arc("a", new(0, 0), new(5, 0), new(0, 5)).Fix("f", "a")
                                            .Point("p", new(-4, -4)).Midpoint("m", "p", "a").Solve();
        Assert.Equal(SketchingDiagnostics.Unsatisfied, result.Error!.Code);
    }

    [Fact]
    public void Symmetric_about_a_line_and_a_point()
    {
        var line = Solved(new ConstrainedSketch().Line("axis", new(0, 0), new(0, 10)).Fix("fa", "axis").Point("p", new(-3, 2)).Fix("fp", "p")
                                                 .Point("q", new(4, 1)).Symmetric("s", "p", "q", "axis"));
        At(line, "q", 3, 2);
        var point = Solved(new ConstrainedSketch().Point("m", new(1, 1)).Fix("fm", "m").Point("p", new(0, 0)).Fix("fp", "p")
                                                  .Point("q", new(2, 3)).Symmetric("s", "p", "q", "m"));
        At(point, "q", 2, 2);
    }

    // ---- Fix ----

    [Fact]
    public void Fix_keeps_a_point_where_it_was_or_puts_it_where_given()
    {
        var s = Solved(new ConstrainedSketch().Point("p", new(1, 2)).Fix("f", "p").Point("q", new(0, 0)).Fix("g", "q", new(7, 8))
                                              .Line("l", new(0, 0), new(3, 1)).Coincident("j", "l.end", "q").Fix("h", "l.start"));
        At(s, "p", 1, 2);
        At(s, "q", 7, 8);
        At(s, "l.start", 0, 0);
        At(s, "l.end", 7, 8);
    }

    [Fact]
    public void A_fixed_entity_stays_put()
    {
        var s = Solved(new ConstrainedSketch().Circle("c", new(3, 3), 2).Fix("fc", "c").Arc("a", new(0, 0), new(4, 0), new(0, 4)).Fix("fa", "a")
                                              .Line("l", new(1, 1), new(5, 6)).Fix("fl", "l"));
        Assert.Equal(new Point2D(3, 3), s.Position("c.center"));
        Assert.Equal(2, ((SketchCircle)s.Entity("c")).Radius);
        At(s, "a.end", 0, 4, 0);
        At(s, "l.end", 5, 6, 0);
    }

    [Fact]
    public void A_fix_is_where_the_point_was_when_it_was_added()
    {
        var sketch = new ConstrainedSketch().Point("p", new(1, 2)).Fix("f", "p").WithPoint("p", new(5, 5));
        At(Solved(sketch), "p", 1, 2);
    }

    // ---- Dimensions ----

    [Fact]
    public void Distance_between_two_points()
    {
        var s = Solved(new ConstrainedSketch().Point("p", new(0, 0)).Fix("f", "p").Point("q", new(8, 1)).Horizontal("h", "p", "q")
                                              .Distance("d", "p", "q", 10));
        At(s, "q", 10, 0);
    }

    [Fact]
    public void Distance_from_a_point_to_a_line_on_the_side_drawn()
    {
        var above = Solved(BaseLine().Point("p", new(3, 4)).HorizontalDistance("x", "base.start", "p", 3).Distance("d", "p", "base", 7));
        At(above, "p", 3, 7);
        var below = Solved(BaseLine().Point("p", new(3, -4)).HorizontalDistance("x", "base.start", "p", 3).Distance("d", "base", "p", 7));
        At(below, "p", 3, -7);
    }

    [Fact]
    public void Distance_between_parallel_lines()
    {
        var s = Solved(BaseLine().Line("l", new(0, 4), new(10, 4.5)).Parallel("p", "base", "l").Vertical("v", "base.start", "l.start")
                                 .Length("len", "l", 10).Distance("d", "base", "l", 6));
        At(s, "l.start", 0, 6);
        At(s, "l.end", 10, 6);
    }

    [Fact]
    public void Horizontal_and_vertical_distances_on_the_side_drawn()
    {
        var p = new ConstrainedSketch().Point("p", new(0, 0)).Fix("f", "p");
        At(Solved(p.Point("q", new(4, 1)).Horizontal("h", "p", "q").HorizontalDistance("d", "p", "q", 12)), "q", 12, 0);
        At(Solved(p.Point("q", new(-4, 1)).Horizontal("h", "p", "q").HorizontalDistance("d", "p", "q", 12)), "q", -12, 0);
        At(Solved(p.Point("q", new(1, 4)).Vertical("v", "p", "q").VerticalDistance("d", "p", "q", 12)), "q", 0, 12);
        At(Solved(p.Point("q", new(1, -4)).Vertical("v", "p", "q").VerticalDistance("d", "p", "q", 12)), "q", 0, -12);
    }

    [Fact]
    public void Length()
    {
        var s = Solved(new ConstrainedSketch().Line("l", new(0, 0), new(20, 1)).Fix("f", "l.start").Horizontal("h", "l").Length("len", "l", 25));
        At(s, "l.end", 25, 0);
    }

    [Fact]
    public void Radius_and_diameter()
    {
        var circle = new ConstrainedSketch().Circle("c", new(0, 0), 3).Fix("f", "c.center");
        Near(7, ((SketchCircle)Solved(circle.Radius("r", "c", 7)).Entity("c")).Radius);
        Near(4.5, ((SketchCircle)Solved(circle.Diameter("d", "c", 9)).Entity("c")).Radius);
        var arc = Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(3, 0.2), new(0.1, 3)).Fix("f", "a.center")
                                                .Horizontal("h", "a.center", "a.start").Vertical("v", "a.center", "a.end").Radius("r", "a", 6));
        At(arc, "a.start", 6, 0);
        At(arc, "a.end", 0, 6);
    }

    [Theory]
    [InlineData(30, 8, 6, 8.660254037844387, 5)]
    [InlineData(-30, 8, -6, 8.660254037844387, -5)]
    [InlineData(120, -4, 9, -5, 8.660254037844387)]
    [InlineData(180, -9, 1, -10, 0)]
    [InlineData(-90, 1, -9, 0, -10)]
    [InlineData(390, 8, 6, 8.660254037844387, 5)]
    public void Angle_from_one_line_to_another_counter_clockwise(double degrees, double drawnX, double drawnY, double x, double y)
    {
        var s = Solved(BaseLine().Line("l", new(0, 0), new(drawnX, drawnY)).Fix("f", "l.start").Length("len", "l", 10).Angle("a", "base", "l", Angle.FromDegrees(degrees)));
        At(s, "l.end", x, y);
    }

    [Fact]
    public void An_angle_met_the_opposite_way_round_fails()
    {
        var result = BaseLine().Line("l", new(0, 0), new(-8, -6)).Fix("f", "l.start").Length("len", "l", 10).Angle("a", "base", "l", Angle.FromDegrees(30)).Solve();
        Assert.Equal(SketchingDiagnostics.Unsatisfied, result.Error!.Code);
        Assert.Contains("'a' measures -150°", result.Error.Message);
    }

    [Theory]
    [InlineData(90, 0, 5.5, 0, 5)]
    [InlineData(270, 0.5, -5, 0, -5)]
    [InlineData(180, -5, 0.4, -5, 0)]
    public void Sweep(double degrees, double drawnX, double drawnY, double x, double y)
    {
        var s = Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(5, 0), new(drawnX, drawnY)).Fix("fc", "a.center").Fix("fs", "a.start")
                                              .SweepAngle("sw", "a", Angle.FromDegrees(degrees)));
        At(s, "a.end", x, y);
        Near(degrees, ((SketchArc)s.Entity("a")).SweepAngle.Degrees);
    }

    // ---- Driven dimensions ----

    [Fact]
    public void Driven_dimensions_measure_the_solved_geometry_and_constrain_nothing()
    {
        var sketch = ClassicSketches.RectangleSketch()
            .Circle("c", new(20, 10), 3).Arc("a", new(0, 30), new(5, 30), new(0, 35))
            .Length("top length", "top").Angle("corner", "bottom", "right").Distance("diagonal", "bottom.start", "top.start")
            .Distance("to top", "bottom.start", "top").Distance("between", "bottom", "top").HorizontalDistance("across", "left.start", "right.end")
            .VerticalDistance("up", "bottom.end", "right.end").Radius("r", "c").Diameter("d", "c").SweepAngle("sw", "a");
        var s = Solved(sketch);
        Assert.Equal(["top length", "corner", "diagonal", "to top", "between", "across", "up", "r", "d", "sw"], s.DrivenValues.Select(d => d.Id));
        Near(40, s.Measure("top length").Number());
        Near(90, s.Measure("corner").Number());
        Near(Math.Sqrt(40 * 40 + 20 * 20), s.Measure("diagonal").Number());
        Near(20, s.Measure("to top").Number());
        Near(20, s.Measure("between").Number());
        Near(40, s.Measure("across").Number());
        Near(20, s.Measure("up").Number());
        Near(3, s.Measure("r").Number());
        Near(6, s.Measure("d").Number());
        Near(90, s.Measure("sw").Number());
        Near(40, s.Measure("width").Number());                    // a driving dimension measures too
        Assert.Equal(s.DrivenValues.Select(d => d.Number()), s.DrivenValues.Select(d => s.Measure(d.Id).Number()));
    }

    [Fact]
    public void A_dimension_made_driven_and_driving_again()
    {
        var sketch = ClassicSketches.RectangleSketch().WithValue("width", 50);
        At(Solved(sketch), "right.end", 50, 20);
        var driven = sketch.AsDriven("width").Length("w2", "top", 30);
        var s = Solved(driven);
        Near(30, s.DrivenValues.Single(d => d.Id == "width").Number());
        Assert.Null(driven.Constraint("width").Value);
        Assert.True(driven.Constraint("width").IsDriven);
    }

    private static double SketchDistance(Point2D a, Point2D b) => Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y));
}
