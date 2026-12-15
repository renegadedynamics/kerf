using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Points found after each solve, part of the way along a curve (decision 84007): on every kind of curve, between two
/// points either way and across a closed curve's start, refused loudly where the ends aren't on the curve, tagged into
/// the curve and its regions, and no part of the solve.
/// </summary>
public class DerivedPointTests
{
    private static ConstrainedSketch Rectangle() => new ConstrainedSketch()
        .Line("bottom", new(0, 0), new(40, 0)).Line("right", new(40, 0), new(40, 20))
        .Line("top", new(40, 20), new(0, 20)).Line("left", new(0, 20), new(0, 0))
        .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
        .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start");

    [Fact]
    public void Along_is_at_the_fraction_of_the_arc_length_on_every_kind_of_curve()
    {
        double h = 10 / Math.Sqrt(2);
        var solution = Solved(new ConstrainedSketch()
            .Line("l", new(0, 0), new(10, 0)).Circle("c", new(0, 0), 10).Arc("a", new(0, 0), new(10, 0), new(0, 10))
            .Ellipse("e", new(0, 0), new(10, 0), 5).Spline("s", [new(0, 0), new(3, 5), new(7, -2), new(10, 1)])
            .PointAlong("onL", "l", 0.3).PointAlong("onC", "c", 0.25).PointAlong("onA", "a", 0.5)
            .PointAlong("onE", "e", 0.25).PointAlong("onS", "s", 0.6).PointAlong("lEnd", "l", 1));
        At(solution, "onL", 3, 0);
        At(solution, "onC", 0, 10);
        At(solution, "onA", h, h);
        At(solution, "onE", 0, 5, 1e-7);
        At(solution, "lEnd", 10, 0, 0);
        var spline = solution.Edges().Single(e => e.Id == "s");
        var expected = ReferencePoints.Along(solution.Edge("s"), 0.6).Value;
        Assert.Equal(0, solution.GlobalPoint("onS").DistanceTo(expected), 12);
        Assert.Empty(solution.Diagnostics);
        _ = spline;
    }

    [Fact]
    public void Between_runs_towards_the_second_point_and_round_a_circle_across_its_start()
    {
        var line = Solved(new ConstrainedSketch().Line("l", new(0, 0), new(10, 0))
            .PointBetween("back", "l", "l.end", "l.start", 0.25).PointBetween("forth", "l", "l.start", "l.end", 0.25));
        At(line, "back", 7.5, 0);
        At(line, "forth", 2.5, 0);
        var circle = Solved(new ConstrainedSketch().Circle("c", new(0, 0), 10)
            .PointAlong("south", "c", 0.75).PointAlong("north", "c", 0.25)
            .PointBetween("east", "c", "south", "north", 0.5).PointBetween("west", "c", "north", "south", 0.5));
        At(circle, "east", 10, 0, 1e-9);
        At(circle, "west", -10, 0, 1e-9);
    }

    [Fact]
    public void An_end_off_the_curve_is_a_warning_and_the_point_a_loud_failure()
    {
        var result = new ConstrainedSketch().Line("l", new(0, 0), new(10, 0)).Point("p", new(5, 5))
            .PointBetween("d", "l", "p", "l.end", 0.5).Solve();
        Assert.True(result.IsSuccess);
        var warning = Assert.Single(result.Value.Diagnostics, d => d.Code == SketchingDiagnostics.DerivedPointFailed);
        Assert.Contains("'d'", warning.Message, StringComparison.Ordinal);
        Assert.Throws<InvalidOperationException>(() => result.Value.GlobalPoint("d"));
        Assert.Throws<InvalidOperationException>(() => result.Value.Position("d"));
        // Asked without throwing: the failure says why
        var asked = result.Value.DerivedPosition("d");
        Assert.False(asked.IsSuccess);
        Assert.Equal(SketchingDiagnostics.DerivedPointFailed, asked.Error!.Code);
        Assert.True(asked.Error.TryGetValue("distance", out double distance) && Math.Abs(distance - 5) < 1e-9);
        KerfAssert.Throws<ArgumentException>(() => result.Value.DerivedPosition("l.start"));
        var found = new ConstrainedSketch().Line("l", new(0, 0), new(10, 0)).PointAlong("m", "l", 0.25).Solve().Value.DerivedPosition("m");
        Assert.Equal(2.5, found.Value.X, 12);
    }

    [Fact]
    public void A_tagged_derived_point_is_a_tagged_point_of_the_curve_and_of_its_regions()
    {
        var sketch = Rectangle().PointAlong("m", "bottom", 0.25).Tag("M", "m");
        var curve = Solved(sketch).ToCurve();
        Assert.True(curve.IsSuccess, curve.Error?.ToString());
        Assert.Empty(curve.Diagnostics);
        Assert.Equal(0, curve.Value.TaggedPoint("M").Value.Point.DistanceTo(new Point3D(10, 0, 0)), 9);
        var regions = FindRegions(curve.Value).Value;
        var point = regions.TaggedPoint("M").Value;
        Assert.Equal(0, point.Point.DistanceTo(new Point3D(10, 0, 0)), 9);
        Assert.Contains(regions.Edges(), e => e.IsSame(point.Edge!.Value));
    }

    [Fact]
    public void Derived_points_take_no_part_in_the_solve()
    {
        var plain = Rectangle().Horizontal("h", "bottom").Distance("w", "bottom.start", "bottom.end", 30);
        var with = plain.PointAlong("m", "bottom", 0.5).PointBetween("n", "right", "right.end", "right.start", 0.1);
        Assert.Equal(Bits(Solved(plain)), Bits(Solved(with)));
        KerfAssert.Throws<ArgumentException>(() => with.Coincident("x", "m", "top.start"));
    }

    [Fact]
    public void Removing_a_derived_point_takes_its_tags_and_what_it_names_can_t_go_first()
    {
        var sketch = Rectangle().PointAlong("m", "bottom", 0.5).Tag("M", "m").PointBetween("n", "bottom", "m", "bottom.end", 0.5);
        KerfAssert.Throws<ArgumentException>(() => sketch.Remove("bottom"));
        KerfAssert.Throws<ArgumentException>(() => sketch.Remove("m"));
        var without = sketch.Remove("n").Remove("m");
        Assert.Empty(without.DerivedPoints);
        Assert.Empty(without.Tags);
        Assert.Equal(["m", "n"], sketch.DerivedPoints.Select(d => d.Id));
    }

    [Fact]
    public void Arguments_wrong_on_their_own_are_the_caller_s_mistake()
    {
        var sketch = Rectangle();
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => sketch.PointAlong("m", "bottom", 1.5));
        KerfAssert.Throws<ArgumentException>(() => sketch.PointAlong("m", "nothing", 0.5));
        KerfAssert.Throws<ArgumentException>(() => sketch.PointAlong("bottom", "top", 0.5));   // the id is taken
        KerfAssert.Throws<ArgumentException>(() => sketch.PointBetween("m", "bottom", "nowhere", "bottom.end", 0.5));
        KerfAssert.Throws<ArgumentException>(() => new ConstrainedSketch().Point("p", new(0, 0)).PointAlong("m", "p", 0.5));
    }
}
