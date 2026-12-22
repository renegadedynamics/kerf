// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Sketching.Tests;

/// <summary>A sketch's angles are Angles (unit ANG, decision 3015): taken, held in degrees for the solver, given back.</summary>
public class AngleValueTests
{
    private static ConstrainedSketch Corner() => new ConstrainedSketch()
        .Line("a", new Point2D(0, 0), new Point2D(10, 0))
        .Line("b", new Point2D(10, 0), new Point2D(14, 8))
        .Coincident("j", "a.end", "b.start")
        .Fix("f", "a.start", new Point2D(0, 0))
        .Horizontal("h", "a")
        .Distance("la", "a.start", "a.end", 10)
        .Distance("lb", "b.start", "b.end", 9)
        .Angle("ang", "a", "b", Angle.FromDegrees(60));

    [Fact]
    public void A_value_is_a_distance_or_an_angle_never_both()
    {
        var sketch = Corner();
        Assert.Equal(60.0, sketch.Constraint("ang").Angle!.Value.Degrees);
        Assert.Null(sketch.Constraint("ang").Distance);
        Assert.Equal(10.0, sketch.Constraint("la").Distance);
        Assert.Null(sketch.Constraint("la").Angle);
        Assert.True(sketch.Constraint("ang").IsAngular);
        Assert.False(sketch.Constraint("la").IsAngular);

        SketchSolution solved = sketch.Solve().Value;
        SketchMeasure angle = solved.Measure("ang"), length = solved.Measure("lb");
        Assert.Equal(60.0, angle.Angle!.Value.Degrees, 9);
        Assert.Null(angle.Distance);
        Assert.Equal(9.0, length.Distance!.Value, 9);
        Assert.Null(length.Angle);
    }

    [Fact]
    public void An_angle_given_in_radians_solves_as_its_degrees()
    {
        var degrees = Corner().Solve().Value.Position("b.end");
        var radians = Corner().WithValue("ang", Angle.FromRadians(Math.PI / 3)).Solve().Value.Position("b.end");
        Assert.Equal(degrees.X, radians.X, 12);
        Assert.Equal(degrees.Y, radians.Y, 12);
    }

    [Fact]
    public void A_number_for_an_angle_and_an_angle_for_a_distance_are_refused()
    {
        var sketch = Corner();
        var number = KerfAssert.Throws<ArgumentException>(() => sketch.WithValue("ang", 45));
        Assert.Contains("'ang' is an angle", number.Message, StringComparison.Ordinal);
        var angle = KerfAssert.Throws<ArgumentException>(() => sketch.WithValue("la", Angle.FromDegrees(45)));
        Assert.Contains("'la'", angle.Message, StringComparison.Ordinal);
        Assert.Equal(45.0, sketch.WithValue("ang", Angle.FromDegrees(45)).Constraint("ang").Angle!.Value.Degrees);
    }

    [Fact]
    public void A_sweep_outside_a_turn_is_refused_in_the_unit_given()
    {
        var arc = new ConstrainedSketch().Arc("c", new Point2D(0, 0), new Point2D(1, 0), new Point2D(0, 1));
        var e = KerfAssert.Throws<ArgumentOutOfRangeException>(() => arc.SweepAngle("s", "c", Angle.FromRadians(7)));
        Assert.Equal("angle", e.ParamName);
        Assert.Equal(90.0, ((SketchArc)arc.SweepAngle("s", "c", Angle.RightAngle).Solve().Value.Entity("c")).SweepAngle.Degrees, 9);
    }

    [Fact]
    public void A_whole_number_of_turns_is_refused_whatever_the_unit()
    {
        var lines = new ConstrainedSketch()
            .Line("o", new Point2D(2, 0), new Point2D(5, 1))
            .Line("k", new Point2D(1, 2), new Point2D(3, 4))
            .Point("p", new Point2D(0, 0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => lines.Rotated("r", "k", "o", "p", Angle.FromDegrees(120), 3));
        // 2π/3 radians is 120.00000000000001°: three of them are still a whole turn
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => lines.Rotated("r", "k", "o", "p", Angle.FromRadians(2 * Math.PI / 3), 3));
        Assert.Equal(1, lines.Rotated("r", "k", "o", "p", Angle.FromRadians(2 * Math.PI / 3), 1).Constraints.Count(c => c.Id == "r"));
    }
}
