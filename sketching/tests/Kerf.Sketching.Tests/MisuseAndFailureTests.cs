using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Misuse throws an <see cref="ArgumentException"/>; what a maker's sketch can do is a <see cref="Result{T}"/> (Swarf's
/// requirements, "What a solve gives back"); and a sketch is a value.
/// </summary>
public class MisuseAndFailureTests
{
    private static readonly ConstrainedSketch Base = new ConstrainedSketch()
        .Point("p", new(0, 0)).Line("l", new(0, 0), new(10, 0)).Line("m", new(0, 5), new(10, 5))
        .Circle("c", new(0, 0), 5).Arc("a", new(0, 0), new(5, 0), new(0, 5)).Length("len", "l", 10);

    public static TheoryData<string> Misuses => [.. MisuseCases().Keys];

    private static Dictionary<string, Func<object>> MisuseCases() => new()
    {
        ["null id"] = () => Base.Point(null!, new(1, 1)),
        ["empty id"] = () => Base.Point("", new(1, 1)),
        ["id with a dot"] = () => Base.Point("a.b", new(1, 1)),
        ["id taken by an entity"] = () => Base.Point("l", new(1, 1)),
        ["id taken by a constraint"] = () => Base.Horizontal("len", "l"),
        ["position not finite"] = () => Base.Point("q", new(double.NaN, 0)),
        ["radius zero"] = () => Base.Circle("d", new(0, 0), 0),
        ["unknown entity"] = () => Base.Horizontal("h", "nothing"),
        ["unknown point"] = () => Base.Coincident("k", "p", "nothing.start"),
        ["unknown point name"] = () => Base.Coincident("k", "p", "l.center"),
        ["a line where a point is needed"] = () => Base.Coincident("k", "p", "l"),
        ["a point where a line is needed"] = () => Base.Horizontal("h", "p"),
        ["a circle's ends"] = () => Base.On("k", "p", "c", withinEnds: true),
        ["a point on a point"] = () => Base.On("k", "l.start", "p"),
        ["parallel with a circle"] = () => Base.Parallel("k", "l", "c"),
        ["tangent between lines"] = () => Base.Tangent("k", "l", "m"),
        ["tangent at two lines' ends"] = () => Base.Tangent("k", "l.end", "m.start"),
        ["tangent at an arc's centre"] = () => Base.Tangent("k", "l.end", "a.center"),
        ["tangent mixing an end and a curve"] = () => Base.Tangent("k", "l.end", "a"),
        ["equal line and circle"] = () => Base.Equal("k", "l", "c"),
        ["concentric with a line"] = () => Base.Concentric("k", "c", "l"),
        ["midpoint of a circle"] = () => Base.Midpoint("k", "p", "c"),
        ["symmetric about a circle"] = () => Base.Symmetric("k", "p", "l.end", "c"),
        ["coincident with itself"] = () => Base.Coincident("k", "p", "p"),
        ["negative length"] = () => Base.Length("k", "l", -1),
        ["infinite distance"] = () => Base.Distance("k", "p", "l.end", double.PositiveInfinity),
        ["negative radius"] = () => Base.Radius("k", "c", -2),
        ["angle not finite"] = () => Base.Angle("k", "l", "m", Angle.FromDegrees(double.NaN)),
        ["sweep of 360"] = () => Base.SweepAngle("k", "a", Angle.FromDegrees(360)),
        ["sweep of 0"] = () => Base.SweepAngle("k", "a", Angle.FromDegrees(0)),
        ["a value for a non-dimension"] = () => Base.Horizontal("h", "l").WithValue("h", 3),
        ["a negative value"] = () => Base.WithValue("len", -3),
        ["removing what is named"] = () => Base.Remove("l"),
        ["removing nothing"] = () => Base.Remove("nothing"),
        ["reading an unknown entity"] = () => Base.Entity("nothing"),
        ["reading a line as a point"] = () => Base.Position("l"),
        ["a null reference"] = () => Base.Horizontal("h", null!),
        ["a null plane is the XY plane, but a null point name isn't"] = () => new ConstrainedSketch(null).Position(null!),
        ["measuring a non-dimension"] = () => Solved(Base.Horizontal("h", "l")).Measure("h").Number(),
        ["an edge of a point"] = () => Solved(Base).Edge("p"),
    };

    [Theory]
    [MemberData(nameof(Misuses))]
    public void Misuse_throws_an_argument_exception(string name)
    {
        var e = Record.Exception(() => MisuseCases()[name]());
        Assert.True(e is ArgumentException, $"{name}: {e?.GetType().Name ?? "nothing"} thrown");
        Assert.False(string.IsNullOrWhiteSpace(e!.Message));
    }

    [Fact]
    public void A_sketch_is_a_value_that_each_method_leaves_as_it_was()
    {
        var before = Base;
        var after = before.Point("q", new(1, 1)).Horizontal("h", "l").WithPoint("l.end", new(3, 4)).WithValue("len", 7);
        Assert.Equal(5, before.Entities.Length);
        Assert.Single(before.Constraints);
        Assert.Equal(new Point2D(10, 0), before.Position("l.end"));
        Assert.Equal(10, before.Constraint("len").Value);
        Assert.Equal(6, after.Entities.Length);
        Assert.Equal(new Point2D(3, 4), after.Position("l.end"));
        Assert.Equal(7, after.Constraint("len").Value);
        Assert.False(after.Remove("h").Contains("h"));
        Assert.True(after.Contains("h"));
    }

    [Fact]
    public void Conflicting_constraints_fail_as_conflicting_with_the_clash_named()
    {
        // A horizontal line can't also be at 30° to a fixed horizontal one (17B names the conflict; 17A said not converged)
        var result = new ConstrainedSketch().Line("base", new(0, 0), new(10, 0)).Fix("f", "base")
            .Line("l", new(0, 0), new(8, 1)).Fix("g", "l.start").Length("len", "l", 8).Horizontal("level", "l").Angle("tilt", "base", "l", Angle.FromDegrees(30)).Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, result.Error!.Code);
        Assert.StartsWith("The constraints 'f', 'level' and 'tilt' conflict", result.Error.Message);
        Assert.True(result.TryGetInvalid(out var last));
        Assert.True(last.MaximumResidual > ConstrainedSketch.Tolerance);
        var issue = Assert.Single(last.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Conflicting, issue.Code);
        Assert.Equal(result.Error.Message, issue.Message);
        Assert.Equal(["tilt", "f", "level"], issue.Ids.AsEnumerable());
        Assert.ThrowsAny<InvalidOperationException>(() => result.Value);
    }

    [Fact]
    public void Lengths_that_can_t_all_hold_fail()
    {
        var result = new ConstrainedSketch().Line("l", new(0, 0), new(20, 0)).Fix("a", "l.start").Fix("b", "l.end").Length("len", "l", 10).Solve();
        Assert.Equal(SketchingDiagnostics.Conflicting, result.Error!.Code);
        Assert.Contains("'len' is 10 mm from holding", result.Error.Message);
    }

    [Fact]
    public void Geometry_that_collapses_fails_as_degenerate()
    {
        var result = new ConstrainedSketch().Line("l", new(0, 0), new(5, 1)).Length("len", "l", 0).Solve();
        Assert.Equal(SketchingDiagnostics.Degenerate, result.Error!.Code);
        Assert.Contains("'l'", result.Error.Message);
        Assert.True(result.TryGetInvalid(out var last));
        Assert.Empty(last.Edges());
        Assert.Throws<InvalidOperationException>(() => last.Edge("l"));
        var circle = new ConstrainedSketch().Circle("c", new(0, 0), 3).Radius("r", "c", 0).Solve();
        Assert.Equal(SketchingDiagnostics.Degenerate, circle.Error!.Code);
    }

    [Fact]
    public void An_empty_sketch_and_one_without_constraints_solve_as_drawn()
    {
        var empty = Solved(new ConstrainedSketch());
        Assert.Empty(empty.Entities);
        Assert.Equal(0, empty.Iterations);
        var free = Solved(new ConstrainedSketch().Line("l", new(1, 2), new(3, 4)).Circle("c", new(5, 6), 7));
        Assert.Equal(new Point2D(3, 4), free.Position("l.end"));
        Assert.Equal(7, ((SketchCircle)free.Entity("c")).Radius);
    }

    [Fact]
    public void An_arc_drawn_with_unequal_radii_is_evened_out_to_the_nearest_arc()
    {
        var s = Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(4, 0), new(0, 6)));
        var arc = (SketchArc)s.Entity("a");
        double ux = arc.Start.X - arc.Center.X, uy = arc.Start.Y - arc.Center.Y, vx = arc.End.X - arc.Center.X, vy = arc.End.Y - arc.Center.Y;
        double ru = Math.Sqrt(ux * ux + uy * uy), rv = Math.Sqrt(vx * vx + vy * vy);
        Near(ru, rv, 1e-12);

        // The nearest: the move from the drawing is along the gradient of |start − centre| − |end − centre| (centre, start, end)
        double[] g = [-ux / ru + vx / rv, -uy / ru + vy / rv, ux / ru, uy / ru, -vx / rv, -vy / rv];
        double[] d = [arc.Center.X, arc.Center.Y, arc.Start.X - 4, arc.Start.Y, arc.End.X, arc.End.Y - 6];
        double along = d.Zip(g, (a, b) => a * b).Sum() / g.Sum(v => v * v);
        Assert.True(d.Zip(g, (a, b) => Math.Abs(a - along * b)).Max() <= 1e-9, "the move isn't normal to the solutions");
    }

    [Fact]
    public void Solving_a_solution_s_sketch_starts_where_it_ended()
    {
        var first = Solved(ClassicSketches.SlotSketch());
        var again = Solved(first.Sketch);
        foreach (string point in new[] { "bottom.start", "bottom.end", "right.center", "top.start", "top.end", "left.center" })
            At(again, point, first.Position(point).X, first.Position(point).Y, 1e-12);
    }
}
