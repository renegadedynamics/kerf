using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// What the sparse solve (unit 17C) must handle as 17A's dense one did: constraints that repeat one another, a solution
/// that is badly conditioned, a drawing far from its shape, a loose sketch dragged. Written fresh, worked by hand.
/// </summary>
public class RobustnessTests
{
    private static ConstrainedSketch Rectangle() => new ConstrainedSketch()
        .Line("bottom", new(0.5, -0.4), new(39, 1)).Line("right", new(39.6, 0.3), new(41, 19))
        .Line("top", new(40, 21), new(1, 20)).Line("left", new(-1, 19.5), new(0.3, 0.6))
        .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
        .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
        .Horizontal("h1", "bottom").Horizontal("h2", "top").Vertical("v1", "left").Vertical("v2", "right")
        .Fix("origin", "bottom.start", new(0, 0));

    private static void Is40By20(SketchSolution s)
    {
        At(s, "bottom.start", 0, 0, 1e-12);
        At(s, "right.start", 40, 0, 1e-12);
        At(s, "top.start", 40, 20, 1e-12);
        At(s, "left.start", 0, 20, 1e-12);
    }

    [Fact]
    public void Redundant_lengths_solve()
    {
        // Every side dimensioned: two of the four follow from the others
        Is40By20(Solved(Rectangle().Length("w", "bottom", 40).Length("h", "left", 20).Length("w2", "top", 40).Length("h3", "right", 20)));
    }

    [Fact]
    public void Redundant_angles_solve()
    {
        // Parallel and perpendicular on top of horizontal and vertical
        Is40By20(Solved(Rectangle().Length("w", "bottom", 40).Length("h", "left", 20)
                                   .Parallel("p", "bottom", "top").Perpendicular("q", "bottom", "left").Equal("e", "bottom", "top")));
    }

    [Fact]
    public void A_redundant_sketch_drags()
    {
        var sketch = Rectangle().Parallel("p", "bottom", "top").Parallel("q", "left", "right").Equal("e", "bottom", "top");
        var result = Solved(sketch).Sketch.Solve(new SketchSolveOptions { Drags = [new("top.start", new(50, 30))] });
        Assert.True(result.IsSuccess, result.IsSuccess ? "" : result.Error!.ToString());
        At(result.Value, "top.start", 50, 30, 1e-12);
        At(result.Value, "left.start", 0, 30, 1e-12);
    }

    [Fact]
    public void A_point_on_two_nearly_parallel_lines_goes_to_where_they_cross()
    {
        // Lines through the origin at 0° and at a slope of 10⁻⁵: they cross at the origin, badly conditioned
        var sketch = new ConstrainedSketch().Line("a", new(-10, 0), new(10, 0)).Line("b", new(-10, -1e-4), new(10, 1e-4))
                                            .Fix("fa", "a").Fix("fb", "b").Point("p", new(3, 0.5)).On("pa", "p", "a").On("pb", "p", "b");
        var s = Solved(sketch);
        At(s, "p", 0, 0, 1e-6);
    }

    [Fact]
    public void An_arc_drawn_far_from_its_shape_reaches_the_nearest_arc_in_few_steps()
    {
        // An arc drawn with radii 4 and 6 (17A's case): the nearest arc has radius 5, its points along their radii
        var s = Solved(new ConstrainedSketch().Arc("a", new(0, 0), new(4, 0), new(0, 6)));
        var arc = (SketchArc)s.Entity("a");
        Near(arc.Radius, SketchEntity.Distance(arc.Center, arc.End), 1e-12);
        Assert.True(s.Iterations <= 8, $"{s.Iterations} steps");
    }

    [Fact]
    public void A_loose_sketch_of_many_free_points_drags_one_and_leaves_the_rest()
    {
        // Thirty points joined in a chain by lengths of 1, nothing fixed: the dragged end reaches the target; the chain
        // moves as little as it can
        var sketch = new ConstrainedSketch();
        for (int i = 0; i < 30; i++)
            sketch = sketch.Point($"p{i}", new(i, 0));
        for (int i = 1; i < 30; i++)
            sketch = sketch.Distance($"d{i}", $"p{i - 1}", $"p{i}", 1);
        var result = sketch.Solve(new SketchSolveOptions { Drags = [new("p29", new(29.5, 3))] });
        Assert.True(result.IsSuccess, result.IsSuccess ? "" : result.Error!.ToString());
        At(result.Value, "p29", 29.5, 3, 1e-12);
        Assert.True(result.Value.MaximumResidual <= ConstrainedSketch.Tolerance);

        // No further from where it was, in the sum of squares, than the chain kept straight and moved to the target along
        // the line from the origin, which also meets the constraints
        double target = Math.Sqrt(29.5 * 29.5 + 9), ux = 29.5 / target, uy = 3 / target, solved = 0, straight = 0;
        for (int i = 0; i < 30; i++)
        {
            var p = result.Value.Position($"p{i}");
            solved += (p.X - i) * (p.X - i) + p.Y * p.Y;
            double sx = (target - 29 + i) * ux, sy = (target - 29 + i) * uy;
            straight += (sx - i) * (sx - i) + sy * sy;
        }

        Assert.True(solved < straight, $"{solved} >= {straight}");
    }
}
