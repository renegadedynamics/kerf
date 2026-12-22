using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Unit 17F: configurations a maker could draw where the rank, judged to first order at the solution, is wrong: curves
/// that only just touch (a point on two circles that touch, a triangle whose sides add up), whose rows are dependent at
/// the solution though the position is isolated. Each now gives the right degrees of freedom, names nothing redundant
/// and warns (<c>sketching.ambiguous</c>), drawn exactly on the touching point or a hair off it; a crossing, where the
/// count can't be told, warns instead; and true redundancies near singular configurations are still named. The degrees
/// of freedom are worked by hand in each comment. Written fresh.
/// </summary>
public class SingularConfigurationTests
{
    private static Diagnostic Touching(SketchSolution solution, params string[] ids)
    {
        var issue = Assert.Single(solution.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Ambiguous, issue.Code);
        Assert.Equal(Severity.Warning, issue.Severity);
        Assert.Equal(ids, issue.Ids.AsEnumerable());
        Assert.Contains("only just hold together here: they meet as curves that touch", issue.Message);
        return issue;
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(0.7)]
    public void A_point_on_two_circles_that_touch_is_held_there(double drawn)
    {
        // Circles of radius 5 fixed at (0, 0) and (10, 0) touch at (5, 0). P on both: 8 coordinates, 6 fixed by the
        // fixes, and the two On rows; at (5, 0) their derivatives by P are (1, 0) and (−1, 0), dependent, so to first
        // order P was free up and down (1 freedom, 'o2' redundant). It isn't: the circles meet only there. 0 freedoms
        var solution = Solved(new ConstrainedSketch().Circle("c1", new(0, 0), 5).Circle("c2", new(10, 0), 5).Point("p", new(5, drawn))
            .Fix("f1", "c1").Fix("f2", "c2").On("o1", "p", "c1").On("o2", "p", "c2"));
        Assert.Equal(0, solution.DegreesOfFreedom);
        Assert.Empty(solution.FreeEntities);
        var issue = Touching(solution, "f1", "f2", "o1", "o2");
        Assert.Contains("None of them is redundant", issue.Message);

        // Up and down, each On row's residual grows as y²/10: the position is only good to about √(10 × 10⁻⁷) ~ 10⁻³ mm
        At(solution, "p", 5, 0, 2e-3);
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(0.7)]
    public void A_point_on_a_circle_and_a_line_touching_it_or_inside_another_circle_is_held_there(double drawn)
    {
        // A fixed line y = 5 touching a fixed circle of radius 5 at the origin: P on both is (0, 5). 2 + 4 + 3
        // coordinates, 7 fixed, 2 On rows: 0 freedoms
        var line = Solved(new ConstrainedSketch().Circle("c", new(0, 0), 5).Line("l", new(-10, 5), new(10, 5)).Point("p", new(drawn, 5))
            .Fix("fc", "c").Fix("fl", "l").On("o1", "p", "c").On("o2", "p", "l"));
        Assert.Equal(0, line.DegreesOfFreedom);
        Touching(line, "fc", "fl", "o1", "o2");

        // A circle of radius 5 at (5, 0) inside one of radius 10 at the origin, touching at (10, 0): the same
        var inside = Solved(new ConstrainedSketch().Circle("c1", new(0, 0), 10).Circle("c2", new(5, 0), 5).Point("p", new(10, drawn))
            .Fix("f1", "c1").Fix("f2", "c2").On("o1", "p", "c1").On("o2", "p", "c2"));
        Assert.Equal(0, inside.DegreesOfFreedom);
        Touching(inside, "f1", "f2", "o1", "o2");
    }

    private static ConstrainedSketch Triangle(double cx, double cy, Func<ConstrainedSketch, ConstrainedSketch> sides) => sides(new ConstrainedSketch()
        .Line("ab", new(0, 0), new(10, 0)).Line("bc", new(10, 0), new(cx, cy)).Line("ca", new(cx, cy), new(0, 0))
        .Coincident("k1", "ab.end", "bc.start").Coincident("k2", "bc.end", "ca.start").Coincident("k3", "ca.end", "ab.start"));

    [Theory]
    [InlineData(0.0)]
    [InlineData(0.7)]
    public void A_triangle_whose_sides_add_up_is_held_flat(double drawn)
    {
        // ab fixed, 10 long; bc and ca 5 each: C is on circles of radius 5 about A and B, which touch at (5, 0). 12
        // coordinates, 6 for the joints, 4 for the fix, 2 lengths: 0 freedoms (to first order 1, C free up and down, and
        // the fix partly redundant)
        var lengths = Solved(Triangle(5, drawn, s => s.Fix("o", "ab").Length("lb", "bc", 5).Length("lc", "ca", 5)));
        Assert.Equal(0, lengths.DegreesOfFreedom);
        Touching(lengths, "k1", "k2", "k3", "lb", "lc", "o");
        At(lengths, "bc.end", 5, 0, 2e-3);

        // The same with the sides equal and one 5 long, and with sides 3 and 7 (C at (7, 0))
        var equal = Solved(Triangle(5, drawn, s => s.Fix("o", "ab").Equal("eq", "bc", "ca").Length("lb", "bc", 5)));
        Assert.Equal(0, equal.DegreesOfFreedom);
        Touching(equal, "eq", "k1", "k2", "k3", "lb", "o");
        var uneven = Solved(Triangle(7, drawn, s => s.Fix("o", "ab").Length("lb", "bc", 3).Length("lc", "ca", 7)));
        Assert.Equal(0, uneven.DegreesOfFreedom);
        At(uneven, "bc.end", 7, 0, 2e-3);

        // Nothing fixed, the three sides 10, 3 and 7: only the rigid motions, 3 (to first order 4, 'lc' redundant)
        var free = Solved(Triangle(7, drawn, s => s.Length("la", "ab", 10).Length("lb", "bc", 3).Length("lc", "ca", 7)));
        Assert.Equal(3, free.DegreesOfFreedom);
        Assert.Equal(["ab", "bc", "ca"], free.FreeEntities.Select(f => f.Id));
        Touching(free, "k1", "k2", "k3", "la", "lb", "lc");
    }

    [Fact]
    public void A_triangle_nearly_flat_is_warned_only_within_the_tolerance_of_flat()
    {
        // Sides 10, 5 and 5 + δ: C stands √(10δ) or so above ab. For δ = 10⁻⁷ a change of a side by the tolerance makes
        // it flat or impossible: warned. For δ = 10⁻⁶ and more the configuration is a simple one: no warning, 0 freedoms
        Touching(Solved(Triangle(5, 0.7, s => s.Fix("o", "ab").Length("lb", "bc", 5).Length("lc", "ca", 5.0000001))), "k1", "k2", "k3", "lb", "lc", "o");
        foreach (double c in new[] { 5.000001, 5.001, 5.1 })
        {
            var solution = Solved(Triangle(5, 0.7, s => s.Fix("o", "ab").Length("lb", "bc", 5).Length("lc", "ca", c)));
            Assert.Equal(0, solution.DegreesOfFreedom);
            Assert.Empty(solution.Diagnostics);
        }
    }

    [Fact]
    public void Distances_that_touch_hold_their_points()
    {
        // P on a fixed circle of radius 5 at the origin, 7 from Q fixed at (12, 0): the circle about Q of radius 7 touches
        // it at (5, 0). 2 + 2 + 3 coordinates, 5 fixed, the On and the distance: 0 freedoms
        var one = Solved(new ConstrainedSketch().Circle("c", new(0, 0), 5).Point("p", new(5, 0)).Point("q", new(12, 0))
            .Fix("fc", "c").Fix("fq", "q").Distance("d", "p", "q", 7).On("o", "p", "c"));
        Assert.Equal(0, one.DegreesOfFreedom);
        Touching(one, "d", "fc", "fq", "o");

        // P and Q on fixed circles of radius 5 at (0, 0) and (20, 0), 10 apart: their nearest points. 2 + 2 + 6, 6 fixed,
        // two On rows and the distance: 0 freedoms (to first order 2, P and Q free up and down, 'oq' redundant)
        var two = Solved(new ConstrainedSketch().Circle("a", new(0, 0), 5).Circle("b", new(20, 0), 5).Point("p", new(5, 0)).Point("q", new(15, 0))
            .Fix("fa", "a").Fix("fb", "b").On("op", "p", "a").On("oq", "q", "b").Distance("d", "p", "q", 10));
        Assert.Equal(0, two.DegreesOfFreedom);
        Touching(two, "d", "fa", "fb", "op", "oq");
    }

    [Fact]
    public void The_freedom_elsewhere_is_counted_and_redundancy_elsewhere_named()
    {
        // The touching point with a free point z (2 freedoms) and a line with its length twice (4 − 1 = 3 freedoms, 'n2'
        // redundant): 0 + 2 and 0 + 3
        var free = Solved(new ConstrainedSketch().Circle("c1", new(0, 0), 5).Circle("c2", new(10, 0), 5).Point("p", new(5, 0)).Point("z", new(3, 9))
            .Fix("f1", "c1").Fix("f2", "c2").On("o1", "p", "c1").On("o2", "p", "c2"));
        Assert.Equal(2, free.DegreesOfFreedom);
        Assert.Equal(["z"], free.FreeEntities.Select(f => f.Id));
        var redundant = new ConstrainedSketch().Circle("c1", new(0, 0), 5).Circle("c2", new(10, 0), 5).Point("p", new(5, 0)).Line("l", new(0, 10), new(7, 10))
            .Fix("f1", "c1").Fix("f2", "c2").On("o1", "p", "c1").On("o2", "p", "c2").Length("n1", "l", 7).Length("n2", "l", 7).Solve().Value;
        Assert.Equal(3, redundant.DegreesOfFreedom);
        Assert.Equal(["l"], redundant.FreeEntities.Select(f => f.Id));
        Assert.Equal([SketchingDiagnostics.Redundant, SketchingDiagnostics.Ambiguous], redundant.Diagnostics.Select(i => i.Code));
        Assert.Equal(["n2", "n1"], redundant.Diagnostics[0].Ids.AsEnumerable());

        // Circles free, with radii 5 and centres 10 apart, and P on both: they touch, P rigidly with them. 3 + 3 + 2, the
        // two radii, the distance and the two On rows: 3, the pair's rigid motions (to first order 4, 'r2' redundant)
        var rigid = Solved(new ConstrainedSketch().Circle("c1", new(0, 0), 5).Circle("c2", new(10, 0), 5).Point("p", new(5, 0))
            .Radius("r1", "c1", 5).Radius("r2", "c2", 5).Distance("dc", "c1.center", "c2.center", 10).On("o1", "p", "c1").On("o2", "p", "c2"));
        Assert.Equal(3, rigid.DegreesOfFreedom);
        Assert.Equal(["c1", "c2", "p"], rigid.FreeEntities.Select(f => f.Id));
        Assert.DoesNotContain("c1.radius", rigid.FreeEntities[0].Coordinates);
        Touching(rigid, "dc", "o1", "o2", "r1", "r2");
    }

    [Fact]
    public void Tangencies_touching_at_one_point_drawn_exactly_there_count_right()
    {
        // 17E's case: k2 (radius 3) inside k1 (radius 5, fixed at (0, 5)), both tangent to the fixed line y = 0 at the
        // origin, tangent as distances. Drawn a hair off, 17E's count happened to be right; drawn exactly at (0, 3) it
        // wasn't (1 freedom, 't2' redundant). 3 coordinates, the radius and the two tangencies: 0. 17E's warning stands
        var solution = Solved(new ConstrainedSketch().Line("l", new(-10, 0), new(10, 0)).Fix("fl", "l")
            .Circle("k1", new(0, 5), 5).Fix("f1", "k1").Circle("k2", new(0, 3), 2.9)
            .Tangent("t1", "l", "k2").Tangent("t2", "k1", "k2").Radius("r2", "k2", 3));
        Assert.Equal(0, solution.DegreesOfFreedom);
        var issue = Assert.Single(solution.Diagnostics);
        Assert.Contains("'t1' and 't2' touch 'k2' at the same point", issue.Message);
    }

    [Fact]
    public void A_crossing_can_t_be_told_and_is_warned_with_the_first_order_count()
    {
        // P on a fixed circle of radius 5 at the origin at its point nearest Q's circle (radius 5, fixed at (20, 0)), Q at
        // its point farthest from P, 20 apart: the distance between the circles' points has a saddle there, and the
        // positions keeping it 20 are two curves crossing. Neither 1 nor 2 freedoms is the count of a crossing: the first
        // order's 2 is given, with a warning that it can't be judged
        var solution = Solved(new ConstrainedSketch().Circle("a", new(0, 0), 5).Circle("b", new(20, 0), 5).Point("p", new(5, 0)).Point("q", new(25, 0))
            .Fix("fa", "a").Fix("fb", "b").On("op", "p", "a").On("oq", "q", "b").Distance("d", "p", "q", 20));
        Assert.Equal(2, solution.DegreesOfFreedom);
        var issue = Assert.Single(solution.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Ambiguous, issue.Code);
        Assert.Equal(["d", "fa", "fb", "op", "oq"], issue.Ids.AsEnumerable());
        Assert.Contains("can't be judged here for certain", issue.Message);
    }

    [Fact]
    public void True_redundancies_near_singular_configurations_are_still_named()
    {
        // Three lines from one point, l1 fixed, at 30° and 30° more, and 60° from l1 to l3: the angles add, at every
        // configuration, so 'a23' follows from 'a12' and 'a13'. 0 freedoms
        var angles = new ConstrainedSketch()
            .Line("l1", new(0, 0), new(10, 0)).Line("l2", new(0, 0), new(8, 5)).Line("l3", new(0, 0), new(5, 8))
            .Fix("f", "l1").Coincident("k2", "l2.start", "l1.start").Coincident("k3", "l3.start", "l1.start")
            .Angle("a12", "l1", "l2", Angle.FromDegrees(30)).Angle("a23", "l2", "l3", Angle.FromDegrees(30)).Angle("a13", "l1", "l3", Angle.FromDegrees(60)).Length("n2", "l2", 10).Length("n3", "l3", 10).Solve();
        Assert.Equal(0, angles.Value.DegreesOfFreedom);
        Assert.Equal(["a23", "a12", "a13"], Assert.Single(angles.Value.Diagnostics).Ids.AsEnumerable());

        // A short line parallel to a fixed horizontal and perpendicular to a fixed vertical: one equation twice. 4 − 1 = 3
        foreach (double length in new[] { 1e-3, 1e-5 })
        {
            var shortLine = new ConstrainedSketch().Line("h", new(0, 0), new(10, 0)).Line("v", new(0, 0), new(0, 10)).Line("s", new(3, 3), new(3 + length, 3 + length / 3))
                .Fix("fh", "h").Fix("fv", "v").Parallel("par", "h", "s").Perpendicular("perp", "v", "s").Solve();
            Assert.Equal(3, shortLine.Value.DegreesOfFreedom);
            Assert.Equal(["perp", "fh", "fv", "par"], Assert.Single(shortLine.Value.Diagnostics).Ids.AsEnumerable());
        }

        // A symmetric pair both on a free axis: their middle is on it already ('s' partly redundant), and the pair at one
        // point. 4 + 2 + 2 less On, On and the perpendicular: 5
        var symmetric = new ConstrainedSketch().Line("ax", new(-10, 0.1), new(10, -0.2)).Point("p", new(1, 0)).Point("q", new(3, 0.1))
            .On("op", "p", "ax").On("oq", "q", "ax").Symmetric("s", "p", "q", "ax").Solve();
        Assert.Equal(5, symmetric.Value.DegreesOfFreedom);
        Assert.Equal(["s", "op", "oq"], Assert.Single(symmetric.Value.Diagnostics).Ids.AsEnumerable());

        // A symmetric pair drawn on its fixed axis is a pair at one point, anywhere: 2 freedoms (1 with P on the axis)
        var onAxis = Solved(new ConstrainedSketch().Line("ax", new(-10, 0), new(10, 0)).Point("p", new(2, 0)).Point("q", new(2.5, 0))
            .Fix("fa", "ax").Symmetric("s", "p", "q", "ax"));
        Assert.Equal(2, onAxis.DegreesOfFreedom);
        Assert.Empty(onAxis.Diagnostics);
        Assert.Equal(1, Solved(onAxis.Sketch.On("op", "p", "ax")).DegreesOfFreedom);
    }

    [Theory]
    [InlineData(3.0)]
    [InlineData(1e-3)]
    public void Parallel_and_perpendicular_together_conflict_however_short_the_line(double length)
    {
        // Only a line of no length is both: where 'perp' holds, 'par' is |h|·sin 90° = 10 mm off (with h first). 17B's first
        // certificate missed it: 'perp' sits at its extremum where 'par' holds, its gradient there rounding, whose
        // direction was judged as if it meant something; it was not converged (or degenerate, with s first)
        var first = new ConstrainedSketch().Line("h", new(0, 0), new(10, 0)).Line("s", new(3, 3), new(3 + length, 3 + length / 3))
            .Fix("fh", "h").Parallel("par", "h", "s").Perpendicular("perp", "h", "s").Solve();
        Assert.Equal(SketchingDiagnostics.Conflicting, first.Error!.Code);
        Assert.Contains("Where 'perp' holds, 'par' is", first.Error.Message);
        var second = new ConstrainedSketch().Line("h", new(0, 0), new(10, 0)).Line("s", new(3, 3), new(3 + length, 3 + length / 3))
            .Fix("fh", "h").Parallel("par", "s", "h").Perpendicular("perp", "s", "h").Solve();
        Assert.Equal(SketchingDiagnostics.Conflicting, second.Error!.Code);
    }

    [Fact]
    public void A_singular_configuration_is_diagnosed_the_same_in_any_order_of_building()
    {
        // The touching point, and z 9 from it: 1 freedom, z round p
        Func<ConstrainedSketch, ConstrainedSketch>[] entities =
            [s => s.Circle("c1", new(0, 0), 5), s => s.Circle("c2", new(10, 0), 5), s => s.Point("p", new(5, 0.7)), s => s.Point("z", new(3, 9))];
        Func<ConstrainedSketch, ConstrainedSketch>[] constraints =
            [s => s.Fix("f1", "c1"), s => s.Fix("f2", "c2"), s => s.On("o1", "p", "c1"), s => s.On("o2", "p", "c2"), s => s.Distance("dz", "z", "p", 9)];
        string Print(ConstrainedSketch sketch)
        {
            var v = Solved(sketch);
            return string.Join("\n", [v.DegreesOfFreedom.ToString(System.Globalization.CultureInfo.InvariantCulture),
                                      .. v.FreeEntities.Select(f => f.Id + ":" + string.Join(",", f.Coordinates)),
                                      .. v.Diagnostics.Select(i => i.Message + string.Join(",", i.Ids)), .. Bits(v).Select(b => b.ToString(System.Globalization.CultureInfo.InvariantCulture))]);
        }

        string expected = Print(ClassicSketches.Build([.. entities, .. constraints]));
        Assert.StartsWith("1\nz:z.x,z.y\n", expected);
        Assert.Contains("'f1', 'f2', 'o1' and 'o2' only just hold together", expected);
        var random = new Random(32201);
        for (int i = 0; i < 4; i++)
            Assert.Equal(expected, Print(ClassicSketches.Build([.. entities.OrderBy(_ => random.Next()), .. constraints.OrderBy(_ => random.Next())])));
    }
}
