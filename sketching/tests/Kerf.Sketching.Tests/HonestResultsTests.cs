using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Batch K4, sketch results that are quiet or garbled (Swarf's requests 17, 18, 23, 25 and 28), and Kerf.Sketching's half
/// of "one way to fail": a solve's diagnostics are Kerf's own, with the ids and numbers a program needs as data, never
/// only in the words; a side the solve chose is said; a constraint alone is named in words that read; the fewest
/// constraints the solver can't meet are apart from those still unmet. Written from the requests' examples.
/// </summary>
public class HonestResultsTests
{
    // Swarf's Starters.RoundedRectangle(width, height, radius) as Kerf's calls, its ids as Swarf names them: four sides and
    // four quarter arcs, joined and tangent, the arcs equal, centred on the sketch's origin, with three sizes
    internal static ConstrainedSketch Starter(double width, double height, double radius)
    {
        double ax = -width / 2, ay = -height / 2, bx = width / 2, by = height / 2;
        double r = Math.Round(Math.Max(Math.Min(bx - ax, by - ay) * 0.2, 1e-3), 3);
        var s = new ConstrainedSketch().Point("origin", new(0, 0)).Reference("origin")
            .Line("bottom", new(ax + r, ay), new(bx - r, ay)).Arc("corner1", new(bx - r, ay + r), new(bx - r, ay), new(bx, ay + r))
            .Line("right", new(bx, ay + r), new(bx, by - r)).Arc("corner2", new(bx - r, by - r), new(bx, by - r), new(bx - r, by))
            .Line("top", new(bx - r, by), new(ax + r, by)).Arc("corner3", new(ax + r, by - r), new(ax + r, by), new(ax, by - r))
            .Line("left", new(ax, by - r), new(ax, ay + r)).Arc("corner4", new(ax + r, ay + r), new(ax, ay + r), new(ax + r, ay));
        string[] ring = ["bottom", "corner1", "right", "corner2", "top", "corner3", "left", "corner4"];
        for (int i = 0; i < 8; i++)
            s = s.Coincident($"coincident{i + 1}", ring[i] + ".end", ring[(i + 1) % 8] + ".start").Tangent($"tangent{i + 1}", ring[i], ring[(i + 1) % 8]);
        return s.Horizontal("horizontal1", "bottom").Horizontal("horizontal2", "top").Vertical("vertical1", "left").Vertical("vertical2", "right")
            .Equal("equal1", "corner1", "corner2").Equal("equal2", "corner1", "corner3").Equal("equal3", "corner1", "corner4")
            .Point("centre", new(0, 0)).Coincident("coincident9", "centre", "origin").Symmetric("symmetric1", "corner1.center", "corner3.center", "centre")
            .Distance("width", "left.start", "right", width).Distance("height", "bottom.start", "top", height).Radius("radius", "corner1", radius);
    }

    // ---- One way to fail: Kerf's diagnostics, with their ids ----

    [Fact]
    public void A_solves_issues_are_its_results_diagnostics_with_their_ids()
    {
        // A third equal length: one warning, the same in the result and the solution, naming 'same' first (the last by id)
        var result = ClassicSketches.RectangleSketch().Equal("zsame", "bottom", "top").Solve();
        Assert.True(result.IsSuccess);
        Assert.Equal(result.Diagnostics, result.Value.Diagnostics);
        var warning = Assert.Single(result.Diagnostics);
        Assert.Equal(SketchingDiagnostics.Redundant, warning.Code);
        Assert.Equal("zsame", warning.Ids[0]);

        // A failure: the solution reached holds the same diagnostics, the error last, as the result lists them
        var failed = ClassicSketches.RectangleSketch().Angle("tilt", "bottom", "left", Angle.FromDegrees(80)).Solve();
        Assert.True(failed.TryGetInvalid(out var last));
        Assert.Equal(failed.Diagnostics, last.Diagnostics);
        Assert.Same(failed.Error, last.Diagnostics[^1]);
        Assert.Equal("tilt", failed.Error!.Ids[0]);
    }

    // ---- Request 17: partly and wholly redundant told apart ----

    [Fact]
    public void A_redundant_constraint_says_how_many_of_its_equations_follow()
    {
        // Collinear on two lines joined end to end: of the joint's two equations, the one across the line follows
        var partly = new ConstrainedSketch().Line("a", new(0, 0), new(10, 0)).Line("b", new(10, 0), new(20, 0))
            .Collinear("c", "a", "b").Coincident("k", "a.end", "b.start").Solve();
        var warning = Assert.Single(partly.Diagnostics, d => d.Code == SketchingDiagnostics.Redundant);
        Assert.Equal("k", warning.Ids[0]);
        Assert.Contains("partly redundant (1 of its 2 equations)", warning.Message, StringComparison.Ordinal);
        Assert.True(warning.TryGetValue(SketchValues.Equations, out double equations));
        Assert.True(warning.TryGetValue(SketchValues.RedundantEquations, out double redundant));
        Assert.Equal((2, 1), (equations, redundant));

        // A third equal length: wholly redundant, its one equation
        var wholly = Assert.Single(ClassicSketches.RectangleSketch().Equal("zsame", "bottom", "top").Solve().Diagnostics);
        Assert.True(wholly.TryGetValue(SketchValues.Equations, out equations));
        Assert.True(wholly.TryGetValue(SketchValues.RedundantEquations, out redundant));
        Assert.Equal((1, 1), (equations, redundant));
    }

    // ---- Request 23: how loosely an ambiguous sketch is placed, as a number ----

    [Fact]
    public void An_ambiguous_sketch_carries_how_loosely_it_is_placed()
    {
        // A point on two fixed circles of radius 5 that touch at (5, 0): placed only within about √(2·tolerance/curvature)
        var touching = new ConstrainedSketch().Circle("a", new(0, 0), 5).Circle("b", new(10, 0), 5).Fix("f1", "a").Fix("f2", "b")
            .Point("p", new(5, 0.001)).On("o1", "p", "a").On("o2", "p", "b").Solve();
        var warning = Assert.Single(touching.Diagnostics, d => d.Code == SketchingDiagnostics.Ambiguous);
        Assert.True(warning.TryGetValue(SketchValues.Within, out double within));
        Assert.Contains($"within about {within.ToString("G4", System.Globalization.CultureInfo.InvariantCulture)} mm", warning.Message,
                        StringComparison.Ordinal);
        Assert.True(within > 0 && within < 0.01, $"{within}");
    }

    // ---- Request 18: perpendicular from exactly parallel lines ----

    [Fact]
    public void Lines_drawn_exactly_parallel_can_be_made_perpendicular()
    {
        // Either turn would do; the solve takes one rather than failing because it can't tell which
        var parallel = new ConstrainedSketch().Line("a", new(0, 0), new(30, 0)).Line("b", new(0, 10), new(30, 10)).Perpendicular("p", "a", "b");
        var solution = Solved(parallel);
        var a = (SketchLine)solution.Entity("a");
        var b = (SketchLine)solution.Entity("b");
        double ux = a.End.X - a.Start.X, uy = a.End.Y - a.Start.Y, vx = b.End.X - b.Start.X, vy = b.End.Y - b.Start.Y;
        Assert.True(Math.Abs(ux * vx + uy * vy) / b.Length <= ConstrainedSketch.Tolerance);
        Near(30, a.Length, 1e-6);
        Near(30, b.Length, 1e-6);

        // With one of them held level, the other turns, its length kept, from exactly parallel and from a degree off (the
        // base collapsed it: sketching.degenerate)
        foreach (double rise in new[] { 0, 0.5236 })
        {
            var held = Solved(new ConstrainedSketch().Line("a", new(0, 0), new(30, 0)).Line("b", new(0, 10), new(30, 10 + rise))
                .Perpendicular("p", "a", "b").Horizontal("h", "a"));
            var turned = (SketchLine)held.Entity("b");
            Assert.True(Math.Abs(turned.End.X - turned.Start.X) <= ConstrainedSketch.Tolerance, $"{turned.Start} {turned.End}");
            Near(30, turned.Length, 0.01);
            Near(30, ((SketchLine)held.Entity("a")).Length, 1e-9);
        }
    }

    [Fact]
    public void Contradictory_angles_never_solve_by_collapsing_a_line()
    {
        // An angle of 30° and a right angle on one pair of lines: a 10⁻⁷ mm line would meet both, and the turned start
        // once returned that as a success (the review's poly583 and lines548). A line too short to hold its angle is
        // collapsed, so the pair is a conflict
        var joined = new ConstrainedSketch().Line("l0", new(0, 0), new(10, 0)).Line("l1", new(10, 0), new(14, 9))
            .Coincident("k", "l0.end", "l1.start").Fix("f", "l0.start").Angle("a", "l0", "l1", Angle.FromDegrees(60)).Perpendicular("p", "l0", "l1").Solve();
        Assert.False(joined.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, joined.Error!.Code);
        var free = new ConstrainedSketch().Line("l0", new(0, 0), new(10, 0)).Line("l1", new(0, 5), new(9, 9))
            .Angle("a", "l0", "l1", Angle.FromDegrees(30)).Perpendicular("p", "l1", "l0").Solve();
        Assert.False(free.IsSuccess);
        Assert.True(free.Error!.Code == SketchingDiagnostics.Conflicting || free.Error.Code == SketchingDiagnostics.Degenerate, free.Error.ToString());
    }

    [Fact]
    public void Two_verticals_made_perpendicular_are_still_certified_a_conflict()
    {
        // The review of 7236255dd's poly766, in small: a subset that a shrunk line meets (b upright, a made level to it)
        // must not be taken for the conflict, which is the two verticals with the perpendicular
        var result = new ConstrainedSketch().Line("a", new(0, 0), new(10, -7)).Line("b", new(10, -7), new(16, 1))
            .Coincident("k", "a.end", "b.start").Fix("f", "a.start").Vertical("va", "a").Perpendicular("p", "a", "b").Vertical("vb", "b").Solve();
        Assert.Equal(SketchingDiagnostics.Conflicting, result.Error!.Code);
        Assert.Equal(["p", "va", "vb"], result.Error.Ids.Order(StringComparer.Ordinal));
    }

    [Fact]
    public void A_side_its_dimensions_leave_almost_nothing_fails_saying_so_plainly()
    {
        // The starter with corners of 4.99996 in a height of 10: its sides are left 8 × 10⁻⁵ mm long by the dimensions,
        // too short to hold their angles. Said as what the solve could leave, not as a line shrunk from its drawing
        var result = Starter(14, 10, 4.99996).Solve();
        Assert.Equal(SketchingDiagnostics.Degenerate, result.Error!.Code);
        Assert.Contains("is a line the solve could leave only", result.Error.Message, StringComparison.Ordinal);
        Assert.Contains("too short to hold its angle", result.Error.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("shrunk", result.Error.Message, StringComparison.Ordinal);
        // With what a maker can do about it
        Assert.Contains("Check the dimensions that size it", result.Error.Message, StringComparison.Ordinal);
        Assert.Contains("draw a slot", result.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_level_line_and_one_drawn_44_degrees_from_perpendicular_solve()
    {
        // Under the 45° the turned start is tried for, but the first solve collapsed the short level line: a line it
        // collapsed is turned too
        double t = Math.Tan(46 * Math.PI / 180);
        var solution = Solved(new ConstrainedSketch().Line("a", new(0, 0), new(1, 0)).Horizontal("h", "a").Line("b", new(0, 2), new(10, 2 + 10 * t))
            .Perpendicular("p", "a", "b"));
        Assert.True(((SketchLine)solution.Entity("a")).Length > 0.5);
    }

    [Fact]
    public void Fixed_parallel_lines_made_perpendicular_conflict_naming_the_fixes()
    {
        // Where nothing can turn, the perpendicular can't hold: a conflict with the fixes, named, in words that read
        var result = new ConstrainedSketch().Line("a", new(0, 0), new(30, 0)).Line("b", new(0, 10), new(30, 10))
            .Fix("fa", "a").Fix("fb", "b").Perpendicular("p", "a", "b").Solve();
        Assert.Equal(SketchingDiagnostics.Conflicting, result.Error!.Code);
        Assert.Equal(["p", "fa", "fb"], result.Error.Ids.AsEnumerable());
        Assert.DoesNotContain("  ", result.Error.Message, StringComparison.Ordinal);
        Assert.True(result.Error.TryGetValue(SketchValues.Residual, out double residual));
        Near(30, residual, 1e-6);
    }

    // ---- Request 25: a side for a distance that leaves zero ----

    [Fact]
    public void A_distance_from_a_line_a_point_was_drawn_on_says_the_side_was_chosen()
    {
        // On a 60 × 40 plate's top, p held on its left edge by a distance of 0, then given 5: it was on the line, so either
        // side was as near, and the solve took one
        var plate = new ConstrainedSketch().Line("left", new(-30, -20), new(-30, 20)).Reference("left").Point("p", new(-30, 0))
            .Distance("d", "p", "left", 0);
        var zero = plate.Solve();
        Assert.True(zero.IsSuccess);
        Assert.DoesNotContain(zero.Diagnostics, d => d.Code == SketchingDiagnostics.SideChosen);
        var five = zero.Value.Sketch.WithValue("d", 5).Solve();
        Assert.True(five.IsSuccess);
        var warning = Assert.Single(five.Diagnostics, d => d.Code == SketchingDiagnostics.SideChosen);
        Assert.Equal(["d", "p", "left"], warning.Ids.AsEnumerable());
        Near(5, Math.Abs(five.Value.Position("p").X + 30), 1e-7);

        // Drawn a little way off on the side meant, the side is kept and nothing is said
        var inside = plate.WithValue("d", 5).Remove("d").Point("q", new(-29.9, 0)).Distance("dq", "q", "left", 5).Solve();
        Assert.True(inside.IsSuccess);
        Assert.Empty(inside.Diagnostics);
        Near(-25, inside.Value.Position("q").X, 1e-7);

        // Solved again from where it went, it keeps that side, and nothing more is said
        Assert.Empty(five.Value.Sketch.Solve().Diagnostics);
    }

    [Fact]
    public void Other_sides_drawn_on_neither_are_said_too()
    {
        // A vertical distance between points drawn level, and a circle tangent to a line its centre was drawn on
        var level = new ConstrainedSketch().Point("a", new(0, 0)).Fix("fa", "a").Point("b", new(10, 0)).VerticalDistance("v", "a", "b", 3).Solve();
        Assert.Equal(["v", "a", "b"], Assert.Single(level.Diagnostics, d => d.Code == SketchingDiagnostics.SideChosen).Ids.AsEnumerable());

        var centred = new ConstrainedSketch().Line("l", new(0, 0), new(20, 0)).Fix("fl", "l").Circle("c", new(10, 0), 4)
            .Tangent("t", "l", "c").Solve();
        Assert.True(centred.IsSuccess);
        Assert.Equal(["t", "l", "c"], Assert.Single(centred.Diagnostics, d => d.Code == SketchingDiagnostics.SideChosen).Ids.AsEnumerable());
    }

    [Fact]
    public void A_tangency_at_ends_whose_arc_centre_was_drawn_on_the_line_says_the_side_was_chosen()
    {
        // The arc's centre on the line's own line: the arc may bulge to either side, and the solve chose one
        var result = new ConstrainedSketch().Line("l", new(0, 0), new(10, 0)).Fix("fl", "l").Arc("a", new(14, 0), new(10, 0), new(18, 0.5))
            .Coincident("j", "l.end", "a.start").Tangent("t", "l.end", "a.start").Solve();
        Assert.True(result.IsSuccess, result.Error?.ToString());
        Assert.Equal(["t", "l", "a"], Assert.Single(result.Diagnostics, d => d.Code == SketchingDiagnostics.SideChosen).Ids.AsEnumerable());
    }

    [Fact]
    public void An_L_drawn_straight_and_made_perpendicular_says_which_way_it_turned_was_chosen()
    {
        // Legs drawn in one straight line: the second can turn up or down, and either is as near
        var result = new ConstrainedSketch().Line("a", new(0, 0), new(10, 0)).Line("b", new(10, 0), new(20, 0))
            .Coincident("k", "a.end", "b.start").Fix("f", "a").Perpendicular("p", "a", "b").Solve();
        Assert.True(result.IsSuccess, result.Error?.ToString());
        var warning = Assert.Single(result.Diagnostics, d => d.Code == SketchingDiagnostics.SideChosen);
        Assert.Equal(["p", "a", "b"], warning.Ids.AsEnumerable());
    }

    [Fact]
    public void With_no_diagnosis_no_side_or_shrink_is_said()
    {
        // Diagnose = false gives no warnings but a projection's (SketchSolveOptions.Diagnose)
        var plate = new ConstrainedSketch().Line("left", new(-30, -20), new(-30, 20)).Reference("left").Point("p", new(-30, 0)).Distance("d", "p", "left", 5);
        var bare = plate.Solve(new SketchSolveOptions { Diagnose = false });
        Assert.True(bare.IsSuccess);
        Assert.Empty(bare.Diagnostics);
        Assert.Contains(plate.Solve().Diagnostics, d => d.Code == SketchingDiagnostics.SideChosen);
    }

    // ---- A line shrunk to meet an angle ----

    [Fact]
    public void A_line_shrunk_to_meet_an_angle_drawn_far_from_holding_is_said()
    {
        // Free lines drawn 0.001° off parallel and made perpendicular: the nearest solution shrinks 'a' to about 3 mm,
        // a tenth of its length, a success that said nothing
        double t = 1.75e-5;
        var result = new ConstrainedSketch().Line("a", new(0, 0), new(30, 0)).Line("b", new(0, 10), new(30, 10 + 30 * t)).Perpendicular("p", "a", "b").Solve();
        Assert.True(result.IsSuccess);
        var warning = Assert.Single(result.Diagnostics, d => d.Code == SketchingDiagnostics.LineShrunk);
        Assert.Equal(["a", "p"], warning.Ids.AsEnumerable());
        Assert.True(warning.TryGetValue(SketchValues.DrawnLength, out double drawn));
        Assert.True(warning.TryGetValue(SketchValues.Length, out double length));
        Near(30, drawn, 1e-12);
        Near(((SketchLine)result.Value.Entity("a")).Length, length, 1e-12);
        Assert.True(length < 7.5, $"{length}");

        // A line drawn nearly upright and made horizontal
        var level = new ConstrainedSketch().Line("l", new(0, 0), new(0.04, 16.2)).Horizontal("h", "l").Solve();
        Assert.Equal(["l", "h"], Assert.Single(level.Diagnostics, d => d.Code == SketchingDiagnostics.LineShrunk).Ids.AsEnumerable());
    }

    [Fact]
    public void A_line_sized_by_its_own_length_or_in_an_ordinary_sketch_is_never_said_to_shrink()
    {
        // Sized, it is meant to be that long
        var sized = new ConstrainedSketch().Line("l", new(0, 0), new(0.04, 16.2)).Horizontal("h", "l").Length("len", "l", 2).Solve();
        Assert.True(sized.IsSuccess);
        Assert.DoesNotContain(sized.Diagnostics, d => d.Code == SketchingDiagnostics.LineShrunk);

        // A tangency isn't a relation the warning means: a starter jittered 2 mm, its sides drawn askew, isn't warned of
        var rng = new Random(9411);
        var jittered = new ConstrainedSketch().Point("origin", new(0, 0)).Reference("origin");
        foreach (var e in Starter(60, 10, 4.9).Entities)
        {
            Point2D J(Point2D p) => new(p.X + 2 * (2 * rng.NextDouble() - 1), p.Y + 2 * (2 * rng.NextDouble() - 1));
            jittered = e switch
            {
                SketchLine l => jittered.Line(l.Id, J(l.Start), J(l.End)),
                SketchArc a => jittered.Arc(a.Id, J(a.Center), a.Start, a.End),
                SketchPoint q when q.Id != "origin" => jittered.Point(q.Id, q.Position),
                _ => jittered,
            };
        }

        foreach (var c in Starter(60, 10, 4.9).Constraints)
        {
            var r = c.References;
            jittered = c.Kind switch
            {
                SketchConstraintKind.Coincident => jittered.Coincident(c.Id, r[0], r[1]),
                SketchConstraintKind.Tangent => jittered.Tangent(c.Id, r[0], r[1]),
                SketchConstraintKind.Horizontal => jittered.Horizontal(c.Id, r[0]),
                SketchConstraintKind.Vertical => jittered.Vertical(c.Id, r[0]),
                SketchConstraintKind.Equal => jittered.Equal(c.Id, r[0], r[1]),
                SketchConstraintKind.Symmetric => jittered.Symmetric(c.Id, r[0], r[1], r[2]),
                SketchConstraintKind.Distance => jittered.Distance(c.Id, r[0], r[1], c.Value!.Value),
                _ => jittered.Radius(c.Id, r[0], c.Value!.Value),
            };
        }

        Assert.DoesNotContain(jittered.Solve().Diagnostics, d => d.Code == SketchingDiagnostics.LineShrunk && d.Ids.Any(id => id.StartsWith("tangent", StringComparison.Ordinal)));

        // Nothing drawn far from holding in the classic sketches, the starter or the timing sketches
        foreach (var sketch in new[]
                 {
                     ClassicSketches.RectangleSketch(), ClassicSketches.SlotSketch(), ClassicSketches.LBracket(), ClassicSketches.Hexagon(),
                     ClassicSketches.RoundedRectangle(), Starter(40, 20, 4), TimingSketches.Make("chain", 50), TimingSketches.Make("grid", 50),
                     TimingSketches.Make("profile", 50),
                 })
        {
            Assert.DoesNotContain(sketch.Solve().Diagnostics, d => d.Code == SketchingDiagnostics.LineShrunk);
        }
    }

    // ---- Request 28: the fewest constraints apart, and the starter's corners certified ----

    [Fact]
    public void The_fewest_constraints_the_solver_cant_meet_are_named_apart_from_those_unmet()
    {
        // P drawn exactly between A and B (10 apart), 6 from each: a saddle, not a conflict. The error names the constraints
        // still unmet; the fewest the solver can't meet together are a warning of their own
        var result = new ConstrainedSketch().Point("a", new(0, 0)).Point("b", new(10, 0)).Point("p", new(5, 0))
            .Fix("fa", "a").Fix("fb", "b").Distance("da", "a", "p", 6).Distance("db", "b", "p", 6).Solve();
        Assert.Equal(SketchingDiagnostics.NotConverged, result.Error!.Code);
        Assert.DoesNotContain("fewest", result.Error.Message, StringComparison.Ordinal);
        var suspected = Assert.Single(result.Diagnostics, d => d.Code == SketchingDiagnostics.SuspectedConflict);
        Assert.Equal(Severity.Warning, suspected.Severity);
        Assert.Equal(["da", "db", "fa", "fb"], suspected.Ids.AsEnumerable());
    }

    [Theory]
    [InlineData(14, 5, 3)]
    [InlineData(14, 10, 6)]
    public void A_rounded_rectangle_whose_corners_cant_fit_names_the_fewest_constraints_apart(double width, double height, double radius)
    {
        // Two corners of radius r, tangent to the top and the bottom, need a height of at least 2r to make a rounded
        // rectangle. From the starter's drawing the solve doesn't converge: the error names the constraints still unmet,
        // and the fewest the solver can't meet together are a warning of their own, where they were words added to the
        // error, their ids after those unmet (Swarf's request 28)
        var result = Starter(width, height, radius).Solve();
        Assert.Equal(SketchingDiagnostics.NotConverged, result.Error!.Code);
        Assert.DoesNotContain("fewest", result.Error.Message, StringComparison.Ordinal);
        var suspected = Assert.Single(result.Diagnostics, d => d.Code == SketchingDiagnostics.SuspectedConflict);
        // The base named the same twelve, in the error's words and after its 31 ids
        Assert.Equal(["coincident2", "coincident3", "coincident4", "equal1", "height", "horizontal1", "horizontal2", "radius",
                      "tangent1", "tangent2", "tangent3", "width"], suspected.Ids.AsEnumerable());
        Assert.Equal(2, result.Diagnostics.Length);
    }

    [Fact]
    public void The_corners_that_cant_fit_have_a_solution_that_crosses_itself_so_no_conflict_is_claimed()
    {
        // Why the starter's sizes aren't certified as conflicting: they don't conflict. Drawn with the right and left sides
        // running back 1 mm, between corners whose centres have passed each other, every constraint holds, every side kept
        // as drawn: a profile that crosses itself. So no certificate could rightly hold, and none does. (That a profile
        // crossing itself solves with nothing said is Swarf's request 29, not this batch's.)
        var s = new ConstrainedSketch().Point("origin", new(0, 0)).Reference("origin")
            .Line("bottom", new(-4, -2.5), new(4, -2.5)).Arc("corner1", new(4, 0.5), new(4, -2.5), new(7, 0.5))
            .Line("right", new(7, 0.5), new(7, -0.5)).Arc("corner2", new(4, -0.5), new(7, -0.5), new(4, 2.5))
            .Line("top", new(4, 2.5), new(-4, 2.5)).Arc("corner3", new(-4, -0.5), new(-4, 2.5), new(-7, -0.5))
            .Line("left", new(-7, -0.5), new(-7, 0.5)).Arc("corner4", new(-4, 0.5), new(-7, 0.5), new(-4, -2.5));
        string[] ring = ["bottom", "corner1", "right", "corner2", "top", "corner3", "left", "corner4"];
        for (int i = 0; i < 8; i++)
            s = s.Coincident($"coincident{i + 1}", ring[i] + ".end", ring[(i + 1) % 8] + ".start").Tangent($"tangent{i + 1}", ring[i], ring[(i + 1) % 8]);
        s = s.Horizontal("horizontal1", "bottom").Horizontal("horizontal2", "top").Vertical("vertical1", "left").Vertical("vertical2", "right")
            .Equal("equal1", "corner1", "corner2").Equal("equal2", "corner1", "corner3").Equal("equal3", "corner1", "corner4")
            .Point("centre", new(0, 0)).Coincident("coincident9", "centre", "origin").Symmetric("symmetric1", "corner1.center", "corner3.center", "centre")
            .Distance("width", "left.start", "right", 14).Distance("height", "bottom.start", "top", 5).Radius("radius", "corner1", 3);
        var crossed = Solved(s);
        At(crossed, "right.start", 7, 0.5, 1e-7);
        At(crossed, "right.end", 7, -0.5, 1e-7);
    }

    [Fact]
    public void The_starter_at_sizes_that_fit_solves()
    {
        var solution = Solved(Starter(14, 10, 3));
        Assert.Equal(0, solution.DegreesOfFreedom);
        Assert.Empty(solution.Diagnostics);
    }

    // ---- Cancellation ----

    [Fact]
    public void A_solve_obeys_cancellation_its_own_and_the_one_in_force()
    {
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        var sketch = ClassicSketches.RectangleSketch();
        Assert.Throws<OperationCanceledException>(() => sketch.Solve(new SketchSolveOptions(), cancelled.Token));
        using (Cancellation.Use(cancelled.Token))
        {
            Assert.Throws<OperationCanceledException>(() => sketch.Solve());
        }

        // A search for a conflict stops too
        using (Cancellation.Use(cancelled.Token))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => sketch.Angle("tilt", "bottom", "left", Angle.FromDegrees(80)).Solve());
        }

        Assert.True(sketch.Solve(new SketchSolveOptions(), CancellationToken.None).IsSuccess);
    }
}
