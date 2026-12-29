// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>A blend that runs on over a sharp join into edges nobody asked for says so (decision 95006), and changes nothing.</summary>
public class RunsOnTests
{
    // A plate 10 thick whose front runs from x = 0 to 20 and on, turned by some degrees at x = 20 and again at 40, to x = 60
    private static Shape Plate(double first, double second, double x = 0)
    {
        double a = Math.Tan(first * Math.PI / 180), b = Math.Tan((first + second) * Math.PI / 180);
        Point3D[] outline = [new(x, 0, 0), new(x + 20, 0, 0), new(x + 40, 20 * a, 0), new(x + 60, 20 * a + 20 * b, 0), new(x + 60, 40, 0), new(x, 40, 0)];
        return Face.FromWire(Wire.Polygon(outline, closed: true).Value).Value.Extrude(new Vector3D(0, 0, 10)).Value.Shape;
    }

    // The top front edges, from the left
    private static Edge[] Front(Shape plate) => [.. plate.AllEdges().Where(e => e.AllVertices().All(v => v.Point.Z > 9.9 && v.Point.Y < 15))
        .OrderBy(static e => e.AllVertices().Average(static v => v.Point.X)).Where(e => e.AllVertices().Max(v => v.Point.X) - e.AllVertices().Min(v => v.Point.X) > 1)];

    private static Diagnostic[] Said(Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : $"{made.Error!.Code}: {made.Error.Message}");
        return [.. made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.RunsOn)];
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_blend_that_runs_on_over_a_join_of_3_degrees_names_the_edge_and_the_angle(bool chamfer)
    {
        Shape plate = Plate(3, 20);
        Edge[] front = Front(plate);
        Assert.Equal(3, front.Length);
        Diagnostic said = Assert.Single(Said(chamfer ? plate.Chamfer([front[0]], 1) : plate.Fillet([front[0]], 1)));
        Assert.Equal(Severity.Warning, said.Severity);
        Assert.StartsWith($"The {(chamfer ? "chamfer" : "fillet")} runs on over a join of 3 degrees at (20, 0, 10) into an edge that wasn't asked for, at (30, ", said.Message);
        Assert.True(Assert.Single(said.Shapes).IsSame(front[1]));

        // Not where both are asked for, nor from the other side of the 20 degrees
        Assert.Empty(Said(chamfer ? plate.Chamfer([front[0], front[1]], 1) : plate.Fillet([front[0], front[1]], 1)));
        Assert.Empty(Said(chamfer ? plate.Chamfer([front[2]], 1) : plate.Fillet([front[2]], 1)));
    }

    [Fact]
    public void Two_joins_are_said_in_one_warning_and_an_edge_between_two_asked_for_is_said()
    {
        Shape plate = Plate(3, 2);
        Edge[] front = Front(plate);
        Diagnostic both = Assert.Single(Said(plate.Fillet([front[0]], 1)));
        Assert.StartsWith("The fillet runs on over joins of 3 degrees at (20, 0, 10) and 2 degrees at (40, ", both.Message);
        Assert.Contains("into 2 edges that weren't asked for, the nearest at (30, ", both.Message);
        Assert.True(both.Shapes[0].IsSame(front[1]) && both.Shapes[1].IsSame(front[2]));
        Diagnostic beside = Assert.Single(Said(plate.Fillet([front[1]], 1)));
        Assert.Contains("over joins of 3 degrees at (20, 0, 10) and 2 degrees at (40, ", beside.Message);
        Assert.Equal(2, beside.Shapes.Length);
        Assert.True(Assert.Single(Assert.Single(Said(plate.Fillet([front[0], front[2]], 1))).Shapes).IsSame(front[1]));
    }

    // An edge drawn as 20 straight pieces that turn by 0.7 degrees each
    [Theory]
    [InlineData(0)]
    [InlineData(7)]
    [InlineData(19)]
    public void A_chain_of_many_pieces_is_said_once(int asked)
    {
        var outline = new List<Point3D> { new(0, 0, 0) };
        for (int i = 0; i < 20; i++)
        {
            double a = 0.7 * i * Math.PI / 180;
            outline.Add(new Point3D(outline[^1].X + 5 * Math.Cos(a), outline[^1].Y + 5 * Math.Sin(a), 0));
        }
        Shape plate = Face.FromWire(Wire.Polygon([.. outline, new Point3D(outline[^1].X, 60, 0), new Point3D(0, 60, 0)], closed: true).Value).Value.Extrude(new Vector3D(0, 0, 10)).Value.Shape;
        Edge[] front = [.. plate.AllEdges().Where(static e => e.AllVertices().All(static v => v.Point.Z > 9.9) && e.AllVertices().Max(static v => v.Point.Y) < 59
            && e.AllVertices().ToArray() is [var a, var b] && Math.Abs(a.Point.DistanceTo(b.Point) - 5) < 1e-6).OrderBy(static e => e.AllVertices().Average(static v => v.Point.X))];
        Assert.Equal(20, front.Length);
        Diagnostic said = Assert.Single(Said(plate.Fillet([front[asked]], 0.5)));
        Assert.StartsWith("The fillet runs on over 19 joins of up to 0.7 degrees, the nearest at (", said.Message);
        Assert.Contains(", into 19 edges that weren't asked for, the nearest at (", said.Message);
        Assert.Equal(19, said.Shapes.Length);
        Assert.Contains(new[] { asked - 1, asked + 1 }, i => i is >= 0 and < 20 && said.Shapes[0].IsSame(front[i]));
    }

    [Theory]
    [InlineData(0.5, false)]
    [InlineData(0.6, true)]
    public void A_join_is_sharp_from_a_hundredth_of_a_radian(double degrees, bool said)
    {
        Shape plate = Plate(degrees, 20);
        Assert.Equal(said ? 1 : 0, Said(plate.Fillet([Front(plate)[0]], 1)).Length);
    }

    [Fact]
    public void A_chain_of_lines_and_arcs_that_meet_smoothly_says_nothing_and_a_plate_far_away_says_what_one_near_does()
    {
        Shape box = Solid.Box(new Point3D(0, 0, 0), new Point3D(30, 20, 10)).Value.Shape;
        Shape round = box.Fillet(box.AllEdges().Where(static e => e.AllVertices().Select(static v => v.Point).ToArray() is [var a, var b] && Math.Abs(a.Z - b.Z) > 1), 4).Value.Shape;
        Edge top = round.AllEdges().First(static e => e.AllVertices().All(static v => v.Point.Z > 9.9));
        Assert.Empty(Said(round.Fillet([top], 1)));
        Assert.Empty(Said(round.Chamfer([top], 1)));

        Shape far = Plate(3, 20, 1e7);
        Assert.Contains("join of 3 degrees", Assert.Single(Said(far.Fillet([Front(far)[0]], 1))).Message);
    }

    [Fact]
    public void Without_checks_nothing_is_said()
    {
        Shape plate = Plate(3, 20);
        Assert.Empty(Said(plate.Fillet([Front(plate)[0]], 1, new FilletOptions { CheckResult = false })));
    }

    // A rib 4 high, on nothing, whose top edge is broken at y = 22.3 by a round notch, an upright one, one across the rib or a ball's, or by a round post
    private static Shape Broken(string by, double r = 1.5, double thick = 10)
    {
        double x = 5 + thick;
        Shape rib = Solid.Box(new Point3D(5, 0, 10), new Point3D(x, 30, 14)).Value.Shape;
        Shape round = (by switch
        {
            "ball" => Solid.Sphere(r, new Frame3D(new Point3D(x, 22.3, 14), Direction3D.UnitZ, Direction3D.UnitX)),
            "across" => Solid.Cylinder(r, 40, new Frame3D(new Point3D(-5, 22.3, 14), Direction3D.UnitX, Direction3D.UnitZ)),
            "post" => Solid.Cylinder(r, 10, new Frame3D(new Point3D(x, 22.3, 8), Direction3D.UnitZ, Direction3D.UnitX)),
            _ => Solid.Cylinder(r, 40, new Frame3D(new Point3D(x, 22.3, -1), Direction3D.UnitZ, Direction3D.UnitX)),
        }).Value.Shape;
        return (by == "post" ? rib.Fuse(round) : rib.Cut(round)).Value.Shape;
    }

    // The two pieces of the edge, the one from past the notch to y = 30 first
    private static Edge[] Pieces(Shape rib, double x = 15)
    {
        Edge[] pieces = [.. rib.AllEdges().Where(e => new EdgeCurveAdaptor(e) is var c && new[] { c.FirstParameter(), (c.FirstParameter() + c.LastParameter()) / 2, c.LastParameter() }
            .All(t => Math.Abs(c.Value(t).X - x) + Math.Abs(c.Value(t).Z - 14) < 1e-6)).OrderBy(static e => -e.AllVertices().Average(static v => v.Point.Y))];
        Assert.Equal(2, pieces.Length);
        return pieces;
    }

    // Past the notch the blend takes the rest of the edge too, which wasn't asked for (decision 95008): over four times what the edge's own takes
    [Theory]
    [InlineData(false, "upright", 1.8)]
    [InlineData(false, "upright", 3)]
    [InlineData(true, "upright", 3)]
    [InlineData(false, "upright", 1.8, 1.5, 2)]
    [InlineData(false, "upright", 1, 0.05)]
    [InlineData(false, "across", 1.8)]
    [InlineData(false, "across", 3)]
    [InlineData(false, "across", 3.7)]
    [InlineData(true, "across", 3)]
    [InlineData(false, "ball", 3.7)]
    [InlineData(true, "ball", 3.7)]
    public void A_blend_that_goes_on_past_a_round_notch_into_the_rest_of_the_edge_says_so(bool chamfer, string by, double size, double notch = 1.5, double thick = 10)
    {
        Shape rib = Broken(by, notch, thick);
        Edge[] pieces = Pieces(rib, 5 + thick);
        Result<ShapeWithHistory<Shape>> one = chamfer ? rib.Chamfer([pieces[0]], size) : rib.Fillet([pieces[0]], size), both = chamfer ? rib.Chamfer(pieces, size) : rib.Fillet(pieces, size);
        Assert.True(!one.IsSuccess || one.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd && d.Message.Contains("the rest of that edge too", StringComparison.Ordinal)),
            one.IsSuccess ? $"took {Volume(rib) - Volume(one.Value.Shape):F3} and said {string.Join(", ", one.Diagnostics.Select(static d => d.Code))}" : "");
        if (by == "upright" && size == 1.8)
        {
            Assert.Equal(18.922, Volume(rib) - Volume(one.Value.Shape), 1e-3);
        }
        Assert.DoesNotContain(both.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    private static double Volume(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value;

    // One that ends in the notch, or at a post in the way, takes nothing past it
    [Theory]
    [InlineData(false, "upright")]
    [InlineData(false, "across")]
    [InlineData(false, "ball")]
    [InlineData(false, "post")]
    [InlineData(true, "upright")]
    [InlineData(true, "across")]
    [InlineData(true, "ball")]
    [InlineData(true, "post")]
    public void A_blend_that_ends_at_the_notch_or_at_a_post_says_nothing(bool chamfer, string by)
    {
        Shape rib = Broken(by);
        Edge edge = Pieces(rib)[0];
        Result<ShapeWithHistory<Shape>> made = chamfer ? rib.Chamfer([edge], 1) : rib.Fillet([edge], 1);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.Empty(made.Diagnostics);
    }

    // Two blocks that meet along a line: the edge of one goes on past the corner as an inside edge, which isn't the rest of it
    [Fact]
    public void An_edge_that_goes_on_as_an_inside_one_is_not_the_rest_of_it()
    {
        Shape blocks = Solid.Box(new Point3D(0, 0, 0), new Point3D(20, 20, 20)).Value.Shape.Fuse(Solid.Box(new Point3D(0, -20, 20), new Point3D(20, 20, 40)).Value.Shape).Value.Shape
            .Fuse(Solid.Box(new Point3D(20, 0, 20), new Point3D(40, 20, 40)).Value.Shape).Value.Shape;
        Edge[] corner = [.. blocks.AllEdges().Where(static e => e.AllVertices().Any(static v => v.Point.DistanceTo(new Point3D(20, 0, 20)) < 1e-6))];
        Assert.Equal(6, corner.Length);
        Assert.Contains(corner, e => blocks.Fillet([e], 2.5).IsSuccess);
        foreach (Edge edge in corner)
        {
            Result<ShapeWithHistory<Shape>> made = blocks.Fillet([edge], 2.5);
            Assert.DoesNotContain(made.Diagnostics, static d => d.Message.Contains("the rest of that edge", StringComparison.Ordinal));
        }
    }

    // Nor does one along the far end, whose own round takes the end of the rest of the edge
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void The_rest_of_an_edge_may_end_at_another_that_is_asked_for(bool chamfer)
    {
        Shape rib = Broken("upright");
        Edge end = Assert.Single(rib.AllEdges(), static e => e.AllVertices().All(static v => Math.Abs(v.Point.Y) + Math.Abs(v.Point.Z - 14) < 1e-6));
        Edge[] asked = [Pieces(rib)[0], end];
        Result<ShapeWithHistory<Shape>> made = chamfer ? rib.Chamfer(asked, 1) : rib.Fillet(asked, 1);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.Empty(made.Diagnostics);
    }

    // A shaft of radius 10 with a keyway 6 wide in its side, flat floored or round, and a post in the keyway or another keyway across from it
    private static Shape Shaft(double deep, bool round, string and = "")
    {
        double x = 10 - deep;
        Shape shaft = Solid.Cylinder(10, 30, new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ, Direction3D.UnitX.Reversed())).Value.Shape;
        Shape key = shaft.Cut(Solid.Box(new Point3D(round ? x + 3 : x, -3, -1), new Point3D(20, 3, 31)).Value.Shape).Value.Shape;
        key = round ? key.Cut(Solid.Cylinder(3, 32, new Frame3D(new Point3D(x + 3, 0, -1), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape : key;
        return and switch
        {
            "post" => key.Fuse(Solid.Box(new Point3D(5, -0.5, 0), new Point3D(9, 0.5, 30)).Value.Shape).Value.Shape,
            "another" => key.Cut(Solid.Box(new Point3D(-20, -3, -1), new Point3D(-x, 3, 31)).Value.Shape).Value.Shape,
            _ => key,
        };
    }

    private static Edge[] Rim(Shape shaft) => [.. shaft.AllEdges().Where(static e => new EdgeCurveAdaptor(e) is var c && Enumerable.Range(0, 5)
        .Select(i => c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * i / 4)).All(static p => Math.Abs(p.Z - 30) + Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 10) < 1e-6))];

    // The rim is asked for on both sides of the keyway, so what is taken of its walls and floor is not past an end (decision 95009): the same as blending the whole
    // rim and cutting the keyway afterwards
    [Theory]
    [InlineData(false, 3.5, false, 3)]
    [InlineData(false, 3.5, false, 3.4)]
    [InlineData(true, 3.5, false, 3)]
    [InlineData(true, 3.5, false, 3.4)]
    [InlineData(false, 3.5, true, 1.75)]
    [InlineData(true, 3.5, true, 1.75)]
    [InlineData(false, 3.5, true, 3.4)]
    [InlineData(true, 3.5, true, 3.4)]
    public void A_rim_with_a_keyway_across_it_says_nothing(bool chamfer, double deep, bool round, double size)
    {
        Shape shaft = Shaft(deep, round);
        Result<ShapeWithHistory<Shape>> made = chamfer ? shaft.Chamfer(Rim(shaft), size) : shaft.Fillet(Rim(shaft), size);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        // Of the shaft without the keyway the blend's ring, less its part over the keyway: by the section turned, out to where the keyway starts at each angle
        double taken = 0;
        const int steps = 1500;
        for (int i = 0; i < steps; i++)
        {
            double d = size * (i + 0.5) / steps, r = 10 - size + d, high = chamfer ? d : size - Math.Sqrt(size * size - d * d);
            double half = r <= 10 - deep ? 0 : round && r < ReachesWall(deep) ? Math.Acos(Math.Clamp((r * r + (13 - deep) * (13 - deep) - 9) / (2 * r * (13 - deep)), -1, 1))
                : Math.Min(Math.Asin(Math.Min(1, 3 / r)), Math.Acos(Math.Min(1, (10 - deep) / r)));
            taken += high * r * (2 * Math.PI - 2 * half) * size / steps;
        }
        Assert.Equal(taken, Volume(shaft) - Volume(made.Value.Shape), 1e-3 * taken);

        static double ReachesWall(double deep) => Math.Sqrt((13 - deep) * (13 - deep) + 9);
    }

    // Nor where only one of two arcs is, whose other end is at a keyway too
    [Theory]
    [InlineData(false, 3)]
    [InlineData(false, 3.4)]
    [InlineData(true, 3)]
    [InlineData(true, 3.4)]
    public void One_arc_between_two_keyways_says_nothing(bool chamfer, double size)
    {
        Shape shaft = Shaft(3.5, false, "another");
        Edge[] rim = Rim(shaft);
        Assert.Equal(2, rim.Length);
        Result<ShapeWithHistory<Shape>> one = chamfer ? shaft.Chamfer([rim[0]], size) : shaft.Fillet([rim[0]], size), both = chamfer ? shaft.Chamfer(rim, size) : shaft.Fillet(rim, size);
        Assert.DoesNotContain(one.Diagnostics.Concat(both.Diagnostics), static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        Assert.Equal((Volume(shaft) - Volume(both.Value.Shape)) / 2, Volume(shaft) - Volume(one.Value.Shape), 1e-4);
    }

    // Deeper than the keyways the blend of one arc would go on behind them into the other: refused or said
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void One_arc_blended_past_the_keyways_depth_is_not_silent(bool chamfer)
    {
        Shape shaft = Shaft(3.5, false, "another");
        Result<ShapeWithHistory<Shape>> one = chamfer ? shaft.Chamfer([Rim(shaft)[0]], 4) : shaft.Fillet([Rim(shaft)[0]], 4);
        Assert.True(!one.IsSuccess || one.Diagnostics.Any(static d => d.Severity == Severity.Warning), one.IsSuccess ? $"took {Volume(shaft) - Volume(one.Value.Shape):F4}" : "");
    }

    // A post in the keyway is left as it stands, though it breaks the floor in two
    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void A_post_in_the_keyway_changes_nothing(bool chamfer, bool round)
    {
        Shape post = Shaft(3.5, round, "post"), key = Shaft(3.5, round);
        Result<ShapeWithHistory<Shape>> made = Blend(post), without = Blend(key);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        Assert.Equal(Volume(key) - Volume(without.Value.Shape), Volume(post) - Volume(made.Value.Shape), 1e-3);

        Result<ShapeWithHistory<Shape>> Blend(Shape shaft) => chamfer ? shaft.Chamfer(Rim(shaft), 3) : shaft.Fillet(Rim(shaft), 3);
    }

    // At a slot or a flat that stops a little below the rim the arc's end is closed by a patch, and the result is 1.4 to 8 per cent short of blending first and cutting
    // afterwards: that isn't silenced, unless it's mended
    [Theory]
    [InlineData(7, 10.5, 0.5, 2.2, 2.2, 128.97246)]
    [InlineData(7, 10.5, 1.5, 2.2, 2.2, 112.67254)]
    [InlineData(7, 10.5, 1.5, 3.1, 3.1, 231.2383)]
    [InlineData(9, 30, 0.5, 0.8, 0.8, 17.538517)]
    [InlineData(9, 30, 0.5, 1.3, 0.78, 27.825204)]
    public void A_notch_whose_corner_is_patched_still_says_so(double from, double to, double down, double onTop, double onSide, double right)
    {
        Shape shaft = Solid.Cylinder(10, 20, new Frame3D(new Point3D(0, 0, 10), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape
            .Cut(Solid.Box(new Point3D(-20, from, 30 - down), new Point3D(20, to, 40)).Value.Shape).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = shaft.Chamfer([.. Rim(shaft).Select(e => onTop == onSide ? EdgeChamfer.Symmetric(e, onTop) : EdgeChamfer.Distances(e, onTop, onSide,
            shaft.AllFaces().First(f => f.AllEdges().Any(x => x.IsSame(e)) && new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane)))]);
        Assert.True(!made.IsSuccess || made.Diagnostics.Any(static d => d.Code.ToString().StartsWith("fillet.past-", StringComparison.Ordinal))
            || Math.Abs(Volume(shaft) - Volume(made.Value.Shape) - right) <= 1e-3 * right, "short, and nothing said");
    }

    // A round boss through a rib's foot breaks it in two, and a fillet wider than the boss stands out goes round behind it: 27.738 of the edge asked for, or 9.938, and both filled
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_fillet_that_goes_on_past_a_boss_into_the_rest_of_a_foot_says_so(bool longer)
    {
        Shape body = Solid.Box(new Point3D(0, 0, 0), new Point3D(60, 40, 6)).Value.Shape.Fuse(Solid.Box(new Point3D(31.6, 0, 6), new Point3D(34.8, 40, 13.9)).Value.Shape).Value.Shape
            .Fuse(Solid.Cylinder(1.2, 8, new Frame3D(new Point3D(31.3, 28.9, 6), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape;
        Edge[] feet = [.. body.AllEdges().Where(static e => e.AllVertices().ToArray() is { Length: 2 } ends && ends.All(static v => Math.Abs(v.Point.X - 31.6) + Math.Abs(v.Point.Z - 6) < 1e-6)
            && Math.Abs(ends[0].Point.Y - ends[1].Point.Y) > 5)];
        Assert.Equal(2, feet.Length);
        Edge asked = feet.OrderBy(static e => e.AllVertices().Max(static v => v.Point.Y) - e.AllVertices().Min(static v => v.Point.Y)).ToArray()[longer ? 1 : 0];
        Result<ShapeWithHistory<Shape>> made = body.Fillet([asked], 1.5);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.Contains("fills in the rest of that edge too", Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd).Message);
        Assert.Equal(18.18997, Volume(made.Value.Shape) - Volume(body), 1e-3);
        Assert.DoesNotContain(body.Fillet([asked], 1).Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }
}
