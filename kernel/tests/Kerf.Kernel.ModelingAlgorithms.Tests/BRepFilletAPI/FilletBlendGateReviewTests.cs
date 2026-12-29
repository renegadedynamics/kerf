// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>Review of lane GAT: what its gate on fillets of one radius and chamfers (decision 88401) still lets by, or says wrongly.</summary>
public class FilletBlendGateReviewTests
{
    // Told to go on past a face too narrow for it, which a chamfer is refused for otherwise (decision 89624)
    private static readonly ChamferOptions GoOn = new() { NarrowFaces = NarrowFaceChamfer.Continue };

    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Solid.Box(x1 - x0, y1 - y0, z1 - z0, new Frame3D(new Point3D(x0, y0, z0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    private static Edge EdgeAt(Shape shape, Point3D at) => shape.AllEdges().MinBy(e =>
    {
        var curve = new EdgeCurveAdaptor(e);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        return Enumerable.Range(0, 201).Min(i => curve.Value(first + (last - first) * i / 200).DistanceTo(at));
    });

    private static Result<ShapeWithHistory<Shape>> Blended(Shape part, string how, double size, params Point3D[] at) => Blended(part, how, size, null, at);

    private static Result<ShapeWithHistory<Shape>> Blended(Shape part, string how, double size, ChamferOptions? options, params Point3D[] at) => how == "fillet"
        ? part.Fillet([.. at.Select(p => new EdgeFillet(EdgeAt(part, p), size))]) : part.Chamfer([.. at.Select(p => EdgeChamfer.Symmetric(EdgeAt(part, p), size))], options);

    // Refused, said, or none of what stands past x = 80 gone
    private static void NothingLostInSilence(Shape body, Shape standing, Result<ShapeWithHistory<Shape>> made)
    {
        if (made.IsFailure)
        {
            Assert.Equal(FilletDiagnostics.ReachesFeature, made.Error!.Code);
            return;
        }
        double was = Volume(standing.Cut(body).Value.Shape);
        Shape left = made.Value.Shape.Cut(body).Value.Shape;
        double lost = was - (left.AllSolids().Any() ? Volume(left) : 0);
        Assert.True(lost < 1e-5 || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd), $"{lost:G4} of {was:G4} gone without a word");
    }

    /// <summary>A lug on the end face, and a second edge picked with the first, that meets it at its other end. The round corner's face there leads on to the first edge's
    /// (<c>Beyond</c>), but the lug's points are then asked of the ends of the second edge alone, so they count as taken rightly: a small lug goes whole, and what runs over a ledge isn't said.</summary>
    [Theory]
    [InlineData(0.6, 1.2, 38.4, 39.6)] // all of it goes
    [InlineData(5.15, 30.0, 20.0, 38.84)] // a ledge as wide as the part
    public void A_second_edge_at_a_corner_doesnt_hide_what_the_first_one_takes(double length, double width, double from, double to)
    {
        Shape body = Block(0, 0, 0, 80, 30, 40), lug = Block(79, 0, from, 80 + length, width, to), part = body.Fuse(lug).Value.Shape.Simplify().Value.Shape;
        NothingLostInSilence(body, lug, Blended(part, "fillet", 4, new Point3D(40, 0, 40), new Point3D(0, 15, 40)));
        NothingLostInSilence(body, lug, Blended(part, "fillet", 4, new Point3D(40, 0, 40), new Point3D(0, 0, 20)));
    }

    /// <summary>A gusset on the end face, narrower than the blend, whose slope starts at the edge's own end: up to half of it goes. Every face that changes touches the edge or its end, so
    /// nothing is asked (<c>Adjoins</c>, and <c>adjoining</c>). One that starts any lower is said.</summary>
    [Theory]
    [InlineData("fillet", "upright", 3.04)]
    [InlineData("chamfer", "level", 5.12)]
    [InlineData("fillet", "level", 5.12)]
    public void A_gusset_from_the_edges_end_isnt_cut_in_silence(string how, string way, double size)
    {
        Shape gusset = way == "upright"
            ? Face.FromWire(Wire.Polygon([new Point3D(79, 0, 26.43), new Point3D(90.94, 0, 26.43), new Point3D(80, 0, 40), new Point3D(79, 0, 40)], closed: true).Value).Value.Extrude(new Vector3D(0, 2.55, 0)).Value.Shape
            : Face.FromWire(Wire.Polygon([new Point3D(79, 0, 34.43), new Point3D(80, 0, 34.43), new Point3D(88.38, 3.77, 34.43), new Point3D(79, 3.77, 34.43)], closed: true).Value).Value.Extrude(new Vector3D(0, 0, 5.57)).Value.Shape;
        Shape body = Block(0, 0, 0, 80, 30, 40), part = body.Fuse(gusset).Value.Shape.Simplify().Value.Shape;
        NothingLostInSilence(body, gusset, Blended(part, how, size, new Point3D(40, 0, 40)));
    }

    /// <summary>A gusset on an end wall that leans 75° from square, 3.5 along it from the edge's own end. A blend of 1 meets the wall further off than it reaches along the edge's faces, and with
    /// the wall's own edges chamfered beyond the gusset that wall meets neither of those faces: only what the gusset hides leads to it (decision 95108).</summary>
    [Theory]
    [InlineData("chamfer", 0.763447)]
    [InlineData("fillet", 0.219800)]
    public void A_gusset_on_a_wall_that_leans_isnt_cut_in_silence(string how, double lost)
    {
        (double wx, double wy) = Math.SinCos(-75 * Math.PI / 180);
        (double sin, double cos) = Math.SinCos(0.3 * 165 * Math.PI / 180);
        const double deep = 3.5;
        double middle = ((deep * wy) + 14) / 2;
        Shape body = Prism(20, Corners((-60, 0), (30, 0), (30 + (14 * wx / wy), 14), (-60, 14)));
        Shape gusset = Prism(9, [.. Corners((30, 0), (30 + (4 * cos), 4 * sin), (30 + (deep * wx), deep * wy), (30 + (deep * wx / 2) - (0.3 * wy), (deep * wy / 2) + (0.3 * wx)))
            .Select(static p => new Point3D(p.X, p.Y, 11))]);
        Shape part = body.Fuse(gusset).Value.Shape.Simplify().Value.Shape;
        foreach (Point3D at in new Point3D[] { new(30 + (middle * wx / wy), middle, 20), new(30, 0, 5.5) })
        {
            part = Blended(part, "chamfer", 0.3, at).Value.Shape;
        }
        Result<ShapeWithHistory<Shape>> made = Blended(part, how, 1, new Point3D(-15, 0, 20));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Shape stands = gusset.Cut(body).Value.Shape;
        Assert.Equal(lost, Volume(stands) - Volume(stands.Intersect(made.Value.Shape).Value.Shape), 1e-4);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    /// <summary>A plain chamfer of a block's edge, whole between square ends, with nothing past them: said to go on past its own end, at the end itself. A boss
    /// tangent to a side sends the chamfer another way, which makes every face anew, so that a rib flush with the far end counts as changed and its side as one of the end's faces.</summary>
    [Theory]
    [InlineData("symmetric", 3.0)]
    [InlineData("symmetric", 1.0)]
    [InlineData("two distances", 3.0)]
    public void A_chamfer_that_ends_with_the_block_says_nothing(string how, double size)
    {
        Shape boss = Solid.Cylinder(3.6, 9, new Frame3D(new Point3D(21, 3.6, 14.7), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape part = Block(0, 0, 0, 47, 38.6, 15.7).Fuse(boss).Value.Shape.Fuse(Block(20, 30.5, 14.7, 47, 36.6, 19.8)).Value.Shape;
        Edge edge = EdgeAt(part, new Point3D(0, 19.3, 15.7));
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([how == "symmetric" ? EdgeChamfer.Symmetric(edge, size) : EdgeChamfer.Distances(edge, size, size / 2)]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(38.6 * size * size / (how == "symmetric" ? 2 : 4), Volume(part) - Volume(made.Value.Shape), 1e-5);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    private static Shape Less(Shape shape, Point3D at, Vector3D outwards)
    {
        // A box of 200 beyond the plane
        Vector3D up = outwards * (1 / outwards.Magnitude), x = up.Cross(new Vector3D(0.3, 0.5, 0.8));
        x *= 1 / x.Magnitude;
        return shape.Cut(Solid.Box(200, 200, 200, new Frame3D(at - 100 * x - 100 * up.Cross(x), new Direction3D(up), new Direction3D(x))).Value.Shape).Value.Shape;
    }

    private static Point3D[] Corners(params (double X, double Y)[] at) => [.. at.Select(static p => new Point3D(p.X, p.Y, 0))];

    private static Shape Prism(double height, params Point3D[] outline) => Face.FromWire(Wire.Polygon(outline, closed: true).Value).Value.Extrude(new Vector3D(0, 0, height)).Value.Shape;

    private static (Shape Body, Shape Standing, (Point3D At, double Size)[] Edges) Case(string what)
    {
        Shape block = Block(0, 0, 0, 80, 30, 40);
        (Point3D, double) top = (new(40, 0, 40), 4);
        switch (what)
        {
            case "ledge, its own edge picked":
                return (block, Block(79, 0, 0, 90, 30, 38), [top, (new(85, 30, 38), 0.5)]);
            case "lug, its own edge picked":
                return (block, Block(79, 0, 30, 90, 5, 38), [top, (new(90, 2, 38), 0.3)]);
            case "lug, the block's far edge picked":
                return (block, Block(79, 0, 30, 90, 5, 38), [top, (new(80, 30, 20), 1)]);
            case "gusset that comes to a point":
                return (block, Less(Less(Block(79, 0, 28, 88, 3, 40), new(80, 0, 40), new(12, 0, 8)), new(80, 0, 40), new(0, 12, 3)), [top]);
            case "ball":
                return (block, Solid.Sphere(0.43, new Frame3D(new Point3D(80, 0.43, 39.398), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape, [(new(40, 0, 40), 1.72)]);
            case "pin":
                return (block, Solid.Cylinder(0.43, 1.72, new Frame3D(new Point3D(80, 0.86, 39.269), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape, [(new(40, 0, 40), 1.72)]);
            case "plate over an inside edge, its end picked":
                return (Prism(80, Corners((0, 0), (45, 0), (45, 12), (14, 12), (14, 45), (0, 45))), Block(14.5, 9, 79, 40, 12, 86), [(new(14, 12, 40), 4), (new(45, 5, 80), 1)]);
            case "pin, an edge that meets the edge picked":
                return (block, Solid.Cylinder(0.445, 2.48, new Frame3D(new Point3D(80, 0.8, 39.555), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape, [(new(40, 0, 40), 1.16), (new(0, 0, 20), 1.16)]);
            case "lug and a hole, three edges of a corner":
                return (block.Cut(Solid.Cylinder(0.825, 8, new Frame3D(new Point3D(0, 1.58, 39.1), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape).Value.Shape, Block(0, 30, 37.52, 1.53, 30.48, 39.06),
                    [(new(0, 15, 40), 1.1), (new(0, 0, 20), 1.1), (new(40, 0, 40), 1.1)]);
            case "low lug, two of its own edges picked":
                return (block, Block(79, 0, 33, 86, 3.5, 38), [top, (new(83, 0, 33), 0.2), (new(86, 3.5, 35), 0.2)]);
            case "level lug, two of its own edges picked":
                return (block, Block(79, 2, 34, 86, 5, 40), [top, (new(83, 5, 40), 0.2), (new(86, 3, 34), 0.2)]);
            case "lug beside a round post at the edge's end":
                return (block.Fuse(Solid.Cylinder(3, 20, new Frame3D(new Point3D(80, 0, 30), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape, Block(79, 2.5, 37, 86, 6, 40), [top]);
            case "ledge beside a round post at the edge's end":
                return (block.Fuse(Solid.Cylinder(4.5, 60, new Frame3D(new Point3D(80, 0, -5), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape, Block(79, 2.5, 20, 86, 30, 40), [(new(40, 0, 40), 5)]);
            case "small edges on two lugs of a flat":
                return (Solid.Cylinder(17.2098, 30, new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape.Cut(Block(8.0887, -50, -1, 60, 50, 31)).Value.Shape,
                    Block(7.0887, -15.19069, 27.81, 8.5887, -13.57069, 30).Fuse(Block(7.0887, -15.19069, 28.8, 8.8387, -14.67069, 30)).Value.Shape,
                    [(new(-17.2098, 0, 30), 1.81), (new(8.5887, -14.38069, 27.81), 0.434), (new(8.7137, -14.67069, 28.8), 0.434)]);
            case "small edge on an inside edge's lug":
                return (Prism(80, Corners((0, 0), (60, 0), (60, 12), (14, 12), (14, 40), (0, 40))), Block(14, 8, 79, 18, 12, 84), [(new(14, 12, 40), 3), (new(14, 10, 80), 0.5)]);
            case "small edge on a ledge past a rim":
                return (Solid.Cylinder(30, 30, new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape.Cut(Block(18, -50, -1, 60, 50, 31)).Value.Shape,
                    Block(17, -24, 0, 20, -18, 30), [(new(-30, 0, 30), 4), (new(19, -18, 30), 0.2)]);
            default:
                throw new ArgumentOutOfRangeException(nameof(what));
        }
    }

    /// <summary>What an attack on the first mends found: a part of what stands past an edge's end is gone, or something is filled over it, and no face that was asked shows it. It hid behind an edge
    /// picked elsewhere on it, or on the end; in touching the edge at its very end; or in a feature that its volume showed to be right (decision 88406).</summary>
    [Theory]
    [InlineData("ledge, its own edge picked")]
    [InlineData("lug, its own edge picked")]
    [InlineData("lug, the block's far edge picked")]
    [InlineData("gusset that comes to a point")]
    [InlineData("ball")]
    [InlineData("pin")]
    [InlineData("plate over an inside edge, its end picked")]
    [InlineData("pin, an edge that meets the edge picked")]
    [InlineData("lug and a hole, three edges of a corner")]
    [InlineData("low lug, two of its own edges picked")]
    [InlineData("level lug, two of its own edges picked")]
    [InlineData("lug beside a round post at the edge's end")]
    [InlineData("ledge beside a round post at the edge's end")]
    public void What_stands_past_an_end_doesnt_hide(string what)
    {
        (Shape body, Shape standing, (Point3D At, double Size)[] edges) = Case(what);
        int said = 0;
        foreach (string foot in new[] { "sharp", "rounded" })
        {
            Shape part = body.Fuse(standing).Value.Shape.Simplify().Value.Shape;
            if (foot == "rounded")
            {
                if (what is not ("ledge, its own edge picked" or "lug, its own edge picked" or "lug, the block's far edge picked"))
                {
                    continue;
                }
                part = part.Fillet([new EdgeFillet(EdgeAt(part, what.StartsWith("ledge", StringComparison.Ordinal) ? new Point3D(80, 15, 38) : new Point3D(80, 2.5, 30)), 0.5)]).Value.Shape;
            }
            foreach (string how in new[] { "fillet", "chamfer" })
            {
                Result<ShapeWithHistory<Shape>> made = how == "fillet" ? part.Fillet([.. edges.Select(e => new EdgeFillet(EdgeAt(part, e.At), e.Size))])
                    : part.Chamfer([.. edges.Select(e => EdgeChamfer.Symmetric(EdgeAt(part, e.At), e.Size))]);
                if (made.IsFailure)
                {
                    // Some the algorithm itself can't build, which is loud too
                    continue;
                }
                Diagnostic[] warned = [.. made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.PastEdgeEnd)];
                Assert.True(warned.Length == 1, $"{foot}, {how}: {Volume(part) - Volume(made.Value.Shape):G6} gone without a word");
                // Another check says that a chamfer runs past a wall, with no advice
                Assert.True((what != "gusset that comes to a point" && !warned[0].Message.Contains("it should stop at that wall", StringComparison.Ordinal)) == warned[0].Message.Contains("A smaller", StringComparison.Ordinal), $"{foot}, {how}: {warned[0].Message}");
                said++;
            }
        }
        // The algorithm builds none of this one, with the second edge or without, and a cut would go on into the lug (88407)
        Assert.True(said > 0 || what == "lug, its own edge picked", "none built");
    }

    /// <summary>The same parts with a blend that stays clear of what stands there say nothing.</summary>
    [Theory]
    [InlineData("ledge, its own edge picked", 1.5)]
    [InlineData("lug, its own edge picked", 1.5)]
    [InlineData("ball", 0.05)]
    [InlineData("pin", 0.05)]
    [InlineData("small edge on an inside edge's lug", 3)]
    [InlineData("small edge on a ledge past a rim", 4)]
    [InlineData("lug beside a round post at the edge's end", 2)]
    [InlineData("small edges on two lugs of a flat", 1.81)]
    public void A_blend_clear_of_what_stands_past_its_end_says_nothing(string what, double size)
    {
        (Shape body, Shape standing, (Point3D At, double Size)[] edges) = Case(what);
        Shape part = body.Fuse(standing).Value.Shape.Simplify().Value.Shape;
        Result<ShapeWithHistory<Shape>> made = part.Fillet([.. edges.Select((e, i) => new EdgeFillet(EdgeAt(part, e.At), i == 0 ? size : e.Size))]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    /// <summary>A rim of a cup whose wall is thinner than the blend is cut as a region, whose tool is asked for its section (88407): a rim has no way along to leave out of it, and asking for one refused
    /// every rim cut like this. The volume is that of the section turned, up to the wall's other side.</summary>
    [Theory]
    [InlineData("fillet", 17)]
    [InlineData("chamfer", 17)]
    [InlineData("fillet", 20)]
    [InlineData("chamfer", 20)]
    public void A_rim_wider_than_its_wall_is_still_cut(string how, double radius)
    {
        Shape cup = Solid.Cylinder(20, 30, new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape
            .Cut(Solid.Cylinder(17, 30, new Frame3D(new Point3D(0, 0, 5), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blended(cup, how, 4, GoOn, new Point3D(radius, 0, 30));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
        double taken = Enumerable.Range(0, 30000).Select(static i => (i + 0.5) * 1e-4).Sum(x => 2 * Math.PI * (radius == 17 ? 17 + x : 20 - x) * (how == "fillet" ? 4 - Math.Sqrt(16 - (4 - x) * (4 - x)) : 4 - x) * 1e-4);
        Assert.Equal(taken, Volume(cup) - Volume(made.Value.Shape), 1e-3);
    }

    /// <summary>A pocket well away from the edge, whose faces the blend makes again as they were, doesn't bring out a warning that the part without it doesn't get.</summary>
    [Theory]
    [InlineData("fillet")]
    [InlineData("chamfer")]
    public void A_pocket_far_off_changes_nothing_that_is_said(string how)
    {
        Shape part = Block(0, 0, 0, 80, 30, 40).Fuse(Solid.Cylinder(3, 20, new Frame3D(new Point3D(80, 0, 30), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape, pocketed = part.Cut(Block(74, 25, 36, 77, 28, 50)).Value.Shape;
        Result<ShapeWithHistory<Shape>> plain = Blended(part, how, 5, new Point3D(20, 0, 40)), made = Blended(pocketed, how, 5, new Point3D(20, 0, 40));
        Assert.True(plain.IsSuccess && made.IsSuccess, made.Error?.Message);
        Assert.Equal(plain.Diagnostics.Select(static d => d.Code), made.Diagnostics.Select(static d => d.Code));
        Assert.Equal(Volume(part) - Volume(plain.Value.Shape), Volume(pocketed) - Volume(made.Value.Shape), 1e-5);
    }

    /// <summary>A blind hole that just touches the end face, under a round that takes some of its rim: the border on its wall lies under the round, not on it, and the hole was taken for lost.</summary>
    [Fact]
    public void A_hole_that_touches_the_end_is_cut_through_by_the_round()
    {
        Shape body = Block(0, 0, 0, 80, 60, 40), hole = Solid.Cylinder(0.825, 3, new Frame3D(new Point3D(0.825, 3.75, 39), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blended(body.Cut(hole).Value.Shape, "fillet", 6.19, new Point3D(40, 0, 40)), plain = Blended(body, "fillet", 6.19, new Point3D(40, 0, 40));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Volume(plain.Value.Shape.Cut(hole).Value.Shape), Volume(made.Value.Shape), 1e-5);
    }

    /// <summary>A pin across the end of an edge that the blend goes on to from the one picked, over a smooth join: no size keeps clear of it, so none is advised.</summary>
    [Fact]
    public void No_smaller_size_is_advised_where_the_edge_goes_on_to_the_pin()
    {
        Shape part = Block(0, 10, 0, 60, 20, 40).Fuse(Block(0, 0, 0, 50, 20, 40)).Value.Shape
            .Fuse(Solid.Cylinder(10, 40, new Frame3D(new Point3D(50, 10, 0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape
            .Fuse(Solid.Cylinder(3, 10, new Frame3D(new Point3D(60, 20, 42), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape).Value.Shape.Simplify().Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blended(part, "fillet", 4, new Point3D(20, 0, 40));
        Assert.True(made.IsFailure || made.Diagnostics.Any(), "nothing said");
        Assert.DoesNotContain(made.Diagnostics, static d => d.Message.Contains("may keep clear", StringComparison.Ordinal));
    }

    /// <summary>A small edge on a lug past the end of a large one, not meeting it: the blend cut as a region took a notch of 6 x 6 x 6 from the block and the lug's end with it, as each edge's tool was let go on
    /// past its end wherever that was behind the other's faces (decision 88407).</summary>
    [Theory]
    [InlineData("fillet")]
    [InlineData("chamfer")]
    public void One_edges_tool_isnt_let_go_on_behind_anothers_faces(string how)
    {
        Shape body = Block(0, 0, 0, 80, 30, 40), lug = how == "fillet" ? Block(79, 0.4, 36, 86, 3.5, 39.5) : Block(79, 1.5, 39, 83, 7, 40), part = body.Fuse(lug).Value.Shape.Simplify().Value.Shape;
        Edge large = EdgeAt(part, new Point3D(40, 0, 40)), small = EdgeAt(part, how == "fillet" ? new Point3D(83, 3.5, 36) : new Point3D(81.5, 7, 39));
        Result<ShapeWithHistory<Shape>> made = how == "fillet" ? part.Fillet([new EdgeFillet(large, 4), new EdgeFillet(small, 0.2)]) : part.Chamfer([EdgeChamfer.Symmetric(large, 4), EdgeChamfer.Symmetric(small, 0.2)]);
        if (made.IsFailure)
        {
            // Neither is built by the algorithm
            return;
        }
        double own = how == "fillet" ? (1 - Math.PI / 4) * 16 * 80 : 8 * 80, taken = Volume(part) - Volume(made.Value.Shape);
        Assert.InRange(taken, 0.99 * own, own + 1 + Volume(lug.Cut(body).Value.Shape));
        Assert.True(taken < own + 0.1 || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd), $"{taken - own:G4} gone without a word");
    }

    /// <summary>The foot of a boss that hangs half over a bar's end, exactly as high as the blend: its contact is the boss's own top edge, and nothing is cut. The volume is the section turned about the
    /// boss's axis, over the bar's flat (16 wide, as the boss is).</summary>
    [Theory]
    [InlineData("fillet", 0)]
    [InlineData("fillet", 90)]
    [InlineData("chamfer", 0)]
    [InlineData("chamfer", 90)]
    public void A_foot_as_high_as_the_boss_is_built(string how, double seam)
    {
        const double size = 2, radius = 8;
        double turn = seam * Math.PI / 180;
        Shape boss = Solid.Cylinder(radius, 10 + size, new Frame3D(new Point3D(40, 8, 0), Direction3D.UnitZ, new Direction3D(Math.Cos(turn), Math.Sin(turn), 0))).Value.Shape;
        Shape part = Block(0, 0, 0, 40, 16, 10).Fuse(boss).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blended(part, how, size, new Point3D(32, 8, 10));
        Assert.True(made.IsSuccess, made.Error?.Message);
        const int steps = 200000;
        double added = 0;
        for (int i = 0; i < steps; i++)
        {
            // Out from the axis r, the arc over the bar: both ways from the bar's length to its side
            double off = (i + 0.5) * size / steps, r = radius + off, high = how == "chamfer" ? size - off : size - Math.Sqrt(size * size - (size - off) * (size - off));
            added += 2 * Math.Asin(radius / r) * r * high * size / steps;
        }
        Assert.Equal(added, Volume(made.Value.Shape) - Volume(part), 1e-3);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd || d.Code == FilletDiagnostics.ReachesFeature);
    }

    /// <summary>A blend whose tool only touches a face near by, along one line: that line is left on the face, with the face whole on both sides of it. It was taken for a border the blend had cut (<c>Borders</c>),
    /// and a right result refused. A standoff in a case, as far from the wall as its own radius; a cup's rim by a rib, the same; and a pin that hangs over the part's end, touching the blend's contact.</summary>
    [Theory]
    [InlineData("standoff", "fillet", 2.05)]
    [InlineData("standoff", "chamfer", 2.05)]
    [InlineData("cup by a rib", "fillet", 2)]
    [InlineData("cup by a rib", "fillet", 3)]
    [InlineData("pin over the end", "fillet", 1)]
    [InlineData("pin over the end", "fillet", 2)]
    [InlineData("pin over the end", "fillet", 4)]
    [InlineData("pin on the side over the end", "fillet", 2)]
    public void A_line_the_tool_leaves_on_a_face_it_touches_is_no_cut(string what, string how, double size)
    {
        static Shape Rod(double x, double y, double z, double radius, double height) =>
            Solid.Cylinder(radius, height, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape body = Block(0, 0, 0, 60, 40, 30);
        (Shape part, Point3D at, double rim, double bore) = what switch
        {
            "standoff" => (Block(0, 0, 0, 60, 40, 20).Cut(Block(2, 2, 2, 58, 38, 21)).Value.Shape.Fuse(Rod(7, 7, 1.5, 2.5, 6.5)).Value.Shape.Cut(Rod(7, 7, 3, 1, 9)).Value.Shape, new Point3D(9.5, 7, 8), 2.5, 1.0),
            "cup by a rib" => (Block(0, 0, 0, 60, 40, 5).Fuse(Rod(20, 20, 4, 5, 11).Cut(Rod(20, 20, 6, 3, 20)).Value.Shape).Value.Shape.Fuse(Block(30, 0, 4, 35, 40, 25)).Value.Shape, new Point3D(25, 20, 15), 5.0, 3.0),
            "pin over the end" => (body.Fuse(Rod(58.5, size + 3, 29, 3, 8)).Value.Shape, new Point3D(20, 0, 30), 0.0, 0.0),
            _ => (body.Fuse(Solid.Cylinder(3, 8, new Frame3D(new Point3D(58.5, 1, 27 - size), -Direction3D.UnitY, Direction3D.UnitX)).Value.Shape).Value.Shape, new Point3D(20, 0, 30), 0.0, 0.0),
        };
        Result<ShapeWithHistory<Shape>> made = Blended(part, how, size, GoOn, at);
        Assert.True(made.IsSuccess, made.Error?.Message);
        // The section turned about the rim's axis, as far as the bore, or along the edge
        double Height(double x) => x >= size ? 0 : how == "fillet" ? size - Math.Sqrt(size * size - (size - x) * (size - x)) : size - x;
        double step = (rim - bore) / 30000;
        double taken = rim > 0 ? Enumerable.Range(0, 30000).Select(i => (i + 0.5) * step).Sum(x => 2 * Math.PI * (rim - x) * Height(x) * step) : (1 - Math.PI / 4) * size * size * 60;
        Assert.Equal(taken, Volume(part) - Volume(made.Value.Shape), 1e-3);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd || d.Code == FilletDiagnostics.ReachesFeature);
    }
}
