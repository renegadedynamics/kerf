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
    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Solid.Box(x1 - x0, y1 - y0, z1 - z0, new Frame3D(new Point3D(x0, y0, z0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    private static Edge EdgeAt(Shape shape, Point3D at) => shape.AllEdges().MinBy(e =>
    {
        var curve = new EdgeCurveAdaptor(e);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        return Enumerable.Range(0, 201).Min(i => curve.Value(first + (last - first) * i / 200).DistanceTo(at));
    });

    private static Result<ShapeWithHistory<Shape>> Blended(Shape part, string how, double size, params Point3D[] at) => how == "fillet"
        ? part.Fillet([.. at.Select(p => new EdgeFillet(EdgeAt(part, p), size))]) : part.Chamfer([.. at.Select(p => EdgeChamfer.Symmetric(EdgeAt(part, p), size))]);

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
        Assert.True(said > 0, "none built");
    }

    /// <summary>The same parts with a blend that stays clear of what stands there say nothing.</summary>
    [Theory]
    [InlineData("ledge, its own edge picked", 1.5)]
    [InlineData("lug, its own edge picked", 1.5)]
    [InlineData("ball", 0.05)]
    [InlineData("pin", 0.05)]
    public void A_blend_clear_of_what_stands_past_its_end_says_nothing(string what, double size)
    {
        (Shape body, Shape standing, (Point3D At, double Size)[] edges) = Case(what);
        Shape part = body.Fuse(standing).Value.Shape.Simplify().Value.Shape;
        Result<ShapeWithHistory<Shape>> made = part.Fillet([.. edges.Select((e, i) => new EdgeFillet(EdgeAt(part, e.At), i == 0 ? size : e.Size))]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }
}
