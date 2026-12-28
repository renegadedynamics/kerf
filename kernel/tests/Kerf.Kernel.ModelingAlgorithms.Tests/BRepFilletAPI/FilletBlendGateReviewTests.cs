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
}
