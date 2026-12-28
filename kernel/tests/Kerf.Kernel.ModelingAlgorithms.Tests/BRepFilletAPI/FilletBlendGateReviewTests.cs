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

    /// <summary>A gusset on the end face, flush with the wall beside the edge, whose slope starts at the edge's own end: up to a quarter of it goes with the edge's
    /// corner. Every face that changes touches the edge or its end, so nothing is asked (<c>Adjoins</c>, and <c>adjoining</c>).</summary>
    [Theory]
    [InlineData("fillet", 5.0, 10.0, 3.3, 3.5)]
    [InlineData("chamfer", 5.0, 10.0, 3.3, 3.5)]
    [InlineData("fillet", 5.0, 12.0, 15.0, 5.0)]
    [InlineData("chamfer", 5.0, 12.0, 15.0, 5.0)]
    public void A_gusset_from_the_edges_end_isnt_cut_in_silence(string how, double width, double length, double height, double size)
    {
        Shape gusset = Face.FromWire(Wire.Polygon([new Point3D(79, 0, 40 - height), new Point3D(80 + length, 0, 40 - height), new Point3D(80, 0, 40), new Point3D(79, 0, 40)], closed: true).Value)
            .Value.Extrude(new Vector3D(0, width, 0)).Value.Shape;
        Shape body = Block(0, 0, 0, 80, 30, 40), part = body.Fuse(gusset).Value.Shape.Simplify().Value.Shape;
        Edge edge = EdgeAt(part, new Point3D(40, 0, 40));
        Result<ShapeWithHistory<Shape>> made = how == "fillet" ? part.Fillet([new EdgeFillet(edge, size)]) : part.Chamfer([EdgeChamfer.Symmetric(edge, size)]);
        if (made.IsFailure)
        {
            Assert.Equal(FilletDiagnostics.ReachesFeature, made.Error!.Code);
            return;
        }
        double lost = width * length * height / 2 - Volume(made.Value.Shape.Cut(body).Value.Shape);
        Assert.True(lost < 1e-5 || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd), $"{lost:G4} of the gusset's {width * length * height / 2:G4} gone without a word");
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
