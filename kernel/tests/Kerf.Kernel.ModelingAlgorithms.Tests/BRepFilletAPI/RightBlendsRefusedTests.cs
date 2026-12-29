// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Fillets and chamfers that were built right before decisions 88711, 88712 and 88401 and were refused after: the smallest shapes found for each of
/// the reasons. Volumes are by hand but for the nut's, which follows from smaller radii.
/// </summary>
public class RightBlendsRefusedTests
{
    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Rod(double x, double y, double z, double radius, double height) =>
        Solid.Cylinder(radius, height, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static Shape Ell() => Box(0, 0, 0, 20, 20, 5).Fuse(Box(0, 10, 0, 20, 20, 20)).Value.Shape;

    private static double Volume(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-11 }).Value;

    private static Edge EdgeAt(Shape shape, double x, double y, double z)
    {
        var at = new Point3D(x, y, z);
        return Assert.Single(shape.AllEdges(), e =>
        {
            var curve = new EdgeCurveAdaptor(e);
            double a = curve.FirstParameter(), b = curve.LastParameter();
            return Enumerable.Range(0, 1001).Any(i => curve.Value(a + (b - a) * i / 1000).DistanceTo(at) < 0.02);
        });
    }

    private static double Added(Shape shape, Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : $"{made.Error!.Code}: {made.Error.Message}");
        return Volume(made.Value.Shape) - Volume(shape);
    }

    // Two bodies of a compound that overlap already, the material the blend adds reaching further into the other one (bug28626_case1_shapes)
    [Fact]
    public void A_foot_is_rounded_where_another_body_overlaps_it()
    {
        Shape both = Builder.MakeCompound(Ell(), Box(8, -30, -30, 12, 30, 30));
        Assert.Equal((1 - Math.PI / 4) * 4 * 20, Added(both, both.Fillet([new EdgeFillet(EdgeAt(both, 5, 10, 5), 2)])), 1e-6);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(2.0)]
    [InlineData(3.0)]
    public void A_foot_is_chamfered_where_a_rod_overlaps_it(double size)
    {
        Shape both = Builder.MakeCompound(Ell(), Rod(10, 5, -30, 6, 60));
        Assert.Equal(size * size / 2 * 20, Added(both, both.Chamfer([EdgeChamfer.Symmetric(EdgeAt(both, 2, 10, 5), size)])), 1e-6);
    }

    // A body with no solid, and a sheet that crosses it already (BUC60912_sec_slow)
    [Fact]
    public void An_open_tube_is_rounded_where_a_sheet_crosses_it()
    {
        Shape tube = Wire.Polygon([new(0, 0, 0), new(0, 10, 0), new(0, 10, 10), new(0, 0, 10)], closed: true).Value.Extrude(new Vector3D(20, 0, 0)).Value.Shape;
        Edge line = Edge.FromCurve(BSplineCurve3D.Interpolate([new Point3D(10, -30, -30), new Point3D(10.4, 0, -30), new Point3D(10, 30, -30)]).Value).Value;
        Shape sheet = Wire.FromEdgesInAnyOrder([line]).Value.Extrude(new Vector3D(0, 0, 60)).Value.Shape;
        Shape both = Builder.MakeCompound(tube, sheet);
        Result<ShapeWithHistory<Shape>> made = both.Fillet([new EdgeFillet(EdgeAt(both, 5, 0, 10), 2)]);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : $"{made.Error!.Code}: {made.Error.Message}");
        Assert.Equal(-(4 - Math.PI) * 20, made.Value.Shape.IntegrateArea().Value - both.IntegrateArea().Value, 1e-6);
    }

    // The foot's chamfer ends at the chamfer of the rib's corner, before it comes to the hole's: what each takes alone (P18 dovetail)
    [Theory]
    [InlineData(0.95)] // passes: under half of the 2 between them
    [InlineData(1.01)]
    [InlineData(1.03)]
    [InlineData(1.1)]
    public void A_ribs_foot_and_a_holes_rim_level_with_its_end_are_chamfered(double size)
    {
        Shape plate = Box(0, 0, 0, 40, 30, 10).Fuse(Box(5, 0, 9, 15, 10, 16)).Value.Shape.Cut(Rod(19, 10, -1, 2, 12)).Value.Shape;
        Edge[] edges = [EdgeAt(plate, 15, 5, 10), EdgeAt(plate, 10, 10, 10), EdgeAt(plate, 15, 10, 13), EdgeAt(plate, 17, 10, 10)];
        double square = size * size, cube = square * size;
        Assert.Equal(7 * square - cube / 3 - Math.PI * (2 * square + cube / 3), Added(plate, plate.Chamfer([.. edges.Select(e => EdgeChamfer.Symmetric(e, size))])), 1e-6);
    }

    // The far one of two edges of a slot's floor that meet at 120 degrees: its round ends in the mitre between them, before the foot's (P288 hexnut)
    [Theory]
    [InlineData(0.6)] // passes
    [InlineData(1.03)]
    [InlineData(1.2)]
    public void The_floor_of_a_slot_across_a_hexagons_corners_is_rounded(double radius)
    {
        double root = Math.Sqrt(3), corner = 18 - 1.5 / root;
        Point3D[] outline = [new(18, 0, 0), new(9, 9 * root, 0), new(-9, 9 * root, 0), new(-18, 0, 0), new(-9, -9 * root, 0), new(9, -9 * root, 0)];
        Shape nut = Face.FromWire(Wire.Polygon(outline, closed: true).Value).Value.Extrude(new Vector3D(0, 0, 8)).Value.Shape.Cut(Box(-30, -1.5, 5, 30, 1.5, 9)).Value.Shape;
        Edge[] edges = [EdgeAt(nut, (18 + corner) / 2, 0.75, 5), EdgeAt(nut, (18 + corner) / 2, -0.75, 5), EdgeAt(nut, 8, 1.5, 5), EdgeAt(nut, corner, 1.5, 7)];
        double At(double r) => Added(nut, nut.Fillet([.. edges.Select(e => new EdgeFillet(e, r))]));

        // Every edge is straight and every face flat: the volume goes by r^2 along the edges and r^3 at the corners
        double small = At(0.4) / 0.16, large = At(0.8) / 0.64;
        Assert.Equal((small + (large - small) * (radius - 0.4) / 0.4) * radius * radius, At(radius), 1e-5);
    }

    // A flat 0.6 wide beside the edge, and then one a few degrees off it, which the ball comes to rest on (RCF's sweeps of ridges). By the section: the round
    // between the wall and the second flat, and the sliver between the two flats on the way
    [Theory]
    [InlineData(-4.5)]
    [InlineData(-2.5)]
    [InlineData(2.5)]
    [InlineData(4.5)]
    public void An_edge_beside_a_flat_that_bends_a_little_is_rounded_over_the_bend(double degrees)
    {
        double slope = Math.Tan(degrees * Math.PI / 180), end = 10 + 39.4 * slope;

        // The edge at x = 0, convex; and the same flats at the foot of a wall there, concave
        Point3D[] top = [new(0, 0, 0), new(40, 0, 0), new(40, 0, end), new(0.6, 0, 10), new(0, 0, 10)];
        Point3D[] foot = [new(-10, 0, 0), new(40, 0, 0), new(40, 0, end), new(0.6, 0, 10), new(0, 0, 10), new(0, 0, 30), new(-10, 0, 30)];
        foreach ((Point3D[] outline, int turn) in new[] { (top, -1), (foot, 1) })
        {
            Shape bar = Face.FromWire(Wire.Polygon(outline, closed: true).Value).Value.Extrude(new Vector3D(0, 30, 0)).Value.Shape;
            double angle = Math.PI / 2 - turn * degrees * Math.PI / 180; // the wedge's, between the wall and the second flat
            double section = 4 * (1 / Math.Tan(angle / 2) - (Math.PI - angle) / 2) - turn * 0.18 * slope;
            Assert.Equal(turn * section * 30, Added(bar, bar.Fillet([new EdgeFillet(EdgeAt(bar, 0, 15, 10), 2)])), 1e-6);
            Result<ShapeWithHistory<Shape>> flat = bar.Chamfer([EdgeChamfer.Symmetric(EdgeAt(bar, 0, 15, 10), 2)]);
            Assert.True(flat.IsSuccess, flat.IsSuccess ? "" : $"{flat.Error!.Code}: {flat.Error.Message}");
        }
    }

    // A shaft on a base that slopes in by 5 degrees: the slope is no foot of something standing, but part of the side the ball rolls up. By Pappus: the
    // round of a plain shaft's rim, and the base's ring of a triangle past the shaft
    [Fact]
    public void A_shafts_rim_is_rounded_over_its_slightly_sloping_base()
    {
        const double high = 0.54;
        double wide = high * Math.Tan(5 * Math.PI / 180);
        Point3D[] outline = [new(0, 0, 0), new(20 + wide, 0, 0), new(20, 0, high), new(20, 0, 1.2), new(28, 0, 1.2), new(28, 0, 30), new(0, 0, 30)];
        Shape shaft = Face.FromWire(Wire.Polygon(outline, closed: true).Value).Value.Revolve(new Axis3D(Point3D.Origin, Direction3D.UnitZ)).Value.Shape;
        double plain = 2 * Math.PI * (19.5 - 19 * Math.PI / 4 - 1.0 / 3), ring = 2 * Math.PI * (wide * high / 2) * (20 + wide / 3);
        Assert.Equal(-(plain + ring), Added(shaft, shaft.Fillet([new EdgeFillet(EdgeAt(shaft, -20 - wide, 0, 0), 1)])), 1e-5);
    }
}
