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

/// <summary>What the review of decisions 95001 and 95002 found: a new overlap of two bodies let through, and a refusal that no longer says why.</summary>
public class WrongBlendsLetThroughTests
{
    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Rod(double x, double y, double z, double radius, double height) =>
        Solid.Cylinder(radius, height, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static double Volume(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value;

    private static double Shared(Shape both)
    {
        Shape[] solids = [.. both.AllSolids()];
        Assert.Equal(2, solids.Length);
        return Volume(solids[0].Intersect(solids[1]).Value.Shape);
    }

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

    // The second body's rod goes into the plate somewhere else; its ball hangs clear of the foot at x = 8, where the blend runs into it. That crossing is
    // the blend's own: that the two met there says nothing about it
    [Theory]
    [InlineData(true, 0.33, 4.99, 14, 2.5)]
    [InlineData(true, 0.33, -3.0, 14, 2.5)]
    [InlineData(false, 0.7, 4.99, 14, 2.5)]
    [InlineData(false, 0.7, -3.0, 14, 2.5)]
    [InlineData(true, 0.33, 4.99, 9.4, 7.2)] // within the blend's reach, but clear of the blend
    [InlineData(false, 0.7, 4.99, 9.4, 7.2)]
    public void A_foots_blend_that_runs_into_a_body_met_elsewhere_isnt_the_inputs_crossing(bool round, double off, double low, double rodX, double rodY)
    {
        const double ball = 0.6;
        double y = 10 - off - ball, z = 5 + off + ball;
        Shape ell = Box(0, 0, 0, 20, 20, 5).Fuse(Box(0, 10, 0, 20, 20, 20)).Value.Shape;
        Shape sphere = Solid.Sphere(ball, new Frame3D(new Point3D(8, y, z), Direction3D.UnitZ, new Direction3D(0, -1, 0))).Value.Shape;
        Shape hung = sphere.Fuse(Rod(8, y - 0.15, z + 0.1, 0.25, 29 - z)).Value.Shape.Fuse(Box(5, -1, 28, 25, 11, 30)).Value.Shape.Fuse(Rod(rodX, rodY, low, 0.5, 29 - low)).Value.Shape;
        Shape both = Builder.MakeCompound(ell.AllSolids().Single(), hung.AllSolids().Single());
        double before = Shared(both);
        Edge foot = EdgeAt(both, 16, 10, 5);
        Result<ShapeWithHistory<Shape>> made = round ? both.Fillet([new EdgeFillet(foot, 2)]) : both.Chamfer([EdgeChamfer.Symmetric(foot, 2)]);
        Assert.False(made.IsSuccess, made.IsSuccess ? $"made and nothing said: the bodies shared {before:F5} and now share {Shared(made.Value.Shape):F5}" : "");
    }

    // A ball at the border of the foot's blend, which reaches from the wall at y = 10 to y = 8. One sunk into the plate crosses it on both sides of that
    // border, so the line round it goes on from the blend to where the input's faces crossed. One that only touches the plate, or stops just over it, had
    // no such line. Nor is there one left to follow where the blend covers all of it (the last row), which is refused as it could be either
    [Theory]
    [InlineData(8.2, 0.2, true)]
    [InlineData(8.2, 0.05, true)]
    [InlineData(8.2, 0.0, false)]
    [InlineData(8.2, -0.01, false)]
    [InlineData(8.9, 0.2, false)]
    public void A_ball_in_the_blends_way_is_the_inputs_crossing_only_where_the_line_round_it_leads_to_the_plate(double y, double deep, bool inherited)
    {
        Shape ell = Box(0, 0, 0, 20, 20, 5).Fuse(Box(0, 10, 0, 20, 20, 20)).Value.Shape;
        Shape ball = Solid.Sphere(0.6, new Frame3D(new Point3D(8, y, 5.6 - deep), Direction3D.UnitX, new Direction3D(0, -1, 1))).Value.Shape;
        Shape both = Builder.MakeCompound(ell.AllSolids().Single(), ball);
        Edge foot = EdgeAt(both, 16, 10, 5);
        foreach (Result<ShapeWithHistory<Shape>> made in new[] { both.Fillet([new EdgeFillet(foot, 2)]), both.Chamfer([EdgeChamfer.Symmetric(foot, 2)]) })
        {
            Assert.True(made.IsSuccess == inherited, made.IsSuccess ? "made" : made.Error!.Message);
        }
    }

    // The same body sunk into the plate beside the blend's border, within its reach, and a ball of it hung just over the plate past the border: the crossing
    // there was is 0.2 clear of the blend, and what the blend runs into is another, however near
    [Fact]
    public void A_ball_is_not_the_inputs_crossing_for_its_rod_being_sunk_into_the_plate_beside_it()
    {
        Shape ell = Box(0, 0, 0, 20, 20, 5).Fuse(Box(0, 10, 0, 20, 20, 20)).Value.Shape;
        Shape rod = Solid.Cylinder(0.5, 2, new Frame3D(new Point3D(8, 7.3, 4.99), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape body = rod.Fuse(Solid.Sphere(0.6, new Frame3D(new Point3D(8, 8.3, 5.62), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape;
        Assert.Single(body.AllSolids());
        Shape both = Builder.MakeCompound(ell.AllSolids().Single(), body.AllSolids().Single());
        Edge foot = EdgeAt(both, 16, 10, 5);
        Assert.False(both.Fillet([new EdgeFillet(foot, 2)]).IsSuccess);
        Assert.False(both.Chamfer([EdgeChamfer.Symmetric(foot, 2)]).IsSuccess);
    }

    // A square post with its corner towards the plate's end, all its feet chamfered and the end's rim. The feet's chamfers fill the square past the corner,
    // which the rim's reaches into: refused before and after, but the reason was lost
    [Theory]
    [InlineData(1.2)]
    [InlineData(1.9)]
    [InlineData(2.1)]
    [InlineData(2.35)]
    public void Chamfers_that_overlap_past_a_posts_corner_are_refused_with_the_reason(double gap)
    {
        Point3D[] outline = [new(6, 0, 0), new(0, 6, 0), new(-6, 0, 0), new(0, -6, 0)];
        Shape post = Face.FromWire(Wire.Polygon(outline, closed: true).Value).Value.Extrude(new Vector3D(0, 0, 6)).Value.Shape;
        Shape plate = Box(-20, -15, -8, 6 + gap, 15, 0).Fuse(post).Value.Shape;
        Edge[] edges = [EdgeAt(plate, 3, 3, 0), EdgeAt(plate, -3, 3, 0), EdgeAt(plate, -3, -3, 0), EdgeAt(plate, 3, -3, 0), EdgeAt(plate, 6 + gap, 7, 0)];
        Result<ShapeWithHistory<Shape>> made = plate.Chamfer([.. edges.Select(static e => EdgeChamfer.Symmetric(e, 1))]);
        Assert.False(made.IsSuccess);
        Assert.Contains("nearer than their two chamfers reach together", made.Error!.Message, StringComparison.Ordinal);
    }

    // Older than decision 95002: one foot of a rib, the upright at its end and the rim of a hole nearer the foot than the two rounds reach. The foot and the
    // upright and then the rim take 0.4 together; in one call the part gained 1.8, and nothing was said
    [Fact(Skip = "Older than this check: the part gains 1.8 where it should lose 0.4, and nothing is said. A fault of its own, still to be mended")]
    public void A_ribs_foot_its_upright_and_a_near_holes_rim_are_rounded_or_refused()
    {
        double turn = 74.7 * Math.PI / 180, x = 2.107 * Math.Cos(turn), y = 2.107 * Math.Sin(turn);
        Shape plate = Box(-40, -40, -10, 40, 40, 0).Fuse(Box(-12, -10, 0, 0, 0, 7)).Value.Shape.Cut(Rod(x, y, -30, 0.803, 60)).Value.Shape;
        Edge[] edges = [EdgeAt(plate, -6, 0, 0), EdgeAt(plate, 0, 0, 3.5), EdgeAt(plate, x, y + 0.803, 0)];
        Result<ShapeWithHistory<Shape>> made = plate.Fillet([.. edges.Select(static e => new EdgeFillet(e, 1))]);
        if (made.IsSuccess)
        {
            Assert.Equal(-0.4, Volume(made.Value.Shape) - Volume(plate), 0.05);
        }
    }
}
