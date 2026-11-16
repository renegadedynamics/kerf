// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Limits where a wall is used up between two rims, where concave edges mix with convex ones, and a chamfer at a rim's limit, built by
/// a turned tool as a fillet there is (unit 18E; decision 1905). Each volume here is the shape's less or plus each rim's section turned
/// about the axis, by Pappus, worked out apart from the construction's own check.
/// </summary>
public class RimLimitTests
{
    // A fillet's section of radius r, a square less a quarter disc: its area, and its centroid's distance from the corner along each face
    private static double FilletArea(double r) => r * r * (1 - Math.PI / 4);

    private static double FilletOffset(double r) => r * (5.0 / 6 - Math.PI / 4) / (1 - Math.PI / 4);

    // A chamfer's section of legs d, a triangle, turned at its centroid's distance from the axis
    private static double Turned(double area, double centroid) => 2 * Math.PI * area * centroid;

    private static Edge[] Rims(Shape shape) =>
        [.. shape.AllEdges().Where(e => e.AllVertices().Length == 1 && !Tool.Degenerated(e) && new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle)];

    private static Edge Rim(Shape shape, double z, double radius) =>
        Rims(shape).First(e => Math.Abs(e.AllVertices()[0].Point.Z - z) < 1e-9 && Math.Abs(new EdgeCurveAdaptor(e).Circle().Radius - radius) < 1e-9);

    private static double Volume(Result<Built<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : null);
        return made.Value.Shape.IntegrateVolume();
    }

    // Past a face's width a chamfer is still ChFi3d's first (decision 1898), so the failure may carry what it made; it says what fits
    private static void AssertRefused(Result<Built<Shape>> made, string most)
    {
        Assert.True(made.IsFailure);
        Assert.Contains(made.Diagnostics, d => d.Code == FilletOperations.TooLarge && d.Message.Contains($"the most that fits is {most}, ", StringComparison.Ordinal));
    }

    private static Shape Cut(Shape shape, Shape tool) => shape.Cut(tool).Value.Shape;

    private static Shape Cylinder(double r, double h, double z = 0) => Solid.Cylinder(r, h, new Frame3D(new Point3D(0, 0, z), Direction3D.UnitZ)).Value.Shape;

    private static Shape Plate(double z0, double z1) => Solid.Box(new Point3D(-15, -15, z0), new Point3D(15, 15, z1)).Value.Shape;

    [Fact]
    public void A_rims_chamfer_that_uses_up_the_wall_is_built_as_its_fillet_is()
    {
        // A disc of 5 by 4: the top rim at 4 is a cone down to the bottom rim on a disc of 1; both rims at 2 share the wall. ChFi3d can't
        // build either, where the fillet's turned tool builds the fillet (decision 2523's open item)
        Shape disc = Solid.Cylinder(5, 4).Value.Shape;
        Edge top = Rim(disc, 4, 5), bottom = Rim(disc, 0, 5);
        double one = Math.PI * 100 - Turned(8, 11.0 / 3), two = Math.PI * 100 - 2 * Turned(2, 13.0 / 3);
        foreach (double d in new[] { 4 - 5e-8, 4 - 1e-9, 4, 4 + 1e-9, 4 + 5e-8 })
        {
            Assert.Equal(one, Volume(disc.Chamfer([top], d)), 1e-6);
        }
        foreach (double d in new[] { 2 - 1e-9, 2, 2 + 1e-9 })
        {
            Assert.Equal(two, Volume(disc.Chamfer([top, bottom], d)), 1e-6);
        }

        // Past it, still refused, saying the limit
        AssertRefused(disc.Chamfer([top], 4 + 1e-6), "4");
        AssertRefused(disc.Chamfer([top, bottom], 2 + 1e-6), "2");
    }

    [Fact]
    public void Two_rims_using_up_a_cylinder_leave_a_bicone()
    {
        // A cylinder of 5 by 10 with both rims chamfered 5: two cones of 5 by 5, base to base; of 8 by 10 at 5, a core of 3 between two cones
        Shape tall = Solid.Cylinder(5, 10).Value.Shape;
        foreach (double d in new[] { 5 - 1e-9, 5, 5 + 1e-9 })
        {
            Result<Built<Shape>> bicone = tall.Chamfer(Rims(tall), d);
            Assert.Equal(2 * Math.PI * 25 * 5 / 3, Volume(bicone), 1e-6);
            Assert.Equal(2, bicone.Value.Shape.AllFaces().Length);
        }
        Shape wide = Solid.Cylinder(8, 10).Value.Shape;
        Assert.Equal(Math.PI * 640 - 2 * Turned(12.5, 19.0 / 3), Volume(wide.Chamfer(Rims(wide), 5)), 1e-6);
        AssertRefused(wide.Chamfer(Rims(wide), 5 + 1e-6), "5");
    }

    [Fact]
    public void A_holes_rims_are_chamfered_where_they_use_up_its_wall()
    {
        // A plate 30 by 30 by 10 with a hole of 5 through it: both rims at 5, and the top rim alone at 10
        Shape plate = Cut(Plate(0, 10), Cylinder(5, 10));
        double holed = 9000 - 250 * Math.PI;
        Assert.Equal(holed - 2 * Turned(12.5, 20.0 / 3), Volume(plate.Chamfer(Rims(plate), 5)), 1e-6);
        Assert.Equal(holed - Turned(50, 25.0 / 3), Volume(plate.Chamfer([Rim(plate, 10, 5)], 10)), 1e-6);
        Assert.Equal(holed - Turned(50, 25.0 / 3), Volume(plate.Chamfer([Rim(plate, 10, 5)], 10 - 1e-9)), 1e-6);
        AssertRefused(plate.Chamfer(Rims(plate), 5 + 1e-6), "5");
    }

    [Fact]
    public void A_convex_rim_and_a_concave_one_sharing_a_wall_are_built_together()
    {
        // A blind hole of 4, 6 deep: its top rim is convex and its floor's concave, so one tool is cut and the other added
        Shape blind = Cut(Plate(0, 10), Cylinder(4, 6, 4));
        double holed = 9000 - 96 * Math.PI;
        Edge top = Rim(blind, 10, 4), floor = Rim(blind, 4, 4);
        double fillet = holed - Turned(FilletArea(3), 4 + FilletOffset(3)) + Turned(FilletArea(3), 4 - FilletOffset(3));
        double chamfer = holed - Turned(4.5, 5) + Turned(4.5, 3);
        foreach (double d in new[] { 3 - 1e-9, 3, 3 + 1e-9 })
        {
            Assert.Equal(fillet, Volume(blind.Fillet([top, floor], d)), 1e-6);
            Assert.Equal(chamfer, Volume(blind.Chamfer([top, floor], d)), 1e-6);
        }
        Assert.True(blind.Fillet([top, floor], 3 + 1e-6).IsFailure);
        AssertRefused(blind.Chamfer([top, floor], 3 + 1e-6), "3");

        // A boss of 5, 8 tall, on a plate: its top rim convex, its root concave
        Shape boss = Plate(0, 6).Fuse(Cylinder(5, 8, 6)).Value.Shape;
        double bossed = 5400 + 200 * Math.PI;
        Edge rim = Rim(boss, 14, 5), root = Rim(boss, 6, 5);
        Assert.Equal(bossed - Turned(FilletArea(4), 5 - FilletOffset(4)) + Turned(FilletArea(4), 5 + FilletOffset(4)), Volume(boss.Fillet([rim, root], 4)), 1e-6);
        Assert.Equal(bossed - Turned(8, 11.0 / 3) + Turned(8, 19.0 / 3), Volume(boss.Chamfer([rim, root], 4)), 1e-6);
        Assert.Equal(bossed + Turned(32, 23.0 / 3), Volume(boss.Chamfer([root], 8)), 1e-6);
        AssertRefused(boss.Chamfer([rim, root], 4 + 1e-6), "4");
    }

    [Fact]
    public void Rims_mixed_with_straight_edges_are_rounded_rims_first()
    {
        // Every edge of a plate 30 by 30 by 10 with a hole of 5 through it, at 5: the plate's edges use up its sides, the rims the hole's
        // wall. Rounded as one it failed; the rims by their tool, then the rest, is the plate as a rounded slab less the hole and the rims
        Shape plate = Cut(Plate(0, 10), Cylinder(5, 10));
        Edge[] edges = [.. plate.AllEdges().Where(e => plate.AllFaces().Count(f => f.AllEdges().Any(x => x.IsSame(e))) == 2)];
        double slab = 4000 + 80 * Math.PI * 25 / 2 + 4.0 / 3 * Math.PI * 125;
        Assert.Equal(slab - 250 * Math.PI - 2 * Turned(FilletArea(5), 5 + FilletOffset(5)), Volume(plate.Fillet(edges, 5)), 1e-6);
    }

    // An L 20 by 20, its arms 6 wide, 8 tall
    private static Shape L()
    {
        var outline = new MakePolygon();
        foreach ((double x, double y) in new[] { (0.0, 0.0), (20.0, 0.0), (20.0, 6.0), (6.0, 6.0), (6.0, 20.0), (0.0, 20.0) })
        {
            outline.Add(new Point3D(x, y, 0));
        }
        outline.Close();
        return new ApiMakePrism(new MakeFace(outline.Wire()).Face(), new Vector3D(0, 0, 8)).Shape();
    }

    [Fact]
    public void Concave_and_convex_straight_edges_at_a_limit_are_built_together()
    {
        // The L's upright edges at 3 use up its arms' ends: five convex corners less one concave, each a section by 8
        Shape l = L();
        Edge[] upright = [.. l.AllEdges().Where(e => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) > 1e-9)];
        foreach (double d in new[] { 3 - 1e-9, 3, 3 + 1e-9 })
        {
            Assert.Equal(1632 - 4 * FilletArea(3) * 8, Volume(l.Fillet(upright, d)), 1e-6);
            Assert.Equal(1632 - 4 * 4.5 * 8, Volume(l.Chamfer(upright, d)), 1e-6);
        }
    }

    // The L's top loop rounded to r, by layers (as FilletLimitSweepTests does): at each depth the plan inset by a width, with a mitre's
    // corner at each of its five convex corners and an arc round the re-entrant one, where the ball pivots
    private static double LTopLoop(double r)
    {
        double removed = 0;
        const int Steps = 20000;
        for (int i = 0; i < Steps; i++)
        {
            double angle = (i + 0.5) / Steps * Math.PI / 2;
            double w = r * (1 - Math.Sin(angle));
            removed += (80 * w - 5 * w * w + Math.PI / 4 * w * w) * r * Math.Sin(angle) * (Math.PI / 2) / Steps;
        }
        return 204 * 8 - removed;
    }

    private static Edge[] TopLoop(Shape shape) => [.. shape.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 8) < 1e-9))];

    [Fact]
    public void Round_a_re_entrant_corner_the_ball_pivots_where_ChFi3d_mitres()
    {
        // ChFi3d carries the two cylinders past the L's inner corner until they meet: valid, and 1615.215 at 1 where the plan inset
        // gives 1615.236. Kerf's construction pivots the ball there and is right; it isn't called in ChFi3d's place yet, as it costs
        // some twenty times the bytes (decision 32104). This records both
        Shape l = L();
        Assert.Equal(1615.215334, Volume(l.Fillet(TopLoop(l), 1)), 1e-6);
        foreach (double r in new[] { 0.5, 1, 2, 2.99 })
        {
            FilletSpec[] specs = [.. TopLoop(l).Select(e => new FilletSpec(e, r))];
            EngineOutcome pivoted = FilletLimits.PivotsInstead(l, specs, FilletOptions.Default)!.Value;
            Shape made = pivoted.Shape();
            Assert.Equal(LTopLoop(r), made.IntegrateVolume(), 1e-6);
            Assert.Contains(made.AllFaces(), f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Torus);
        }
    }

    [Fact]
    public void An_arm_of_a_face_that_isnt_four_sided_is_a_width()
    {
        // The L's top loop: its arms are 6 wide, so 3 is the most, not the 8 of its sides; at it, within tolerance either way, the top
        // is used up and the ball pivots at the inner corner; past it, refused
        Shape l = L();
        Edge[] top = TopLoop(l);
        AssertRefused(l.Fillet(top, 8), "3");
        AssertRefused(l.Chamfer(top, 8), "3");
        AssertRefused(l.Fillet(top, 3 + 1e-6), "3");
        foreach (double d in new[] { 3 - 1e-9, 3, 3 + 1e-9 })
        {
            Assert.Equal(LTopLoop(3), Volume(l.Fillet(top, d)), 1e-6);

            // A chamfer there has no construction yet, and ChFi3d isn't asked
            Result<Built<Shape>> chamfer = l.Chamfer(top, d);
            Assert.Equal(FilletOperations.TooLarge, chamfer.Error!.Code);
            Assert.Contains("uses up the whole width of a face", chamfer.Error.Message, StringComparison.Ordinal);
        }
    }
}
