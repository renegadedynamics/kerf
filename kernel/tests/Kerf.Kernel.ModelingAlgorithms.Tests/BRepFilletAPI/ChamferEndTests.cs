// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// A chamfer stops at its picked edge's end (the owner's ruling; decision 87801): where the edge ends at a wall standing on one of
/// its faces, at that wall's plane. Each volume is the chamfer's own prism, cut by the planes at its two ends.
/// </summary>
public class ChamferEndTests
{
    private static readonly BooleanOptions Merged = new() { Simplify = true };

    private static Shape Along(Vector3D way, params Point3D[] outline) =>
        Face.FromWire(Wire.Polygon(outline, closed: true).Value, planarOnly: true).Value.Extrude(way).Value.Shape;

    // Outlines in yz drawn out along x, and in xz along y
    private static Shape AlongX(double from, double to, params (double Y, double Z)[] outline) =>
        Along(new Vector3D(to - from, 0, 0), [.. outline.Select(p => new Point3D(from, p.Y, p.Z))]);

    private static Shape AlongY(double from, double to, params (double X, double Z)[] outline) =>
        Along(new Vector3D(0, to - from, 0), [.. outline.Select(p => new Point3D(p.X, from, p.Z))]);

    private static Shape Fused(Shape one, Shape other) => BooleanOperations.Fuse([one], [other], Merged).Value.Shape;

    private static Shape Less(Shape one, params Shape[] others) => BooleanOperations.Cut([one], others, Merged).Value.Shape;

    private static Shape Shared(Shape one, Shape other) => BooleanOperations.Intersect([one], [other], Merged).Value.Shape;

    private static Edge EdgeAt(Shape shape, Point3D a, Point3D b) => shape.AllEdges().Single(e =>
        e.AllVertices() is { Length: 2 } ends && ((ends[0].Point.DistanceTo(a) < 1e-6 && ends[1].Point.DistanceTo(b) < 1e-6)
                                                  || (ends[0].Point.DistanceTo(b) < 1e-6 && ends[1].Point.DistanceTo(a) < 1e-6)));

    // A block 10 high to x = 10, its top running on from there to x = 15 at a slope, its front (y = 0 at z = 10) leaning; and an
    // upright on the level part, its front and the side the sloping edge ends at leaning too. In a pocket, all of it is a hollow
    private static Shape Stepped(bool pocket, double slope, double front, double uprightFront, double side)
    {
        Shape block = Shared(AlongX(0, 15, (-10 * front, 0), (15, 0), (15, 20), (10 * front, 20)),
                             AlongY(-30, 30, (0, 0), (15, 0), (15, 10 + 5 * slope), (10, 10), (0, 10)));
        Shape upright = Shared(AlongX(-1, 25, (0, 10), (15, 10), (15, 20), (10 * uprightFront, 20)),
                               AlongY(-30, 30, (0, 10), (10, 10), (10 + 10 * side, 20), (0, 20)));
        Shape body = Fused(block, upright);
        Shape around = Solid.Box(new Point3D(-5, -10, -5), new Point3D(15, 20, 30)).Value.Shape;
        return pocket ? Less(around, body) : body;
    }

    // The prism with this section between two planes: its area times the length of the line through its centroid
    private static double Prism(Point3D start, Point3D end, Vector3D topOut, Vector3D frontOut, double onTop, double onFront, Vector3D atStart, Vector3D atEnd)
    {
        Vector3D along = new Vector3D(start, end).Normalized();
        Vector3D top = along.Cross(topOut).Normalized(), down = along.Cross(frontOut).Normalized();
        top = (top.Dot(frontOut) > 0 ? top.Reversed() : top).Multiplied(onTop);
        down = (down.Dot(topOut) > 0 ? down.Reversed() : down).Multiplied(onFront);
        Vector3D centroid = top.Added(down).Multiplied(1 / 3.0);
        double from = -centroid.Dot(atStart) / along.Dot(atStart), to = start.DistanceTo(end) - (centroid.Dot(atEnd) / along.Dot(atEnd));
        return top.Cross(down).Magnitude / 2 * (to - from);
    }

    private static double Changed(Shape shape, Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(new Kerf.Engine.Healing.Checks.Analyzer(made.Value.Shape).IsValid());
        return made.Value.Shape.IntegrateVolume().Value - shape.IntegrateVolume().Value;
    }

    public static TheoryData<bool, double, double, double, double> Walls
    {
        get
        {
            var data = new TheoryData<bool, double, double, double, double>();
            foreach (bool pocket in new[] { false, true })
            {
                foreach (double slope in new[] { -1, -0.3, 0.3 })
                {
                    foreach ((double front, double uprightFront, double side) in new[]
                             {
                                 (0.0, 0.0, 0.0), (0, 0, 0.3), (0, 0, -0.3), (0.3, 0.3, 0.3), (-0.3, 0, 0.3), (0, 0.3, 0), // the upright's side alone is a wall
                                 (0, -0.3, 0.3), (0.3, 0, -0.3), (0.3, -0.3, 0), (0.3, -0.3, -0.3), (0.3, -0.3, 0.3),      // its overhanging front is too
                             })
                    {
                        data.Add(pocket, slope, front, uprightFront, side);
                    }
                }
            }
            return data;
        }
    }

    [Theory]
    [MemberData(nameof(Walls))]
    public void A_chamfer_stops_at_the_wall_its_edge_ends_at(bool pocket, double slope, double front, double uprightFront, double side)
    {
        Shape body = Stepped(pocket, slope, front, uprightFront, side);
        Point3D at = new(10, 0, 10), end = new(15, 5 * slope * front, 10 + 5 * slope);
        Vector3D top = new Vector3D(-slope, 0, 1).Normalized(), out_ = new Vector3D(0, -1, front).Normalized();
        Edge edge = EdgeAt(body, at, end);
        Face onTop = body.AllFaces().Single(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().Any(v => v.Point.DistanceTo(new Point3D(15, 15, 10 + 5 * slope)) < 1e-6));
        double corner = Math.PI - Math.Acos(top.Dot(out_)), angle = Math.PI * 35 / 180;
        foreach ((EdgeChamfer spec, double d1, double d2) in new[]
                 {
                     (EdgeChamfer.Symmetric(edge, 1), 1.0, 1.0),
                     (EdgeChamfer.Distances(edge, 1, 1.6, onTop), 1, 1.6),
                     (EdgeChamfer.Distances(edge, 1.6, 1, onTop), 1.6, 1),
                     (EdgeChamfer.DistanceAngle(edge, 1, Angle.FromRadians(angle), onTop), 1, Math.Sin(angle) / Math.Sin(corner + angle)),
                 })
        {
            // Always the upright's side, which the edge runs into more squarely than its overhanging front, whatever the lengths
            double expected = Prism(at, end, top, out_, d1, d2, new Vector3D(1, 0, -side), new Vector3D(1, 0, 0));
            Assert.Equal(pocket ? expected : -expected, Changed(body, body.Chamfer([spec])), 1e-6);
        }
    }

    [Fact]
    public void A_wall_that_leans_back_a_little_under_the_upright_doesnt_take_the_end_from_the_floor()
    {
        // The upright's own corner edge, down to a floor falling away by 0.05 in x and a slab front leaning back 0.12: the chamfer goes to
        // the floor. Ended by the front's plane it would stop 0.6 / 0.12 = 5 short of it on the side face
        Shape slab = Shared(AlongX(-15, 15, (-1.2, 0), (15, 0), (15, 20), (1.2, 20)), AlongY(-30, 30, (-15, 0), (15, 0), (15, 10), (-10, 10), (-15, 9.75)));
        Shape body = Fused(slab, Solid.Box(new Point3D(-10, 0, 10), new Point3D(10, 15, 20)).Value.Shape);
        Point3D at = new(-10, 0, 10), end = new(-10, 0, 20);
        double expected = -Prism(at, end, new(-1, 0, 0), new(0, -1, 0), 0.6, 0.6, new Vector3D(-0.05, 0, 1), new Vector3D(0, 0, 1));
        Assert.Equal(expected, Changed(body, body.Chamfer([EdgeAt(body, at, end)], 0.6)), 1e-6);
    }

    [Fact]
    public void Where_two_walls_overhang_the_facing_one_ends_the_chamfer_even_where_the_end_was_on_the_other()
    {
        // The foot of an upright's side on a level block, a concave edge: its fill ends at the block's upright front, square to it, not
        // at the upright's front, which leans out over it by 0.3 (7.55 before)
        Shape body = Fused(Solid.Box(20, 15, 10).Value.Shape, AlongX(0, 10, (0, 10), (15, 10), (15, 20), (-3, 20)));
        Assert.Equal(7.5, Changed(body, body.Chamfer([EdgeAt(body, new(10, 0, 10), new(10, 15, 10))], 1)), 1e-6);
    }

    [Fact]
    public void A_tie_between_two_walls_is_settled_by_the_shape_alone()
    {
        // A nook: a wall on each of the edge's faces, both leaning back from it by 0.3, so that the edge runs into both equally squarely.
        // The same end however the body is built, turned or mirrored, in whichever order its faces come
        double? first = null;
        foreach (bool swapped in new[] { false, true })
        {
            Shape block = Solid.Box(20, 20, 10).Value.Shape;
            Shape top = AlongY(0, 25, (0, 10), (10, 10), (7, 20), (0, 20)), front = Along(new Vector3D(0, 0, 10), new(0, 0, 0), new(10, 0, 0), new(7, -10, 0), new(0, -10, 0));
            Shape body = swapped ? Fused(Fused(front, block), top) : Fused(Fused(block, top), front);
            foreach (Transform3D way in new[]
                     {
                         new Transform3D(), new Transform3D().WithRotation(new Axis3D(new Point3D(3, -7, 11), new Direction3D(1, 2, 3)), 0.7),
                         new Transform3D().WithMirror(new Frame3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0))),
                     })
            {
                Shape placed = new Transform(body, way, true).Shape();
                double changed = Changed(placed, placed.Chamfer([EdgeAt(placed, new Point3D(10, 0, 10).Transformed(way), new Point3D(20, 0, 10).Transformed(way))], 1));
                Assert.Equal(first ??= changed, changed, 1e-6);
            }
        }
    }

    /// <summary>A column with a corner on the edge, one side standing on the top of a slab and the other on its front, both as square to the edge: the chamfer runs on to
    /// the wall the cut meets (the owner's ruling). Where the column comes to a point there, that is the one behind the point, and where it has a notch, the
    /// one before it: the side that stands on the top each time, or on the front with the part turned over.</summary>
    [Theory]
    [InlineData(45, 1, 1)] // a point, which ended the chamfer at the other side's plane, carried on into the slab: 6.8333 for 7.1667
    [InlineData(45, 1, 2.2)]
    [InlineData(45, 2.4, 1.3)]
    [InlineData(10, 1, 1)]
    [InlineData(-45, 1, 1)] // a notch, which was right
    [InlineData(-45, 2.4, 1.3)]
    public void Between_two_walls_as_square_to_the_edge_the_chamfer_runs_on_to_the_one_the_cut_meets(double lean, double onTop, double onFront)
    {
        double slope = Math.Tan(lean * Math.PI / 180);
        Shape body = Fused(Solid.Box(new Point3D(0, 0, -10), new Point3D(34, 14, 0)).Value.Shape,
            Along(new Vector3D(0, 0, 17), new(14 + (6 * slope), 6, -10), new(14, 0, -10), new(14 + (5 * slope), -5, -10), new(27, -5, -10), new(27, 6, -10)));
        foreach (Transform3D way in new[]
                 {
                     new Transform3D(), new Transform3D().WithMirror(new Frame3D(new Point3D(17, 0, 0), Direction3D.UnitX)), // at the column's other side
                     new Transform3D().WithMirror(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 1, 1))), // the top for the front
                     new Transform3D().WithRotation(new Axis3D(new Point3D(3, -7, 11), new Direction3D(1, 2, 3)), 0.7),
                 })
        {
            Shape placed = new Transform(body, way, true).Shape();
            Edge edge = EdgeAt(placed, new Point3D(0, 0, 0).Transformed(way), new Point3D(14, 0, 0).Transformed(way));
            Face top = placed.AllFaces().Single(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().Any(v => v.Point.DistanceTo(new Point3D(0, 14, 0).Transformed(way)) < 1e-6));
            Result<ShapeWithHistory<Shape>> made = placed.Chamfer([EdgeChamfer.Distances(edge, onTop, onFront, top)]);
            Assert.Equal(-onTop * onFront * (7 + (slope * onTop / 6)), Changed(placed, made), 1e-6);
            Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        }
    }

    [Theory]
    [InlineData(-0.21, -0.15)] // the upright's front leans back more than the slab's plane: that plane passes the fill's end, which stands
    [InlineData(0.28, 0.19)] // it leans out: the slab's front plane, the facing one, ends the fill
    public void A_curved_foot_ends_at_the_facing_wall_or_as_it_did(double uprightLean, double frontLean)
    {
        // A drum on a slab, cut by the two fronts; the fill of the drum's foot, round to its back, is the same from its mirror image
        Shape slab = AlongX(-15, 15, (-10 * frontLean, 0), (15, 0), (15, 10), (0, 10));
        Shape drum = Shared(Solid.Cylinder(Math.Sqrt(136), 12, new Frame3D(new Point3D(0, 6, 8), Direction3D.UnitZ)).Value.Shape,
                            AlongX(-20, 20, (0, 10), (15, 10), (15, 20), (-10 * uprightLean, 20)));
        Shape body = Fused(slab, drum);
        double[] made = [.. new[] { -1, 1 }.Select(side => Changed(body, body.Chamfer([EdgeAt(body, new(10 * side, 0, 10), new(Math.Sqrt(55) * side, 15, 10))], 1)))];
        Assert.InRange(made[0], 7.5, 9);
        Assert.Equal(made[0], made[1], 1e-6);
    }

    // A wall that reaches less far down beside the edge than the chamfer does: it ran on under it, 7 for 4, with a warning (decision 87802). It's cut as its region now, which
    // ends at the wall's plane, and there is nothing to warn of (decision 189606)
    [Theory]
    [InlineData(-0.5)] // a wall that reaches 0.5 down beside the edge, the chamfer 1
    [InlineData(-0.9)]
    [InlineData(-1.0)]
    [InlineData(-3.0)]
    public void A_chamfer_stops_at_a_wall_lower_than_itself(double foot)
    {
        Shape body = Fused(Solid.Box(new Point3D(-12, 0, -10), new Point3D(8, 15, 0)).Value.Shape, Solid.Box(new Point3D(-8, -1, foot), new Point3D(0, 9, 8)).Value.Shape);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([EdgeAt(body, new(0, 0, 0), new(8, 0, 0))], 1);
        Assert.Equal(-4, Changed(body, made), 1e-6);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    [Theory]
    [InlineData(0.4)] // the chamfer stops at the wall, and the patch filled in beyond it bites into the upright
    [InlineData(-0.3)] // it runs on
    public void Over_a_corner_of_the_slab_under_a_leaning_upright_it_warns(double frontLean)
    {
        Shape slab = Along(new Vector3D(0, 0, 10), new Point3D(-10, 0, -10), new(0, 0, -10), new(5, 2, -10), new(5, 15, -10), new(-10, 15, -10));
        Shape body = Fused(slab, AlongX(-8, 0, (0, 0), (9, 0), (9, 8), (8 * frontLean, 8)));
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([EdgeAt(body, new(0, 0, 0), new(5, 2, 0))], 1);
        Assert.True(Changed(body, made) < -2.7); // 2.692582 is right
        Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    [Fact]
    public void A_flat_overhang_with_a_level_underside_ends_the_chamfer()
    {
        // It ran on under the overhang, 4.791465
        Shape slab = Fused(Solid.Box(new Point3D(-12, 0, -10), new Point3D(0, 15, 0)).Value.Shape, AlongY(0, 15, (0, -10), (8, -10), (8, -3.2), (0, 0)));
        Shape body = Fused(slab, Solid.Box(new Point3D(-8, -1, 0), new Point3D(0, 9, 8)).Value.Shape);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([EdgeAt(body, new(0, 0, 0), new(8, 0, -3.2))], 1);
        Assert.Equal(-Math.Sqrt(1.16) * 4, Changed(body, made), 1e-6);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    [Fact]
    public void Mirrored_and_turned_the_chamfer_stops_at_the_same_wall()
    {
        Shape body = Stepped(false, -0.3, 0, 0, 0.3);
        double expected = -Prism(new(10, 0, 10), new(15, 0, 8.5), new(0.3, 0, 1), new(0, -1, 0), 1, 1, new(1, 0, -0.3), new(1, 0, 0));
        var turned = new Transform3D().WithRotation(new Axis3D(new Point3D(3, -7, 11), new Direction3D(1, 2, 3)), 0.7);
        foreach (Transform3D way in new[] { new Transform3D().WithMirror(new Frame3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0))), turned })
        {
            Shape placed = new Transform(body, way, true).Shape();
            Edge edge = EdgeAt(placed, new Point3D(10, 0, 10).Transformed(way), new Point3D(15, 0, 8.5).Transformed(way));
            Assert.Equal(expected, Changed(placed, placed.Chamfer([edge], 1)), 1e-6);
        }
    }

    [Fact]
    public void The_slab_with_an_upright_across_its_sloping_corners()
    {
        // Issue rig S7: a slab leaning in y, its corners cut at 45 degrees, and an upright whose sides stand where the cuts begin. The
        // chamfers of the slab's cut edges ran on into the upright, 0.418645 too much
        Shape slab = Less(AlongX(-14, 14, (-12.9, 9), (12.9, 9), (17.9, 29), (-7.9, 29)),
                          AlongY(-50, 50, (14, 25), (10, 29), (20, 40), (20, 25)), AlongY(-50, 50, (-14, 25), (-10, 29), (-20, 40), (-20, 25)));
        Shape body = Fused(slab, Solid.Box(new Point3D(-10, -7.9, 29), new Point3D(10, 17.9, 65)).Value.Shape);
        foreach ((double y, Vector3D out_) in new[] { (17.9, new Vector3D(0, 20, -5)), (-7.9, new Vector3D(0, -20, 5)) })
        {
            foreach (int side in new[] { 1, -1 })
            {
                Point3D at = new(10 * side, y, 29), end = new(14 * side, y - 1, 25);
                double expected = -Prism(at, end, new Vector3D(side, 0, 1).Normalized(), out_.Normalized(), 1, 1, new Vector3D(1, 0, 0), new Vector3D(1, 0, 0));
                Assert.Equal(expected, Changed(body, body.Chamfer([EdgeAt(body, at, end)], 1)), 1e-6);
            }
        }
    }

    /// <summary>
    /// The foot of a boss cut flush with a bar's end, touching the bar's side at the corner: the wall's plane meets the chamfer's line on
    /// the floor at the foot's other end alone, and doesn't stop it at this one. A step beyond that end changes nothing.
    /// </summary>
    [Theory]
    [InlineData(8, 0, false)]
    [InlineData(8, 90, false)]
    [InlineData(8, 100, false)]
    [InlineData(8, 180, false)]
    [InlineData(5, 0, false)]
    [InlineData(5, 250, false)]
    [InlineData(6, 45, false)]
    [InlineData(8, 0, true)]
    [InlineData(8, 90, true)]
    public void A_wall_met_at_the_edges_other_end_doesnt_stop_the_chamfer(double radius, double seam, bool step)
    {
        Shape Box(double y0, double x1, double y1, double z1) => Solid.Box(new Point3D(0, y0, 0), new Point3D(x1, y1, z1)).Value.Shape;
        double stepAt = (2 * radius) + 4, turn = seam * Math.PI / 180;
        Shape bar = step ? Fused(Box(0, 40, stepAt, 10), Box(stepAt, 60, 30, 10)) : Box(0, 40, 22, 10);
        Shape rod = Solid.Cylinder(radius, 16, new Frame3D(new Point3D(40, radius, 0), Direction3D.UnitZ, new Direction3D(Math.Cos(turn), Math.Sin(turn), 0))).Value.Shape;
        Shape body = Fused(bar, Shared(rod, Box(0, 40, 30, 16)));
        // In two pieces where the rod's seam is on the bar
        Edge[] foot = [.. body.AllEdges().Where(e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && Math.Abs(c.Circle().Origin.Z - 10) < 1e-6)];
        Face floor = body.AllFaces().Single(f => f.AllEdges().Any(e => e.IsSame(foot[0])) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-6));
        foreach ((double on, double up) in new[] { (2.0, 3.0), (3, 2), (0.7, 1.1), (2, 2) })
        {
            // Each ring of the strip on the floor: the quarter over the bar, and what is left of the other before the side
            double expected = 0;
            const int N = 4000;
            for (int i = 0; i < N; i++)
            {
                double s = (i + 0.5) / N, r = radius + (on * s * s);
                expected += up * (1 - (s * s)) * r * ((Math.PI / 2) + Math.Asin(radius / r)) * 2 * on * s / N;
            }
            Assert.Equal(expected, Changed(body, body.Chamfer([.. foot.Select(e => EdgeChamfer.Distances(e, on, up, floor))])), 1e-3);
        }
    }

    /// <summary>
    /// The same foot where the bar steps out just where the foot ends, so that the step's edge runs straight on from it. Two walls meet the
    /// foot there, the ends of the boss and the bar in one plane, square to it, and the step's side, along it: the facing one, the first, ends
    /// the chamfer (decision 87801), however far the step goes out. The end may lean, bar and boss together.
    /// </summary>
    [Theory]
    [InlineData(0, 0)] // no step
    [InlineData(1, 0)]
    [InlineData(3, 0)]
    [InlineData(20, 0)]
    [InlineData(20, -0.3)]
    public void A_foot_that_a_steps_edge_runs_straight_on_from_ends_at_the_facing_wall(double outBy, double lean)
    {
        const double R = 8, Flat = 10;
        double End(double z) => 40 + (lean * (z - Flat));
        Shape bar = Fused(AlongY(0, 2 * R, (0, 0), (End(0), 0), (End(Flat), Flat), (0, Flat)), Solid.Box(new Point3D(0, 2 * R, 0), new Point3D(40 + outBy, 30, Flat)).Value.Shape);
        Shape rod = Solid.Cylinder(R, 16, new Frame3D(new Point3D(40, R, 0), Direction3D.UnitZ)).Value.Shape;
        Shape body = Fused(bar, Shared(rod, AlongY(-1, 30, (0, 0), (End(0), 0), (End(16), 16), (0, 16))));
        Edge foot = body.AllEdges().Single(e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && Math.Abs(c.Circle().Origin.Z - Flat) < 1e-6);
        Face floor = body.AllFaces().Single(f => f.AllEdges().Any(e => e.IsSame(foot)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - Flat) < 1e-6));
        foreach ((double on, double up) in new[] { (2.0, 3.0), (3, 2), (0.7, 1.1), (2, 2) })
        {
            // The strip over the flat, short of the end's plane at each height
            double expected = 0;
            const int N = 1000;
            for (int i = 0; i < N; i++)
            {
                double s = (i + 0.5) / N, r = R + (on * s * s), top = up * (1 - (s * s));
                for (int j = 0; j < 20; j++)
                {
                    double past = Math.Asin(lean * top * (j + 0.5) / 20 / r); // how far round from the centre's line the plane is at this height
                    expected += top / 20 * r * ((Math.PI / 2) + past + Math.Min((Math.PI / 2) + past, Math.Asin(R / r))) * 2 * on * s / N;
                }
            }
            Assert.Equal(expected, Changed(body, body.Chamfer([EdgeChamfer.Distances(foot, on, up, floor)])), 2e-3);
        }
    }

    /// <summary>
    /// The same foot rounded: ChFi3d's own ends where the boss does, and is kept where nothing can be said against it (decision 87809). The whole circle's round
    /// was taken there, which goes on over the step: 2.7 % too much at R6 with the step 0.5 out, with a warning; 0.13.1 was right.
    /// </summary>
    [Theory]
    [InlineData(6, 0, 0.5, 1, false)]
    [InlineData(6, 170, 3, 1, false)]
    [InlineData(6, 200, 3, 1, false)]
    [InlineData(6, 90, 0.5, 0.4, false)]
    [InlineData(12, 90, 0.5, 0.03, false)]
    [InlineData(12, 90, 0.5, 2, false)]
    [InlineData(12, 0, 0.5, 0.1, false)]
    [InlineData(3, 200, 0.5, 0.19, false)]
    [InlineData(3, 90, 3, 2, true)]
    [InlineData(200, 0, 20, 2, false)]
    public void A_round_there_ends_at_the_facing_wall(double radius, double seam, double outBy, double round, bool mirrored)
    {
        double turn = seam * Math.PI / 180, end = radius + 20;
        Shape Box(double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;
        Shape rod = Solid.Cylinder(radius, Math.Min(8, radius), new Frame3D(new Point3D(end, radius, 0), Direction3D.UnitZ, new Direction3D(Math.Cos(turn), Math.Sin(turn), 0))).Value.Shape;
        Shape body = Fused(Fused(Box(0, -10, end, 2 * radius, 0), Box(2 * radius, -10, end + outBy, (2 * radius) + 14, 0)), Shared(rod, Box(0, 0, end, (2 * radius) + 14, 99)));
        if (mirrored)
        {
            body = body.Transformed(Transform3D.Mirror(new Frame3D(new Point3D(0, 3, 0), Direction3D.UnitY, Direction3D.UnitX))).Value.Shape;
        }
        Edge foot = body.AllEdges().Single(e => e.AllVertices() is { Length: 2 } ends && ends.All(v => Math.Abs(v.Point.Z) < 1e-6) && new EdgeCurveAdaptor(e) is var c
                                                && c.GetType() == CurveKind.Circle && Math.Abs(c.Circle().Origin.Z) < 1e-6);
        double expected = 0;
        const int N = 2000;
        for (int i = 0; i < N; i++)
        {
            double s = (i + 0.5) / N, u = 1 - (s * s), r = radius + (round * s * s);
            expected += round * (1 - Math.Sqrt(1 - (u * u))) * r * ((Math.PI / 2) + Math.Asin(radius / r)) * 2 * round * s / N;
        }
        Result<ShapeWithHistory<Shape>> made = body.Fillet([foot], round);
        Assert.Equal(expected, Changed(body, made), 2e-4 * expected);
        Assert.Empty(made.Diagnostics);
    }

    /// <summary>
    /// The same foot at small lengths, where all that goes on past its end is in the last tenth of the chamfer's border, between the points once looked at:
    /// it was 3 to 5 % too much without a word (decision 87804). A boss that hangs over the bar's end can't be stopped there yet, and says so.
    /// The same edge as an outside one, on the wall of a pocket of the body's shape, is cut the same, and was silent at every length.
    /// </summary>
    [Theory]
    [InlineData(12, 90, 20, 0.5, false, false)]
    [InlineData(12, 0, 20, 0.35, false, false)]
    [InlineData(8, 170, 3, 0.35, false, false)]
    [InlineData(5, 90, 3, 0.2, false, false)]
    [InlineData(8, 0, 6, 0.1, false, false)]
    [InlineData(30, 170, 60, 0.6, false, false)]
    [InlineData(12, 90, 20, 0.5, true, false)]
    [InlineData(8, 0, 3, 0.2, true, false)]
    [InlineData(8, 270, 12, 0.1, true, false)]
    [InlineData(8, 0, 3, 0.35, true, true)]
    [InlineData(8, 270, 3, 0.35, true, true)]
    [InlineData(3, 90, 8, 1, true, true)]
    [InlineData(3, 90, 8, 2.5, true, true)]
    [InlineData(8, 90, 3, 0.35, false, true)]
    [InlineData(12, 90, 20, 0.5, false, true)]
    public void A_small_chamfer_there_ends_at_the_facing_wall_or_says_it_runs_on(double radius, double seam, double outBy, double length, bool hangsOver, bool pocket)
    {
        double turn = seam * Math.PI / 180;
        Shape Box(double y0, double x1, double y1, double z1) => Solid.Box(new Point3D(0, y0, 0), new Point3D(x1, y1, z1)).Value.Shape;
        Shape bar = Fused(Box(0, 40, 2 * radius, 10), Box(2 * radius, 40 + outBy, (2 * radius) + 14, 10));
        Shape rod = Solid.Cylinder(radius, hangsOver ? 8 : 16, new Frame3D(new Point3D(40, radius, hangsOver ? 8 : 0), Direction3D.UnitZ, new Direction3D(Math.Cos(turn), Math.Sin(turn), 0))).Value.Shape;
        Shape body = Fused(bar, hangsOver ? rod : Shared(rod, Box(0, 40, 2 * radius, 16)));
        if (pocket)
        {
            body = Less(Solid.Box(new Point3D(-30, -10, -5), new Point3D(110, 90, 40)).Value.Shape, body);
        }
        Edge foot = body.AllEdges().Single(e => e.AllVertices() is { Length: 2 } ends && ends.All(v => Math.Abs(v.Point.Z - 10) < 1e-6) && new EdgeCurveAdaptor(e) is var c
                                                && c.GetType() == CurveKind.Circle && Math.Abs(c.Circle().Origin.Z - 10) < 1e-6);
        double expected = 0;
        const int N = 2000;
        for (int i = 0; i < N; i++)
        {
            double s = (i + 0.5) / N, r = radius + (length * s * s);
            expected += length * (1 - (s * s)) * r * ((Math.PI / 2) + Math.Asin(radius / r)) * 2 * length * s / N;
        }
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([foot], length);
        double added = (pocket ? -1 : 1) * Changed(body, made);
        if (hangsOver)
        {
            Assert.True(added > expected * 1.01);
            Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        }
        else
        {
            Assert.Equal(expected, added, 1e-3 * expected);
            Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        }
    }

    /// <summary>
    /// A boss with one keyway: its foot is most of a circle, and its middle is on the far side of the wall it ends at. The fill ends at the keyway's
    /// two walls, and isn't said to go on past them (decision 87805).
    /// </summary>
    [Theory]
    [InlineData(5, 0.3, 2, 0.15, true)]
    [InlineData(5, 0.3, 1, 0.15, false)]
    [InlineData(10, 1, 4, 0.15, false)]
    [InlineData(20, 1, 4, 0.4, true)]
    public void The_foot_of_a_boss_with_one_keyway_ends_at_its_walls_without_a_warning(double radius, double deep, double wide, double size, bool rounded)
    {
        double seam = 40 * Math.PI / 180;
        Shape boss = Less(Solid.Cylinder(radius, 12, new Frame3D(Point3D.Origin, Direction3D.UnitZ, new Direction3D(Math.Cos(seam), Math.Sin(seam), 0))).Value.Shape,
                          Solid.Box(new Point3D(radius - deep, -wide / 2, -1), new Point3D(radius + 5, wide / 2, 14)).Value.Shape);
        Shape body = Fused(boss, Solid.Box(new Point3D(-40, -40, -8), new Point3D(40, 40, 0)).Value.Shape);
        Edge foot = body.AllEdges().Single(e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && Math.Abs(c.Circle().Origin.Z) < 1e-6);
        double expected = 0;
        const int N = 2000;
        for (int i = 0; i < N; i++)
        {
            double s = (i + 0.5) / N, off = size * s * s, r = radius + off;
            double high = rounded ? size - Math.Sqrt(size * size - ((size - off) * (size - off))) : size - off;
            expected += high * r * 2 * (Math.PI - Math.Asin(wide / 2 / r)) * 2 * size * s / N;
        }
        Result<ShapeWithHistory<Shape>> made = rounded ? body.Fillet([foot], size) : body.Chamfer([foot], size);
        Assert.Equal(expected, Changed(body, made), 1e-3 * expected);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    /// <summary>
    /// A boss whose centre is inside the bar's end, over a step whose side starts where its foot ends: the bar's own end is hidden in the boss there, and the
    /// chamfer runs on to the step's side, which is what its edge ends at (decision 87805). Checked by its volume over all the floor there is.
    /// </summary>
    [Theory]
    [InlineData(8, 1.8, 0.5, 3, 2, false, 170, 3.7441)]
    [InlineData(3, 2.3, 0, 20, 0, true, 270, 1.5849)]
    public void A_foot_over_half_way_round_runs_on_to_the_steps_side_it_ends_at_without_a_warning(double radius, double at, double inBy, double outBy, double slopes, bool through, double seam, double expected)
    {
        double x = 40 + (radius * Math.Cos(at)), y = radius + inBy, end = y + Math.Sqrt((radius * radius) - ((40 - x) * (40 - x))), turn = seam * Math.PI / 180;
        Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;
        Shape step = Face.FromWire(Wire.Polygon([new Point3D(-20, end, 0), new(40 + outBy, end, 0), new(40 + outBy + (slopes * 12), end + 12, 0), new(-20, end + 12, 0)], closed: true).Value, planarOnly: true)
            .Value.Extrude(new Vector3D(0, 0, 10)).Value.Shape;
        double from = through ? 0 : 8;
        Shape boss = Shared(Solid.Cylinder(radius, 16 - from, new Frame3D(new Point3D(x, y, from), Direction3D.UnitZ, new Direction3D(Math.Cos(turn), Math.Sin(turn), 0))).Value.Shape, Box(-20, 0, 0, 90, 70, 16));
        Shape body = Fused(Fused(Box(-20, 0, 0, 40, end, 10), step), boss);
        Edge[] foot = [.. body.AllEdges().Where(e => e.AllVertices() is { Length: 2 } ends && ends.All(v => Math.Abs(v.Point.Z - 10) < 1e-6) && new EdgeCurveAdaptor(e) is var c
                                                     && c.GetType() == CurveKind.Circle && Math.Abs(c.Circle().Origin.Z - 10) < 1e-6 && c.Value((c.FirstParameter() + c.LastParameter()) / 2).X < 40)];
        Assert.Equal(2, foot.Length);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer(foot, 0.5);
        Assert.Equal(expected, Changed(body, made), 3e-4 * expected);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    /// <summary>
    /// The foot of a post, 299 degrees round, that ends at the flat of another post cut off beside it: the chamfer goes 2.6 degrees further round to meet the
    /// flat, which isn't past the foot's end (decision 87805).
    /// </summary>
    [Fact]
    public void A_foot_most_of_the_way_round_a_post_runs_on_to_the_flat_it_ends_at_without_a_warning()
    {
        Shape Rod(double x, double y, double radius, double high) =>
            Solid.Cylinder(radius, high, new Frame3D(new Point3D(x, y, 8), Direction3D.UnitZ, new Direction3D(1, -2, 0))).Value.Shape;
        Shape slab = Solid.Box(new Point3D(-20, -20, 0), new Point3D(40, 40, 8)).Value.Shape;
        Shape cut = Shared(Rod(8, 8, 4, 3), Solid.Box(new Point3D(-20, -20, 0), new Point3D(10, 40, 20)).Value.Shape);
        Shape body = Fused(Fused(slab, Rod(6, 10, 5, 5)), cut);
        Edge foot = body.AllEdges().Single(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 8) < 1e-6) && new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle
                                                && Math.Abs(c.Circle().Radius - 5) < 1e-9 && Math.Abs(c.Circle().Origin.Z - 8) < 1e-6);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([foot], 0.6);
        // By an integral over the ring from radius 5 to 5.6, less what is inside the second post
        Assert.Equal(4.98441, Changed(body, made), 5e-3);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    /// <summary>
    /// A boss that stands on the floor and hangs over the bar's end, its underside level with the floor: its foot goes on over a step that begins where it
    /// ends, 11 % too much at 1 by 1, and the level underside, which nothing on the floor is ever past, kept that from being said (decision 87806).
    /// </summary>
    [Theory]
    [InlineData(0, 0.03, false, false)]
    [InlineData(0, 1, false, false)]
    [InlineData(90, 0.4, false, true)]
    [InlineData(270, 1, false, true)]
    [InlineData(0, 2, true, false)]
    public void A_foot_under_a_boss_whose_underside_is_level_with_the_floor_says_it_runs_on(double seam, double size, bool rounded, bool otherSide)
    {
        const double R = 6;
        double turn = seam * Math.PI / 180;
        Shape bar = Fused(Solid.Box(new Point3D(0, 0, -10), new Point3D(26, 2 * R, 0)).Value.Shape, Solid.Box(new Point3D(0, 2 * R, -10), new Point3D(86, (2 * R) + 14, 0)).Value.Shape);
        Shape body = Fused(bar, Solid.Cylinder(R, 6, new Frame3D(new Point3D(26, R, 0), Direction3D.UnitZ, new Direction3D(Math.Cos(turn), Math.Sin(turn), 0))).Value.Shape);
        if (otherSide)
        {
            body = body.Transformed(Transform3D.Mirror(new Frame3D(Point3D.Origin, Direction3D.UnitY))).Value.Shape;
        }
        Edge foot = body.AllEdges().Single(e => e.AllVertices() is { Length: 2 } ends && ends.All(v => Math.Abs(v.Point.Z) < 1e-6) && new EdgeCurveAdaptor(e) is var c
                                                && c.GetType() == CurveKind.Circle && Math.Abs(c.Circle().Origin.Z) < 1e-6 && c.Value((c.FirstParameter() + c.LastParameter()) / 2).X < 26);
        Result<ShapeWithHistory<Shape>> made = rounded ? body.Fillet([foot], size) : body.Chamfer([foot], size);
        Assert.True(Changed(body, made) > 0);
        Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    /// <summary>
    /// A boss flush with a bar's end and its leaning side, whose foot comes to that side at a tangent: the end is closed there with a fitted patch many times
    /// too large, that cuts into the bar below the floor, and says so (decision 87807). With the side upright, or leaning out, there is no patch and it's right.
    /// </summary>
    [Theory]
    [InlineData(8, 0.3, 0.2, 20, 1, false, 11.8903)]
    [InlineData(8, 0.3, 0.2, 20, 2, false, 47.5905)]
    [InlineData(8, 0, 0.2, 3, 0.5, false, 2.9893)]
    [InlineData(8, 0, 0.2, 0, 1.5, false, 26.5501)]
    [InlineData(3, 0.3, 0.2, 3, 0.5, false, 1.1133)]
    [InlineData(8, 0, 0.05, 0, 0.5, false, 3.0080)]
    [InlineData(8, 0, 0.2, 3, 0.5, true, 2.9893)]
    [InlineData(8, 0, 0, 3, 1, false, 11.9905)]
    [InlineData(8, 0, 0, 0, 2, true, 48.0555)]
    public void A_foot_tangent_to_a_leaning_side_says_its_end_cuts_into_the_part(double radius, double endLeans, double sideLeans, double step, double length, bool mirrored, double right)
    {
        Shape Prism(Vector3D along, params Point3D[] outline) => Face.FromWire(Wire.Polygon(outline, closed: true).Value, planarOnly: true).Value.Extrude(along).Value.Shape;
        double End(double z) => 40 + (endLeans * (z - 10));
        double Side(double z) => sideLeans * (z - 10);
        Shape Outline(double top) => Shared(
            Prism(new Vector3D(0, 110, 0), new Point3D(-20, -40, 0), new Point3D(End(0), -40, 0), new Point3D(End(top), -40, top), new Point3D(-20, -40, top)),
            Prism(new Vector3D(120, 0, 0), new Point3D(-21, Side(0), 0), new Point3D(-21, 70, 0), new Point3D(-21, 70, top), new Point3D(-21, Side(top), top)));
        double far = 2 * radius;
        Shape bar = Shared(Outline(10), Solid.Box(new Point3D(-20, -9, 0), new Point3D(90, step > 0 ? far : far + 9, 10)).Value.Shape);
        if (step > 0)
        {
            bar = Fused(bar, Solid.Box(new Point3D(-20, far, 0), new Point3D(40 + step, far + 12, 10)).Value.Shape);
        }
        Shape body = Fused(bar, Shared(Solid.Cylinder(radius, 16, new Frame3D(new Point3D(40, radius, 0), Direction3D.UnitZ, Direction3D.UnitY)).Value.Shape, Outline(16)));
        if (mirrored)
        {
            body = body.Transformed(Transform3D.Mirror(new Frame3D(new Point3D(0, 3, 0), Direction3D.UnitY, Direction3D.UnitX))).Value.Shape;
        }
        Edge foot = body.AllEdges().Single(e => e.AllVertices() is { Length: 2 } ends && ends.All(v => Math.Abs(v.Point.Z - 10) < 1e-6) && new EdgeCurveAdaptor(e) is var c
                                                && c.GetType() == CurveKind.Circle && Math.Abs(c.Circle().Origin.Z - 10) < 1e-6);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([foot], length);
        double added = Changed(body, made);
        if (sideLeans > 0)
        {
            Assert.True(Math.Abs(added - right) > 1e-3 * right);
            Diagnostic said = Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
            Assert.Contains("cuts into the part", said.Message);
        }
        else
        {
            Assert.Equal(right, added, 1e-4 * right);
            Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        }
    }

    /// <summary>
    /// A boss flush with a bar's end, by a step whose top slopes away from the foot's end, and a level step at its other end: the first is closed with a patch that cuts into the bar,
    /// and says so (decision 87807).
    /// </summary>
    [Theory]
    [InlineData(18)]
    [InlineData(9)]
    public void A_foot_by_a_step_that_slopes_away_says_its_end_cuts_into_the_part(double length)
    {
        const double R = 60;
        Shape bar = Fused(Fused(Solid.Box(new Point3D(-240, -132, -60), new Point3D(0, 132, 0)).Value.Shape,
            Along(new Vector3D(366, 0, 0), new Point3D(-6, R, -60), new(-6, 132, -60), new(-6, 132, -20.16), new(-6, R, 0))), Solid.Box(new Point3D(-6, -132, -60), new Point3D(252, -R, 0)).Value.Shape);
        Shape body = Fused(bar, Shared(Solid.Cylinder(R, 114, new Frame3D(new Point3D(0, 0, -60), Direction3D.UnitZ, new Direction3D(0, -1, 0))).Value.Shape,
            Solid.Box(new Point3D(-120, -120, -60), new Point3D(0, 120, 54)).Value.Shape));
        Edge foot = body.AllEdges().Single(e => e.AllVertices() is { Length: 2 } ends && ends.All(v => Math.Abs(v.Point.Z) < 1e-6) && new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([foot], length);
        Assert.True(length * length / 2 * Math.PI * (R + (length / 3)) - Changed(body, made) > 20);
        Assert.Contains("cuts into the part", Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd).Message);
    }

    /// <summary>
    /// An edge at a slant to a bar's side, that ends at the corner of it and the bar's cone-shaped or ball-shaped end. In the pocket of that shape the end is closed with
    /// a patch many times too large that lies in the side, where it does no harm: the chamfer is right, and nothing is said (decision 87807). The ball's leaves the
    /// side, and takes too little.
    /// </summary>
    [Theory]
    [InlineData(false, 2.0, 3.0, 212.958142)]
    [InlineData(false, 2.0, 2.0, 141.972095)]
    [InlineData(false, 0.7, 1.1, 27.329628)]
    [InlineData(true, 2.0, 3.0, 206.335166)]
    public void A_large_patch_that_lies_in_the_side_does_no_harm(bool ball, double on, double up, double right)
    {
        double turn = 25 * Math.PI / 180, c = Math.Cos(turn), q = Math.Sin(turn), side = ball ? -300 : 300;
        double Radius(double z) => ball ? Math.Sqrt(256 - ((z - 5) * (z - 5))) : 8 + (0.05 * (z - 10) * 8 / 12);
        double from = 40 - Radius(10);
        Shape round = ball ? Solid.Sphere(16, new Frame3D(new Point3D(from, 0, 5), Direction3D.UnitZ, new Direction3D(1, 1, 0))).Value.Shape
            : Solid.Cone(Radius(-1), Radius(17), 18, new Frame3D(new Point3D(from, 0, -1), Direction3D.UnitZ, new Direction3D(-1, 0, 0))).Value.Shape;
        Shape bar = Fused(Solid.Box(new Point3D(-60, 0, 0), new Point3D(from, 30, 16)).Value.Shape, Shared(round, Solid.Box(new Point3D(from - 1, 0, 0), new Point3D(90, 30, 16)).Value.Shape));
        Shape wall = Along(new Vector3D(0, 0, 20), new Point3D(40 + (80 * c), -80 * q, 10), new(40 - (150 * c), 150 * q, 10),
            new(40 - (150 * c) + (side * q), (150 * q) + (side * c), 10), new(40 + (80 * c) + (side * q), (-80 * q) + (side * c), 10));
        Shape body = Fused(Shared(bar, Solid.Box(new Point3D(-60, 0, 0), new Point3D(90, 30, 10)).Value.Shape), Shared(bar, wall));
        if (!ball)
        {
            body = Less(Solid.Box(new Point3D(-70, -10, -5), new Point3D(120, 40, 30)).Value.Shape, body);
        }
        Edge foot = body.AllEdges().Single(e => e.AllVertices() is { Length: 2 } ends && ends.Any(v => v.Point.DistanceTo(new Point3D(40, 0, 10)) < 1e-4)
            && ends.All(v => Math.Abs(v.Point.Z - 10) < 1e-5 && Math.Abs(((v.Point.X - 40) * q) + (v.Point.Y * c)) < 1e-4));
        Face floor = body.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(foot)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-5));
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([EdgeChamfer.Distances(foot, on, up, floor)]);
        double changed = Math.Abs(Changed(body, made));
        if (ball)
        {
            Assert.True(Math.Abs(changed - right) > 5e-4 * right);
            Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        }
        else
        {
            Assert.Equal(right, changed, 1e-6 * right);
            Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        }
    }

    /// <summary>
    /// A foot that starts at the corner of a bar's side and its rounded end, flush with both: the end's whole cylinder is met by the
    /// chamfer's line on the floor further along, where there is no wall, and doesn't stop it there. A rib right across the bar, and a boss.
    /// </summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_rounded_end_met_again_further_along_doesnt_stop_the_chamfer(bool boss)
    {
        const double Round = 12, R = 8, Flat = 10;
        double turn = 25 * Math.PI / 180, c = Math.Cos(turn), q = Math.Sin(turn);
        Shape Bar(double height) => Fused(Solid.Box(new Point3D(-60, 0, 0), new Point3D(40 - Round, 30, height)).Value.Shape,
            Shared(Solid.Cylinder(Round, height, new Frame3D(new Point3D(40 - Round, 0, 0), Direction3D.UnitZ, new Direction3D(-1, 0, 0))).Value.Shape,
                   Solid.Box(new Point3D(-60, 0, 0), new Point3D(60, 30, height)).Value.Shape));
        Shape upright = boss ? Solid.Cylinder(R, 20, new Frame3D(new Point3D(40, R, Flat), Direction3D.UnitZ)).Value.Shape
            : Along(new Vector3D(0, 0, 20), new Point3D(40, 0, Flat), new(40 - (150 * c), 150 * q, Flat), new(40 - (150 * c) + (300 * q), (150 * q) + (300 * c), Flat), new(40 + (300 * q), 300 * c, Flat));
        Shape body = Fused(Bar(Flat), Shared(Bar(16), upright));
        Edge foot = body.AllEdges().Single(e => e.AllVertices() is { Length: 2 } ends && ends.Any(v => v.Point.DistanceTo(new Point3D(40, 0, Flat)) < 1e-6) && ends.All(v => Math.Abs(v.Point.Z - Flat) < 1e-6
            && Math.Abs(boss ? v.Point.DistanceTo(new Point3D(40, R, Flat)) - R : ((v.Point.X - 40) * q) + (v.Point.Y * c)) < 1e-6));
        Face floor = body.AllFaces().Single(f => f.AllEdges().Any(e => e.IsSame(foot)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - Flat) < 1e-6));
        foreach ((double on, double up) in new[] { (2.0, 3.0), (3, 2), (0.7, 1.1) })
        {
            double expected = on * up / 2 * 30 / q; // the rib's: every line of the strip goes from side to side
            if (boss)
            {
                expected = 0;
                const int N = 2000;
                for (int i = 0; i < N; i++)
                {
                    double s = (i + 0.5) / N, r = R + (on * s * s), within = 0, past = 1.2;
                    for (int j = 0; j < 50; j++) // where the ring leaves the rounded end
                    {
                        double at = (within + past) / 2, x = Round - (r * Math.Cos(at)), y = R + (r * Math.Sin(at));
                        (within, past) = (x * x) + (y * y) < Round * Round ? (at, past) : (within, at);
                    }
                    expected += up * (1 - (s * s)) * r * (Math.Asin(R / r) + within) * 2 * on * s / N;
                }
            }
            Assert.Equal(expected, Changed(body, body.Chamfer([EdgeChamfer.Distances(foot, on, up, floor)])), 1e-3);
        }
    }

    /// <summary>
    /// A post thinner than the chamfer's line on the front runs on, over a corner of a slab whose end slopes out: that line ends past the post's
    /// far side, so outside its cylinder again, and the chamfer still stops where the line first comes to the post.
    /// </summary>
    [Theory]
    [InlineData(1, 45, 2, 0.7, 1.1)]
    [InlineData(2, 60, 1, 1.1, 1.5)]
    [InlineData(3, 60, 2, 2, 2)]
    [InlineData(3, 60, 2, 2, 3)]
    [InlineData(5, 65, 2, 2, 3)]
    public void A_post_the_chamfers_line_runs_right_through_stops_it(double radius, double turn, double slope, double on, double down)
    {
        double cx = 40 + (radius * Math.Cos(turn * Math.PI / 180)), cy = radius * Math.Sin(turn * Math.PI / 180);
        Shape post = Solid.Cylinder(radius, 8, new Frame3D(new Point3D(cx, cy, 10), Direction3D.UnitZ)).Value.Shape;
        Shape body = Fused(AlongY(0, 30, (0, 0), (40 + (10 * slope), 0), (40, 10), (0, 10)), post);
        Edge edge = EdgeAt(body, new Point3D(0, 0, 10), new Point3D(40, 0, 10));
        Face top = body.AllFaces().Single(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-6));
        double expected = 0;
        const int N = 2000;
        for (int i = 0; i < N; i++)
        {
            double y = on * (i + 0.5) / N; // each line along the edge ends where it comes to the post's cylinder
            expected += on / N * down * (1 - (y / on)) * (cx - Math.Sqrt((radius * radius) - ((y - cy) * (y - cy))));
        }
        Assert.Equal(-expected, Changed(body, body.Chamfer([EdgeChamfer.Distances(edge, on, down, top)])), 2e-3);
    }

    [Fact]
    public void What_the_chamfer_was_made_of_is_in_its_history()
    {
        Shape body = Stepped(false, -0.3, 0, 0, 0.3);
        Edge edge = EdgeAt(body, new(10, 0, 10), new(15, 0, 8.5));
        ShapeWithHistory<Shape> made = body.Chamfer([edge], 1).Value;
        Face chamfer = ShapeCasts.Face(Assert.Single(made.History.Generated(edge)));
        Assert.Contains(made.Shape.AllFaces(), f => f.IsSame(chamfer));
        Assert.Equal(body.AllFaces().Length + 1, made.Shape.AllFaces().Length);

        // No face is lost: each is in the result, or what it became is
        Assert.All(body.AllFaces(), f => Assert.True(made.Shape.AllFaces().Any(g => g.IsSame(f)) || made.History.Modified(f).Count == 1));
        Assert.Empty(body.Chamfer([edge], 1).Diagnostics.Where(static d => d.Code != ModelingToleranceApplied));
    }

    private static readonly DiagnosticCode ModelingToleranceApplied = new("modeling.tolerance-applied");

    /// <summary>
    /// A boss flush with a bar's end, by a step whose side turns away from the foot's end by an angle: the fillet goes on over the step past the boss's flat end,
    /// where there is no boss to round to, and says so (decision 87812). The chamfer stops at the end.
    /// </summary>
    [Theory]
    [InlineData(0.09, true, 0.45)]
    [InlineData(0.09, true, 0.9)]
    [InlineData(0.3, true, 0.9)]
    [InlineData(0.09, false, 0.45)]
    [InlineData(0.09, false, 0.9)]
    public void A_fillet_by_a_step_whose_side_turns_away_says_it_runs_on(double turns, bool rounded, double size)
    {
        const double R = 3;
        Shape bar = Fused(Solid.Box(new Point3D(-12, -6.6, -3), new Point3D(0, 9.6, 0)).Value.Shape,
            Along(new Vector3D(0, 0, 3), new Point3D(0, R, -3), new(4.5, R + (4.5 * turns), -3), new(4.5, 9.6, -3), new(0, 9.6, -3)));
        Shape body = Fused(bar, Shared(Solid.Cylinder(R, 2.7, new Frame3D(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitY)).Value.Shape, Solid.Box(new Point3D(-6, -6, 0), new Point3D(0, 6, 2.7)).Value.Shape));
        Edge foot = body.AllEdges().Single(e => e.AllVertices() is { Length: 2 } ends && ends.All(v => Math.Abs(v.Point.Z) < 1e-6) && new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle);
        Result<ShapeWithHistory<Shape>> made = rounded ? body.Fillet([foot], size) : body.Chamfer([foot], size);
        double added = Changed(body, made);
        if (rounded)
        {
            Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        }
        else
        {
            Assert.Equal(size * size / 2 * Math.PI * (R + (size / 3)), added, 1e-6);
            Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        }
    }

    /// <summary>
    /// A slab's edge that ends at a leaning round upright, wide enough to end the whole chamfer: ChFi3d ends it short of the upright, or past it, with a corner in the plane of the
    /// slab's end. The slab's end begins behind the upright, further in than the chamfer comes, so the corner isn't at a next side, and it says so (decision 87808).
    /// </summary>
    [Theory]
    [InlineData(2, 180, 1.1, 0.7, 15.2272)]
    [InlineData(12, 90, 0.7, 1.1, 15.2489)]
    public void A_chamfer_that_misses_a_wide_round_wall_at_its_end_says_so(double radius, double seam, double onTop, double onFront, double expected)
    {
        double leaning = 65 * Math.PI / 180, turn = seam * Math.PI / 180;
        Shape upright = Solid.Cone(radius, radius + 0.8, 8, new Frame3D(new Point3D(40 + (radius * Math.Cos(leaning)), radius * Math.Sin(leaning), 10), Direction3D.UnitZ,
            new Direction3D(Math.Cos(turn), Math.Sin(turn), 0))).Value.Shape;
        Shape body = Fused(Solid.Box(new Point3D(0, 0, 0), new Point3D(40, 30, 10)).Value.Shape, upright);
        Edge edge = EdgeAt(body, new Point3D(0, 0, 10), new Point3D(40, 0, 10));
        Face top = body.AllFaces().Single(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(static v => Math.Abs(v.Point.Z - 10) < 1e-6));
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([EdgeChamfer.Distances(edge, onTop, onFront, top)]);
        // Right, or said not to be
        Assert.True(!made.IsSuccess || Math.Abs(-Changed(body, made) - expected) < 0.01 || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd));
    }
}
