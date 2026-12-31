// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// Kernel decisions 198101 and 198102: which side of a hollow's inner wall a point is on, where that wall is the offset of a revolved spline.
/// Judged by the point's distance from the solid that was hollowed: less than the wall's thickness is wall.
/// </summary>
public class HollowSideTests
{
    // A vase turned from a spline, with a bore off its axis: hollowed by 5.917 it has two rooms, the upper's ceiling at 26.983.
    // Straight up from the first point, the line meets the room's wall after 0.0544 and its ceiling after 0.0557
    [Fact]
    public void Points_by_the_corner_of_a_hollowed_vase_s_ceiling_are_on_the_side_their_distance_says()
    {
        double[] radii = [11.4, 10.95, 8, 8.5, 14.3, 14.52];
        const double height = 32.9, wall = 5.917;
        Point3D[] profile = [.. radii.Select((r, i) => new Point3D(r, 0, height * i / 5))];
        Part vase = Revolve(FindRegions(new IShape[] { new Spline(profile), new Polyline([profile[^1], new Point3D(0, 0, height), new Point3D(0, 0, 0), profile[0]]) }).Value, Axis3D.ZAxis).Value;
        vase -= (Part)(Placement.Translation(2.63, 0, 0) * new Cylinder(1.3, 100));
        Part hollow = Hollow(vase, -wall, new ModelOffsetOptions { Join = JoinKind.Arc }).Value;
        Assert.Equal(3, hollow.Shells().Count);
        Solid solid = Assert.Single(hollow.Solids());
        ShapeList<Face> faces = vase.Faces();

        var corner = new Point3D(-6.284149602654925, 2.5394300681880813, 26.927266905291596);
        var random = new Random(5);
        int walls = 0, rooms = 0;
        for (int i = 0; i < 80; i++)
        {
            double Away() => i == 0 ? 0 : 0.2 * (random.NextDouble() - 0.5);
            Point3D point = corner + new Vector3D(Away(), Away(), Away());
            double distance = faces.Min(f => f.DistanceTo(point));
            if (Math.Abs(distance - wall) < 1e-3)
            {
                continue;
            }

            Assert.True(solid.IsInside(point) == distance < wall, $"{point}, {distance} from the vase, is on the wrong side");
            (walls, rooms) = distance < wall ? (walls + 1, rooms) : (walls, rooms + 1);
        }

        Assert.True(walls > 20 && rooms > 5, $"{walls} in the wall, {rooms} in the room");
    }

    // A loft of closed splines on a circle's seven points, in and out by turns
    private static Part Loft(double[] radii, double height, double wave)
    {
        IEnumerable<Face> sections = radii.Select((r, i) => FindRegions(new IShape[] { new Spline(Enumerable.Range(0, 7).Select(j =>
        {
            double at = 2 * Math.PI * j / 7, s = r + (j % 2 == 0 ? wave : -wave);
            return new Point3D(s * Math.Cos(at), s * Math.Sin(at), height * i / (radii.Length - 1));
        }), true) }).Value.Faces()[0]);
        return Kerf.Modeling.Operations.Loft(sections).Value.Part;
    }

    private static Solid Opened(Part loft, double thickness, int openings) =>
        Assert.Single(Hollow(loft, thickness, new ModelOffsetOptions { Openings = [.. loft.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).Take(openings)] }).Value.Solids());

    // Decision 198103: a point 7.5 outside a loft's wall, which 0.13.1 read inside: its line missed the wall, an offset of a B-spline surface.
    // How far it is, and that it is outside, is a fine mesh's word (its winding number)
    [Fact]
    public void A_point_well_outside_a_loft_s_offset_wall_is_outside() =>
        Assert.False(Opened(Loft([14.89, 12.3, 8.089, 11.579], 21.178, 2.8770632924870885), 1.2, 1).IsInside(new Point3D(-16.16198914138246, -13.137010194900679, 16.458551268518384)));

    // And points 0.01 to 0.02 outside another's, by its edge: 0.13.1 missed the wall, and with decision 78002 two lines well apart both missed it and agreed
    [Fact]
    public void Points_by_the_edge_of_a_loft_s_offset_wall_that_two_lines_miss_are_outside()
    {
        Solid wall = Opened(Loft([12.9, 8.318, 9.73], 20.2, 1.8015795791529023), -1.03, 2);
        Assert.All(new Point3D[]
        {
            new(-8.300202982613943, -3.949944706628058, 9.223215234917962),
            new(-8.043692991901315, -3.8371470712657634, 12.275581218931498),
            new(-8.093073961741547, -3.8629780427725824, 13.844416608756395),
        }, point => Assert.False(wall.IsInside(point), $"{point}"));
    }

    // A block with a spline side and that side's upper edge rounded
    private static Part Block(double length, double[] side, double height, double rounding)
    {
        Point3D[] top = [new(0, side[0], 0), new(length * 0.3, side[1], 0), new(length * 0.65, side[2], 0), new(length, side[3], 0)];
        Part block = Extrude(FindRegions(new IShape[] { new Spline(top), new Polyline([top[^1], new Point3D(length, 0, 0), new Point3D(0, 0, 0), top[0]]) }).Value, height).Value;
        return Fillet(block, block.Edges().Where(e => e.GeometryKind != GeometryKind.Line && Math.Abs(e.Center().Z - height) < 1e-6), rounding).Value;
    }

    // Decision 198103: hollowed by 2.695 where the rounding is 2.783, so that the rounding's inner wall shrinks to a sliver beside the point,
    // and no line from it can be proved. The point is 2.6896 from the end at x = 43.22, so in the wall
    [Fact]
    public void A_point_beside_a_sliver_of_an_offset_wall_is_settled_by_lines_that_agree()
    {
        Part block = Block(43.22, [13.3, 9.57, 14.5, 13.3], 25.32, 2.783);
        block -= (Part)(Placement.Translation(13.21, 2.4, 0) * new Cylinder(0.7, 100));
        block -= (Part)(Placement.Translation(6.277, 5.4, 0) * new Cylinder(1.175, 100));
        Solid solid = Assert.Single(Hollow(block, -2.695, new ModelOffsetOptions { Join = JoinKind.Arc }).Value.Solids());
        Assert.True(solid.IsInside(new Point3D(40.530391382584114, 11.671817648358257, 22.555830008013388)));
    }

    // Decision 198103: a bent pipe hollowed to a thread, whose wall no proof is tried on. Judged by the distance from the pipe's middle line
    [Fact]
    public void Points_in_a_bent_pipe_hollowed_to_a_thread_are_on_the_side_their_distance_says()
    {
        const double radius = 2.7352, wall = 2.6352;
        Point3D[] through = [new(0, 0, 0), new(2, -1.5, 12), new(-4, 3, 25), new(3, 5, 38)];
        var path = new Spline(through);
        Edge line = path.Edges()[0];
        Part pipe = Sweep(new Frame3D(through[0], new Direction3D(line.TangentAt(0))) * new Circle(radius), path).Value.Shape;
        Solid solid = Assert.Single(Hollow(pipe, -wall, new ModelOffsetOptions { Join = JoinKind.Arc }).Value.Solids());
        var random = new Random(11);
        int walls = 0, rooms = 0;
        for (int i = 0; i < 60; i++)
        {
            Point3D middle = line.PositionAt(0.2 + (0.6 * random.NextDouble()));
            Point3D point = middle + (new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5) * 0.3);
            double distance = line.DistanceTo(point);
            if (Math.Abs(distance - (radius - wall)) < 1e-3)
            {
                continue;
            }

            Assert.True(solid.IsInside(point) == distance > radius - wall, $"{point}, {distance} from the middle line, is on the wrong side");
            (walls, rooms) = distance > radius - wall ? (walls + 1, rooms) : (walls, rooms + 1);
        }

        Assert.True(walls > 10 && rooms > 10, $"{walls} in the wall, {rooms} in the room");
    }

    // Decision 198102: the second line runs in the first of the classifier's fixed directions. The block stands so that every upright wall and
    // edge, the offset one too, lies exactly along it, or a flat wall does
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Points_in_a_hollowed_block_whose_walls_lie_along_the_second_line_are_on_the_side_their_distance_says(bool upright)
    {
        const double wall = 2.2;
        double z = 1 - (1.0 / 12), r = Math.Sqrt(1 - (z * z));
        var along = new Vector3D(r * Math.Cos(0.37), r * Math.Sin(0.37), z);
        Vector3D across = along.Cross(new Vector3D(0, 0, 1)).Normalized();
        Part block = Block(30, [12, 9.5, 13, 12], 18, 2.8);
        ShapeList<Face> faces = block.Faces();
        Solid hollow = Assert.Single(Hollow(block, -wall, new ModelOffsetOptions { Join = JoinKind.Arc }).Value.Solids());
        Placement turned = Placement.FromFrame(new Frame3D(new Point3D(1, 2, 3), new Direction3D(upright ? along : across)));
        Solid solid = Assert.Single(((Part)(turned * new Part(hollow))).Solids());
        var random = new Random(7);
        int walls = 0, rooms = 0;
        for (int i = 0; i < 150; i++)
        {
            // half of them by the room's walls, near its edges too
            Point3D point = new(30 * random.NextDouble(), 13 * random.NextDouble(), 18 * random.NextDouble());
            double distance = faces.Min(f => f.DistanceTo(point));
            if (i % 2 == 0 && Math.Abs(distance - wall) > 0.6 || Math.Abs(distance - wall) < 1e-3 || !block.Solids()[0].IsInside(point))
            {
                continue;
            }

            Assert.True(solid.IsInside(turned.Transform * point) == distance < wall, $"{point}, {distance} from the block, is on the wrong side");
            (walls, rooms) = distance < wall ? (walls + 1, rooms) : (walls, rooms + 1);
        }

        Assert.True(walls > 15 && rooms > 15, $"{walls} in the wall, {rooms} in the room");
    }

    // A loft's room, open at one end. Its wall's outline has a gap of 4e-5 of its width at a corner, so its classifier cuts a sliver off along
    // a whole side. By a fine mesh the point is 0.0088 inside the wall
    private static readonly Point3D ByTheGap = new(10.049776548085234, -0.12366847828834396, 0.8957957127376716);

    private static Solid Gapped() => Opened(Loft([10.4, 10.31, 12.4], 20.7, 0.8393214358199954), -1.11, 1);

    // Decision 98105: the first line's crossing, 0.0156 from the point, falls in the sliver
    [Fact]
    public void A_line_through_the_sliver_a_gap_cuts_off_a_face_doesn_t_decide_alone() => Assert.True(Gapped().IsInside(ByTheGap));

    // Nor do any number of them together: here the fixed directions all lead through the sliver, up to most of the way along the side
    [Fact]
    public void Lines_through_the_sliver_a_gap_cuts_off_a_face_don_t_settle_a_point_between_them()
    {
        Solid solid = Gapped();
        Face wall = solid.Faces().Where(f => Tool.Surface(f, out _) is OffsetSurface)
            .Single(f => Tool.Surface(f, out Placement p)!.Value(0.99998728, 0.047616105).Transformed(p.Transform).DistanceTo(ByTheGap) < 0.02);
        Surface surface = Tool.Surface(wall, out Placement at)!;
        try
        {
            SClassifier.s_directions = [.. new[] { 0.06, 0.09, 0.13, 0.2, 0.3 }.Select(v => at.Transform * surface.Value(1 - (1.2e-5 * (1 - v)), v) - ByTheGap)];
            SClassifier.s_gapped = 0;
            Assert.True(solid.IsInside(ByTheGap));
            Assert.True(SClassifier.s_gapped > 1, $"{SClassifier.s_gapped} lines through the sliver");
        }
        finally
        {
            SClassifier.s_directions = null;
        }
    }
}
