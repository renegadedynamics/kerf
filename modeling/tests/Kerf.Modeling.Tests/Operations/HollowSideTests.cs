// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// Kernel decisions 98101 and 98102: which side of a hollow's inner wall a point is on, where that wall is the offset of a revolved spline.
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

    // Decision 98103: a point 7.5 outside a loft's wall, which 0.13.1 read inside: its line missed the wall, an offset of a B-spline surface.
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

    // Decision 98104: a rounded block with a spline side, hollowed by 2.695 where the rounding is 2.783, so that the rounding's inner wall
    // shrinks to a sliver beside the point, and no line from it can be proved. The point is 2.6896 from the end at x = 43.22, so in the wall
    [Fact]
    public void A_point_beside_a_sliver_of_an_offset_wall_is_settled_by_lines_that_agree()
    {
        Point3D[] top = [new(0, 13.3, 0), new(43.22 * 0.3, 9.57, 0), new(43.22 * 0.65, 14.5, 0), new(43.22, 13.3, 0)];
        Part block = Extrude(FindRegions(new IShape[] { new Spline(top), new Polyline([top[^1], new Point3D(43.22, 0, 0), new Point3D(0, 0, 0), top[0]]) }).Value, 25.32).Value;
        block = Fillet(block, block.Edges().Where(e => e.GeometryKind != GeometryKind.Line && Math.Abs(e.Center().Z - 25.32) < 1e-6), 2.783).Value;
        block -= (Part)(Placement.Translation(13.21, 2.4, 0) * new Cylinder(0.7, 100));
        block -= (Part)(Placement.Translation(6.277, 5.4, 0) * new Cylinder(1.175, 100));
        Solid solid = Assert.Single(Hollow(block, -2.695, new ModelOffsetOptions { Join = JoinKind.Arc }).Value.Solids());
        Assert.True(solid.IsInside(new Point3D(40.530391382584114, 11.671817648358257, 22.555830008013388)));
    }
}
