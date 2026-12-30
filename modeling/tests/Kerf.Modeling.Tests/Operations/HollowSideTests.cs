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
}
