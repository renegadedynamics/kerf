// Kernel decisions 89552 to 89556: a distance to a face, where its foot lies by a corner's line or the face is very large.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class DistanceFootSideTests
{
    // An ordinary L plate 10 thick, from 1 above and below it: a point just off the line from a corner to an edge read
    // 18.028, 12.042, 10.05 or 14.345, by where the outline started
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(5)]
    public void APlateIsAsFarAsItsFaceIs(int start)
    {
        Point3D[] corners = [new(100, 0, 0), new(100, 40, 0), new(40, 40, 0), new(40, 100, 0), new(0, 100, 0), new(0, 0, 0)];
        Sketch outline = FillOutline(new Polyline([.. Enumerable.Range(0, 7).Select(i => corners[(i + start) % 6])])).Value;
        Part plate = Extrude(outline, 10).Value;
        foreach (var (x, y) in new[] { (22, 41.475999), (28, 40.983999), (10, 42.459999), (25.689999, 51.999999) })
        {
            Assert.Equal(1, plate.DistanceTo(new Point3D(x, y, 11)), 1e-9);
            Assert.Equal(1, plate.DistanceTo(new Point3D(x, y, -1)), 1e-9);
            Assert.Equal(1, outline.DistanceTo(new Point3D(x, y, 1)), 1e-9);
        }
    }

    // Each side of 1 km across, and far past it: the distance is given, not refused as unproved
    [Theory]
    [InlineData(3e5)]
    [InlineData(4e5)]
    [InlineData(1e6)]
    [InlineData(1e7)]
    public void AVeryLargePartIsMeasured(double radius)
    {
        Part part = new Cylinder(radius, radius);
        Part box = Placement.Translation(3 * radius, 0, 0) * new Box(10, 10, 10);
        var point = new Point3D(3 * radius, 0, 0);
        Assert.Equal(2 * radius, part.DistanceTo(point), 1e-9 * radius);
        Assert.Equal(2 * radius - 5, part.DistanceTo(box), 1e-9 * radius);
        Assert.Equal(2 * radius - 5, Assert.Single(part.Distances(box)), 1e-9 * radius);
        Assert.Equal(radius, part.ClosestPoints(point).OnThis.X, 1e-9 * radius);
    }
}
