// OCCT #305 (kernel decision 2643): two edges on offset ellipse arcs that cross twice. The kernel's distance now gives
// both crossings among its solutions; Kerf.Modeling's distance and closest points read its value and first solution,
// which are as they were.
using Kerf.Construction;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class DistanceCrossingTests
{
    private static Edge OffsetEllipseArc(Point3D centre, double angle, double major, double minor, double u1, double u2)
    {
        Direction3D z = new(0, 0, 1);
        Frame3D frame = new Frame3D(centre, z).Rotated(new Axis3D(centre, z), Angle.FromRadians(angle));
        TrimmedCurve3D arc = GeometryOperations.Arc(new Ellipse3D(frame, major, minor), Angle.FromRadians(u1), Angle.FromRadians(u2)).Value;
        return ShapeFactory.FromCurve(new OffsetCurve3D(arc, 1.358370, z)).Value;
    }

    [Fact]
    public void Edges_that_cross_twice_are_no_distance_apart_at_the_crossing_found_first()
    {
        Edge a = OffsetEllipseArc(new Point3D(-10.1267, -3.83438, 0), 3.05018, 3.28231, 3.22419, 3.74954, 8.81587);
        Edge b = OffsetEllipseArc(new Point3D(-4.28788, -4.29777, 0), 0.179513, 3.7124, 3.54058, 3.42763, 8.6199);
        Assert.True(a.DistanceTo(b) < 1e-9);
        Assert.True(a.DistanceTo(b) < 1e-9);

        var (onA, onB) = a.ClosestPoints(b);
        Point3D bottom = new(-7.845690560378543, -7.830647024529389, 0);
        Assert.True(new Vector3D(bottom, onA).Magnitude < 1e-12);
        Assert.True(new Vector3D(bottom, onB).Magnitude < 1e-9);
    }
}
