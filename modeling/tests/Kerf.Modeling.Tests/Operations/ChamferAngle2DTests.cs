using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// A 2D chamfer by a distance and an angle is at that angle from its reference edge whatever angle the corner's edges make
/// (OPS-A review S2, decision 66002). Before, the second distance was the distance times the angle's tangent, that angle only
/// at a right-angled corner: on a parallelogram's 60° corner, 30° asked gave 35.10°, and on its 120° corner 21.21°.
/// </summary>
public class ChamferAngle2DTests
{
    private static readonly double Height = 5 * Math.Sqrt(3);

    // Its corner at (0, 0) is 60°, at (20, 0) 120°
    private static Polygon Parallelogram() =>
        new(new Point3D(0, 0, 0), new Point3D(20, 0, 0), new Point3D(25, Height, 0), new Point3D(5, Height, 0));

    // The distance from a point to the line through two others
    private static double FromLine(Point3D p, Point3D a, Point3D b) => (p - a).Cross(b - a).Magnitude / (b - a).Magnitude;

    private static bool OnLineOf(Point3D p, Edge edge) => FromLine(p, edge.Vertices()[0].Center(), edge.Vertices()[1].Center()) < 1e-9;

    [Theory]
    [InlineData(0.0, 30.0)]
    [InlineData(0.0, 45.0)]
    [InlineData(0.0, 60.0)]
    [InlineData(20.0, 30.0)]
    [InlineData(20.0, 45.0)]
    public void A_chamfer_by_an_angle_at_a_corner_that_isnt_square_is_at_that_angle_from_its_reference_edge(double cornerX, double degrees)
    {
        Polygon shape = Parallelogram();
        Vertex vertex = shape.Vertices().Single(v => v.Center().DistanceTo(new Point3D(cornerX, 0, 0)) < 1e-9);
        Point3D corner = vertex.Center();
        var original = shape.Edges().ToList();
        foreach (Edge reference in original.Where(e => e.Vertices().Any(v => v.IsSame(vertex))))
        {
            Sketch made = Chamfer(shape, [vertex], 2, Angle.FromDegrees(degrees), reference).Value;
            // The chamfer's edge is the one on no line of the parallelogram's
            Edge cut = made.Edges().Single(e => !original.Any(o => e.Vertices().All(v => OnLineOf(v.Center(), o))));
            var ends = cut.Vertices().Select(v => v.Center()).ToList();
            Point3D onReference = ends.Single(p => OnLineOf(p, reference)), onOther = ends.Single(p => !OnLineOf(p, reference));
            Assert.Equal(2, corner.DistanceTo(onReference), 9);
            Assert.Equal(degrees, (corner - onReference).AngleTo(onOther - onReference).Degrees, 9);
        }
    }

    // OPS-A review S2: a corner of 120° with 60° asked closes no triangle: refused as S1's 3D chamfer is, saying the largest
    // angle that fits, where before it was built at 38.79°
    [Fact]
    public void An_angle_that_with_the_corner_reaches_180_degrees_is_no_solution()
    {
        Polygon shape = Parallelogram();
        Vertex vertex = shape.Vertices().Single(v => v.Center().DistanceTo(new Point3D(20, 0, 0)) < 1e-9);
        var made = Chamfer(shape, [vertex], 2, Angle.FromDegrees(60));
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.NoSolution, made.Error!.Code);
        Assert.Contains("its edges meet at 120°", made.Error.Message);
        Assert.Contains("less than 60°", made.Error.Message);
    }

    // At a right-angled corner the second distance is the distance times the tangent, as before: the same shape, bit for bit
    [Theory]
    [InlineData(10.0)]
    [InlineData(30.0)]
    [InlineData(45.0)]
    [InlineData(60.0)]
    [InlineData(80.0)]
    public void At_right_angled_corners_the_angle_gives_exactly_what_the_tangent_gave(double degrees)
    {
        var rectangle = new Rectangle(20, 10);
        var vertices = rectangle.Vertices();
        double second = 1 * Math.Tan(Angle.FromDegrees(degrees).Degrees * Constants.DegToRad);
        Sketch before = Chamfer(rectangle, vertices, 1, second).Value;
        Sketch now = Chamfer(rectangle, vertices, 1, Angle.FromDegrees(degrees)).Value;
        Assert.Equal(before.Area, now.Area);
        var points = before.Vertices().Select(v => v.Center()).ToList();
        Assert.Equal(points.Count, now.Vertices().Count);
        Assert.All(now.Vertices(), v => Assert.Contains(v.Center(), points));
    }

    // Corners of two angles take two second distances, which the kernel's 2D chamfer, one pair of distances a call, builds one
    // group after the other: each corner's triangle is the one its own angle makes
    [Theory]
    [InlineData(30.0)]
    [InlineData(45.0)]
    public void Corners_of_different_angles_each_take_their_own_second_distance(double degrees)
    {
        Polygon shape = Parallelogram();
        Sketch made = Chamfer(shape, shape.Vertices(), 2, Angle.FromDegrees(degrees)).Value;
        double a = degrees * Math.PI / 180, removed = 0;
        foreach (double corner in new[] { Math.PI / 3, 2 * Math.PI / 3, Math.PI / 3, 2 * Math.PI / 3 })
            removed += 0.5 * 2 * (2 * Math.Sin(a) / Math.Sin(corner + a)) * Math.Sin(corner);
        Assert.Equal(shape.Area - removed, made.Area, 1e-9 * made.Area);
        Assert.Equal(8, made.Edges().Count);

        // The curve's corners the same way
        Curve outline = new(shape.Faces()[0].OuterWire().Value);
        Curve chamfered = Chamfer(outline, outline.Vertices(), 2, Angle.FromDegrees(degrees)).Value;
        Assert.Equal(8, chamfered.Edges().Count);
        Assert.Equal(made.Edges().Sum(e => e.Length), chamfered.Edges().Sum(e => e.Length), 9);
    }
}
