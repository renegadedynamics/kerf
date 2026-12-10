using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// A 2D chamfer by a distance and an angle is at that angle from its reference edge whatever angle the corner's edges make
/// (OPS-A review S2, decision 3104). Before, the second distance was the distance times the angle's tangent, that angle only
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

    // OPS-A re-review, RB1: where a straight reference edge meets an arc, the chamfer's line is drawn at the angle from the
    // point at the distance along the reference, and the second distance is the length along the arc to where it meets
    // it, as the kernel measures it. Before, it was the straight triangle's side by the arc's tangent: 40° asked on this
    // circular segment's corner gave 52.77°, 50° gave 128.99°, and 60°, which exists, was refused
    [Theory]
    [InlineData(-4.0, 20.0)]
    [InlineData(-4.0, 40.0)]
    [InlineData(-4.0, 50.0)]
    [InlineData(-4.0, 60.0)]
    [InlineData(4.0, 20.0)]
    [InlineData(4.0, 40.0)]
    [InlineData(4.0, 50.0)]
    [InlineData(4.0, 60.0)]
    public void At_a_corner_of_a_line_and_a_convex_arc_the_chamfer_is_at_the_angle_from_the_line(double cornerX, double degrees) =>
        AtTheAngle(Segment(), new Point3D(cornerX, -3, 0), Point3D.Origin, degrees);

    // A major segment of a circle of radius 5 about the origin: the chord y = -3 meets the arc at 126.87° by its tangent.
    // Its arc and chord meet at both their ends, its only two corners
    private static Sketch Segment() => FillOutline(new IShape[]
    {
        new ThreePointArc(new Point3D(4, -3, 0), new Point3D(0, 5, 0), new Point3D(-4, -3, 0)),
        new Line(new Point3D(-4, -3, 0), new Point3D(4, -3, 0)),
    }).Value;

    // Decision 3113: an arc and its chord meet at both ends, and a corner handed down as the pair of them was chamfered at
    // whichever end the kernel found first: asked at (4, -3), the chamfer was at (-4, -3), by every form. Each form now
    // chamfers the corner asked, measured from it, and leaves the other corner as it was
    [Theory]
    [InlineData(-4.0, "one distance")]
    [InlineData(4.0, "one distance")]
    [InlineData(-4.0, "two distances")]
    [InlineData(4.0, "two distances")]
    [InlineData(-4.0, "two distances from the arc")]
    [InlineData(4.0, "two distances from the arc")]
    [InlineData(-4.0, "an angle")]
    [InlineData(4.0, "an angle")]
    public void On_a_face_of_two_corners_the_chamfer_is_at_the_corner_asked(double cornerX, string form)
    {
        Sketch segment = Segment();
        Point3D cornerAt = new(cornerX, -3, 0), otherAt = new(-cornerX, -3, 0);
        Vertex vertex = segment.Vertices().Single(v => v.Center().DistanceTo(cornerAt) < 1e-9);
        Edge chord = segment.Edges().Single(e => e.GeometryKind == GeometryKind.Line);
        Edge arc = segment.Edges().Single(e => e.GeometryKind == GeometryKind.Circle);
        // Along the chord, and along the arc (an arc length: its chord from the corner is 2·5·sin(length / 10))
        var (made, alongChord, alongArc) = form switch
        {
            "one distance" => (Chamfer(segment, [vertex], 1), 1.0, 1.0),
            "two distances" => (Chamfer(segment, [vertex], 1, 0.5, chord), 1.0, 0.5),
            "two distances from the arc" => (Chamfer(segment, [vertex], 0.5, 1, arc), 1.0, 0.5),
            _ => (Chamfer(segment, [vertex], 1, Angle.FromDegrees(60), chord), 1.0, double.NaN),
        };
        Sketch chamfered = made.Value;
        Assert.True(chamfered.IsValid);
        var corners = chamfered.Vertices().Select(v => v.Center()).ToList();
        Assert.Contains(corners, p => p.DistanceTo(otherAt) < 1e-9);
        Assert.DoesNotContain(corners, p => p.DistanceTo(cornerAt) < 1e-6);
        Edge cut = chamfered.Edges().Single(e => e.GeometryKind == GeometryKind.Line && Math.Abs(e.Vertices()[0].Center().Y + 3) + Math.Abs(e.Vertices()[1].Center().Y + 3) > 1e-9);
        var ends = cut.Vertices().Select(v => v.Center()).ToList();
        Point3D onChord = ends.Single(p => Math.Abs(p.Y + 3) < 1e-9), onArc = ends.Single(p => Math.Abs(p.Y + 3) >= 1e-9);
        Assert.Equal(alongChord, cornerAt.DistanceTo(onChord), 9);
        Assert.Equal(5, onArc.DistanceTo(Point3D.Origin), 9);
        if (double.IsNaN(alongArc))
            Assert.Equal(60, (cornerAt - onChord).AngleTo(onArc - onChord).Degrees, 9);
        else
            Assert.Equal(2 * 5 * Math.Sin(alongArc / 10), cornerAt.DistanceTo(onArc), 9);
    }

    // The 2D fillet takes its corner by vertex: it was at the corner asked already, and still is
    [Theory]
    [InlineData(-4.0)]
    [InlineData(4.0)]
    public void On_a_face_of_two_corners_the_fillet_is_at_the_corner_asked(double cornerX)
    {
        Sketch segment = Segment();
        Point3D cornerAt = new(cornerX, -3, 0), otherAt = new(-cornerX, -3, 0);
        Vertex vertex = segment.Vertices().Single(v => v.Center().DistanceTo(cornerAt) < 1e-9);
        Sketch filleted = Fillet(segment, [vertex], 0.5).Value;
        var corners = filleted.Vertices().Select(v => v.Center()).ToList();
        Assert.Contains(corners, p => p.DistanceTo(otherAt) < 1e-9);
        Assert.DoesNotContain(corners, p => p.DistanceTo(cornerAt) < 1e-6);
        Edge round = filleted.Edges().Single(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.ArcCenter!.Value.DistanceTo(e.PositionAt(0)) - 0.5) < 1e-9);
        Assert.True(round.ArcCenter!.Value.DistanceTo(cornerAt) < 1.5, $"{round.ArcCenter}");
    }

    // An arc bulging into the face: a square's top side bowed down, the circle of radius 5 about (0, 8)
    [Theory]
    [InlineData(30.0)]
    [InlineData(45.0)]
    [InlineData(70.0)]
    public void At_a_corner_of_a_line_and_a_concave_arc_the_chamfer_is_at_the_angle_from_the_line(double degrees)
    {
        Sketch bowed = FillOutline(new IShape[]
        {
            new Line(new Point3D(-4, -3, 0), new Point3D(4, -3, 0)),
            new Line(new Point3D(4, -3, 0), new Point3D(4, 5, 0)),
            new ThreePointArc(new Point3D(4, 5, 0), new Point3D(0, 3, 0), new Point3D(-4, 5, 0)),
            new Line(new Point3D(-4, 5, 0), new Point3D(-4, -3, 0)),
        }).Value;
        AtTheAngle(bowed, new Point3D(4, 5, 0), new Point3D(0, 8, 0), degrees);
    }

    // The chamfer of the corner at `corner` by 1 along its straight edge at `degrees` from it: its line starts 1 along the
    // straight edge, makes the angle with it, and ends on the arc (radius 5 about `centre`)
    private static void AtTheAngle(Sketch shape, Point3D cornerAt, Point3D centre, double degrees)
    {
        Vertex vertex = shape.Vertices().Single(v => v.Center().DistanceTo(cornerAt) < 1e-9);
        var at = shape.Edges().Where(e => e.Vertices().Any(v => v.IsSame(vertex))).ToList();
        Edge straight = at.Single(e => e.GeometryKind == GeometryKind.Line);
        Sketch made = Chamfer(shape, [vertex], 1, Angle.FromDegrees(degrees), straight).Value;
        var original = shape.Edges().ToList();
        Edge cut = made.Edges().Single(e => e.GeometryKind == GeometryKind.Line && !original.Any(o => o.GeometryKind == GeometryKind.Line
                                                                         && e.Vertices().All(v => OnLineOf(v.Center(), o))));
        var ends = cut.Vertices().Select(v => v.Center()).ToList();
        Point3D onStraight = ends.Single(p => OnLineOf(p, straight)), onArc = ends.Single(p => !OnLineOf(p, straight));
        Assert.Equal(1, cornerAt.DistanceTo(onStraight), 9);
        Assert.Equal(5, centre.DistanceTo(onArc), 9);
        Assert.Equal(degrees, (cornerAt - onStraight).AngleTo(onArc - onStraight).Degrees, 9);
    }

    // An angle from an arc is no one direction: refused, saying to give two distances, where it was built by the tangent
    [Fact]
    public void An_arc_as_the_reference_of_a_chamfer_by_an_angle_is_refused()
    {
        Sketch segment = FillOutline(new IShape[]
        {
            new ThreePointArc(new Point3D(4, -3, 0), new Point3D(0, 5, 0), new Point3D(-4, -3, 0)),
            new Line(new Point3D(-4, -3, 0), new Point3D(4, -3, 0)),
        }).Value;
        Vertex vertex = segment.Vertices().Single(v => v.Center().DistanceTo(new Point3D(-4, -3, 0)) < 1e-9);
        Edge arc = segment.Edges().Single(e => e.GeometryKind == GeometryKind.Circle);
        var made = Chamfer(segment, [vertex], 1, Angle.FromDegrees(30), arc);
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.NoSolution, made.Error!.Code);
        Assert.Contains("give two distances", made.Error.Message);
        // Two distances there build
        Assert.True(Chamfer(segment, [vertex], 1, 0.5, arc).IsSuccess);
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
