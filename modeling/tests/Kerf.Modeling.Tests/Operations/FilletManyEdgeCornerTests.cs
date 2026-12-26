// Corners of four edges and more, as a caller meets them (kernel decisions 87301 to 87303): the corner's warning, the exact
// corners without one, and the tags. The shapes themselves are held to the ball in the kernel's FilletManyEdgeCornerTests.
namespace Kerf.Modeling.Tests;

using Kerf.Fillets;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class FilletManyEdgeCornerTests
{
    // A pyramid 9 high on a square of 10, its tip at (0, 0, 9)
    private static Part Pyramid() => ConvexPolyhedron.Make([new(-5, -5, 0), new(5, -5, 0), new(5, 5, 0), new(-5, 5, 0), new(0, 0, 9)]).Value;

    // Four balls of radius R through one point, their centers round the axis under it: what they have in common comes to a tip of
    // four curved edges there. Uneven: two of the four lower, so that no one ball touches all four faces
    private static (Part Body, Vertex Tip, List<Edge> Edges, Point3D[] Centers, double R) Domes(bool uneven = false)
    {
        const double big = 10;
        (double Out, double Down) = uneven ? (5, Math.Sqrt(75)) : (6, 8);
        Point3D[] centers = [new(6, 0, -8), new(0, Out, -Down), new(-6, 0, -8), new(0, -Out, -Down)];
        Part body = Placement.Translation(0, 0, -2) * new Box(12, 12, 4);
        foreach (var c in centers)
            body = body.Intersect(Placement.Translation(c.X, c.Y, c.Z) * new Sphere(big)).Value;
        var tip = body.Vertices().Single(v => v.Position.DistanceTo(new Point3D(0, 0, 0)) < 1e-6);
        var edges = body.Edges().Where(e => e.Vertices().Any(v => v.IsSame(tip))).OrderBy(e => Math.Atan2(e.Center().Y, e.Center().X)).ToList();
        Assert.Equal(4, edges.Count);
        return (body, tip, edges, centers, big);
    }

    private static List<Edge> AtTip(Part pyramid) => [.. pyramid.Edges().Where(e => e.Center().Z > 1).OrderBy(e => Math.Atan2(e.Center().Y, e.Center().X))];

    [Fact]
    public void Any_of_a_pyramids_four_edges_are_built_without_a_warning()
    {
        Part pyramid = Pyramid();
        var edges = AtTip(pyramid);
        Assert.Equal(4, edges.Count);
        foreach (var some in new[] { edges, [edges[0], edges[1], edges[2]], [edges[0], edges[1]], [edges[0], edges[2]], [edges[0]] })
        {
            var made = Fillet(pyramid, some, 1);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == FilletDiagnostics.CornerPatched);
            Assert.True(made.Value.IsValid);
        }
    }

    [Fact]
    public void All_four_among_curved_faces_are_built_with_a_warning()
    {
        var (body, tip, edges, _, _) = Domes(uneven: true);
        Result<Part> made = Fillet(body, edges, 0.4);
        Assert.True(made.IsSuccess, made.Error?.Message);
        var warned = Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.CornerPatched);
        Assert.False(warned.IsError);
        Assert.Contains("where 4 edges meet and 4 of them are rounded", warned.Message, StringComparison.Ordinal);
        Assert.True(warned.TryGetValue("off", out double off) && off is > 0.004 and < 0.4);
        Assert.True(warned.TryGetValue("radius", out double radius) && radius == 0.4);
        Assert.Equal(5, warned.Shapes.Length);
        Assert.True(tip.Position.DistanceTo(new Point3D(0, 0, 0)) < 1e-6);
    }

    [Fact]
    public void All_four_leave_one_ball_at_the_tip()
    {
        // The four sides lean alike, so one ball touches them all: its center r / sin(the tip's half angle, at a side's middle) under the tip
        Part pyramid = Pyramid();
        Part made = Fillet(pyramid, AtTip(pyramid), 1).Value;
        var ball = made.Faces().Where(f => f.GeometryKind == GeometryKind.Sphere).ToList();
        double depth = 1 / Math.Sin(Math.Atan2(5, 9));
        Assert.Single(ball);
        Assert.All(ball[0].Vertices(), v => Assert.Equal(1, v.Position.DistanceTo(new Point3D(0, 0, 9 - depth)), 1e-7));
    }

    [Theory]
    [InlineData(5.1, 5.1)]
    [InlineData(5.7, 4.7)]
    [InlineData(6.8, 3.8)]
    public void A_nearly_smooth_edge_at_the_tip_does_not_stand_in_the_balls_way(double x, double y)
    {
        // The edge up to (x, y, 0) turns by 0.03 to 0.1 radians, about where ChFi3d takes it for smooth: it rolls its neighbors' rounds on over it
        Part gem = ConvexPolyhedron.Make([new(10, 0, 0), new(x, y, 0), new(0, 10, 0), new(-10, 0, 0), new(0, -10, 0), new(0, 0, 9), new(0, 0, -8)]).Value;
        var tip = gem.Edges().Where(e => e.Vertices().Any(v => v.Position.Z > 5)).ToList();
        Assert.Equal(5, tip.Count);
        var made = Fillet(gem, tip, 0.4);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == FilletDiagnostics.CornerPatched);
        Assert.InRange(made.Value.Faces().Count(f => f.GeometryKind == GeometryKind.Sphere), 2, 3);
        Assert.InRange(FilletCornerGapTests.OffTheBall(gem, made.Value, new(0, 0, 9), 0.4), 0, 1e-5);
    }

    [Fact]
    public void Tags_outlive_a_miter()
    {
        Part pyramid = Pyramid();
        var edges = AtTip(pyramid);
        var side = pyramid.Faces().Single(f => f.Edges().Any(e => e.IsSame(edges[0])) && f.Edges().Any(e => e.IsSame(edges[1])));
        var back = pyramid.Faces().Single(f => f.Edges().Any(e => e.IsSame(edges[2])) && f.Edges().Any(e => e.IsSame(edges[3])));
        Part tagged = pyramid.WithTag("side", side).WithTag("back", back);
        var asked = AtTip(tagged);
        Part made = Fillet(tagged, [asked[0], asked[1]], 1).Value;
        Assert.True(made.TaggedFace("side").Value.Area < side.Area);
        Assert.InRange(made.TaggedFace("back").Value.Area, 0.9 * back.Area, back.Area);
    }

    [Theory]
    [InlineData(0, 1, 1.0)]
    [InlineData(0, 2, 1.0)]
    [InlineData(1, 2, 1.8)]
    public void Two_rounds_among_curved_faces_meet_in_the_miter(int first, int second, double ratio)
    {
        // A ball of radius r on two of the balls has its center R - r from both centers
        const double r = 0.4;
        var (body, tip, edges, centers, big) = Domes();
        Edge one = edges[first], two = edges[second];
        var asked = new[] { new EdgeFillet((global::Kerf.Topology.Edge)one, r), new EdgeFillet((global::Kerf.Topology.Edge)two, ratio * r) };
        Part Round(params EdgeFillet[] on)
        {
            var made = FilletOperations.Fillet((global::Kerf.Topology.Shape)body, on);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == FilletDiagnostics.CornerPatched);
            return new Part(made.Value.Shape);
        }
        Part both = Round(asked), alone = Round(asked[0]), other = Round(asked[1]);

        // Inside each round alone, and every point of its new faces near the tip on one of the two, to a thousandth of the radius: past
        // the tip, where its edge ends, ChFi3d carries a fitted round on only so well (5.3e-4 off at the wider of 0.4 and 0.72)
        double volume = both.Volume;
        Assert.Equal(volume, both.Intersect(alone).Value.Volume, 1e-5);
        Assert.Equal(volume, both.Intersect(other).Value.Volume, 1e-5);
        Point3D[] Beside(Edge e) => [.. centers.OrderBy(c => Math.Abs(c.DistanceTo(e.PositionAt(0.5)) - big)).Take(2)];
        var rounds = new[] { (Rests: Beside(one), Radius: r), (Rests: Beside(two), Radius: ratio * r) };
        int seen = 0;
        foreach (var face in both.Faces())
        {
            foreach (var p in face.Tessellate(0.02).Value.Vertices.Where(p => p.DistanceTo(tip.Position) < 2))
            {
                if (centers.Any(c => Math.Abs(p.DistanceTo(c) - big) < 1e-5))
                    continue; // a face of the body, or the round's contact on it
                var n = face.NormalAt(p);
                Assert.Contains(rounds, q => q.Rests.All(c => Math.Abs((p - q.Radius * new Vector3D(n.X, n.Y, n.Z)).DistanceTo(c) - big + q.Radius) < 1e-3 * q.Radius));
                seen++;
            }
        }
        Assert.True(seen > 20);
    }
}
