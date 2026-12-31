// Corners of four edges and more, as a caller meets them (kernel decisions 3936 to 3938): the corner's warning, the exact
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

    // Kernel decision 3944: a Boolean between the runs lost a crossing in one order of the five and gave the box back without its pocket
    private static readonly Point3D[] s_pocket = [
        new(-89.553626018089858, -39.531209252128178, -20.431141967020633),
        new(-53.446878001404698, -83.634606737260526, -12.193596180238986),
        new(44.423060219962842, -89.016157217123407, 10.134864330119132),
        new(97.197649367761798, 7.802737287169176, 22.17508169565675),
        new(23.507838901714603, 97.049563816921506, 5.3631775204921608),
        new(-78.316174937207052, 59.559494512210961, -17.867382479106787),
        new(-3.8181873718329449, 28.570388885480533, 41.548346911977426)];

    [Fact]
    public void Five_rounds_in_a_pocket_are_all_there_in_any_order()
    {
        Part pocket = ConvexPolyhedron.Make(s_pocket).Value;
        Part body = (new Box(600, 600, 600) - pocket);
        double[] radii = [63.098506499405602, 69.059493460123093, 88.252226932544474, 75.664658772111935, 73.13093624193364];
        int[] from = [0, 1, 5, 2, 4];
        var edges = from.Select(i => body.Edges().Single(e => Joins(e, s_pocket[i], s_pocket[6]))).ToList();
        double least = body.Volume;
        foreach (int[] order in new int[][] { [0, 1, 2, 3, 4], [4, 3, 2, 1, 0], [3, 4, 2, 0, 1] })
        {
            var made = FilletOperations.Fillet((global::Kerf.Topology.Shape)body, order.Select(i => new EdgeFillet((global::Kerf.Topology.Edge)edges[i], radii[i])));
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == FilletDiagnostics.CornerPatched);
            // Each round adds: 623.199, 491.259, 5418.986, 1984.147 and 5396.798 alone, less where two add the same
            Assert.Equal(215662954.878, new Part(made.Value.Shape).Volume, 0.5);
        }
        Assert.Equal(215649837.261, least, 0.5);
    }

    // The same decision: one round of the three gone in part (336.745511), and the corner patched in the other orders
    private static readonly Point3D[] s_hull = [
        new(-45.440105038693012, 51.233195666752636, -16.974528501391763),
        new(-43.81293548692291, 50.197138409197464, -13.057707724326903),
        new(-50.551489078545394, 61.000159067735879, -9.1422666174829175),
        new(-33.098989336017794, 57.258653539827712, -18.002472607905833),
        new(-32.582898310780834, 62.848298255920113, -11.00301858189543),
        new(-42.342044173271645, 50.378344351051147, -16.582386706164463)];

    [Fact]
    public void Three_rounds_on_a_hull_are_all_there_in_any_order()
    {
        const double r = 0.42252670218869792;
        Part body = ConvexPolyhedron.Make(s_hull).Value;
        List<Edge> edges = [.. new[] { (1, 4), (1, 5), (0, 1) }.Select(k => body.Edges().Single(e => Joins(e, s_hull[k.Item1], s_hull[k.Item2])))];
        foreach (int[] order in new int[][] { [0, 1, 2], [2, 1, 0], [1, 2, 0], [0, 2, 1] })
        {
            var made = Fillet(body, order.Select(i => edges[i]), r);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == FilletDiagnostics.CornerPatched);
            Assert.Equal(336.729881, made.Value.Volume, 2e-6);
        }
    }

    // Kernel decision 3948: in the shape's own order ChFi3d can't make one of the runs that it makes in the order asked, and the corner was patched
    [Theory]
    [InlineData(false, 196.939492)]
    [InlineData(true, 699.942157)]
    public void A_run_that_one_order_cannot_make_is_made_in_the_order_asked(bool onBlock, double volume)
    {
        Part body = onBlock
            ? new Part(Kerf.Booleans.BooleanOperations.Fuse([(Shape)(Placement.Translation(0, 0, -2) * new Box(10, 10, 4))], [(Shape)Pyramid()]).Value.Shape)
            : Pyramid();
        (Point3D A, Point3D B, double R)[] asked = onBlock
            ? [(new(5, -5, 0), new(5, 5, 0), 0.12), (new(5, 5, -4), new(5, 5, 0), 0.1056), (new(5, 5, -4), new(5, -5, -4), 0.0912),
                (new(5, -5, -4), new(5, -5, 0), 0.0768), (new(-5, 5, 0), new(5, 5, 0), 0.12), (new(5, 5, -4), new(-5, 5, -4), 0.1056)]
            : [(new(5, -5, 0), new(5, 5, 0), 2.5), (new(5, 5, 0), new(-5, 5, 0), 2.2), (new(-5, -5, 0), new(0, 0, 9), 1.9),
                (new(-5, -5, 0), new(-5, 5, 0), 1.6), (new(5, 5, 0), new(0, 0, 9), 2.5), (new(-5, -5, 0), new(5, -5, 0), 2.2)];
        var made = FilletOperations.Fillet((Shape)body, asked.Select(x => new EdgeFillet((Kerf.Topology.Edge)body.Edges().Single(e => Joins(e, x.A, x.B)), x.R)));
        if (OperatingSystem.IsLinux() && onBlock && made.IsFailure)
        {
            // Linux finds no face for one of the corners that the Mac patches, and refuses; for 0.15.0
            Assert.Contains("no face was found that closes it there", made.Error!.Message, StringComparison.Ordinal);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Diagnostic[] patched = [.. made.Diagnostics.Where(d => d.Code == FilletDiagnostics.CornerPatched)];
        if (OperatingSystem.IsMacOS() && onBlock && patched.Length > 0)
        {
            // The Mac patches two of the corners, 0.012 and 0.021 off the ball, and says so; the volume is 8.6e-5 over; for 0.15.0
            Assert.InRange(patched.Length, 1, 2);
            Assert.All(patched, d => Assert.InRange(d.TryGetValue("off", out double off) ? off : double.NaN, 0, 0.022));
            Assert.Equal(volume, new Part(made.Value.Shape).Volume, 1e-4);
            return;
        }
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == FilletDiagnostics.CornerPatched);
        Assert.Equal(volume, new Part(made.Value.Shape).Volume, 2e-5);
    }

    private static bool Joins(Edge e, Point3D a, Point3D b) =>
        e.Vertices().Any(v => v.Position.DistanceTo(a) < 1e-6) && e.Vertices().Any(v => v.Position.DistanceTo(b) < 1e-6);

    [Theory]
    [InlineData(0.2)]
    [InlineData(0.5)]
    [InlineData(1.0)]
    public void A_sharp_uneven_tip_keeps_the_ball(double r)
    {
        // Kernel decision 3944: the ball's pole fell inside its piece, and the fillet was refused as "Unorientable shape"
        Part body = ConvexPolyhedron.Make([new(10, 3, 0), new(-3, 10, 0), new(-9, -5, 0), new(7, -7, 0), new(-3, -3, 72)]).Value;
        var made = Fillet(body, body.Edges().Where(e => e.Center().Z > 1), r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == FilletDiagnostics.CornerPatched);

        // At every point of the rounds a ball of the radius that touches it there is inside the four sides and rests on two of them
        var sides = body.Faces().Where(f => f.Center().Z > 1).Select(f => (On: f.Center(), Out: f.NormalAt(f.Center()))).ToList();
        Assert.Equal(4, sides.Count);
        int seen = 0;
        foreach (var face in made.Value.Faces().Where(f => f.GeometryKind != GeometryKind.Plane))
        {
            foreach (var p in face.Tessellate(0.02 * r).Value.Vertices.Where(p => p.Z > 20))
            {
                var center = p - r * face.NormalAt(p);
                double[] depths = [.. sides.Select(s => new Vector3D(center, s.On).Dot(s.Out)).Order()];
                Assert.Equal(r, depths[0], 1e-6);
                Assert.Equal(r, depths[1], 1e-6);
                seen++;
            }
        }
        Assert.True(seen > 100);
    }

    [Fact]
    public void Radii_that_differ_by_a_rounding_error_are_one()
    {
        // 0.1 + 0.2 is 0.30000000000000004 (kernel decision 3945)
        Part pyramid = Pyramid();
        var edges = AtTip(pyramid);
        Part Round(params double[] radii) =>
            new(FilletOperations.Fillet((global::Kerf.Topology.Shape)pyramid, edges.Select((e, i) => new EdgeFillet((global::Kerf.Topology.Edge)e, radii[i]))).Value.Shape);
        Part one = Round(0.3, 0.3, 0.3, 0.3);
        Assert.Single(one.Faces(), f => f.GeometryKind == GeometryKind.Sphere);
        foreach (var near in new[] { Round(0.3, 0.1 + 0.2, 0.3, 0.3), Round(0.1 + 0.2, 0.3, 0.3, 0.3), Round(0.3, 0.3 + 5e-8, 0.3 - 4e-8, 0.3) })
        {
            Assert.Single(near.Faces(), f => f.GeometryKind == GeometryKind.Sphere);
            Assert.Equal(one.Volume, near.Volume, 1e-5);
        }
        // A thousandth apart they differ, and leave the miter
        Assert.DoesNotContain(Round(0.3, 0.301, 0.3, 0.3).Faces(), f => f.GeometryKind == GeometryKind.Sphere);
    }

    [Fact]
    public void A_lofted_basins_rim_is_built_and_its_mitred_corners_said()
    {
        // SolidCore's fillets/1080 (kernel decision 3946): the walls lean 19 in 20 at the front and 10 in 20 elsewhere, so the front rounds touch
        // the edge between them at two heights. The ball turns on that edge; ChFi3d's patch there is within 0.018 of the radius of its skin,
        // and its miters at the back corners aren't, which the warnings say
        Part pit = Loft([Placement.Translation(50, 25.5, 30) * new Rectangle(60, 49), Placement.Translation(50, 30, 10) * new Rectangle(40, 20)]).Value.Part;
        Part body = (Placement.Translation(50, 30, 15) * new Box(100, 60, 30)) - pit;
        Assert.Equal(144533.333333, body.Volume, 1e-3);
        Point3D[] rim = [new(50, 1, 30), new(80, 25.5, 30), new(50, 50, 30), new(20, 25.5, 30)];
        var edges = rim.Select(p => body.Edges().Single(e => e.PositionAt(0.5).DistanceTo(p) < 1e-6)).ToList();
        Assert.All(edges, e => Assert.NotEqual(GeometryKind.Line, e.GeometryKind));
        var made = Fillet(body, edges, 0.5);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(144530.430589, made.Value.Volume, 1e-4);
        var said = made.Diagnostics.Where(d => d.Code == FilletDiagnostics.CornerPatched).ToList();
        Assert.Equal(2, said.Count);
        Assert.All(said, d => Assert.Contains(", 50, 30), where two of its edges meet round a re-entrant corner", d.Message, StringComparison.Ordinal));
    }
}
