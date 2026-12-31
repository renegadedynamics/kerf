// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// A chamfer whose edge ends at a post with sides narrower than the chamfer is wide goes on to the post's next side, as 0.13.1's does (decision 87808).
/// The post stands on a slab's top edge, cut flush with its front, and breaks the edge in two. Each volume is worked out from the post's outline: every line of
/// the chamfer along the edge ends where it first comes to it.
/// </summary>
public class ChamferRoundPostTests
{
    private const double Long = 40;

    private static readonly BooleanOptions Merged = new() { Simplify = true };

    private static Point3D[] Regular(int sides, double radius, double turn, double x, double y) => [.. Enumerable.Range(0, sides).Select(i =>
    {
        double at = (turn * Math.PI / 180) + (i * 2 * Math.PI / sides);
        return new Point3D(x + (radius * Math.Cos(at)), y + (radius * Math.Sin(at)), 0);
    })];

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    // The slab with the post on it, or the hollow of that shape in a block; and the two pieces of its edge, the left one first
    private static (Shape Body, Edge[] Edges, Face Top) Standing(Point3D[] outline, bool pocket, double length = Long)
    {
        Shape post = Face.FromWire(Wire.Polygon(outline, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 6)).Value.Shape;
        post = BooleanOperations.Intersect([post], [Box(-9, 0, 0, 99, 99, 7)], Merged).Value.Shape;
        Shape body = BooleanOperations.Fuse([Box(0, 0, -20, length, 30, 0)], [post], Merged).Value.Shape;
        if (pocket)
        {
            body = BooleanOperations.Cut([Box(-20, -20, -30, length + 20, 50, 20)], [body], Merged).Value.Shape;
        }
        Edge[] edges = [.. body.AllEdges().Where(e => e.AllVertices() is { Length: 2 } ends && ends.All(static v => Math.Abs(v.Point.Z) < 1e-6 && Math.Abs(v.Point.Y) < 1e-6)
                                                       && ends.Any(v => v.Point.X < 1e-6 || v.Point.X > length - 1e-6)).OrderBy(static e => e.AllVertices().Min(static v => v.Point.X))];
        Assert.Equal(2, edges.Length);
        Face top = body.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edges[0])) && f.AllVertices().All(static v => Math.Abs(v.Point.Z) < 1e-6));
        return (body, edges, top);
    }

    // Where a line along the edge, so far in, meets the outline first from the left and from the right
    private static (double Left, double Right) Meets(Point3D[] outline, double y)
    {
        (double left, double right) = (double.PositiveInfinity, double.NegativeInfinity);
        for (int i = 0; i < outline.Length; i++)
        {
            Point3D a = outline[i], b = outline[(i + 1) % outline.Length];
            if (a.Y > y != b.Y > y)
            {
                double x = a.X + ((y - a.Y) / (b.Y - a.Y) * (b.X - a.X));
                (left, right) = (Math.Min(left, x), Math.Max(right, x));
            }
        }
        return (left, right);
    }

    private static double Taken(Point3D[] outline, string which, double on, double down, double length = Long)
    {
        const int N = 20000;
        double sum = 0;
        for (int i = 0; i < N; i++)
        {
            double y = on * (i + 0.5) / N;
            (double left, double right) = Meets(outline, y);
            sum += down * (1 - (y / on)) * on / N * (which == "left" ? left : which == "right" ? length - right : left + length - right);
        }
        return sum;
    }

    private static Edge[] Asked(Edge[] edges, string which) => which == "both" ? edges : [edges[which == "left" ? 0 : 1]];

    private static double Changed(Shape body, Shape made) => Math.Abs(made.IntegrateVolume().Value - body.IntegrateVolume().Value);

    private static bool SaysPast(Result<ShapeWithHistory<Shape>> made) => made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd);

    /// <summary>The hexagon it was found on, and posts and hollows of other shapes, which 0.13.1 has right.</summary>
    [Theory]
    [InlineData(6, 4, 39.55, 16.5, 3.2, false, "left", 3, 30)]
    [InlineData(6, 4, 39.55, 16.5, 3.2, false, "both", 1.5, 30)]
    [InlineData(6, 4, 39.55, 16.5, 3.2, false, "both", 3, 30)]
    [InlineData(8, 3, 40.30, 21.52, 0, false, "both", 1.2, Long)]
    [InlineData(8, 3, 40.30, 21.52, 0, false, "both", 2.5, Long)]
    [InlineData(6, 8, 21.04, 21.25, 4.8, false, "both", 4, Long)]
    [InlineData(4, 1.5, 4.09, 18.15, 1.275, false, "both", 2.5, Long)]
    [InlineData(8, 3, 44.08, 20.21, 2.55, false, "both", 4, Long)]
    [InlineData(6, 8, 6.67, 20.09, 6.8, true, "both", 2.5, Long)]
    [InlineData(8, 3, 9.86, 21.37, 1.8, true, "both", 0.5, Long)]
    [InlineData(8, 3, 9.86, 21.37, 1.8, true, "both", 1.2, Long)]
    [InlineData(8, 8, 11.75, 20.72, 2.4, true, "both", 2.5, Long)]
    public void A_chamfer_wider_than_the_posts_side_goes_on_to_its_next(int sides, double radius, double turn, double x, double y, bool pocket, string which, double size, double length)
    {
        Point3D[] outline = Regular(sides, radius, turn, x, y);
        (Shape body, Edge[] edges, _) = Standing(outline, pocket, length);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer(Asked(edges, which), size);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.False(SaysPast(made));
        double expected = Taken(outline, which, size, size, length);
        Assert.Equal(expected, Changed(body, made.Value.Shape), 1e-3 * expected);
    }

    /// <summary>What isn't built yet, two lengths and an angle on such posts, is refused, never cut short at the first side's plane; or it is right.</summary>
    [Theory]
    [InlineData(4, 5, 21.86, 19.97, 4.25, "both", 4, 20, true)]
    [InlineData(6, 5, 49.78, 19.58, 0, "both", 4, 8, false)]
    [InlineData(8, 3, 44.08, 20.21, 2.55, "both", 1.2, 0.84, false)]
    [InlineData(8, 1.5, 35.20, 18.39, 1.275, "both", 0.5, 0.25, false)]
    [InlineData(3, 5, 9.07, 20.19, 1.5, "right", 4, 5.6, false)]
    [InlineData(7, 5, 20.81, 21.90, 1.5, "left", 4, 8, false)]
    public void Two_lengths_on_to_a_next_side_are_never_cut_short(int sides, double radius, double turn, double x, double y, string which, double on, double other, bool angle)
    {
        Point3D[] outline = Regular(sides, radius, turn, x, y);
        (Shape body, Edge[] edges, Face top) = Standing(outline, false);
        double down = angle ? on * Math.Tan(other * Math.PI / 180) : other;
        Result<ShapeWithHistory<Shape>> made = body.Chamfer(Asked(edges, which).Select(e => angle ? EdgeChamfer.DistanceAngle(e, on, Angle.FromDegrees(other), top) : EdgeChamfer.Distances(e, on, down, top)));
        if (made.IsSuccess)
        {
            double expected = Taken(outline, which, on, down);
            Assert.Equal(expected, Changed(body, made.Value.Shape), 1e-3 * expected);
        }
    }

    /// <summary>A post that the chamfer is wide enough to pass altogether: it stops in the first side's plane, carried on past the post, and says so.</summary>
    [Fact]
    public void A_chamfer_wider_than_the_whole_post_says_where_it_stops()
    {
        Point3D[] outline = Regular(3, 1.5, 85.19, 21, 0);
        (Shape body, Edge[] edges, _) = Standing(outline, false);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([edges[0]], 4);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double depth = outline.Max(static p => p.Y);
        Assert.Contains($"up to {depth.ToString("G4", System.Globalization.CultureInfo.InvariantCulture)} of the face", Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd).Message);

        // One that just fits goes on to the next side
        Result<ShapeWithHistory<Shape>> less = body.Chamfer([edges[0]], depth - 0.01);
        Assert.True(less.IsSuccess, less.Error?.Message);
        Assert.False(SaysPast(less));
        double expected = Taken(outline, "left", depth - 0.01, depth - 0.01);
        Assert.Equal(expected, Changed(body, less.Value.Shape), 1e-3 * expected);
    }

    // A slab 30 by 14 by 10 with a column over its front that goes down to the slab's underside; the pieces of the top front edge, the left one first
    private static (Shape Body, Edge[] Edges) Column(Point3D[] outline)
    {
        Shape column = Face.FromWire(Wire.Polygon(outline, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 17)).Value.Shape;
        Shape body = BooleanOperations.Fuse([Box(0, 0, 0, 30, 14, 10)], [column], Merged).Value.Shape;
        return (body, [.. body.AllEdges().Where(static e => e.AllVertices() is { Length: 2 } ends && ends.All(static v => Math.Abs(v.Point.Z - 10) < 1e-6 && Math.Abs(v.Point.Y) < 1e-6))
            .OrderBy(static e => e.AllVertices().Min(static v => v.Point.X))]);
    }

    /// <summary>A post over the slab's end: its sides and then the slab's end lead further and further in from the edge, and each line of the chamfer ends at one of them.</summary>
    [Theory]
    [InlineData(3, 26, 1, 28, -4, 33, -2, 31, 3)]
    [InlineData(2, 26, 1, 28, -4, 33, -2, 31, 3)]
    [InlineData(4.5, 30.96469818, 4.738794196, 25.17392207, 2.277414453, 27.6353018, -3.513361654, 33.42607793, -1.051981911)]
    public void A_chamfer_goes_on_past_a_post_over_the_slabs_end_to_the_end(double size, double x1, double y1, double x2, double y2, double x3, double y3, double x4, double y4)
    {
        Point3D[] outline = [new(x1, y1, 0), new(x2, y2, 0), new(x3, y3, 0), new(x4, y4, 0)];
        (Shape body, Edge[] edges) = Column(outline);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([edges[0]], size);
        Assert.True(made.IsSuccess, made.Error?.Message);
        const int N = 20000;
        double expected = Enumerable.Range(0, N).Select(i => size * (i + 0.5) / N).Sum(y => (size - y) * size / N * Math.Min(30, Meets(outline, y).Left is var left && double.IsInfinity(left) ? 30 : left));
        Assert.Equal(expected, Changed(body, made.Value.Shape), 1e-4 * expected);
        Assert.False(SaysPast(made)); // decision 87811
    }

    /// <summary>A post whose far side comes back towards the edge before the slab's end: what is behind it could be the chamfer's or not. It isn't cut short at the first side's plane.</summary>
    [Fact]
    public void A_chamfer_past_a_post_that_comes_back_before_the_slabs_end_isnt_cut_short()
    {
        Point3D[] outline = [new(28.813597811690396, -4.392784333839551, 0), new(32.1953924531011, -3.001953155986995, 0), new(32.681794641410704, 0.6221825027830401, 0),
            new(29.786402188309605, 2.855486983700521, 0), new(26.4046075468989, 1.4646558058479677, 0), new(25.918205358589297, -2.159479852922076, 0)];
        (Shape body, Edge[] edges) = Column(outline);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([edges[0]], 3);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(119.9258, Changed(body, made.Value.Shape), 0.01); // the first side's plane gives 118.540
    }

    /// <summary>A column at the middle that ends the chamfer's line on the front, but on the top is narrower than the chamfer: it says that it stops in the side's plane.</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_wall_passed_on_one_face_is_said_though_it_ends_the_chamfer_on_the_other(bool both)
    {
        (Shape body, Edge[] edges) = Column([new(12, 1, 0), new(14, -4, 0), new(19, -2, 0), new(17, 2, 0)]);
        Assert.Equal(2, edges.Length);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer(both ? edges : [edges[0]], 3);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(both ? 2 : 1, made.Diagnostics.Count(static d => d.Code == FilletDiagnostics.PastEdgeEnd));
    }
}
