// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// A face beside a chamfered edge isn't too narrow for the chamfer because the corner at the edge's end is rounded off: the round counts as the sharp corner would
/// (decision 87810). Each volume is worked out from the outline: every line of the chamfer along the edge ends where it comes to it.
/// </summary>
public class ChamferNarrowRoundTests
{
    private const double Long = 40;

    private static readonly BooleanOptions Merged = new() { Simplify = true };

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static double Changed(Shape body, Shape made) => Math.Abs(made.IntegrateVolume().Value - body.IntegrateVolume().Value);

    // The volume under a chamfer of one size, where a line so far in along the edge has this length
    private static double Taken(double size, Func<double, double> length)
    {
        const int N = 20000;
        double sum = 0;
        for (int i = 0; i < N; i++)
        {
            double at = size * (i + 0.5) / N;
            sum += (size - at) * size / N * length(at);
        }
        return sum;
    }

    /// <summary>Posts with rounded corners, cut flush with a slab's front, and hollows of that shape, whose side leans over the edge by less than 45 degrees; and the same with
    /// sharp corners.</summary>
    [Theory]
    [InlineData(6, 3, 18.52, 21.45, 2.55, 0.75, true, "right", 0.5)]
    [InlineData(6, 3, 18.52, 21.45, 2.55, 0.75, true, "right", 4)]
    [InlineData(7, 1.5, 27.30, 21.50, 1.275, 0.15, true, "left", 2.5)]
    [InlineData(7, 8, 7.65, 19.57, 4.8, 0.8, true, "left", 1.2)]
    [InlineData(8, 3, 17.43, 18.84, 2.55, 0.3, false, "both", 1.2)]
    [InlineData(8, 3, 17.43, 18.84, 2.55, 0.3, false, "both", 2.5)]
    [InlineData(5, 5, 5.05, 18.19, 4.25, 0.5, false, "both", 1.2)]
    [InlineData(5, 5, 5.05, 18.19, 4.25, 0.5, false, "both", 4)]
    [InlineData(5, 1.5, 48.61, 19.93, 1.275, 0.15, false, "left", 1.2)]
    public void A_post_with_rounded_corners_takes_the_chamfer_its_sharp_one_takes(int sides, double radius, double turn, double x, double y, double corner, bool pocket, string which, double size)
    {
        foreach (double round in new[] { corner, 0 })
        {
            Point3D Corner(double r, int i) => new(x + (r * Math.Cos((turn * Math.PI / 180) + (i * 2 * Math.PI / sides))), y + (r * Math.Sin((turn * Math.PI / 180) + (i * 2 * Math.PI / sides))), 0);
            Shape post = Face.FromWire(Wire.Polygon([.. Enumerable.Range(0, sides).Select(i => Corner(radius, i))], closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 6)).Value.Shape;
            if (round > 0)
            {
                post = post.Fillet([.. post.AllEdges().Where(static e => e.AllVertices() is { Length: 2 } ends && Math.Abs(ends[0].Point.Z - ends[1].Point.Z) > 5)], round).Value.Shape;
            }
            post = BooleanOperations.Intersect([post], [Box(-9, 0, 0, 99, 99, 7)], Merged).Value.Shape;
            Shape body = BooleanOperations.Fuse([Box(0, 0, -20, Long, 30, 0)], [post], Merged).Value.Shape;
            if (pocket)
            {
                body = BooleanOperations.Cut([Box(-20, -20, -30, Long + 20, 50, 20)], [body], Merged).Value.Shape;
            }
            Edge[] edges = [.. body.AllEdges().Where(static e => e.AllVertices() is { Length: 2 } ends && ends.All(static v => Math.Abs(v.Point.Z) < 1e-6 && Math.Abs(v.Point.Y) < 1e-6)
                                                           && ends.Any(static v => v.Point.X is < 1e-6 or > Long - 1e-6)).OrderBy(static e => e.AllVertices().Min(static v => v.Point.X))];
            Assert.Equal(2, edges.Length);
            Result<ShapeWithHistory<Shape>> made = body.Chamfer(which == "both" ? edges : [edges[which == "left" ? 0 : 1]], size);
            Assert.True(made.IsSuccess, made.Error?.Message);

            // The outline: the circles of the corners, and what joins them
            double inner = radius - (round / Math.Cos(Math.PI / sides));
            Point3D[] outline = [.. Enumerable.Range(0, sides).SelectMany(i => Enumerable.Range(0, 201).Select(k =>
            {
                double to = (turn * Math.PI / 180) + (i * 2 * Math.PI / sides) + (((k / 200.0) - 0.5) * 2 * Math.PI / sides);
                Point3D at = Corner(inner, i);
                return new Point3D(at.X + (round * Math.Cos(to)), at.Y + (round * Math.Sin(to)), 0);
            }))];
            double expected = Taken(size, at =>
            {
                (double left, double right) = (double.PositiveInfinity, double.NegativeInfinity);
                for (int i = 0; i < outline.Length; i++)
                {
                    Point3D a = outline[i], b = outline[(i + 1) % outline.Length];
                    if (a.Y > at != b.Y > at)
                    {
                        double meets = a.X + ((at - a.Y) / (b.Y - a.Y) * (b.X - a.X));
                        (left, right) = (Math.Min(left, meets), Math.Max(right, meets));
                    }
                }
                return which == "left" ? left : which == "right" ? Long - right : left + Long - right;
            });
            Assert.Equal(expected, Changed(body, made.Value.Shape), 1e-3 * expected);
        }
    }

    // A plate whose right end goes from the edge's own end by these lines (a length) and arcs (a radius and a turn in degrees), and then straight up; and where a line so far in ends
    private static (Shape Body, Edge Edge, Func<double, double> Length) Plate(double heading, double top, params (double Size, double Turn)[] pieces)
    {
        List<Edge> edges = [];
        List<Point3D> line = [new(Long, 0, 0)];
        double way = heading * Math.PI / 180;
        foreach ((double size, double turn) in pieces)
        {
            Point3D from = line[^1];
            if (turn == 0)
            {
                line.Add(new(from.X - (size * Math.Cos(way)), from.Y + (size * Math.Sin(way)), 0));
                edges.Add(Edge.Line(from, line[^1]).Value);
                continue;
            }
            double by = turn * Math.PI / 180, side = Math.Sign(turn);
            Point3D middle = new(from.X + (side * size * Math.Sin(way)), from.Y + (side * size * Math.Cos(way)), 0);
            double start = Math.Atan2(from.Y - middle.Y, from.X - middle.X);
            line.AddRange(Enumerable.Range(1, 400).Select(k => new Point3D(middle.X + (size * Math.Cos(start - (by * k / 400))), middle.Y + (size * Math.Sin(start - (by * k / 400))), 0)));
            edges.Add(Edge.Arc(new Circle3D(new Frame3D(middle, Direction3D.UnitZ, Direction3D.UnitX), size), Angle.FromRadians(Math.Min(start, start - by)), Angle.FromRadians(Math.Max(start, start - by)), true).Value);
            way += by;
        }
        if (line[^1].Y < top)
        {
            line.Add(new(line[^1].X, top, 0));
            edges.Add(Edge.Line(line[^2], line[^1]).Value);
        }
        edges.Add(Edge.Line(line[^1], new(0, line[^1].Y, 0)).Value);
        edges.Add(Edge.Line(new(0, line[^1].Y, 0), Point3D.Origin).Value);
        edges.Add(Edge.Line(Point3D.Origin, line[0]).Value);
        Shape body = Face.FromWire(Wire.FromEdgesInAnyOrder([.. edges]).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 20)).Value.Shape;
        Edge asked = body.AllEdges().Single(static e => e.AllVertices() is { Length: 2 } ends && ends.All(static v => Math.Abs(v.Point.Z) < 1e-6 && Math.Abs(v.Point.Y) < 1e-6));
        return (body, asked, at =>
        {
            int i = Enumerable.Range(0, line.Count - 1).First(k => line[k].Y <= at && line[k + 1].Y > at);
            return line[i].X + ((at - line[i].Y) / (line[i + 1].Y - line[i].Y) * (line[i + 1].X - line[i].X));
        });
    }

    /// <summary>A shallow lean rounded to a steep one, by one arc small or large, and by two.</summary>
    [Theory]
    [InlineData(20, 1.5, 0.1, 80, 0, 0, 1.5, false)]
    [InlineData(20, 1.5, 1, 80, 0, 0, 1.5, false)]
    [InlineData(20, 1.5, 1, 80, 0, 0, 4, false)]
    [InlineData(35, 1.5, 6, 50, 0, 0, 2.5, false)]
    [InlineData(15, 1.5, 0.4, 20, 2, 55, 1.5, true)] // said of the first face, which the edge itself ends at: 87811 leaves out the later ones only
    public void A_shallow_lean_rounded_to_a_steep_one_ends_the_chamfer(double heading, double first, double radius, double turn, double radiusTwo, double turnTwo, double size, bool said)
    {
        (Shape body, Edge edge, Func<double, double> length) = Plate(heading, 12, radiusTwo > 0 ? [(first, 0), (radius, turn), (radiusTwo, turnTwo)] : [(first, 0), (radius, turn)]);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([edge], size);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double expected = Taken(size, length);
        Assert.Equal(expected, Changed(body, made.Value.Shape), 1e-3 * expected);

        // Each line of the chamfer ends at one of the faces there, so none of them is past the end (decision 87811)
        Assert.Equal(said, made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd));
    }

    /// <summary>A steep end rounded to a shallow taper is a wedge, too narrow for the chamfer as its sharp one is; and so is one lean rounded to another that is still shallow.</summary>
    [Theory]
    [InlineData(70, 1, 1, -50, 4)]
    [InlineData(30, 2, 1, -15, 2.5)]
    [InlineData(15, 2, 1, 20, 2.5)]
    public void A_round_that_comes_to_a_shallow_lean_leaves_the_face_too_narrow(double heading, double first, double radius, double turn, double size)
    {
        (Shape body, Edge edge, _) = Plate(heading, 12, (first, 0), (radius, turn), (10, 0));
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([edge], size);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error?.Code);
    }

    /// <summary>A strip narrower than the chamfer, with a half-round end, is too narrow still.</summary>
    [Fact]
    public void A_strip_with_a_round_end_stays_too_narrow()
    {
        (Shape body, Edge edge, _) = Plate(30, 0, (1, 0), (1, 150));
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([edge], 4);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error?.Code);
    }
}
