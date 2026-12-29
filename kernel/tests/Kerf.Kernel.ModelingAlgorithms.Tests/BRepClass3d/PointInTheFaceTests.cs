// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Healing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The point the solid classifier looks for in a face, to aim a line at, is the one OCCT's order of questions finds, to the
/// bit, though the 2D classifier is asked first and the solid's edges only of a point it finds in (decision 95451).
/// </summary>
public class PointInTheFaceTests(ITestOutputHelper output)
{
    private static Shape Crossed(double thin)
    {
        var along = new Frame3D(new Point3D(-10, 0, 5), Direction3D.UnitX);
        return Solid.Cylinder(5, 10).Value.Shape.Fuse(Solid.Cylinder(thin, 20, along).Value.Shape).Value.Shape;
    }

    private static Shape Of(string which) => which switch
    {
        "box" => Solid.Box(new Point3D(0, 0, 0), new Point3D(10, 4, 0.2)).Value.Shape,
        "ball" => Solid.Sphere(5).Value.Shape,
        "ring" => Solid.Torus(8, 2).Value.Shape,
        "crossed" => Crossed(3),
        "nearly crossed" => Crossed(4.9999),
        "ball cut" => Solid.Sphere(5).Value.Shape.Cut(Solid.Box(new Point3D(-1, -9, -9), new Point3D(9, 9, 9)).Value.Shape).Value.Shape,
        _ => throw new ArgumentException(which),
    };

    private static Shape Loosened(Shape shape, double tolerance)
    {
        if (tolerance == 0)
        {
            return shape;
        }
        Shape copy = new Copy(shape).InternalShape();
        var builder = new BrepBuilder();
        foreach (Edge edge in copy.SubShapes<Edge>())
        {
            builder.UpdateEdge(edge, tolerance);
        }
        foreach (Vertex vertex in copy.SubShapes<Vertex>())
        {
            builder.UpdateVertex(vertex, tolerance);
        }
        return copy;
    }

    // Every point the grid of each face gives, one after another, with all that is left behind; an exception by its type
    private static List<string> Walk(Shape shape, bool edgesFirst, int most = 1500)
    {
        SolidExplorer.s_edgesFirst = edgesFirst;
        try
        {
            List<string> found = [];
            var explorer = new SolidExplorer(shape);
            foreach (Face face in shape.SubShapes<Face>())
            {
                Point3D point = new();
                double u = 0, v = 0, param = 0;
                for (int index = 1, before = 0; index > before && index < most; index++)
                {
                    before = index;
                    point = new Point3D(1e6, 1e6, 1e6); // or the point found last, still in the face, is given again
                    try
                    {
                        bool isFound = explorer.PointInTheFace(face, ref point, ref u, ref v, ref param, ref index);
                        found.Add(FormattableString.Invariant($"{isFound} {point.X:R} {point.Y:R} {point.Z:R} {u:R} {v:R} {param:R} {index}"));
                        if (!isFound)
                        {
                            break;
                        }
                    }
                    catch (Exception caught) when (caught is not OutOfMemoryException)
                    {
                        found.Add(caught.GetType().Name + " " + caught.Message);
                        break;
                    }
                }
            }
            return found;
        }
        finally
        {
            SolidExplorer.s_edgesFirst = false;
        }
    }

    private static int Asked() => SplineHull.s_keptAway + SplineHull.s_extremaAsked + SplineHull.s_analyticKeptAway;

    [Theory]
    [InlineData("box", 0)]
    [InlineData("box", 0.09)] // the narrow sides all but within their edges' tolerance
    [InlineData("box", 0.2)] // and wholly within it
    [InlineData("ball", 0)]
    [InlineData("ball", 1)]
    [InlineData("ring", 0)]
    [InlineData("ring", 0.5)]
    [InlineData("crossed", 0)]
    [InlineData("crossed", 0.5)]
    [InlineData("nearly crossed", 0)]
    [InlineData("nearly crossed", 0.05)]
    [InlineData("ball cut", 0)]
    [InlineData("ball cut", 3)]
    public void The_points_found_are_those_of_OCCTs_order_to_the_bit(string which, double loose)
    {
        Shape shape = Loosened(Of(which), loose);
        int start = Asked();
        List<string> before = Walk(shape, edgesFirst: true);
        int asked = Asked() - start;
        List<string> now = Walk(shape, edgesFirst: false);
        int less = Asked() - start - asked;
        // As many places in the surface, so that the walk can't go round and round one point
        int places = before.Select(static b => b.Split(' ')).Where(static b => b[0] == "True").Select(static b => (b[^4], b[^3])).Distinct().Count();
        output.WriteLine($"{before.Count} points, {places} places, edges asked {asked} in OCCT's order, {less} now; {before.Count(b => !b.StartsWith("True"))} not found");
        Assert.Equal(before, now);
        Assert.True(places > 100, $"{places} places"); // more than the first, coarse grid has
        Assert.True(less <= asked, $"{less} > {asked}");
    }

    // Half a rectangle of 1001 by 1001 turns of a torus, so that half the grid is outside it and the 2D classifier, which would
    // try those points a million periods round, refuses them (decision 86702)
    private static Face Runaway()
    {
        var world = new CoordinateSystem(new Point3D(), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        var torus = new ToroidalSurface(world, 8, 2);
        double most = 1001 * 2 * Math.PI;
        Point2D[] corners = [new(0, 0), new(most, 0), new(most, most)];
        var wire = new MakeWire();
        for (int i = 0; i < 3; i++)
        {
            var along = new Vector2D(corners[i], corners[(i + 1) % 3]);
            wire.Add(new MakeEdge(new LineCurve2D(corners[i], new Direction2D(along.X, along.Y)), torus, 0.0, along.Magnitude).InternalEdge());
        }
        return new MakeFace(torus, wire.InternalWire()).InternalFace();
    }

    [Theory]
    [InlineData(0, true)] // the 2D classifier's refusal comes out in both orders
    [InlineData(30, false)] // every point is by an edge, so OCCT's order never asks the 2D classifier: its refusal stays unseen
    public void A_face_the_2D_classifier_refuses_is_refused_only_where_no_edge_answers(double loose, bool isRefused)
    {
        Shape shape = Loosened(Runaway(), loose);
        List<string> before = Walk(shape, edgesFirst: true), now = Walk(shape, edgesFirst: false);
        output.WriteLine(string.Join("\n", before.Take(5)) + $"\n{before.Count}");
        Assert.Equal(before, now);
        Assert.Equal(isRefused, before.Any(b => b.Contains("periods")));
    }

    // A ball whose polar cap, of this radius, is a face of its own, or two halves, within its edges' tolerance. The pole's curve
    // in the parameters of the first runs out over so many turns and back, as a file's may: the ball is valid
    private static Shape WoundCap(double turns, bool isHalved)
    {
        (double radius, double loose) = isHalved ? (0.05, 0.12) : (0.001, 0.0022);
        var world = new CoordinateSystem(new Point3D(), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        var sphere = new SphericalSurface(world, 5);
        double at = Math.Acos(radius / 5);
        var sewing = new Sewing(1e-6, true, true, true, false);
        sewing.Add(new MakeFace(sphere, 0, 2 * Math.PI, -Math.PI / 2, at, 1e-7).InternalFace());
        for (int i = 0, n = isHalved ? 2 : 1; i < n; i++)
        {
            sewing.Add(new MakeFace(sphere, 2 * Math.PI * i / n, 2 * Math.PI * (i + 1) / n, at, Math.PI / 2, 1e-7).InternalFace());
        }
        sewing.Perform();
        Shape sewn = new Copy(sewing.InternalSewedShape()).InternalShape();
        // The cap, or its first half, before the rest of the ball in the shell, so that the first line is aimed at it
        Face[] all = [.. sewn.SubShapes<Face>()];
        Face wound = all.MinBy(static f =>
        {
            BrepTools.UVBounds(f, out double from, out _, out double low, out double high);
            return high - low > 1 ? 100 : from;
        });
        Face[] faces = [wound, .. all.Where(f => !f.IsSame(wound))];
        var builder = new BrepBuilder();
        foreach (Edge edge in wound.SubShapes<Edge>())
        {
            if (Tool.Degenerated(edge))
            {
                Curve2D pole = Tool.CurveOnSurface(edge, wound, out double first, out double last)!;
                Point2D start = pole.Value(first);
                builder.UpdateEdge(edge, new BSplineCurve2D([start, new Point2D(turns * 2 * Math.PI, start.Y), pole.Value(last)],
                    [first, (first + last) / 2, last], [2, 1, 2], 1), wound, 1e-7);
            }
            builder.UpdateEdge(edge, loose);
        }
        foreach (Vertex vertex in wound.SubShapes<Vertex>())
        {
            builder.UpdateVertex(vertex, loose);
        }
        Shell shell = new();
        builder.MakeShell(ref shell);
        foreach (Face face in faces)
        {
            builder.Add(shell, face);
        }
        shell.Closed(true);
        Solid solid = new();
        builder.MakeSolid(ref solid);
        builder.Add(solid, shell);
        solid.TShape()?.FreezeGraph();
        return solid;
    }

    // The 2D classifier tries a point at every turn a face's curves run over, and refuses a face over a million, where the edges,
    // by which every point of these caps lies, settle it at once. Asked first, it made the common of the first ball a thousand
    // times slower, and had the cut of the halved one, right in OCCT's order, refused
    [Theory]
    [InlineData(5, false)]
    [InlineData(200_000, false)]
    [InlineData(1_500_000, false)]
    [InlineData(5, true)]
    [InlineData(200_000, true)]
    [InlineData(1_500_000, true)]
    public void The_2D_classifier_is_not_asked_of_points_by_an_edge_of_a_face_that_runs_over_many_turns(double turns, bool isHalved)
    {
        Shape ball = WoundCap(turns, isHalved);
        Assert.True(ball.Validate().IsValid);
        Face cap = ball.SubShapes<Face>().First();
        int Classified(bool edgesFirst, out string found)
        {
            SolidExplorer.s_classified = 0;
            SolidExplorer.s_edgesFirst = edgesFirst;
            try
            {
                Point3D point = new();
                double u = 0, v = 0, param = 0;
                int index = 1;
                bool isFound = new SolidExplorer(ball).PointInTheFace(cap, ref point, ref u, ref v, ref param, ref index);
                found = FormattableString.Invariant($"{isFound} {point} {u:R} {v:R} {param:R} {index}");
            }
            finally
            {
                SolidExplorer.s_edgesFirst = false;
            }
            return SolidExplorer.s_classified;
        }
        int before = Classified(true, out string native), now = Classified(false, out string mine);
        output.WriteLine($"{before} questions of the 2D classifier in OCCT's order, {now} now: {mine}");
        Assert.Equal(native, mine);
        Assert.Equal(before, now);
        Assert.Equal(0, now);
    }

    [Theory]
    [InlineData(200_000, false)]
    [InlineData(1_500_000, false)]
    [InlineData(200_000, true)]
    [InlineData(1_500_000, true)]
    public void A_ball_with_a_wound_cap_is_cut_as_in_OCCTs_order(double turns, bool isHalved)
    {
        (string Result, int Asked) Cut(double turns, bool edgesFirst)
        {
            SolidExplorer.s_classified = 0;
            SolidExplorer.s_edgesFirst = edgesFirst;
            try
            {
                Shape ball = WoundCap(turns, isHalved), box = Solid.Box(new Point3D(20, 0, 0), new Point3D(21, 1, 1)).Value.Shape;
                var cut = ball.Cut(box, new BooleanOptions { Parallel = false });
                return (cut.IsSuccess ? FormattableString.Invariant($"{ReconComparison.Volume(cut.Value.Shape):R}") : cut.Error!.Code.Value, SolidExplorer.s_classified);
            }
            finally
            {
                SolidExplorer.s_edgesFirst = false;
            }
        }
        var before = Cut(turns, edgesFirst: true);
        var now = Cut(turns, edgesFirst: false);
        output.WriteLine($"in OCCT's order {before}, now {now}");
        Assert.Equal(before.Result, now.Result);
        Assert.StartsWith("523.59877559829", now.Result); // 500π/3, the ball whole
        // Nothing is asked of the cap, and the first point tried on the rest of the ball is found, so no more is asked than in OCCT's order
        Assert.InRange(now.Asked, 1, before.Asked);
    }

    // A piece of a torus whose curves lie a thousand turns from the start of its range: the 2D classifier steps over all of them
    [Fact]
    public void A_face_many_turns_from_its_surfaces_range_keeps_OCCTs_order()
    {
        var world = new CoordinateSystem(new Point3D(), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        int Classified(double turns)
        {
            var far = (Face)Loosened(new MakeFace(new ToroidalSurface(world, 8, 2), 0, 1, 0, 1, 1e-7).InternalFace(), 0.1);
            var builder = new BrepBuilder();
            foreach (Edge edge in far.SubShapes<Edge>())
            {
                Curve2D curve = Tool.CurveOnSurface(edge, far, out double first, out double last)!;
                Point2D from = curve.Value(first), to = curve.Value(last);
                double by = turns * 2 * Math.PI;
                builder.UpdateEdge(edge, new BSplineCurve2D([new Point2D(from.X + by, from.Y), new Point2D(to.X + by, to.Y)], [first, last], [2, 2], 1), far, 1e-7);
            }
            SolidExplorer.s_classified = 0;
            List<string> before = Walk(far, edgesFirst: true);
            int asked = SolidExplorer.s_classified;
            SolidExplorer.s_classified = 0;
            Assert.Equal(before, Walk(far, edgesFirst: false));
            return SolidExplorer.s_classified - asked;
        }
        // The rim of the fine grid is by an edge, so OCCT's order doesn't ask the 2D classifier about it
        Assert.True(Classified(0) > 0);
        Assert.True(Classified(2) > 0);
        Assert.Equal(0, Classified(1000));
        Assert.Equal(0, Classified(-1000));
    }

    [Fact]
    public void A_face_of_a_turn_or_so_is_asked_of_the_2D_classifier_first()
    {
        Shape ring = Loosened(Of("ring"), 0.5);
        SolidExplorer.s_classified = 0;
        Walk(ring, edgesFirst: true);
        int before = SolidExplorer.s_classified;
        Walk(ring, edgesFirst: false);
        output.WriteLine($"{before}, then {SolidExplorer.s_classified - before}");
        Assert.True(SolidExplorer.s_classified - before > before, $"{before}, then {SolidExplorer.s_classified - before}");
    }

    // A strip half a unit wide along two sides of a square of 10, so that the coarse grid finds nothing in it and nothing by its edges
    [Fact]
    public void A_narrow_face_its_coarse_grid_misses_is_asked_of_the_2D_classifier_first()
    {
        Point3D[] corners = [new(0, 0, 0), new(10, 0, 0), new(10, 0.5, 0), new(0.5, 0.5, 0), new(0.5, 10, 0), new(0, 10, 0)];
        Shape strip = Loosened(Face.FromWire(Wire.Polygon(corners, true).Value).Value, 0.1);
        SolidExplorer.s_classified = 0;
        List<string> found = Walk(strip, edgesFirst: true);
        int before = SolidExplorer.s_classified;
        Assert.Equal(found, Walk(strip, edgesFirst: false));
        int now = SolidExplorer.s_classified - before;
        output.WriteLine($"a strip: {found.Count} points, {before} questions in OCCT's order, {now} now");
        // The points outside the strip that are by its edges
        Assert.True(now > before, $"{before}, then {now}");
    }

    // A post whose top is a polygon of so many sides, the edges and corners of the top loosened, and the top first in the shell
    private static Shape Post(int sides, double loose)
    {
        Point3D[] corners = [.. Enumerable.Range(0, sides).Select(i => new Point3D(Math.Cos(2 * Math.PI * i / sides), Math.Sin(2 * Math.PI * i / sides), 0))];
        Shape post = new Copy(Face.FromWire(Wire.Polygon(corners, true).Value).Value.Extrude(new Vector3D(0, 0, 10)).Value.Shape).InternalShape();
        Face[] faces = [.. post.SubShapes<Face>().OrderByDescending(static f => f.SubShapes<Vertex>().Min(static v => Tool.Pnt(v).Z))];
        var builder = new BrepBuilder();
        foreach (Edge edge in faces[0].SubShapes<Edge>())
        {
            builder.UpdateEdge(edge, loose);
        }
        foreach (Vertex vertex in faces[0].SubShapes<Vertex>())
        {
            builder.UpdateVertex(vertex, loose);
        }
        Shell shell = new();
        builder.MakeShell(ref shell);
        foreach (Face face in faces)
        {
            builder.Add(shell, face);
        }
        shell.Closed(true);
        Solid solid = new();
        builder.MakeSolid(ref solid);
        builder.Add(solid, shell);
        solid.TShape()?.FreezeGraph();
        return solid;
    }

    // Where most points of a face are by an edge, its 2D classifier's answers about them are for nothing, and each takes a time that
    // goes with the face's edges. The coarse grid tells: with every third point by an edge, or more, the face keeps OCCT's order
    [Theory]
    [InlineData(4, 1.2, true)] // the whole top within the tolerance of its edges
    [InlineData(40, 1.2, true)]
    [InlineData(400, 1.2, true)]
    [InlineData(400, 0.8, true)] // all but its middle
    [InlineData(400, 0.5, true)] // 12 of the coarse grid's 16, the other 4 found one search after another
    [InlineData(400, 0.1, false)] // its rim only
    public void A_face_mostly_by_its_edges_keeps_OCCTs_order(int sides, double loose, bool isKept)
    {
        Shape post = Post(sides, loose);
        Assert.True(post.Validate().IsValid);
        Face top = post.SubShapes<Face>().First();
        (int Asked, string Found) Search(bool edgesFirst)
        {
            SolidExplorer.s_classified = 0;
            SolidExplorer.s_edgesFirst = edgesFirst;
            try
            {
                var explorer = new SolidExplorer(post);
                List<string> found = [];
                double u = 0, v = 0, param = 0;
                for (int index = 1, before = 0; index > before && index < 1500; index++)
                {
                    before = index;
                    var point = new Point3D(1e6, 1e6, 1e6);
                    bool isFound = explorer.PointInTheFace(top, ref point, ref u, ref v, ref param, ref index);
                    found.Add(FormattableString.Invariant($"{isFound} {point.X:R} {point.Y:R} {point.Z:R} {u:R} {v:R} {param:R} {index}"));
                    if (!isFound)
                    {
                        break;
                    }
                }
                return (SolidExplorer.s_classified, string.Join("\n", found));
            }
            finally
            {
                SolidExplorer.s_edgesFirst = false;
            }
        }
        var before = Search(edgesFirst: true);
        var now = Search(edgesFirst: false);
        output.WriteLine($"{sides} sides loosened {loose}: {before.Asked} questions in OCCT's order, {now.Asked} now");
        Assert.Equal(before.Found, now.Found);
        if (isKept)
        {
            Assert.Equal(before.Asked, now.Asked);
        }
        else
        {
            Assert.True(now.Asked > before.Asked);
        }
    }
}
