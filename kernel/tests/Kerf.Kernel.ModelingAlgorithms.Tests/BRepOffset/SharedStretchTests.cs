// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Curves;
using Kerf.Engine.Offsets;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The rule that says which points of two edges' 2D intersection make a vertex (decision 99601), both ways. Dropped: the
/// points on a stretch where the edges are one curve joined at an end (one curve fitted twice, at every size, far from the
/// origin). Kept: the crossings and touches tried here, one vertex a stretch (at a shallow angle, a short way before an
/// edge's end, twice on one edge, through a long stretch the edges run together on, with edges too short to tell). How
/// densely a stretch is read, and what that shows, is in <see cref="SharedStretchReadingTests"/>.
/// </summary>
public class SharedStretchTests
{
    private static Edge Line(double x1, double y1, double x2, double y2) => Line(new Point3D(x1, y1, 0), new Point3D(x2, y2, 0));

    // the share of the edge's range nearest the point
    private static double ShareAt(Edge e, double x, double y)
    {
        var c = new EdgeCurveAdaptor(e);
        double best = 0, least = double.MaxValue;
        for (int i = 0; i <= 200000; i++)
        {
            double s = i / 200000.0;
            double d = c.Value(c.FirstParameter() + s * (c.LastParameter() - c.FirstParameter())).DistanceTo(new Point3D(x, y, 0));
            if (d < least)
            {
                least = d;
                best = s;
            }
        }
        return best;
    }

    private static Edge Line(Point3D from, Point3D to) => new MakeEdge(from, to).Edge();

    // the point at the given share of each edge's range
    private static bool Shared(Edge e1, Edge e2, double share1, double share2, double tol)
    {
        var c1 = new EdgeCurveAdaptor(e1);
        var c2 = new EdgeCurveAdaptor(e2);
        double t1 = c1.FirstParameter() + share1 * (c1.LastParameter() - c1.FirstParameter());
        double t2 = c2.FirstParameter() + share2 * (c2.LastParameter() - c2.FirstParameter());
        return Inter2d.OnASharedStretch(e1, e2, c1, c2, t1, t2, tol);
    }

    // One curve fitted twice: a line and the same line 5e-8 to the side (the fits' noise, as measured on CHE900), ending
    // together at one end as CHE900's two sections do, at sizes from a thousandth to a hundred thousand times, at the origin
    // and 1e6 times the size away, the tolerance the size rule's
    [Theory]
    [InlineData(1e-3, 0)]
    [InlineData(1, 0)]
    [InlineData(1, 1e6)]
    [InlineData(1e3, 0)]
    [InlineData(1e5, 0)]
    [InlineData(1e5, 1e6)]
    public void A_point_on_one_curve_fitted_twice_is_dropped(double scale, double away)
    {
        double d = away * scale, noise = 5e-8, tol = Math.Max(1e-6, 1e-7 * scale);
        Edge a = Line(new Point3D(d, d, d), new Point3D(d + 1.5 * scale, d, d));
        Edge b = Line(new Point3D(d - 8 * scale, d + noise, d), new Point3D(d + 1.5 * scale, d + noise, d));
        // a point in the middle of the short one, as the 2D intersection returned on CHE900 (0.87 and 0.886 of the ranges)
        Assert.True(Shared(a, b, 0.3, (8 + 0.45) / 9.5, tol));
        Assert.True(Shared(b, a, (8 + 0.45) / 9.5, 0.3, tol));
    }

    // A crossing, down to an angle of a thousandth of a radian, is kept: the edges part on both sides
    [Theory]
    [InlineData(1, Math.PI / 2)]
    [InlineData(1, 0.1)]
    [InlineData(1, 1e-3)]
    [InlineData(1e-3, 1e-3)]
    [InlineData(1e5, 1e-3)]
    public void A_crossing_is_kept(double scale, double angle)
    {
        double tol = Math.Max(1e-6, 1e-7 * scale), l = 10 * scale;
        Edge a = Line(new Point3D(-l, 0, 0), new Point3D(l, 0, 0));
        Edge b = Line(new Point3D(-l * Math.Cos(angle), -l * Math.Sin(angle), 0), new Point3D(l * Math.Cos(angle), l * Math.Sin(angle), 0));
        Assert.False(Shared(a, b, 0.5, 0.5, tol));
    }

    // Edges meeting at a tangent (a line and an arc of radius 5 touching it) are kept: 1 along, the arc is 0.1 off the line
    [Fact]
    public void A_tangent_meeting_is_kept()
    {
        Edge line = Line(new Point3D(-2, 0, 0), new Point3D(2, 0, 0));
        double s = 5 * Math.Sin(0.4), c = 5 - 5 * Math.Cos(0.4);
        Edge arc = new MakeEdge(new MakeArcOfCircle(new Point3D(-s, c, 0), new Point3D(0, 0, 0), new Point3D(s, c, 0)).Value()).Edge();
        Assert.False(Shared(line, arc, 0.5, 0.5, 1e-6));
    }

    // A crossing by an edge's end, nearer it than the edges can be told apart by, is kept: that edge ends on the other, the
    // other side parts, and the two edges' ends don't meet there
    [Fact]
    public void A_crossing_by_an_edges_end_is_kept()
    {
        Edge a = Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0));
        Edge b = Line(new Point3D(1e-6, -5, 0), new Point3D(1e-6, 5, 0));
        Assert.False(Shared(a, b, 1e-7, 0.5, 1e-6));
        Assert.False(Shared(b, a, 0.5, 1e-7, 1e-6));
    }

    // A line crossed twice, squarely, by an arc, at a third and two thirds of its length (the review's case: halfway from
    // each crossing to the line's far end is the other crossing). The arc is 0.118 from the line between them: both kept
    [Fact]
    public void Two_crossings_a_third_of_the_edge_apart_are_kept()
    {
        Edge line = Line(0, 0, 3, 0);
        double r = Math.Sqrt(1.25);
        Edge arc = new MakeEdge(new MakeArcOfCircle(new Point3D(0.5, 0.5, 0), new Point3D(1.5, 1 - r, 0), new Point3D(2.5, 0.5, 0)).Value()).Edge();
        double at1 = ShareAt(arc, 1, 0), at2 = ShareAt(arc, 2, 0);
        Assert.False(Shared(line, arc, 1 / 3.0, at1, 1e-6));
        Assert.False(Shared(line, arc, 2 / 3.0, at2, 1e-6));
        Assert.False(Shared(arc, line, at1, 1 / 3.0, 1e-6));
        Assert.False(Shared(arc, line, at2, 2 / 3.0, 1e-6));
        // and as one call, as EdgeInter makes it: two stretches, a vertex each
        var c1 = new EdgeCurveAdaptor(line);
        var c2 = new EdgeCurveAdaptor(arc);
        double f = c2.FirstParameter(), l = c2.LastParameter();
        bool[] dropped = Inter2d.OnSharedStretches(line, arc, c1, c2, null, null, [1, 2], [f + at1 * (l - f), f + at2 * (l - f)], 1e-6, out int[] turns);
        Assert.Equal([false, false], dropped);
        // the line goes into the arc's inside at one and out at the other
        Assert.Equal(-1, turns[0] * turns[1]);
    }

    // A crossing at a shallow angle a short way before one edge's end (the review's cases): on that side the edges are
    // within the tolerance asked, on the other three branches they part by a hundred times it and more
    [Theory]
    [InlineData(1e-3, 1e-3, 1e-6)]
    [InlineData(1e-3, 0.15, 1e-4)]
    [InlineData(1e-2, 1e-2, 1e-4)]
    [InlineData(0.2, 9e-6, 1e-6)]
    [InlineData(0.2, 1e-7, 1e-6)]
    [InlineData(1e-3, 1e-5, 1e-6)]
    public void A_crossing_a_short_way_before_an_edges_end_is_kept(double angle, double past, double tol)
    {
        Edge a = Line(-10, 0, past, 0);
        Edge b = Line(-10 * Math.Cos(angle), -10 * Math.Sin(angle), 10 * Math.Cos(angle), 10 * Math.Sin(angle));
        Assert.False(Shared(a, b, 10 / (10 + past), 0.5, tol));
        Assert.False(Shared(b, a, 0.5, 10 / (10 + past), tol));
    }

    // The same with both edges ending a short way past the crossing, their ends meeting within the tolerance asked (the
    // corner of the cavity of a cylinder with a shallow flat, where a line and an arc cross 0.0007 before both end): the
    // edges part on the other side, so it is a crossing however near their ends meet
    [Theory]
    [InlineData(1.4e-3, 7e-4, 1e-5)]
    [InlineData(1.4e-3, 7e-4, 1e-6)]
    [InlineData(1e-3, 1e-5, 1e-6)]
    [InlineData(0.2, 1e-7, 1e-6)]
    public void A_crossing_a_short_way_before_both_edges_ends_is_kept(double angle, double past, double tol)
    {
        Edge a = Line(-10, 0, past, 0);
        Edge b = Line(-10 * Math.Cos(angle), -10 * Math.Sin(angle), past * Math.Cos(angle), past * Math.Sin(angle));
        Assert.True(past * angle < 2 * tol, "the ends are to meet, or nearly");
        Assert.False(Shared(a, b, 10 / (10 + past), 10 / (10 + past), tol));
        Assert.False(Shared(b, a, 10 / (10 + past), 10 / (10 + past), tol));
    }

    // A line touching an arc of radius 5 and ending 0.005 past the touch (the review's case)
    [Fact]
    public void A_tangent_meeting_a_short_way_before_an_edges_end_is_kept()
    {
        Edge line = Line(-2, 0, 0.005, 0);
        double s = 5 * Math.Sin(0.4), c = 5 - 5 * Math.Cos(0.4);
        Edge arc = new MakeEdge(new MakeArcOfCircle(new Point3D(-s, c, 0), new Point3D(0, 0, 0), new Point3D(s, c, 0)).Value()).Edge();
        Assert.False(Shared(line, arc, 2 / 2.005, 0.5, 1e-6));
        Assert.False(Shared(arc, line, 0.5, 2 / 2.005, 1e-6));
    }

    // Two edges 4e-6 long, 1e-8 apart, their ends meeting at both ends, are one curve: no vertex between its ends
    [Fact]
    public void Tiny_edges_joined_at_their_ends_are_one_curve()
    {
        Edge a = Line(new Point3D(0, 0, 0), new Point3D(4e-6, 0, 0));
        Edge b = Line(new Point3D(0, 1e-8, 0), new Point3D(4e-6, 1e-8, 0));
        Assert.True(Shared(a, b, 0.5, 0.5, 1e-6));
    }

    // An edge too short to part from the one it crosses (2e-6 long at 0.1 rad: its ends are 1e-7 from the other, which the
    // two can't be told apart by) keeps its point: the edges' ends meet nowhere, so nothing says they are one curve. So
    // does an edge lying along the middle of another
    [Fact]
    public void An_edge_too_short_to_part_keeps_its_point()
    {
        Edge shortOne = Line(-1e-6 * Math.Cos(0.1), -1e-6 * Math.Sin(0.1), 1e-6 * Math.Cos(0.1), 1e-6 * Math.Sin(0.1));
        Edge longOne = Line(-10, 0, 10, 0);
        Assert.False(Shared(shortOne, longOne, 0.5, 0.5, 1e-6));
        Assert.False(Shared(longOne, shortOne, 0.5, 0.5, 1e-6));
        Edge along = Line(-1, 5e-8, 1, 5e-8);
        Assert.False(Shared(along, longOne, 0.5, 0.5, 1e-6));
        Assert.False(Shared(longOne, along, 0.5, 0.5, 1e-6));
    }

    // What coincides is said by the edges' own tolerances and the sections' fits, not by the tolerance asked: two lines
    // 1e-4 apart, their ends meeting at a tolerance of 1e-3, are two curves while their tolerances are 1e-7 (the flat's
    // sagitta of 1e-5 at a tolerance asked of 1e-5 is such a case), and one once the edges' tolerances say 1e-4
    [Fact]
    public void The_edges_tolerances_say_what_coincides_not_the_tolerance_asked()
    {
        Edge a = Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0));
        Edge b = Line(new Point3D(0, 1e-4, 0), new Point3D(10, 1e-4, 0));
        Assert.False(Shared(a, b, 0.5, 0.5, 1e-3));
        Assert.False(Shared(a, b, 0.5, 0.5, 1e-5));
        a = CoarseLine(0, 0, 10, 5e-5);
        b = CoarseLine(0, 1e-4, 10, 5e-5);
        Assert.True(Shared(a, b, 0.5, 0.5, 1e-3));
        // their ends 1e-4 apart don't meet at 1e-5: nothing joins them, and the point is kept
        Assert.False(Shared(a, b, 0.5, 0.5, 1e-5));
    }

    // a line along x at the height y, from x1 to x2, as an edge of the given tolerance
    private static Edge CoarseLine(double x1, double y, double x2, double tolerance)
    {
        var builder = new BrepBuilder();
        Vertex from = new(), to = new();
        builder.MakeVertex(ref from, new Point3D(x1, y, 0), tolerance);
        builder.MakeVertex(ref to, new Point3D(x2, y, 0), tolerance);
        Edge edge = new();
        builder.MakeEdge(ref edge, new LineCurve3D(new Point3D(x1, y, 0), new Direction3D(1, 0, 0)), tolerance);
        builder.Add(edge, from.Oriented(Orientation.Forward));
        builder.Add(edge, to.Oriented(Orientation.Reversed));
        builder.Range(edge, 0.0, x2 - x1);
        return edge;
    }

    // Two edges running together for a third of their length, one coming in from one side of the other and leaving on the
    // other side (as a pair of sections of Modeling's letter h does for 52/96 of its length): y = 1e-9 x^5 against the x
    // axis, within 4e-7 of it from -3.3 to 3.3 and 1e-4 off at the ends. The 2D intersection returns points all along such
    // a stretch (33 on the letter h); they make one vertex, with the turn of the true crossing, read in the face's
    // parameters from the two sides
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_crossing_through_a_long_stretch_makes_one_vertex(bool mirrored)
    {
        double c = mirrored ? -1e-4 : 1e-4;
        Face plane = new MakeFace(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), -20, 20, -20, 20).Face();
        Edge axis = Line(-10, 0, 10, 0);
        Point3D[] poles = [new(-10, -c, 0), new(-6, c, 0), new(-2, -c, 0), new(2, c, 0), new(6, -c, 0), new(10, c, 0)];
        Edge quintic = new MakeEdge(new BezierCurve3D(poles)).Edge();
        var c1 = new EdgeCurveAdaptor(axis);
        var c2 = new EdgeCurveAdaptor(quintic);
        Assert.Equal(1e-9 * Math.Sign(c) * 32, c2.Value(0.6).Y, 1e-15);
        Curve2D p1 = Tool.CurveOnSurface(axis, plane, out _, out _)!, p2 = Tool.CurveOnSurface(quintic, plane, out _, out _)!;
        double[] xs = [-3, -2, -1, 0, 1, 2.5, 3.2];
        double[] on1 = [.. xs.Select(x => x + 10)], on2 = [.. xs.Select(x => (x + 10) / 20)];
        bool[] dropped = Inter2d.OnSharedStretches(axis, quintic, c1, c2, p1, p2, on1, on2, 1e-6, out int[] turns);
        Assert.Equal(1, dropped.Count(d => !d));
        Assert.False(dropped[3]);
        // the cross product of the quintic's tangent with the axis's where they truly cross has the sign of -c
        Assert.Equal(-Math.Sign(c), turns[3]);
        // the other way round: one vertex, the opposite turn
        dropped = Inter2d.OnSharedStretches(quintic, axis, c2, c1, p2, p1, on2, on1, 1e-6, out turns);
        Assert.Equal(1, dropped.Count(d => !d));
        Assert.Equal(Math.Sign(c), turns[Array.IndexOf(dropped, false)]);
        // a point alone on the stretch, away from the true crossing, is kept and takes the stretch's turn too: the 2D
        // intersection can return one point and segments (it did on CHE900), and the tangents there show a turn of
        // their own (here they are parallel to 4e-9)
        dropped = Inter2d.OnSharedStretches(axis, quintic, c1, c2, p1, p2, [12.5], [12.5 / 20], 1e-6, out turns);
        Assert.Equal([false], dropped);
        Assert.Equal([-Math.Sign(c)], turns);
    }

    // Two curves that touch along a stretch and part to the side they came from (y = 1e-9 x^6, within 4e-7 of the axis
    // from -2.7 to 2.7): nothing crosses, so several points found on the stretch make no vertex (each pair bounds a lens
    // thinner than the edges can be told apart by); one point alone is a touch, kept as OCCT makes it
    [Fact]
    public void A_touch_along_a_stretch_makes_no_vertex_of_several_points()
    {
        Edge axis = Line(-10, 0, 10, 0);
        const double c = 1e-3;
        Point3D[] poles = [new(-10, c, 0), new(-20 / 3.0, -c, 0), new(-10 / 3.0, c, 0), new(0, -c, 0), new(10 / 3.0, c, 0), new(20 / 3.0, -c, 0), new(10, c, 0)];
        Edge sextic = new MakeEdge(new BezierCurve3D(poles)).Edge();
        var c1 = new EdgeCurveAdaptor(axis);
        var c2 = new EdgeCurveAdaptor(sextic);
        Assert.Equal(1e-9 * 64, c2.Value(0.6).Y, 1e-15);
        bool[] dropped = Inter2d.OnSharedStretches(axis, sextic, c1, c2, null, null, [9.0, 10.0, 11.5], [0.45, 0.5, 0.575], 1e-6, out int[] turns);
        Assert.Equal([true, true, true], dropped);
        dropped = Inter2d.OnSharedStretches(axis, sextic, c1, c2, null, null, [10.0], [0.5], 1e-6, out turns);
        Assert.Equal([false], dropped);
        Assert.Equal([0], turns);
    }

    // Where the edges part one way and an edge ends on the stretch the other way, the point nearest the parting is the one
    // kept: there the two meet. Where an edge ends each way and their ends don't meet (one edge starts on the other, which
    // ends on the first), the two outermost points are kept
    [Fact]
    public void A_stretch_an_edge_ends_on_keeps_the_points_that_mark_something()
    {
        // b comes down onto a at x = 0 and runs along it, 5e-8 off, to a's end and on
        Edge a = Line(-4, 0, 1.5, 0);
        Point3D[] poles = [new(-1, 1, 0), new(0, 5e-8, 0), new(3, 5e-8, 0)];
        Edge b = new MakeEdge(new BSplineCurve3D(poles, [0, 1, 2], [2, 1, 2], 1)).Edge();
        var c1 = new EdgeCurveAdaptor(a);
        var c2 = new EdgeCurveAdaptor(b);
        bool[] dropped = Inter2d.OnSharedStretches(a, b, c1, c2, null, null, [4.2, 4.6, 5.0, 5.4], [1 + 0.2 / 3, 1 + 0.6 / 3, 1 + 1.0 / 3, 1 + 1.4 / 3], 1e-6, out _);
        Assert.Equal([false, true, true, true], dropped);
        // c starts on a's middle and ends past a's end
        Edge c = Line(0, 5e-8, 3, 5e-8);
        var c3 = new EdgeCurveAdaptor(c);
        dropped = Inter2d.OnSharedStretches(a, c, c1, c3, null, null, [4.2, 4.6, 5.0, 5.4], [0.2, 0.6, 1.0, 1.4], 1e-6, out _);
        Assert.Equal([false, true, true, false], dropped);
    }

    // Points on a stretch where the edges are one curve joined at an end make no vertex, however many are found
    [Fact]
    public void Several_points_on_one_curve_fitted_twice_are_all_dropped()
    {
        Edge a = Line(0, 0, 1.5, 0);
        Edge b = Line(-8, 5e-8, 1.5, 5e-8);
        var c1 = new EdgeCurveAdaptor(a);
        var c2 = new EdgeCurveAdaptor(b);
        bool[] dropped = Inter2d.OnSharedStretches(a, b, c1, c2, null, null, [0.3, 0.9, 1.2], [8.3, 8.9, 9.2], 1e-6, out _);
        Assert.Equal([true, true, true], dropped);
        dropped = Inter2d.OnSharedStretches(b, a, c2, c1, null, null, [8.3, 8.9, 9.2], [0.3, 0.9, 1.2], 1e-6, out _);
        Assert.Equal([true, true, true], dropped);
    }
}
