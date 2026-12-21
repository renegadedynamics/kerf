// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Curves;
using Kerf.Engine.Offsets;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The rule that tells a point on a stretch two edges share from a crossing (decision 99601), both ways: the points it must
/// drop (one curve fitted twice, at every size, far from the origin) and the near misses it must keep (a crossing at a shallow
/// angle, edges meeting at a tangent, a crossing by an edge's end, edges too short to tell).
/// </summary>
public class SharedStretchTests
{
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

    // One curve fitted twice: a line and the same line 5e-8 to the side (the fits' noise, as measured on CHE900), at sizes from
    // a thousandth to a hundred thousand times, at the origin and 1e6 times the size away, the tolerance the size rule's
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

    // A crossing, down to an angle of a thousandth of a radian, is kept: halfway to an end the edges are apart by far more
    // than the tolerance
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

    // A crossing by an edge's end, nearer it than the rule can tell (four times the tolerance), is kept, not dropped: on that
    // side no probe is read, and the other side parts
    [Fact]
    public void A_crossing_by_an_edges_end_is_kept()
    {
        Edge a = Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0));
        Edge b = Line(new Point3D(1e-6, -5, 0), new Point3D(1e-6, 5, 0));
        Assert.False(Shared(a, b, 1e-7, 0.5, 1e-6));
    }

    // Two edges shorter than the rule can tell on (under eight times the tolerance) are never said to share a stretch
    [Fact]
    public void Edges_too_short_to_tell_are_kept()
    {
        Edge a = Line(new Point3D(0, 0, 0), new Point3D(4e-6, 0, 0));
        Edge b = Line(new Point3D(0, 1e-8, 0), new Point3D(4e-6, 1e-8, 0));
        Assert.False(Shared(a, b, 0.5, 0.5, 1e-6));
    }

    // A coarse tolerance asked makes a wider stretch shared, as the tolerance says what coincides: two lines 1e-4 apart are
    // one at 1e-3 and two at 1e-5
    [Fact]
    public void The_tolerance_asked_says_what_coincides()
    {
        Edge a = Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0));
        Edge b = Line(new Point3D(0, 1e-4, 0), new Point3D(10, 1e-4, 0));
        Assert.True(Shared(a, b, 0.5, 0.5, 1e-3));
        Assert.False(Shared(a, b, 0.5, 0.5, 1e-5));
    }
}
