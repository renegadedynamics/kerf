// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.IntTools;

/// <summary>
/// Two edges that run beside one another at the tolerance or just past it (decision 95853). Halved by their boxes alone, which stand off along each axis, a
/// pair at a slant was cut down to pieces of the tolerance all along: minutes to hours.
/// </summary>
public class EdgeEdgeApartTests
{
    private static readonly Frame3D Slanted = new(new Point3D(50_000, -25_000, 10_000), new Direction3D(1, 2, 3), new Direction3D(3, 0, -1));

    private static EdgeEdge Met(Edge one, Edge two)
    {
        Tool.Range(one, out double f1, out double l1);
        Tool.Range(two, out double f2, out double l2);
        var met = new EdgeEdge(one, f1, l1, two, f2, l2);
        met.Perform();
        Assert.True(met.IsDone);
        return met;
    }

    private static Edge Circle(double radius) => new MakeEdge(new Circle3D(Slanted, radius)).Edge();

    // The tolerance the two are held to is 3e-7: 1e-7 for each and as much for the comparison
    [Theory]
    [InlineData(3e-7)]
    [InlineData(3.0000001e-7)]
    [InlineData(3.01e-7)]
    [InlineData(3.5e-7)]
    [InlineData(5e-7)]
    [InlineData(1e-6)]
    public void Two_circles_just_apart_are_found_so_in_bounded_work(double gap)
    {
        EdgeEdge met = Met(Circle(16.7), Circle(16.7 + gap));
        Assert.True(met.PairsForTests < 1_000_000, $"{met.PairsForTests} pairs of ranges");
        if (gap > 3.0001e-7)
        {
            Assert.Equal(0, met.CommonParts().Length());
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1e-7)]
    [InlineData(2.5e-7)]
    public void Two_circles_within_the_tolerance_lie_on_one_another(double gap)
    {
        EdgeEdge met = Met(Circle(16.7), Circle(16.7 + gap));
        Assert.True(met.CommonParts().Length() > 0);
        Assert.Contains(Enumerable.Range(1, met.CommonParts().Length()), i => met.CommonParts().Value(i).Type() == ShapeKind.Edge);
    }

    [Fact]
    public void Two_circles_that_cross_at_a_small_angle_still_cross()
    {
        // The second's centre is moved by 1e-5 in its plane, and they are as large: they cross at two points, at an angle of 6e-7
        const double radius = 16.7, off = 1e-5;
        Point3D centre = Slanted.Origin.Translated(new Vector3D(Slanted.XDirection) * off);
        Edge other = new MakeEdge(new Circle3D(new Frame3D(centre, Slanted.ZDirection, Slanted.XDirection), radius)).Edge();
        EdgeEdge met = Met(Circle(radius), other);
        Assert.True(met.PairsForTests < 1_000_000, $"{met.PairsForTests} pairs of ranges");
        Assert.True(met.CommonParts().Length() >= 2);
        for (int i = 1; i <= met.CommonParts().Length(); i++)
        {
            // Each holds one of the crossings, a quarter turn either way from the way it's moved
            double at = met.CommonParts().Value(i).Range1().First(), to = met.CommonParts().Value(i).Range1().Last();
            Assert.True(new[] { 0.5, 1.5 }.Any(q => at <= q * Math.PI + 0.05 && to >= q * Math.PI - 0.05), $"{at} to {to}");
        }
    }

    [Fact]
    public void A_circle_and_a_line_that_touches_it_are_as_before()
    {
        const double radius = 16.7;
        Direction3D x = Slanted.XDirection, y = Slanted.YDirection;
        foreach (double gap in new[] { 0, 2e-7, 3.2e-7, 1e-6 })
        {
            Point3D near = Slanted.Origin.Translated(new Vector3D(x) * (radius + gap));
            Edge line = new MakeEdge(near.Translated(new Vector3D(y) * -20), near.Translated(new Vector3D(y) * 20)).Edge();
            Assert.Equal(gap < 3e-7, Met(Circle(radius), line).CommonParts().Length() > 0);
        }
    }

    // A curve through the slanted frame's plane and out of it, and one beside it that comes to within gap of it at three places
    private static Edge Wavy(double gap, double sway)
    {
        const int spans = 40;
        const double h = 1.0 / spans, e = 1e-6;
        List<Point3D> poles = [At(0)];
        for (int i = 0; i < spans; i++)
        {
            poles.Add(At(i * h).Translated(Slope(i * h) * (h / 3)));
            poles.Add(At((i + 1) * h).Translated(Slope((i + 1) * h) * (-h / 3)));
            poles.Add(At((i + 1) * h));
        }
        for (int i = spans - 1; i > 0; i--)
        {
            poles.RemoveAt(3 * i);
        }
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => i * h)];
        int[] times = [4, .. Enumerable.Repeat(2, spans - 1), 4];
        return new MakeEdge(new BSplineCurve3D([.. poles], knots, times, 3)).Edge();

        Vector3D Slope(double u) => (At(u + e) - At(u - e)) * (1 / (2 * e));

        Point3D At(double u)
        {
            double across = 12 * Math.Cos(3 * u), length = Math.Sqrt(900 + across * across), off = gap + sway * (1 - Math.Cos(6 * Math.PI * (u - 0.13))) / 2;
            return Slanted.Origin.Translated(new Vector3D(Slanted.XDirection) * (30 * u - across / length * off)
                                             + new Vector3D(Slanted.YDirection) * (4 * Math.Sin(3 * u) + 30 / length * off) + new Vector3D(Slanted.ZDirection) * (2 * u * u));
        }
    }

    [Theory]
    [InlineData(0, 3e-7)]
    [InlineData(0, 1e-6)]
    [InlineData(0, 1e-5)]
    [InlineData(2.76e-7, 1e-6)]
    [InlineData(2.91e-7, 3e-7)]
    [InlineData(2.91e-7, 1e-6)]
    [InlineData(2.91e-7, 1e-5)]
    public void Two_splines_that_touch_at_three_places_meet_at_each(double gap, double sway)
    {
        EdgeEdge met = Met(Wavy(0, 0), Wavy(gap, sway));
        Assert.True(met.PairsForTests < 100_000, $"{met.PairsForTests} pairs of ranges");
        foreach (double place in new[] { 0.13, 0.13 + 1.0 / 3, 0.13 + 2.0 / 3 })
        {
            Assert.Contains(Enumerable.Range(1, met.CommonParts().Length()), i =>
                met.CommonParts().Value(i).Range1().First() <= place + 1e-3 && met.CommonParts().Value(i).Range1().Last() >= place - 1e-3);
        }
    }

    [Fact]
    public void It_hears_a_cancellation()
    {
        using var stopped = new CancellationTokenSource();
        stopped.Cancel();
        using Cancellation.Scope scope = Cancellation.Use(stopped.Token);
        Assert.ThrowsAny<OperationCanceledException>(() => Met(Circle(16.7), Circle(16.7 + 3e-7)));
    }
}
