// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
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

    // What a construction with a work budget is told (decision 95857): the pairs one search has looked at, every 256 past the first 1,024, from nothing
    // for the next search; and it can stop the search there
    [Fact]
    public void The_pairs_looked_at_are_counted_past_the_first_1024()
    {
        var told = new List<int>();
        EdgeEdge.Counted.Value = told.Add;
        try
        {
            EdgeEdge met = Met(Circle(16.7), Circle(16.7 + 3e-7));
            Assert.True(met.PairsForTests > 2_048, $"{met.PairsForTests}");
            int[] once = [.. Enumerable.Range(5, (met.PairsForTests - 1) / 256 - 4).Select(n => n * 256)];
            Assert.Equal(once, told);
            Met(Circle(16.7), Circle(16.7 + 3e-7));
            Assert.Equal([.. once, .. once], told);
            told.Clear();
            Met(Circle(16.7), Circle(16.7 + 1e-3));
            Assert.Empty(told);

            using var stop = new CancellationTokenSource();
            EdgeEdge.Counted.Value = pairs => { told.Add(pairs); stop.Cancel(); };
            using (Cancellation.UseJoined(stop.Token))
                Assert.Throws<OperationCanceledException>(() => Met(Circle(16.7), Circle(16.7 + 3e-7)));
            Assert.Equal([1_280], told);
        }
        finally
        {
            EdgeEdge.Counted.Value = null;
        }
    }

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

    // A disc's rim in a hole's, off its centre, so that their distance passes through the tolerance along the way. It is the tolerance to its last digits
    // there for micrometres, and the part they have in common broke into as many as 21, which a Boolean then took minutes over
    [Theory]
    [InlineData(16.7, 0.97, 1, 0, false)]
    [InlineData(16.7, 0.995, 0.5, 0, false)]
    [InlineData(60, 0.97, 1, 0, false)]
    [InlineData(60, 0.995, 0.5, 0, false)]
    [InlineData(60, 1.003, 1, 0, false)]
    [InlineData(60, 1.3, 1, 0, false)]
    [InlineData(60, 1.003, 1, 0.7, false)]
    [InlineData(60, 1.003, 1, 0.7, true)]
    [InlineData(16.7, 0.97, 1, 2.5, false)]
    [InlineData(16.7, 0.995, 0.5, -0.2, true)]
    [InlineData(60, 1, 1e-3, 1, false)]
    public void A_part_that_ends_where_the_distance_is_the_tolerance_is_one_part(double radius, double gap, double off, double turn, bool other)
    {
        const double tolerance = 3e-7;
        Direction3D x = Slanted.XDirection, y = Slanted.YDirection, z = Slanted.ZDirection;
        Point3D centre = Slanted.Origin.Translated(new Vector3D(x) * (off * gap * tolerance));
        var start = new Direction3D(new Vector3D(x) * Math.Cos(turn) + new Vector3D(y) * Math.Sin(turn));
        Edge disc = new MakeEdge(new Circle3D(new Frame3D(centre, other ? z.Reversed() : z, start), radius)).Edge();
        EdgeEdge met = Met(disc, Circle(radius + gap * tolerance));
        Assert.True(met.PairsForTests < 1_000_000, $"{met.PairsForTests} pairs of ranges");
        (double From, double To)[] parts = [.. Enumerable.Range(1, met.CommonParts().Length()).Select(i => met.CommonParts().Value(i)).Select(p =>
        {
            Assert.Equal(ShapeKind.Vertex, p.Type());
            return (p.Range1().First(), p.Range1().Last());
        })];
        // Either side of the seams there may be one more
        Assert.InRange(parts.Length, 1, 4);
        for (int i = 0; i < 720; i++)
        {
            // How far apart they are a way round the disc, from the way it's moved
            double at = i * Math.PI / 360, way = other ? turn - at : turn + at, apart = gap * (1 - off * Math.Cos(way));
            bool inside = parts.Any(p => at >= p.From - 1e-6 && at <= p.To + 1e-6);
            // The search by boxes alone counts a piece as within the tolerance by points along it, but not at its ends: up to a tenth past it
            if (apart < 0.998 || apart > (met.PairsForTests > 1_024 ? 1.002 : 1.1))
            {
                Assert.True(inside == apart < 1, $"{at}: {apart} of the tolerance apart, {met.PairsForTests} pairs, {(inside ? "in" : "outside")} a part");
            }
        }
    }

    // An ellipse round a circle, within the tolerance beside its ends and past it by a little at its sides, or the other way about: two parts, however small the
    // rise between them. What is joined again is only what the rounding of the coordinates broke: a rise of 7e-11 at 56 m, 0.0002 of the tolerance
    [Theory]
    [InlineData(4, 0.004, 0)]
    [InlineData(4, 0.004, 1)]
    [InlineData(4, 0.05, 1)]
    [InlineData(4, 0.3, 1)]
    [InlineData(60, 0.004, 0)]
    [InlineData(60, 0.004, 1)]
    [InlineData(60, 0.05, 1)]
    [InlineData(60, 0.3, 1)]
    [InlineData(60, 0.004, 3)]
    [InlineData(60, 0.02, 3)]
    [InlineData(4, 0.02, 3)]
    public void Two_parts_with_a_rise_just_past_the_tolerance_between_them_stay_two(double radius, double rise, double away)
    {
        const double tolerance = 3e-7;
        var frame = new Frame3D(new Point3D(50_000 * away, -25_000 * away, 10_000 * away), Slanted.ZDirection, Slanted.XDirection);
        Edge circle = new MakeEdge(new Circle3D(frame, radius)).Edge();
        Edge round = new MakeEdge(new Ellipse3D(frame, radius + tolerance * (1 + rise), radius + tolerance * (1 - rise))).Edge();
        EdgeEdge met = Met(circle, round);
        Assert.True(met.PairsForTests < 1_000_000, $"{met.PairsForTests} pairs of ranges");
        (double From, double To)[] parts = [.. Enumerable.Range(1, met.CommonParts().Length()).Select(i => met.CommonParts().Value(i).Range1()).Select(r => (r.First(), r.Last()))];
        Assert.Contains(parts, p => p.From < Math.PI / 2 && p.To > Math.PI / 2);
        Assert.Contains(parts, p => p.From < 1.5 * Math.PI && p.To > 1.5 * Math.PI);
        Assert.DoesNotContain(parts, p => (p.From < Math.PI && p.To > Math.PI) || p.To - p.From > 2.5);
    }

    [Theory]
    [InlineData(16.7, 0.97, 1)]
    [InlineData(16.7, 0.995, 0.5)]
    [InlineData(60, 1.003, 1)]
    public void A_disc_off_centre_in_a_ring_is_fused_and_cut_right(double radius, double gap, double off)
    {
        const double tolerance = 3e-7, height = 10;
        double wide = gap * tolerance, slack = 4 * Math.PI * (radius + 5) * height * tolerance;
        Shape disc = Rod(radius, height, 0, off * wide), ring = Rod(radius + 5, height, 0, 0).Cut(Rod(radius + wide, height + 2, -1, 0)).Value.Shape;
        double round = Math.PI * height, whole = round * (radius + 5) * (radius + 5), hole = round * radius * radius;
        // A tenth of a second each. Stopped long before the minutes it took, and not by a figure a busy machine would miss
        using var stop = new CancellationTokenSource(TimeSpan.FromSeconds(60));
        using Cancellation.Scope scope = Cancellation.Use(stop.Token);
        Assert.Equal(whole, ring.Fuse(disc).Value.Shape.IntegrateVolume().Value, slack);
        Assert.Equal(whole - hole, ring.Cut(disc).Value.Shape.IntegrateVolume().Value, slack);
        Assert.Empty(ring.Intersect(disc).Value.Shape.AllSolids());

        static Shape Rod(double radius, double height, double up, double across) => Solid.Cylinder(radius, height, new Frame3D(
            Slanted.Origin.Translated(new Vector3D(Slanted.ZDirection) * up + new Vector3D(Slanted.XDirection) * across), Slanted.ZDirection, Slanted.XDirection)).Value.Shape;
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
