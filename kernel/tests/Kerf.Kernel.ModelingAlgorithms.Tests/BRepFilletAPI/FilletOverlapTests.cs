// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// The rounds of two bosses' feet that overlap (lane FOF, decisions 87101 to 87104). There are two right answers, each worked out here
/// without Kerf's fillets: the union of the two feet, by columns, and the ball of the later round rolled on up the earlier one, which is
/// tangent to the plate, by its envelope. Never the two feet's volumes together, with what they share counted twice.
/// </summary>
public class FilletOverlapTests
{
    private const double Plate = 80 * 60 * 10;

    private static readonly MassOptions Precise = new() { Tolerance = 1e-9 };

    private static Shape Cylinder(double radius, double x, double y) => Solid.Cylinder(radius, 11, new Frame3D(new Point3D(x, y, 9), Direction3D.D.Z)).Value.Shape;

    private static Shape On(params Shape[] bosses) =>
        bosses.Aggregate((Shape)Solid.Box(new Point3D(-40, -30, 0), new Point3D(40, 30, 10)).Value.Shape, static (a, b) => a.Fuse(b).Value.Shape).Simplify().Value.Shape;

    // Two round bosses, the first about the origin
    private static Shape Two(double a, double b, double gap) => On(Cylinder(a, 0, 0), Cylinder(b, a + gap + b, 0));

    // A slot-shaped boss: its straight walls along y, as long as it is wide
    private static Shape Slot(double radius, double x) =>
        Solid.Box(new Point3D(x - radius, -radius, 9), new Point3D(x + radius, radius, 20)).Value.Shape
             .Fuse(Cylinder(radius, x, -radius)).Value.Shape.Fuse(Cylinder(radius, x, radius)).Value.Shape.Simplify().Value.Shape;

    private static Point3D At(Edge edge, double part)
    {
        var curve = new EdgeCurveAdaptor(edge);
        return curve.Value(curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * part);
    }

    // The edges at the plate's top between two places along x
    private static Edge[] Foot(Shape part, double from, double to) =>
        [.. part.AllEdges().Where(e => At(e, 0.5) is var m && Math.Abs(m.Z - 10) < 1e-6 && At(e, 0.1).Z < 10 + 1e-6 && m.X > from - 1e-6 && m.X < to + 1e-6 && Math.Abs(m.Y) < 29)
             .DistinctBy(static e => (Math.Round(At(e, 0.5).X, 6), Math.Round(At(e, 0.5).Y, 6)))];

    private static Shape Rounded(Shape part, double from, double to, double radius)
    {
        Result<ShapeWithHistory<Shape>> made = part.Fillet(Foot(part, from, to), radius);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.Validate().IsValid);
        return made.Value.Shape;
    }

    // A foot's height at a distance from its wall, its volume round a cylinder, and what two round bosses' feet share
    private static double Height(double t, double r) => t < 0 || t >= r ? 0 : r - Math.Sqrt(r * r - (r - t) * (r - t));

    // The corner outside a quarter circle, turned: Pappus, its middle at r (10 - 3 pi) / (12 - 3 pi) from the wall
    private static double Foot(double boss, double r) => 2 * Math.PI * (1 - Math.PI / 4) * r * r * (boss + r * (10 - 3 * Math.PI) / (12 - 3 * Math.PI));

    private static double Shared(double a, double r, double b, double q, double gap)
    {
        const int n = 1500;
        double d = a + gap + b, x0 = a + gap - q, x1 = a + r, top = Math.Min(a + r, b + q), sum = 0;
        for (int i = 0; i < n; i++)
        {
            double x = x0 + (x1 - x0) * (i + 0.5) / n;
            for (int j = 0; j < n; j++)
            {
                double y = top * (j + 0.5) / n;
                sum += Math.Min(Height(Math.Sqrt(x * x + y * y) - a, r), Height(Math.Sqrt((x - d) * (x - d) + y * y) - b, q));
            }
        }
        return 2 * sum * (x1 - x0) / n * top / n;
    }

    private static double Union(double a, double r, double b, double q, double gap) =>
        Plate + Math.PI * (a * a + b * b) * 10 + Foot(a, r) + Foot(b, q) - Shared(a, r, b, q, gap);

    // How much more than the union a ball of r leaves, rolled round boss a and on up the foot of q round b: in polar about a, at each place
    // the lowest the ball's bottom comes over all its places, less the two feet, out to where it touches
    private static double RolledOn(double a, double r, double b, double q, double gap)
    {
        const int m = 6000, n = 400;
        double d = a + gap + b;
        var ball = new (double X, double Y, double Z)[m + 1];
        var touch = new (double Angle, double Radius)[m + 1];
        for (int i = 0; i <= m; i++)
        {
            double angle = 1.5 * i / m, x = (a + r) * Math.Cos(angle), y = (a + r) * Math.Sin(angle);
            double off = Math.Sqrt((x - d) * (x - d) + y * y), u = Math.Max(0, q - (off - b));
            // Its middle over the plate or, inside the foot's hollow, q - r from that one's own middle circle
            ball[i] = (x, y, u == 0 ? r : q - Math.Sqrt((q - r) * (q - r) - u * u));
            double s = u * r / (q - r), kx = x - (x - d) / off * s, ky = y - y / off * s;
            touch[i] = (Math.Atan2(ky, kx), Math.Sqrt(kx * kx + ky * ky));
        }
        double sum = 0;
        int at = 0;
        for (int i = 0; i < n; i++)
        {
            double angle = 1.2 * (i + 0.5) / n;
            while (touch[at + 1].Angle < angle)
            {
                at++;
            }
            double end = touch[at].Radius + (touch[at + 1].Radius - touch[at].Radius) * (angle - touch[at].Angle) / (touch[at + 1].Angle - touch[at].Angle);
            for (int j = 0; j < n; j++)
            {
                double w = (j + 0.5) / n, rho = a + (end - a) * w * w, x = rho * Math.Cos(angle), y = rho * Math.Sin(angle), low = double.MaxValue;
                foreach (var (bx, by, bz) in ball)
                {
                    double across = (bx - x) * (bx - x) + (by - y) * (by - y);
                    if (across < r * r)
                    {
                        low = Math.Min(low, bz - Math.Sqrt(r * r - across));
                    }
                }
                double foot = Math.Max(Height(rho - a, r), Height(Math.Sqrt((x - d) * (x - d) + y * y) - b, q));
                sum += (low - foot) * rho * (end - a) * 2 * w / n * 1.2 / n;
            }
        }
        return 2 * sum;
    }

    /// <summary>The larger foot first and then the smaller, whose ball fits in the larger's hollow and rolls on up it: what decision 86603
    /// took for up to 1.07 too much.</summary>
    [Theory]
    [InlineData(6, 1, 3, 2, 2.2)]
    [InlineData(6, 1, 3, 2, 2.5)]
    [InlineData(5, 1, 5, 1.5, 2.1)]
    public void A_smaller_round_beside_a_larger_one_is_the_ball_rolled_on_up_it_or_the_two_joined(double a, double r, double b, double q, double gap)
    {
        Shape part = Rounded(Two(a, b, gap), a + gap, a + gap + 2 * b, q);
        double made = Rounded(part, -a, a, r).IntegrateVolume(Precise).Value - Union(a, r, b, q, gap), rolled = RolledOn(a, r, b, q, gap);
        Assert.True(Math.Abs(made) < 1e-4 || Math.Abs(made - rolled) < 2e-3 * rolled, $"{made} more than the union, where the ball leaves {rolled}");
    }

    /// <summary>The smaller first: the larger one's ball can't go into its hollow.</summary>
    [Theory]
    [InlineData(6, 1, 3, 2, 2.2)]
    [InlineData(6, 1, 3, 2, 2.7)]
    [InlineData(5, 1, 5, 1.5, 2.1)]
    public void A_larger_round_beside_a_smaller_one_is_the_two_joined(double a, double r, double b, double q, double gap)
    {
        Shape part = Rounded(Two(a, b, gap), -a, a, r);
        Assert.Equal(Union(a, r, b, q, gap), Rounded(part, a + gap, a + gap + 2 * b, q).IntegrateVolume(Precise).Value, 1e-4);
    }

    /// <summary>Both in one call, which failed once they overlapped by more than about a millionth of the part (decision 87104).</summary>
    [Theory]
    [InlineData(6, 1, 3, 2, 2.1)]
    [InlineData(6, 2, 3, 2, 2.8)]
    [InlineData(5, 1, 5, 1, 1.4)]
    public void Two_rounds_that_overlap_are_built_in_one_call(double a, double r, double b, double q, double gap)
    {
        Shape part = Two(a, b, gap);
        EdgeFillet[] both = [.. Foot(part, -a, a).Select(e => new EdgeFillet(e, r)), .. Foot(part, a + gap, a + gap + 2 * b).Select(e => new EdgeFillet(e, q))];
        foreach (EdgeFillet[] edges in new[] { both, [.. both.Reverse()] })
        {
            Result<ShapeWithHistory<Shape>> made = part.Fillet(edges);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(made.Value.Shape.Validate().IsValid);
            double over = made.Value.Shape.IntegrateVolume(Precise).Value - Union(a, r, b, q, gap);
            double rolled = r == q ? 0 : RolledOn(a, r, b, q, gap);
            Assert.True(Math.Abs(over) < 1e-4 || Math.Abs(over - rolled) < 2e-3 * rolled, $"{over} more than the union, where the ball leaves {rolled}");
        }
    }

    /// <summary>The Boolean keeps both feet whole where these cross, one inside the other: valid, and what they share is in the volume
    /// twice, 0.0506 of it here. It's refused, and says why (decision 87102).</summary>
    [Fact]
    public void Two_rounds_the_boolean_keeps_whole_where_they_cross_are_refused()
    {
        Shape part = Rounded(On(Slot(4, 0), Slot(2.5, 7.05)), -4, 4, 0.5);
        Result<ShapeWithHistory<Shape>> made = part.Fillet(Foot(part, 4.55, 9.55), 0.5);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.ReachesFeature, made.Error!.Code);
        Assert.Contains("overlaps the fillet, and the two couldn't be joined where they cross", made.Error.Message, StringComparison.Ordinal);
    }

    /// <summary>The same where the later ball does roll on up the earlier foot: the algorithm's own is right, and is given in place of
    /// the Boolean's (decision 87103). The two figures are the probe's, by its own integration.</summary>
    [Fact]
    public void A_round_rolled_on_up_a_slots_foot_is_given_where_the_boolean_fails()
    {
        Shape part = Rounded(On(Slot(4, 0), Slot(2.5, 9.2)), 6.7, 11.7, 2);
        Assert.Equal(49622.6051 + 0.312778, Rounded(part, -4, 4, 1).IntegrateVolume(Precise).Value, 1e-3);
    }
}
