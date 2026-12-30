// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// One foot of a rib, the upright at its end and a hole's rim so near that the foot's round and the rim's overlap (decisions 95271 and 95272). Built one kind
/// after the other, the rounded upright made the rib's two feet one, and the foot nobody asked for was rounded too, without a word.
/// </summary>
public class RibOtherFootTests
{
    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Rod(double x, double y, double z, double radius, double height) =>
        Solid.Cylinder(radius, height, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    // A rib 12 along x and 10 along a direction at the angle, its corner at the origin, on a plate with a hole through it
    private static Shape Plate(double degrees, double holeX, double holeY, double hole, double lean = 0)
    {
        double a = degrees * Math.PI / 180, x = -10 * Math.Cos(a), y = -10 * Math.Sin(a);
        Shape rib = Face.FromWire(Wire.Polygon([new(0, 0, -1), new(-12, 0, -1), new(-12 + x, y, -1), new(x, y, -1)], closed: true).Value).Value.Extrude(new Vector3D(lean * 8, 0, 8)).Value.Shape;
        return Box(-40, -40, -10, 40, 40, 0).Fuse(rib).Value.Shape.Cut(Rod(holeX, holeY, -30, hole, 60)).Value.Shape;
    }

    private static Edge EdgeAt(Shape shape, double x, double y, double z)
    {
        var at = new Point3D(x, y, z);
        return shape.AllEdges().MinBy(e =>
        {
            var curve = new EdgeCurveAdaptor(e);
            double a = curve.FirstParameter(), b = curve.LastParameter();
            return Enumerable.Range(0, 201).Min(i => curve.Value(a + (b - a) * i / 200).DistanceTo(at));
        });
    }

    private static double Volume(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value;

    private static bool Inside(Shape shape, Point3D point)
    {
        var classifier = new SolidClassifier(shape.AllSolids().Single());
        classifier.Perform(point, 1e-7);
        return classifier.State() == Containment.In;
    }

    private static Result<ShapeWithHistory<Shape>> Round(Shape shape, params (Edge Edge, double Radius)[] edges) => shape.Fillet([.. edges.Select(static e => new EdgeFillet(e.Edge, e.Radius))]);

    // What the rounds changed, or null where they are refused with the reason. The rib's other foot must be sharp
    private static double? Changed(Shape shape, double degrees, double foot, params (Edge Edge, double Radius)[] edges)
    {
        Result<ShapeWithHistory<Shape>> made = Round(shape, edges);
        if (!made.IsSuccess)
        {
            Assert.Contains("nearer than their two fillets reach together", made.Error!.Message, StringComparison.Ordinal);
            return null;
        }
        double a = degrees * Math.PI / 180, off = 0.15 * foot;
        Assert.False(Inside(made.Value.Shape, new Point3D(-7 * Math.Cos(a) + off * Math.Sin(a), -7 * Math.Sin(a) - off * Math.Cos(a), off)), "the foot not asked for is rounded");
        return Volume(made.Value.Shape) - Volume(shape);
    }

    // By 0.13.1: right at the 1.2 to 1.99 far from the corner. The foot and the rim, and the foot and the upright, are each right alone, and the rim is clear of the upright
    [Theory]
    [InlineData(-10, 1.0)]
    [InlineData(-6, 1.0)]
    [InlineData(-6, 0.3)]
    [InlineData(-6, 0.5, 0.4)] // everything but the upright at 0.4 of the size
    public void A_ribs_foot_and_upright_and_a_near_rim_are_what_they_are_in_pairs(double x, double upright, double scale = 1)
    {
        foreach (double gap in new[] { 1.2, 1.5, 1.8, 1.95, 1.99, 2.05 })
        {
            Shape plate = Plate(90, x, gap * scale + 1, 1);
            (Edge, double) foot = (EdgeAt(plate, -6, 0, 0), scale), up = (EdgeAt(plate, 0, 0, 3.5), upright), rim = (EdgeAt(plate, x, gap * scale + 2, 0), scale);
            double Of(params (Edge, double)[] edges) => Volume(Round(plate, edges).Value.Shape) - Volume(plate);
            Assert.Equal(Of(foot, rim) + Of(foot, up) - Of(foot), Changed(plate, 90, scale, foot, up, rim)!.Value, 1e-3);
        }
    }

    // The hole all along the foot, off the corner and beside the other foot: right, or refused with the reason, and never the other foot
    [Fact]
    public void Wherever_the_hole_is_the_ribs_other_foot_stays_sharp()
    {
        double half = Math.Sqrt(0.5);
        Func<double, (double X, double Y)>[] places = [g => (-10, g + 1), g => (-6, g + 1), g => (-2, g + 1), g => (0, g + 1), g => ((g + 1) * half, (g + 1) * half), g => (g + 1, -5), g => (g + 1, 0)];
        int built = 0;
        foreach (double upright in new[] { 1.0, 0.3 })
        {
            foreach (Func<double, (double X, double Y)> place in places)
            {
                foreach (double gap in new[] { 1.2, 1.5, 1.8, 1.95, 1.99, 2, 2.05, 2.3, 3 })
                {
                    (double x, double y) = place(gap);
                    Shape plate = Plate(90, x, y, 1);
                    built += Changed(plate, 90, 1, (EdgeAt(plate, -6, 0, 0), 1), (EdgeAt(plate, 0, 0, 3.5), upright), (EdgeAt(plate, x, y + 1, 0), 1)) is null ? 0 : 1;
                }
            }
        }
        Assert.Equal(117, built); // of 126
    }

    // The 24 of 2,500 random ribs that came out wrong
    [Theory]
    [InlineData(90.0, 1.000, 1.000, 0.803, 1.304, 74.7, 1.000)]
    [InlineData(90.0, 1.000, 1.000, 3.406, 2.964, 133.5, 1.000)]
    [InlineData(71.2, 1.000, 1.000, 1.884, 1.257, 29.8, 1.000)]
    [InlineData(107.8, 1.000, 1.000, 2.545, 1.479, 42.4, 1.000)]
    [InlineData(69.1, 1.000, 1.000, 1.168, 1.283, 59.1, 1.000)]
    [InlineData(135.2, 1.000, 1.000, 1.550, 1.007, 58.0, 1.000)]
    [InlineData(90.0, 1.000, 1.000, 3.028, 2.395, 121.8, 1.000)]
    [InlineData(90.0, 1.000, 1.000, 1.554, 2.034, 127.9, 1.000)]
    [InlineData(62.9, 1.000, 1.000, 1.075, 2.041, 120.5, 1.000)]
    [InlineData(90.0, 1.000, 1.000, 2.138, 1.045, 70.8, 1.000)]
    [InlineData(100.5, 1.000, 1.000, 3.921, 2.190, 114.2, 1.000)]
    [InlineData(90.0, 1.000, 1.000, 3.320, 1.014, 61.8, 1.000)]
    [InlineData(90.0, 0.597, 0.695, 2.508, 2.586, 135.7, 1.039)]
    [InlineData(108.0, 0.757, 0.711, 3.528, 1.385, 76.1, 0.696)]
    [InlineData(104.3, 0.636, 0.454, 3.780, 0.954, 89.7, 0.530)]
    [InlineData(70.5, 0.844, 1.043, 2.705, 0.624, 24.8, 0.448)]
    [InlineData(113.6, 1.113, 0.926, 3.577, 2.859, 123.6, 1.362)]
    [InlineData(87.9, 0.668, 0.971, 1.375, 1.169, 94.3, 1.155)]
    [InlineData(104.7, 1.318, 1.139, 1.434, 2.298, 141.4, 0.719)]
    [InlineData(92.3, 0.959, 0.337, 1.893, 2.440, 118.3, 1.370)]
    [InlineData(60.5, 1.199, 1.268, 3.085, 1.271, 72.9, 0.635)]
    [InlineData(107.5, 1.342, 1.416, 1.789, 2.727, 127.4, 1.219)]
    [InlineData(138.0, 1.448, 0.378, 2.587, 1.234, 79.4, 1.067)]
    [InlineData(76.2, 0.647, 0.408, 1.686, 1.818, 102.7, 1.114)]
    public void Ribs_at_any_angle_keep_their_other_foot_sharp(double degrees, double foot, double upright, double hole, double off, double turn, double rim)
    {
        double x = Math.Cos(turn * Math.PI / 180), y = Math.Sin(turn * Math.PI / 180);
        Shape plate = Plate(degrees, x * (off + hole), y * (off + hole), hole);
        Changed(plate, degrees, foot, (EdgeAt(plate, -6, 0, 0), foot), (EdgeAt(plate, 0, 0, 3.5), upright), (EdgeAt(plate, x * (off + 2 * hole), y * (off + 2 * hole), 0), rim));
    }

    [Theory]
    [InlineData(90, 0.1)]
    [InlineData(90, -0.1)]
    [InlineData(45, 0)]
    [InlineData(135, 0)]
    public void Leaning_and_slanting_ribs_too(double degrees, double lean)
    {
        foreach (double gap in new[] { 1.2, 1.6, 1.95 })
        {
            Shape plate = Plate(degrees, -6, gap + 1, 1, lean);
            Result<ShapeWithHistory<Shape>> made = Round(plate, (EdgeAt(plate, -6 + lean, 0, 0), 1), (EdgeAt(plate, lean * 4.5, 0, 3.5), 1), (EdgeAt(plate, -6, gap + 2, 0), 1));
            if (made.IsSuccess)
            {
                double a = degrees * Math.PI / 180;
                Assert.False(Inside(made.Value.Shape, new Point3D(-7 * Math.Cos(a) + lean + 0.15 * Math.Sin(a) + Math.Abs(lean) * 0.2, -7 * Math.Sin(a) - 0.15 * Math.Cos(a), 0.15)));
            }
        }
    }

    // Both uprights of the foot, and neither of the feet beyond them
    [Theory]
    [InlineData(1.2)]
    [InlineData(1.8)]
    public void The_feet_past_both_uprights_stay_sharp(double gap)
    {
        Shape plate = Plate(90, -6, gap + 1, 1);
        (Edge, double) foot = (EdgeAt(plate, -6, 0, 0), 1), one = (EdgeAt(plate, 0, 0, 3.5), 1), two = (EdgeAt(plate, -12, 0, 3.5), 1), rim = (EdgeAt(plate, -6, gap + 2, 0), 1);
        double Of(params (Edge, double)[] edges) => Volume(Round(plate, edges).Value.Shape) - Volume(plate);
        double? made = Changed(plate, 90, 1, foot, one, two, rim);
        Assert.Equal(Of(foot, rim) + Of(foot, one, two) - Of(foot), made!.Value, 1e-3);
    }

    // A rib as long as its plate, or shorter, with the upright, the foot and the rim of a hole of radius 3 (by 0.13.1's volumes and by the edges in pairs).
    // Where it is as long, the corner is built in turn (decision 95102), which gives 0.04506 r³ less than the patch did; with the hole 1.5 away it is still the patch
    [Theory]
    [InlineData(0, 3, 4.5, -6.5076)]
    [InlineData(0, 1.5, 2, -0.8456)]
    [InlineData(0, 3, 3.5, -9.8690)]
    [InlineData(0, 1.5, 2.5, -0.4200)]
    [InlineData(0, 1.5, 1.5, -1.3270)]
    [InlineData(0, 2, 3, -1.6751)]
    [InlineData(7, 3, 4.5, -10.2659)]
    [InlineData(7, 2, 3, -2.7887)]
    [InlineData(7, 1.5, 1.5, -1.9489)]
    public void A_rib_as_long_as_its_plate_or_shorter_is_rounded(double past, double radius, double gap, double change)
    {
        foreach (double wide in new[] { 5.5, 12 })
        {
            Shape plate = Box(-18 - past, -30, 0, 18 + past, 35, 8).Fuse(Box(-18, 11 - wide, 8, 18, 11, 24)).Value.Shape.Cut(Rod(-7, 14 + gap, -30, 3, 60)).Value.Shape;
            Result<ShapeWithHistory<Shape>> made = Round(plate, (EdgeAt(plate, 0, 11, 8), radius), (EdgeAt(plate, 18, 11, 16), radius), (EdgeAt(plate, -7, 17 + gap, 8), radius));
            Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
            Assert.Equal(change, Volume(made.Value.Shape) - Volume(plate), 1e-3);
        }
    }

    // With both feet asked for, both are rounded, as before
    [Fact]
    public void Both_feet_asked_for_are_both_rounded()
    {
        Shape plate = Plate(90, -6, 2.5, 1);
        Result<ShapeWithHistory<Shape>> made = Round(plate, (EdgeAt(plate, -6, 0, 0), 1), (EdgeAt(plate, 0, -5, 0), 1), (EdgeAt(plate, 0, 0, 3.5), 1), (EdgeAt(plate, -6, 3.5, 0), 1));
        Assert.True(made.IsSuccess);
        Assert.True(Inside(made.Value.Shape, new Point3D(0.15, -7, 0.15)));
    }

    // The other way in (decision 88703): a bar's top edge and the foot of a boss at its end, as wide as the bar, and with them a rib's foot and upright
    [Fact]
    public void A_ribs_other_foot_stays_sharp_beside_a_boss_as_wide_as_its_bar()
    {
        Shape bar = Box(0, 0, 0, 40, 16, 10).Fuse(Rod(40, 8, 0, 8, 20)).Value.Shape.Fuse(Box(10, 5, 9, 20, 11, 18)).Value.Shape;
        (Edge, double)[] level = [(EdgeAt(bar, 25, 0, 10), 1), (EdgeAt(bar, 32, 8, 10), 1)], rib = [(EdgeAt(bar, 15, 5, 10), 1), (EdgeAt(bar, 10, 5, 14), 1)];
        double Of(params (Edge, double)[] edges) => Volume(Round(bar, edges).Value.Shape) - Volume(bar);
        Result<ShapeWithHistory<Shape>> made = Round(bar, [.. level, .. rib]);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.False(Inside(made.Value.Shape, new Point3D(9.85, 9, 10.15)), "the foot not asked for is rounded");
        Assert.Equal(Of(level) + Of(rib), Volume(made.Value.Shape) - Volume(bar), 1e-3);
    }

    // A dimple wholly inside the round of a convex edge asked for goes with it: its edges at the bottom, concave and not asked for, are cut away, not rounded (decision 95272)
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_dimple_inside_a_rounds_cut_goes_with_it(bool inTheRim)
    {
        // The rim's round, 4 wide, overlaps the foot's; the dimple, 0.3 in radius and 0.3 deep, is 0.5 from the rim, on the side away from the rib
        Shape plate = Plate(90, -6, 8, 3), dimpled = plate.Cut(Rod(-6, inTheRim ? 11.5 : 20, -0.3, 0.3, 5)).Value.Shape;
        (Edge, double)[] Asked(Shape shape) => [(EdgeAt(shape, -6, 0, 0), 2), (EdgeAt(shape, 0, 0, 3.5), 1), (EdgeAt(shape, -9, 8, 0), 4)];
        double without = Volume(Round(plate, Asked(plate)).Value.Shape);
        Result<ShapeWithHistory<Shape>> made = Round(dimpled, Asked(dimpled));
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.Equal(without - (inTheRim ? 0 : Math.PI * 0.027), Volume(made.Value.Shape), 1e-3);
        Assert.False(Inside(made.Value.Shape, new Point3D(0.15, -7, 0.15)), "the foot not asked for is rounded");
    }

    // The upright waits for the second step, and is measured there; the foot, whose ball rolls over the rim's round, isn't, so nothing is stated
    [Theory]
    [InlineData(1.2)]
    [InlineData(1.8)]
    public void Measured_rounds_are_built_in_two_steps_too(double gap)
    {
        Shape plate = Plate(90, -6, gap + 1, 1);
        EdgeFillet[] edges = [new(EdgeAt(plate, -6, 0, 0), 1), new(EdgeAt(plate, 0, 0, 3.5), 0.5), new(EdgeAt(plate, -6, gap + 2, 0), 1)];
        Result<ShapeWithHistory<Shape>> made = plate.Fillet(edges, new FilletOptions { MeasureRounds = true });
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.Equal(Volume(plate.Fillet(edges).Value.Shape), Volume(made.Value.Shape), 1e-9);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured);
    }

    // The refusal where faces meet smoothly says to try two calls where the edges, convex and concave, form two runs or more; not for one run, for one
    // kind, or where another order was found to build
    [Theory]
    [InlineData(-6, 0, 0, 0, -5, 8, true)]
    [InlineData(-6, 0, 0, 0, 0, 3.5, false)]
    [InlineData(-6, 0, 8, -6, -10, 8, false)]
    public void The_refusal_at_a_smooth_meeting_suggests_two_calls_for_edges_of_both_kinds_that_dont_touch(double x0, double y0, double z0, double x1, double y1, double z1, bool said)
    {
        const string hint = ". Blending the edges in two calls, those at the foot first and the others after, may build it.";
        Shape plate = Plate(90, 20, 20, 1);
        Edge[] edges = [EdgeAt(plate, x0, y0, z0), EdgeAt(plate, x1, y1, z1)];
        Assert.Equal(said, FilletLimits.TangentEndsFailure(plate, edges, "chamfer").Message.EndsWith(hint, StringComparison.Ordinal));
        Assert.DoesNotContain(hint, FilletLimits.TangentEndsFailure(plate, edges, "chamfer", convexFirst: true).Message, StringComparison.Ordinal);
        Assert.EndsWith("couldn't be built there right.", FilletLimits.TangentEndsFailure(plate, [edges[0]], "fillet").Message, StringComparison.Ordinal);
    }
}
