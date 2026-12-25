// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A round wire bent to an arc sunk into a ring of the same section (GitHub issue 207, decisions 84801 and 84802). The loop
/// where they cross runs over the ring's seam, and its short piece past the seam was missed, so the faces weren't divided: the
/// union was two solids and the cut took nothing off, successes both. The overlap is counted here by the distance of points to
/// the two centre lines, without Kerf.
/// </summary>
public class SeamCrossingTests
{
    private static readonly BooleanOptions Unchecked = new() { CheckResult = false, Simplify = false };

    // The wire's centre line: radius bend about (0, 0, -bend) in the half-plane turned by turn about Z, half a radian long, its
    // middle at the angle whose sine is ring / bend. The ring's centre line is the wire's middle nearer that centre by gap,
    // swept about Z
    private readonly record struct Pair(double Bend, double Radius, double Ring, double Gap, double Turn)
    {
        private double Middle => Math.Asin(Ring / Bend);

        private double Shrunk => (Bend - Gap) / Bend;

        public Shape RingSolid() => Solid.Torus(Ring * Shrunk, Radius,
            new Frame3D(new Point3D(0, 0, (Bend * Math.Cos(Middle) * Shrunk) - Bend), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

        public Shape Wire()
        {
            double t = Middle - 0.25;
            var across = new Vector3D(Math.Cos(Turn), Math.Sin(Turn), 0);
            var normal = new Direction3D(-Math.Sin(Turn), Math.Cos(Turn), 0);
            Vector3D start = (across * Math.Sin(t)) + (new Vector3D(0, 0, 1) * Math.Cos(t));
            return Solid.Torus(Bend, Radius, new Frame3D(new Point3D(0, 0, -Bend), normal, new Direction3D(start.X, start.Y, start.Z)),
                new TorusOptions { MajorAngle = Angle.FromRadians(0.5) }).Value.Shape;
        }

        // The volume in both: points on a grid of 160 a side, in the frame of the wire's middle
        public double Overlap()
        {
            const int n = 160;
            double s = Math.Sin(Middle), c = Math.Cos(Middle), depth = (2 * Radius) - Gap;
            double wide = 1.5 * Math.Sqrt(2 * Radius * depth), high = depth;
            double ring = Ring * Shrunk, level = Bend * c * Shrunk;
            long both = 0;
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++)
                {
                    for (int k = 0; k < n; k++)
                    {
                        // Along the wire, along the ring, and out from the wire's bend, from the middle of the overlap
                        double along = (((i + 0.5) / n * 2) - 1) * wide, side = (((j + 0.5) / n * 2) - 1) * wide,
                               r = Bend - (0.5 * Gap) + (((((k + 0.5) / n) * 2) - 1) * high);
                        double x = (r * s) + (along * c), z = (r * c) - (along * s);
                        double toWire = Hypot(Hypot(x, z) - Bend, side), toRing = Hypot(Hypot(x, side) - ring, z - level);
                        both += toWire < Radius && toRing < Radius ? 1 : 0;
                    }
                }
            }
            return both * 8.0 * wide * wide * high / ((double)n * n * n);
        }

        private static double Hypot(double a, double b) => Math.Sqrt((a * a) + (b * b));
    }

    private static double Volume(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-6 }).Value;

    private static Shape Made(Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        return made.Value.Shape;
    }

    public static TheoryData<double, double, double, double, double> Pairs()
    {
        var data = new TheoryData<double, double, double, double, double>();
        foreach (var (bend, radius, ring, gap) in new[] { (90.0, 0.8, 62.0, 1.3), (140.0, 1.0, 85.0, 1.6), (60.0, 0.5, 40.0, 0.8) })
        {
            for (int i = 0; i < 6; i++)
            {
                data.Add(bend, radius, ring, gap, 7 + (60 * i));
            }
        }
        return data;
    }

    [Theory]
    [MemberData(nameof(Pairs))]
    public void A_wire_sunk_in_a_ring_over_its_seam_is_joined_cut_and_split(double bend, double radius, double ring, double gap, double degrees)
    {
        var pair = new Pair(bend, radius, ring, gap, degrees * Math.PI / 180);
        Shape a = pair.RingSolid(), b = pair.Wire();
        double overlap = pair.Overlap(), within = 0.02 * overlap, va = Volume(a), vb = Volume(b);

        foreach (var (one, other) in new[] { (a, b), (b, a) })
        {
            Shape fuse = Made(BooleanOperations.Fuse([one], [other], Unchecked));
            Assert.Single(fuse.AllSolids());
            Assert.Equal(overlap, va + vb - Volume(fuse), within);
        }
        Assert.Equal(overlap, Volume(Made(BooleanOperations.Intersect([a], [b], Unchecked))), within);
        Assert.Equal(overlap, va - Volume(Made(BooleanOperations.Cut([a], [b], Unchecked))), within);
        // The ring in two pieces, or in three with the wire's
        Assert.Equal(2, Made(BooleanOperations.Split([a], [b], Unchecked)).AllSolids().Length);
        Assert.Equal(3, Made(BooleanOperations.Partition([a, b], Unchecked)).AllSolids().Length);
        Assert.True(BooleanOperations.Section([a], [b]).IsSuccess);
        Shape joined = Made(BooleanOperations.Fuse([a], [b]));
        Assert.Single(joined.AllSolids());
    }

    // Solids whose faces touch along a line or at a point, or lie in one another, and don't cross
    public static TheoryData<string> Touches => ["cylinder on a plane", "ball in a groove", "tubes side by side", "boxes face to face", "ball on a plane"];

    [Theory]
    [MemberData(nameof(Touches))]
    public void Solids_that_only_touch_are_not_refused(string touch)
    {
        static Frame3D At(double x, double y, double z, Direction3D axis) => new(new Point3D(x, y, z), axis);
        static Shape Box(double x, double y, double z, double lx, double ly, double lz) =>
            Solid.Box(lx, ly, lz, At(x, y, z, Direction3D.UnitZ)).Value.Shape;
        Shape block = Box(-10, -10, -5, 20, 20, 5);
        (Shape a, Shape b) = touch switch
        {
            "cylinder on a plane" => (block, Solid.Cylinder(2, 12, At(-6, 0, 2, Direction3D.UnitX)).Value.Shape),
            "ball in a groove" => (Made(BooleanOperations.Cut([block], [Solid.Cylinder(2, 30, At(-15, 0, 0, Direction3D.UnitX)).Value.Shape])),
                Solid.Sphere(2, At(1, 0, 0, Direction3D.UnitZ)).Value.Shape),
            "tubes side by side" => (Solid.Cylinder(2, 12, At(-6, 0, 0, Direction3D.UnitX)).Value.Shape, Solid.Cylinder(3, 9, At(-4, 5, 0, Direction3D.UnitX)).Value.Shape),
            "boxes face to face" => (block, Box(-3, -3, 0, 6, 6, 4)),
            _ => (block, Solid.Sphere(2, At(1, 1, 2, Direction3D.UnitZ)).Value.Shape),
        };
        double va = Volume(a), vb = Volume(b), within = 1e-6 * (va + vb);
        Assert.Equal(va + vb, Volume(Made(BooleanOperations.Fuse([a], [b], Unchecked))), within);
        Assert.Equal(va, Volume(Made(BooleanOperations.Cut([a], [b], Unchecked))), within);
        Assert.Equal(va, Volume(Made(BooleanOperations.Split([a], [b], Unchecked))), within);
        Assert.Equal(va + vb, Volume(Made(BooleanOperations.Partition([a, b], Unchecked))), within);
        Assert.True(BooleanOperations.Section([a], [b], Unchecked).IsSuccess);
    }

    // A ball of radius 0.5 about half inside a cylinder, among other solids, was kept whole: a common of 18.736, where points
    // counted without Kerf give 18.47. The filler had grown a tolerance there that excused the crossing. Right, or refused
    [Fact]
    public void A_ball_half_inside_a_cylinder_is_not_kept_whole()
    {
        static Frame3D At(double x, double y, double z, double dx, double dy, double dz, double xx, double xy, double xz) =>
            new(new Point3D(x, y, z), new Direction3D(dx, dy, dz), new Direction3D(xx, xy, xz));
        double c = Math.Sqrt(0.75);
        Shape[] objects =
        [
            Solid.Cylinder(3, 2, At(-1, 2 - c, 1, 0, c, 0.5, 1, 0, 0)).Value.Shape,
            Solid.Sphere(3, At(1, -2, 0, 1, 0, 0, 0, 1, 0)).Value.Shape,
        ];
        Shape[] tools =
        [
            Solid.Sphere(0.5, At(2.5, -1.5, 0, 1, 0, 0, 0, 1, 0)).Value.Shape,
            Solid.Sphere(0.5, At(-3, 3, -0.5, 0, -c, -0.5, 0, -0.5, c)).Value.Shape,
            Solid.Cylinder(1.5, 6, At(2, -3.5, 2.5, 0, 1, 0, -0.5, 0, -c)).Value.Shape,
        ];
        Result<ShapeWithHistory<Shape>> common = BooleanOperations.Intersect(objects, tools, Unchecked);
        if (common.IsSuccess)
        {
            Assert.InRange(Volume(common.Value.Shape), 18.42, 18.52);
        }
        else
        {
            Assert.Equal(BooleanDiagnostics.SectionEdgeLost, common.Error!.Code);
        }
    }

    // A straight wire touching 0.036 into a ring: the crossing is found whole, and a part of it once more, as a stray line
    // that divides nothing. The result is right (0.00309 counted without Kerf), and isn't refused for the stray
    [Fact]
    public void A_piece_of_a_crossing_found_twice_does_not_refuse_a_right_result()
    {
        const double length = 36.53118964890347;
        var axis = new Vector3D(-0.3560221908867902, -0.3932908981536798, 0.8476853596857992);
        Point3D middle = new(-119.84625335063207, 63.343980180016196, -0.49269588429332933);
        Shape ring = Solid.Torus(137.095887449176, 1.0651293694344952).Value.Shape;
        Shape wire = Solid.Cylinder(0.4158936172797781, length, new Frame3D(middle - (axis * (0.5 * length)), new Direction3D(axis.X, axis.Y, axis.Z),
            new Direction3D(-0.9297729875940632, 0.23999262229974505, -0.27915180956266816))).Value.Shape;
        static double Fine(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;
        double va = Fine(ring), vb = Fine(wire);
        Assert.InRange(va + vb - Fine(Made(BooleanOperations.Fuse([ring], [wire], Unchecked))), 0.0030, 0.0032);
        Assert.InRange(va - Fine(Made(BooleanOperations.Cut([ring], [wire], Unchecked))), 0.0030, 0.0032);
        Assert.InRange(Fine(Made(BooleanOperations.Intersect([ring], [wire], Unchecked))), 0.0030, 0.0032);
    }
}
