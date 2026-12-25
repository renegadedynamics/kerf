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
}
