// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A straight wire through a ring where the ring's seam runs through the crossing (GitHub issue 224, decisions 84801 and 84804).
/// The loop's piece past the seam, 0.036 to 0.22 long, was missed, so the union was the sum of the two and valid, or was
/// refused; and with a second wire elsewhere, which did cross, the check of volumes passed it. The volume in both is counted
/// here by the length of lines along the wire inside the ring, without Kerf.
/// </summary>
public class StraightWireSeamTests
{
    private static readonly BooleanOptions Unchecked = new() { CheckResult = false, Simplify = false };

    // Ring radii, where the wire crosses the ring's plane, its lean sideways for 1 up, and its radius
    public static TheoryData<double, double, double, double, double, double, double> Wires => new()
    {
        { 40, 1.5, 40, -0.2, 0.1, 0, 1 },
        { 40, 1.5, 40.5, 0.2, 0, 0.5, 1 },
        { 40, 1.5, 40.5, 0.5, -0.2, 1, 1 },
        { 18.5, 1.5, 18.5, 0, 0, 0, 1.2 },
        { 18.5, 1.5, 18.5, 0.1, 0.1, 0.1, 1.2 },
        { 14, 6, 14, 0.3, 0.1, 0, 2 },
    };

    [Theory]
    [MemberData(nameof(Wires))]
    public void A_straight_wire_through_a_rings_seam_is_joined_and_cut(double major, double minor, double x, double y, double leanX, double leanY, double radius)
    {
        const double half = 20;
        Shape ring = Solid.Torus(major, minor).Value.Shape, wire = Wire(x, y, leanX, leanY, radius, half), far = Wire(-major, 0, 0, 0, radius, half);
        double share = Share(major, minor, x, y, leanX, leanY, radius, half), farShare = Share(major, minor, -major, 0, 0, 0, radius, half);
        double inRing = Volume(ring), inWire = Volume(wire), inFar = Volume(far), within = 0.01 * share;

        foreach (BooleanOptions options in new[] { Unchecked, new BooleanOptions { Simplify = false } })
        {
            Shape joined = Made(BooleanOperations.Fuse([ring], [wire], options));
            Assert.Single(joined.AllSolids());
            Assert.Equal(share, inRing + inWire - Volume(joined), within);
            Assert.Equal(share, inRing - Volume(Made(BooleanOperations.Cut([ring], [wire], options))), within);
            Assert.Equal(share, Volume(Made(BooleanOperations.Intersect([ring], [wire], options))), within);
            Assert.True(Made(BooleanOperations.Split([ring], [wire], options)).AllSolids().Length >= 2);

            // With a second wire on the far side, or a second hole
            Shape both = Made(BooleanOperations.Fuse([ring], [wire, far], options));
            Assert.Single(both.AllSolids());
            Assert.Equal(share + farShare, inRing + inWire + inFar - Volume(both), within);
            Assert.Equal(share + farShare, inRing - Volume(Made(BooleanOperations.Cut([ring], [wire, far], options))), within);
        }
    }

    // However the wire is turned about its axis, so its own seam runs through the crossing too, and whichever end it is built from
    [Theory]
    [InlineData(40, -0.2, 0.1, 0)]
    [InlineData(40.5, 0.2, 0, 0.5)]
    [InlineData(40.5, 0.5, -0.2, 1)]
    public void It_is_joined_and_cut_however_the_wires_own_seam_lies(double x, double y, double leanX, double leanY)
    {
        Shape ring = Solid.Torus(40, 1.5).Value.Shape;
        double share = Share(40, 1.5, x, y, leanX, leanY, 1, 20), inRing = Volume(ring), within = 0.01 * share;
        var axis = new Vector3D(leanX, leanY, 1);
        Vector3D across = axis.Cross(new Vector3D(0, 1, 0)).Normalized(), other = axis.Normalized().Cross(across);
        for (int i = 0; i < 16; i++)
        {
            double turn = Math.PI * i / 4;
            Vector3D zero = (across * Math.Cos(turn)) + (other * Math.Sin(turn)), way = i < 8 ? axis : -axis;
            Point3D foot = new Point3D(x, y, 0) - (way.Normalized() * 20);
            Shape wire = Solid.Cylinder(1, 40, new Frame3D(foot, new Direction3D(way.X, way.Y, way.Z), new Direction3D(zero.X, zero.Y, zero.Z))).Value.Shape;

            Shape joined = Made(BooleanOperations.Fuse([ring], [wire], Unchecked));
            Assert.Single(joined.AllSolids());
            Assert.Equal(share, inRing + Volume(wire) - Volume(joined), within);
            Assert.Equal(share, inRing - Volume(Made(BooleanOperations.Cut([ring], [wire], Unchecked))), within);
            Assert.Equal(share, Volume(Made(BooleanOperations.Intersect([ring], [wire], Unchecked))), within);
        }
    }

    [Fact]
    public void A_union_with_one_of_its_tools_left_whole_through_it_is_proved_wrong()
    {
        Shape ring = Solid.Torus(40, 1.5).Value.Shape, wire = Wire(40.5, 0.2, 0, 0.5, 1, 20), far = Wire(-40, 0, 0, 0, 1, 20);
        Shape partly = Made(BooleanOperations.Fuse([ring], [far], Unchecked));
        Shape wrong = Compound.Create([partly, wire]);

        Assert.Equal(DiagnosticCode.InvalidResult, BooleanVolumes.Check(BooleanKind.Fuse, [ring], [wire, far], wrong)?.Code);
        Assert.Null(BooleanVolumes.Check(BooleanKind.Fuse, [ring], [wire, far], Made(BooleanOperations.Fuse([ring], [wire, far], Unchecked))));

        // Two solids that stay apart, their boxes one in the other: a wire through the ring's hole
        Shape through = Wire(0, 0, 0, 0, 1, 20);
        Assert.Null(BooleanVolumes.Check(BooleanKind.Fuse, [ring], [through, far], Made(BooleanOperations.Fuse([ring], [through, far], Unchecked))));
    }

    private static Shape Wire(double x, double y, double leanX, double leanY, double radius, double half)
    {
        double length = Math.Sqrt((leanX * leanX) + (leanY * leanY) + 1);
        return Solid.Cylinder(radius, 2 * half, new Frame3D(new Point3D(x - (half * leanX / length), y - (half * leanY / length), -half / length),
            new Direction3D(leanX, leanY, 1))).Value.Shape;
    }

    private static double Volume(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-6 }).Value;

    private static Shape Made(Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        return made.Value.Shape;
    }

    // Over lines along the wire, spread evenly over its section, the length of each within the ring's tube
    private static double Share(double major, double minor, double x, double y, double leanX, double leanY, double radius, double half)
    {
        const int around = 90, outward = 50, steps = 400;
        double length = Math.Sqrt((leanX * leanX) + (leanY * leanY) + 1), reach = Math.Min(half, 6 * minor * length), step = 2 * reach / steps, sum = 0;
        var along = new Vector3D(leanX / length, leanY / length, 1 / length);
        Vector3D one = along.Cross(new Vector3D(0, 1, 0)).Normalized(), two = along.Cross(one);
        for (int j = 0; j < outward; j++)
        {
            double r = radius * Math.Sqrt((j + 0.5) / outward);
            for (int i = 0; i < around; i++)
            {
                double turn = 2 * Math.PI * (i + 0.5) / around;
                Point3D from = new Point3D(x, y, 0) + (one * (r * Math.Cos(turn))) + (two * (r * Math.Sin(turn)));
                double Beyond(double t)
                {
                    Point3D p = from + (along * t);
                    double off = Math.Sqrt((p.X * p.X) + (p.Y * p.Y)) - major;
                    return (off * off) + (p.Z * p.Z) - (minor * minor);
                }
                double last = Beyond(-reach);
                for (int k = 1; k <= steps; k++)
                {
                    double next = Beyond(-reach + (k * step));
                    sum += last < 0 && next < 0 ? step : last < 0 != next < 0 ? step * Math.Max(-last, -next) / Math.Abs(next - last) : 0;
                    last = next;
                }
            }
        }
        return sum * Math.PI * radius * radius / (around * outward);
    }
}
