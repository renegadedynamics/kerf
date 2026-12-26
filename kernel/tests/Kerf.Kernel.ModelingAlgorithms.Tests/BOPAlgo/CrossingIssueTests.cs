// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Issues 242, 243, 244 and 248 (decisions 84801 to 84804): round shapes whose crossing was missed, with nothing said. One is
/// right now; the others are right or refused. What each should hold is counted by points, without Kerf.
/// </summary>
public class CrossingIssueTests
{
    private static Shape Rod(Point3D from, Direction3D along, double radius, double length) =>
        Primitives.Cylinder(radius, length, new Frame3D(from, along)).Value.Shape;

    private static Shape Ball(Point3D centre, double radius) =>
        Primitives.Sphere(radius, new Frame3D(centre, Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    // The volume of what both hold, in a cube about the point
    private static double Both(Point3D centre, double half, Func<double, double, double, bool> one, Func<double, double, double, bool> other)
    {
        const int n = 240;
        double cell = 2 * half / n;
        long both = 0;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                for (int k = 0; k < n; k++)
                {
                    double x = centre.X - half + ((i + 0.5) * cell), y = centre.Y - half + ((j + 0.5) * cell), z = centre.Z - half + ((k + 0.5) * cell);
                    both += one(x, y, z) && other(x, y, z) ? 1 : 0;
                }
            }
        }
        return both * cell * cell * cell;
    }

    private static double Square(double x) => x * x;

    private static void RightOrRefused(Result<ShapeWithHistory<Shape>> made, double volume, double within)
    {
        if (made.IsFailure)
        {
            Assert.Contains(made.Error!.Code, new[] { BooleanDiagnostics.SectionEdgeLost, DiagnosticCode.InvalidResult });
            return;
        }
        Assert.Equal(volume, made.Value.Shape.IntegrateVolume().Value, within);
    }

    // The ball was taken whole, or left whole
    [Fact]
    public void Issue_242_a_ball_half_in_a_bar_is_not_taken_whole()
    {
        const double at = -4.9;
        Shape bar = Rod(new(0, 0, -10), Direction3D.UnitZ, 5, 20), ball = Ball(new(at, 0, 0), 4);
        double both = Both(new(at, 0, 0), 4, static (x, y, _) => (x * x) + (y * y) < 25, static (x, y, z) => Square(x - at) + (y * y) + (z * z) < 16);
        double inBar = Math.PI * 500, inBall = Math.PI * 256 / 3;
        RightOrRefused(BooleanOperations.Cut([bar], [ball]), inBar - both, 0.5);
        RightOrRefused(BooleanOperations.Fuse([bar], [ball]), inBar + inBall - both, 0.5);
        RightOrRefused(BooleanOperations.Intersect([bar], [ball]), both, 0.5);
    }

    // At one end of the oval the crossing was lost
    [Fact]
    public void Issue_243_a_ring_round_an_oval_bar_is_joined_at_both_ends()
    {
        Shape bar = Face.FromWire(Wire.FromEdges([Edge.FromCurve(new EllipseCurve3D(new Ellipse3D(new Frame3D(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX), 20, 15))).Value]).Value).Value
            .Extrude(new Vector3D(0, 0, 30)).Value.Shape;
        Shape ring = Primitives.Torus(20, 2, new Frame3D(new Point3D(0, 0, 15), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        // A thin crossing: counted over the plane, with the ring's height at each point
        double both = 0;
        const int n = 2200;
        const double cell = 44.0 / n;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double x = -22 + ((i + 0.5) * cell), y = -22 + ((j + 0.5) * cell);
                double left = 4 - Square(Math.Sqrt((x * x) + (y * y)) - 20);
                both += left > 0 && Square(x / 20) + Square(y / 15) < 1 ? 2 * Math.Sqrt(left) * cell * cell : 0;
            }
        }
        double inBar = Math.PI * 9000, inRing = 2 * Math.PI * Math.PI * 80;
        Assert.Equal(inBar - both, BooleanOperations.Cut([bar], [ring]).Value.Shape.IntegrateVolume().Value, 0.002 * both);
        Assert.Equal(inBar + inRing - both, BooleanOperations.Fuse([bar], [ring]).Value.Shape.IntegrateVolume().Value, 0.002 * both);
        Assert.Equal(both, BooleanOperations.Intersect([bar], [ring]).Value.Shape.IntegrateVolume().Value, 0.002 * both);
    }

    // One foot was left whole beside the rest
    [Fact]
    public void Issue_244_no_foot_of_four_is_left_unjoined()
    {
        const double radius = 15, foot = 5;
        Shape box = Rod(new(0, 0, 0), Direction3D.UnitZ, radius, 30);
        Shape[] feet = [Ball(new(radius, 0, 0), foot), Ball(new(0, radius, 0), foot), Ball(new(-radius, 0, 0), foot), Ball(new(0, -radius, 0), foot)];
        double both = Both(new(radius, 0, 0), foot, static (x, y, z) => (x * x) + (y * y) < radius * radius && z > 0,
                           static (x, y, z) => Square(x - radius) + (y * y) + (z * z) < foot * foot);
        double whole = (Math.PI * radius * radius * 30) + (4 * ((4 * Math.PI / 3 * foot * foot * foot) - both));
        RightOrRefused(BooleanOperations.Fuse([box], feet), whole, 1);
    }

    // A shank as thick as the ring's tube, out of its side
    [Fact]
    public void Issue_248_a_ring_and_a_shank_as_thick_are_right_or_refused()
    {
        const double major = 8, minor = 2;
        Shape ring = Primitives.Torus(major, minor).Value.Shape;
        Shape shank = Primitives.Cylinder(minor, 30, new Frame3D(new Point3D(major, 0, 0), Direction3D.UnitX, new Direction3D(0, 0, -1))).Value.Shape;
        double both = Both(new(major, 0, 0), 4.4, static (x, y, z) => Square(Math.Sqrt((x * x) + (y * y)) - major) + (z * z) < minor * minor,
                           static (x, y, z) => (y * y) + (z * z) < minor * minor && x > major);
        double inRing = 2 * Math.PI * Math.PI * major * minor * minor, inShank = Math.PI * minor * minor * 30;
        RightOrRefused(BooleanOperations.Cut([ring], [shank]), inRing - both, 0.3);
        RightOrRefused(BooleanOperations.Fuse([ring], [shank]), inRing + inShank - both, 0.3);
        RightOrRefused(BooleanOperations.Intersect([ring], [shank]), both, 0.3);
    }
}
