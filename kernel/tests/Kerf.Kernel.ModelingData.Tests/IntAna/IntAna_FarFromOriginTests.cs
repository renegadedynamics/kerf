// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Intersection;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Lane SCL (decision 97901): a quadric's coefficients made in a local system from its surface, not rewritten from the
/// global ones, so intersections far from the origin keep the accuracy they have at it. 1e6 from the origin a line met a
/// sphere of radius 10 1e-4 off it, and 1e8 from it the equation kept no digits of the radius. Each case is measured at
/// the origin and moved by 1e3, 1e6 and 1e8, against the closed form, and must agree within the numeric floor there
/// (50 times the double precision of the largest coordinate) plus 1e-9.
/// </summary>
public class IntAna_FarFromOriginTests
{
    public static TheoryData<double> Offsets => [0, 1e3, 1e6, 1e8];

    private static Vector3D Shift(double o) => new(o, 0.5 * o, o / 3);

    private static double Floor(double o) => 50 * 2.220446049250313e-16 * Math.Max(1, o) + 1e-9;

    [Theory]
    [MemberData(nameof(Offsets))]
    public void LineMeetsSphereWhereTheClosedFormSays(double o)
    {
        Point3D centre = new Point3D(1, 2, 3).Translated(Shift(o));
        var sphere = new Sphere3D(new CoordinateSystem(centre, new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10);
        // A line 3 from the centre: it meets the sphere sqrt(91) either side of its foot
        var direction = new Direction3D(1, 2, 2);
        Point3D foot = centre.Translated(new Vector3D(2, 2, -3) * (3 / Math.Sqrt(17)));
        Assert.True(Math.Abs(new Vector3D(foot, centre).Dot(new Vector3D(direction))) < 1e-6 * Math.Max(1, o));
        // The line's own origin is 40 back along it, so its parameters are 40 -+ sqrt(91)
        var line = new Line3D(foot.Translated(new Vector3D(direction) * -40), direction);
        var hits = new IntConicQuad(line, new Quadric(sphere));
        Assert.True(hits.IsDone);
        Assert.Equal(2, hits.PointCount);
        double half = Math.Sqrt(100 - Math.Pow(new Vector3D(centre, foot).Magnitude, 2));
        double[] expected = [40 - half, 40 + half];
        double[] found = [.. Enumerable.Range(1, 2).Select(hits.ParamOnConic).Order()];
        for (int i = 0; i < 2; i++)
        {
            Assert.True(Math.Abs(found[i] - expected[i]) <= Floor(o), $"o {o}: parameter {found[i]:R}, expected {expected[i]:R}");
            Point3D p = hits.Point(i + 1);
            Assert.True(Math.Abs(p.DistanceTo(centre) - 10) <= Floor(o), $"o {o}: point {p.DistanceTo(centre) - 10:G3} off the sphere");
        }
    }

    [Theory]
    [MemberData(nameof(Offsets))]
    public void CircleMeetsCylinderOnBoth(double o)
    {
        // A circle of radius 5 in the plane z = 3, centred 2 off a cylinder of radius 4 whose axis is z
        Point3D axis = new Point3D(-4, 7, 0).Translated(Shift(o));
        var cylinder = new Cylinder3D(new CoordinateSystem(axis, new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 4);
        Point3D centre = axis.Translated(new Vector3D(2, 0, 3));
        var circle = new Circle3D(new Frame3D(centre, new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5);
        var hits = new IntConicQuad(circle, new Quadric(cylinder));
        Assert.True(hits.IsDone);
        Assert.Equal(2, hits.PointCount);
        for (int i = 1; i <= 2; i++)
        {
            Point3D p = hits.Point(i);
            double fromAxis = Math.Sqrt(Math.Pow(p.X - axis.X, 2) + Math.Pow(p.Y - axis.Y, 2));
            Assert.True(Math.Abs(fromAxis - 4) <= Floor(o), $"o {o}: {fromAxis - 4:G3} off the cylinder");
            Assert.True(Math.Abs(p.DistanceTo(centre) - 5) <= Floor(o), $"o {o}: {p.DistanceTo(centre) - 5:G3} off the circle");
        }
    }

    [Theory]
    [MemberData(nameof(Offsets))]
    public void CylinderMeetsSphereOnBoth(double o)
    {
        // The section lane MEA measured: a cylinder of radius 4 whose axis is 3 off a sphere's (radius 10) centre
        Point3D centre = new Point3D(0, 0, 0).Translated(Shift(o));
        var sphere = new Sphere3D(new CoordinateSystem(centre, new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10);
        Point3D axis = centre.Translated(new Vector3D(3, 0, 0));
        var cylinder = new Cylinder3D(new CoordinateSystem(axis, new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 4);
        var section = new IntQuadQuad(cylinder, new Quadric(sphere), 1e-7);
        Assert.True(section.IsDone);
        Assert.True(section.CurveCount > 0);
        double worst = 0;
        for (int i = 1; i <= section.CurveCount; i++)
        {
            Curve curve = section.Curve(i);
            curve.Domain(out double first, out double last);
            for (int k = 0; k <= 64; k++)
            {
                Point3D p = curve.Value(first + (last - first) * k / 64);
                double fromAxis = Math.Sqrt(Math.Pow(p.X - axis.X, 2) + Math.Pow(p.Y - axis.Y, 2));
                worst = Math.Max(worst, Math.Max(Math.Abs(fromAxis - 4), Math.Abs(p.DistanceTo(centre) - 10)));
            }
        }
        Assert.True(worst <= Floor(o), $"o {o}: the section is {worst:G3} off the surfaces");
    }

    // The review of 97901: a line along a cone's axis meets it only at its apex, in a double root, which an error e in the
    // equation's constant term moves by √e. With the global coefficients 512 from the origin it fell 1.07e-5 before the
    // apex, and with the cone placed at its circle of reference (16 − 32 + 16 for radius 4, height 6) 7.5e-8; with the cone
    // placed at its apex it falls on it
    [Theory]
    [InlineData(0.0)]
    [InlineData(512.0)]
    [InlineData(1025.0)]
    [InlineData(2048.0)]
    [InlineData(1048576.0)]
    [InlineData(1e8)]
    public void LineAlongAConesAxisMeetsItAtItsApex(double o)
    {
        // Radius 4 at the base, apex 6 above it (Primitives.Cone(4, 0, 6)), moved along x
        var axes = new CoordinateSystem(new Point3D(o, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        var cone = new Cone3D(axes, Angle.FromRadians(-Math.Atan2(4, 6)), 4);
        // From a point 0.0015 below the apex, down the axis: the apex at parameter -0.0015
        var line = new Line3D(new Point3D(o, 0, 6 - 0.0015), new Direction3D(0, 0, -1));
        var hits = new IntConicQuad(line, new Quadric(cone));
        Assert.True(hits.IsDone);
        Assert.True(hits.PointCount >= 1);
        for (int i = 1; i <= hits.PointCount; i++)
        {
            Assert.True(Math.Abs(hits.ParamOnConic(i) + 0.0015) <= 1e-12 + 50 * 2.220446049250313e-16 * o,
                        $"o {o}: parameter {hits.ParamOnConic(i):R}, the apex at -0.0015");
        }
    }
}
