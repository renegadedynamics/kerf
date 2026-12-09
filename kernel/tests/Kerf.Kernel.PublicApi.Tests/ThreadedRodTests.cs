// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// OCCT #1671's threaded rod (decisions 2635, 2653 and 2654): a core cylinder of radius 3 with a ridge swept along a
/// left-hand helix of pitch 3.3 over about 18 turns, and two flats cut along it. Built as the issue's <c>rod.cpp</c> builds
/// it, through the public API, at twelve phases over a pitch.
/// </summary>
public class ThreadedRodTests
{
    private const double Pitch = 3.3, Radius = 3, Height = 0.5, Chamfer = 0.3, X0 = 67, X1 = 129.25, HalfGap = 2.8, Bury = 0.05;
    private static readonly double Flank = 15 * Math.PI / 180, RootHalf = Pitch / 4, CrestHalf = RootHalf - Height * Math.Tan(Flank);
    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    private static double Turns(double phase) => (X1 - Chamfer - phase - RootHalf) / Pitch;

    // The rod and the flats. The helix is a line on the core's cylinder, its curve in space made to 1e-7; it starts at the
    // profile, a trapezoid in the plane y = 0 buried 0.05 in the core, which the Frenet frame carries round the helix.
    private static (Shape Rod, Shape Flats) Build(double phase)
    {
        double norm = Math.Sqrt(4 * Math.PI * Math.PI + Pitch * Pitch);
        var cylinder = new CylindricalSurface(new CoordinateSystem(new Point3D(phase, 0, 0), Direction3D.UnitX, Direction3D.UnitZ), Radius);
        var line = new LineCurve2D(new Point2D(0, 0), new Direction2D(-2 * Math.PI, Pitch));
        Edge helix = (Edge)Edge.FromCurve(line, cylinder, new Interval(0, Turns(phase) * norm), computeCurve3D: false).Value
                                .WithCurves3D(1e-7, Continuity.C1, 14, 200).Value.Shape;
        double slant = Bury * Math.Tan(Flank);
        Wire profile = Wire.Polygon([new Point3D(phase - RootHalf - slant, 0, Radius - Bury), new Point3D(phase + RootHalf + slant, 0, Radius - Bury),
                                     new Point3D(phase + CrestHalf, 0, Radius + Height), new Point3D(phase - CrestHalf, 0, Radius + Height)], closed: true).Value;
        Shape ridge = Sweeps.Sweep(profile, Wire.FromEdges([helix]).Value,
                                   new SweepOptions { Frame = SweepFrame.Frenet, Tolerance = 1e-5, TryOtherFrames = false }).Value.Shape;
        Shape core = Solid.Cylinder(Radius, X1 - X0, new Frame3D(new Point3D(X0, 0, 0), Direction3D.UnitX, Direction3D.UnitZ)).Value.Shape;
        Shape above = Solid.Box(new Point3D(X0 - 0.5, HalfGap, -5), new Point3D(X1 + 1, 7, 5)).Value.Shape;
        Shape below = Solid.Box(new Point3D(X0 - 0.5, -7, -5), new Point3D(X1 + 1, -HalfGap, 5)).Value.Shape;
        return (core.Fuse(ridge).Value.Shape, above.Fuse(below).Value.Shape);
    }

    // The volumes worked by hand. The ridge is a screw motion of its profile, whose ends lie in planes through the axis, so
    // along x through a point at radius r and angle u it holds w(r) for each time the helix passes u, where w(r) is the
    // profile's width at r: 2 (1.65 / 2 - (r - 3) tan 15 degrees). Outside the core, r from 3 to 3.5, the ridge is
    // the integral of w(r) 2 pi T r dr, T the turns. The flats keep |y| > 2.8: of the core, two circular segments along its
    // length; of the ridge, the integral of w(r) A(r) r dr, A(r) the measure of the angles in [0, 2 pi T] where
    // |sin u| > 2.8 / r.
    private static (double Rod, double Flats) Worked(double phase)
    {
        double turns = Turns(phase), length = X1 - X0;
        double segment = Radius * Radius * Math.Acos(HalfGap / Radius) - HalfGap * Math.Sqrt(Radius * Radius - HalfGap * HalfGap);
        double ridge = Integrate(r => Width(r) * 2 * Math.PI * turns * r, Radius, Radius + Height);
        double ridgeInFlats = Integrate(r => Width(r) * AnglesBeyond(turns, HalfGap / r) * r, Radius, Radius + Height);
        return (Math.PI * Radius * Radius * length + ridge, 2 * segment * length + ridgeInFlats);
    }

    private static double Width(double r) => 2 * (RootHalf - (r - Radius) * Math.Tan(Flank));

    private static double AnglesBeyond(double turns, double sine)
    {
        double a = Math.Asin(sine), end = 2 * Math.PI * turns, sum = 0;
        for (int k = 0; k * Math.PI < end; k++)
        {
            sum += Math.Max(0, Math.Min(Math.PI - a + k * Math.PI, end) - (a + k * Math.PI));
        }
        return sum;
    }

    // Composite four-point Gauss-Legendre
    private static double Integrate(Func<double, double> f, double a, double b, int n = 2000)
    {
        double[] x = [-0.8611363115940526, -0.3399810435848563, 0.3399810435848563, 0.8611363115940526];
        double[] w = [0.3478548451374538, 0.6521451548625461, 0.6521451548625461, 0.3478548451374538];
        double h = (b - a) / n, sum = 0;
        for (int i = 0; i < n; i++)
        {
            for (int k = 0; k < 4; k++)
            {
                sum += w[k] * f(a + (i + 0.5) * h + x[k] * h / 2);
            }
        }
        return sum * h / 2;
    }

    // At phase 11 the cut was a success that left the flat below's material in place: 1963.408 for 1901.671, the point
    // (100, -2.95, 0) inside it, and the common 61.863, half what it should be, so the two agreed and the volume check
    // passed. Five other phases failed (kerf.invalid-result); at the six left the cut was right in volume and invalid to the
    // exact check. Now each cut and common is a success, right to the worked volumes, valid to the exact check, and
    // the points in the flats are outside the cut and inside the common.
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(6)]
    [InlineData(7)]
    [InlineData(8)]
    [InlineData(9)]
    [InlineData(10)]
    [InlineData(11)]
    public void Cutting_the_flats_of_a_threaded_rod_keeps_no_flats_material(int step)
    {
        double phase = 68.434 + step * Pitch / 12;
        (Shape rod, Shape flats) = Build(phase);
        (double rodVolume, double inFlats) = Worked(phase);
        Assert.Equal(rodVolume, rod.IntegrateVolume(Measured).Value, 0.001);

        Result<ShapeWithHistory<Shape>> cut = rod.Cut(flats), common = rod.Intersect(flats);

        Assert.True(cut.IsSuccess, cut.Error?.Message);
        Assert.True(common.IsSuccess, common.Error?.Message);
        Shape cutShape = cut.Value.Shape, commonShape = common.Value.Shape;
        Assert.Equal(rodVolume - inFlats, cutShape.IntegrateVolume(Measured).Value, 0.001);
        Assert.Equal(inFlats, commonShape.IntegrateVolume(Measured).Value, 0.001);
        foreach (Point3D point in new[] { new Point3D(100, 2.95, 0), new Point3D(100, -2.95, 0) })
        {
            Assert.Equal(Containment.Out, cutShape.ClassifyPoint(point).Value);
            Assert.Equal(Containment.In, commonShape.ClassifyPoint(point).Value);
        }
        Assert.Equal(Containment.In, cutShape.ClassifyPoint(new Point3D(100, 0, 2.95)).Value);
        Assert.True(cutShape.Validate(new ValidationOptions { Exact = true }).IsValid);
        Assert.True(commonShape.Validate(new ValidationOptions { Exact = true }).IsValid);
    }
}
