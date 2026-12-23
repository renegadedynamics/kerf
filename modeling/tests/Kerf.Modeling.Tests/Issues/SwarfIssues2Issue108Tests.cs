// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Topology;
using ShapeFactory = Kerf.Construction.ShapeFactory;

namespace Kerf.Modeling.Tests.Issues;

/// <summary>GitHub issue 108: a shell on part of a periodic surface (decisions 82901 and 82902).</summary>
public class SwarfIssues2Issue108Tests
{
    [Theory]
    [InlineData(1.309, 3.732, 0.932, 2.643)]
    [InlineData(0, 1, 0, 1)]
    [InlineData(1, 2, 0.932, 2.643)]
    [InlineData(1.309, 3.732, 0, 1)]
    [InlineData(1, 5, 3, 6)]
    [InlineData(5, 7, 5, 7)]
    public void Part_of_a_torus_is_the_face_asked_for(double u0, double u1, double v0, double v1)
    {
        var torus = new ToroidalSurface(new CoordinateSystem(Frame3D.XY), 9, 3);
        var made = ShapeFactory.FromSurface(torus, (new Interval(u0, u1), new Interval(v0, v1)));
        Assert.True(made.IsSuccess);
        var face = made.Value.Faces()[0];
        var exact = 3 * (u1 - u0) * (9 * (v1 - v0) + 3 * (Math.Sin(v1) - Math.Sin(v0)));
        Assert.True(face.IsValid && Math.Abs(face.Area - exact) < 1e-6, $"area {face.Area}, exact {exact}, valid {face.IsValid}");
    }

    public static TheoryData<string> Periodic => new("torus", "ellipse", "sphere", "cylinder", "cone", "arc");

    // Every periodic surface, each way: a part, a part over the seam, once round from the seam and from elsewhere
    [Theory]
    [MemberData(nameof(Periodic))]
    public void A_piece_of_a_periodic_surface_is_the_piece_asked_for(string name)
    {
        var axes = new CoordinateSystem(Frame3D.XY);
        var up = new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitZ);
        var across = new Frame3D(new Point3D(9, 0, 0), new Direction3D(0, 1, 0));
        Surface surface = name switch
        {
            "torus" => new ToroidalSurface(axes, 9, 3),
            "ellipse" => new RevolutionSurface(new EllipseCurve3D(new Ellipse3D(across, 3, 2)), up),
            "sphere" => new SphericalSurface(axes, 9),
            "cylinder" => new CylindricalSurface(axes, 9),
            "cone" => new ConicalSurface(axes, Angle.FromRadians(0.4), 9),
            _ => new RevolutionSurface(new TrimmedCurve3D(new CircleCurve3D(new Circle3D(across, 3)), 0.5, 2), up),
        };
        const double Round = 2 * Math.PI;
        (double, double)[] pieces = [(0.2, 1), (5, 7), (-1, 1), (0, Round), (1, 1 + Round)];
        foreach (var (u0, u1) in pieces)
            foreach (var (v0, v1) in surface.IsVPeriodic ? pieces : [(0.7, 1.5)])
            {
                var made = ShapeFactory.FromSurface(surface, (new Interval(u0, u1), new Interval(v0, v1)));
                Assert.True(made.IsSuccess, $"{u0} {u1} {v0} {v1}: {made.Error}");
                Shape shell = made.Value;
                bool roundU = u1 - u0 > 6, roundV = v1 - v0 > 6;
                Assert.True(shell.IsValid);
                Assert.Equal((1, 4 - (roundU ? 1 : 0) - (roundV ? 1 : 0), (roundU ? 1 : 2) * (roundV ? 1 : 2)), (shell.Faces().Count, shell.Edges().Count, shell.Vertices().Count));
                Assert.Equal(1, shell.Area / Exact(surface, u0, u1, v0, v1), 1e-4);
                // The face maker agrees
                Assert.Equal(1, shell.Area / ShapeFactory.FromSurface(surface, (new Interval(u0, u1), new Interval(v0, v1)), checkResult: true).Value.Area, 1e-9);
            }
        // More than once round lies over itself
        foreach (var (u, v) in surface.IsVPeriodic ? new[] { ((0.0, 7.0), (0.7, 1.5)), ((0.7, 1.5), (0.0, 7.0)) } : [((0.0, 7.0), (0.7, 1.5))])
        {
            var bounds = (new Interval(u.Item1, u.Item2), new Interval(v.Item1, v.Item2));
            Assert.Equal("construction.shell-parameters-out-of-range", ShapeFactory.FromSurface(surface, bounds).Error!.Code.ToString());
            Assert.Equal("construction.parameters-out-of-range", ShapeFactory.FromSurface(surface, bounds, checkResult: true).Error!.Code.ToString());
        }
    }

    // The area by its definition, the midpoints of a grid
    private static double Exact(Surface surface, double u0, double u1, double v0, double v1)
    {
        const int Steps = 200;
        const double Reach = 1e-5;
        double du = (u1 - u0) / Steps, dv = (v1 - v0) / Steps, sum = 0;
        for (int i = 0; i < Steps; i++)
            for (int j = 0; j < Steps; j++)
            {
                double u = u0 + (i + 0.5) * du, v = v0 + (j + 0.5) * dv;
                sum += (surface.Evaluate(u + Reach, v) - surface.Evaluate(u - Reach, v)).Cross(surface.Evaluate(u, v + Reach) - surface.Evaluate(u, v - Reach)).Magnitude;
            }
        return sum * du * dv / (4 * Reach * Reach);
    }
}
