// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A shell thickened over a bend of under 0.1 radians beside a curved face, which OCCT takes for smooth and covers with a tolerance:
/// mitred (decision 88802).
/// </summary>
public class SlightBendTests
{
    // A quarter of a cylinder of radius 10, 30 long, and a flat 20 long that leaves its top turned down from tangent by an angle
    private static Shell Sheet(double angle)
    {
        Edge line = Edge.Line(new Point3D(20 * Math.Cos(angle), 10 - 20 * Math.Sin(angle), 0), new Point3D(0, 10, 0)).Value;
        var circle = new Circle3D(new Frame3D(Point3D.Origin, new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10);
        Edge arc = Edge.Arc(circle, Math.PI / 2, Math.PI).Value;
        Shape[] faces = [.. new[] { line, arc }.Select(e => (Shape)Sweeps.Extrude((Shape)e, new Vector3D(0, 0, 30)).Value.Shape.AllFaces()[0])];
        return HealingOperations.Sew(faces, new SewOptions { Tolerance = 1e-6 }).Value.Shape.AllShells().Single();
    }

    private static double Largest(Solid solid) => solid.AllEdges().Max(e => e.Tolerance);

    [Theory]
    [InlineData(1e-3)]
    [InlineData(0.02)]
    [InlineData(0.09)]
    public void A_slight_bend_is_mitred(double angle)
    {
        var options = new OffsetOptions { Join = JoinKind.Intersection, IntersectAllFaces = true, RemoveInternalEdges = true, Tolerance = 1e-5 };
        // Outside: the flat's slab, the quarter ring's, and between them two right triangles of leg tan(θ/2)
        double outside = 30 * (20 + Math.PI * (121 - 100) / 4 + Math.Tan(angle / 2));
        Solid[] made = [.. new[] { 1.0, -1.0 }.Select(t => Sheet(angle).Thicken(t, options).Value.Shape)];
        Assert.All(made, s => Assert.InRange(Largest(s), 0, 1e-4));
        Assert.Equal(outside, made.Max(s => s.IntegrateVolume().Value), 1e-8 * outside);
    }

    [Fact]
    public void A_smooth_joint_is_left_smooth()
    {
        var options = new OffsetOptions { Join = JoinKind.Intersection, IntersectAllFaces = true, RemoveInternalEdges = true, Tolerance = 1e-5 };
        double outside = 30 * (20 + Math.PI * (121 - 100) / 4), inside = 30 * (20 + Math.PI * (100 - 81) / 4);
        double[] made = [.. new[] { 1.0, -1.0 }.Select(t => Sheet(0).Thicken(t, options).Value.Shape.IntegrateVolume().Value).Order()];
        Assert.Equal(inside, made[0], 1e-9 * inside);
        Assert.Equal(outside, made[1], 1e-9 * outside);
    }
}
