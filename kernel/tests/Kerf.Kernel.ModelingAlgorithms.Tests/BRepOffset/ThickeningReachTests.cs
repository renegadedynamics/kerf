// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// How far a thickening may reach, from the shape's own geometry (decision 6801; Swarf's request 68): the thickness with round
/// joins; with mitred ones the thickness times the sharpest of a cone's tip, a mitre between two faces and a corner of three.
/// A result past it is wrong, said at a cone's apex only where the face that passed it comes to one.
/// </summary>
public class ThickeningReachTests
{
    private static Face ConeSide(Solid solid) => solid.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is ConicalSurface);

    // A square of side 1 in the XY plane, its corner at the origin
    private static Face Square() =>
        Face.FromSurface(new PlaneSurface(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), (new Interval(0, 1), new Interval(0, 1))).Value;

    [Fact]
    public void The_reach_comes_from_the_geometry()
    {
        Assert.Equal(2, OffsetLimits.ThickeningReach(Square(), 2, JoinKind.Intersection), 12);
        Assert.Equal(2, OffsetLimits.ThickeningReach(Square(), -2, JoinKind.Arc), 12);
        // A cone's tip: 1 / sin(α)
        Face cone = ConeSide(Solid.Cone(10, 0, 20).Value.Shape);
        Assert.Equal(2 / Math.Sin(Math.Atan(0.5)), OffsetLimits.ThickeningReach(cone, 2, JoinKind.Intersection), 9);
        Assert.Equal(2, OffsetLimits.ThickeningReach(cone, 2, JoinKind.Arc), 12);
        // A box's shell: at each corner three faces at right angles, their offsets meeting √3 times the thickness away; along
        // each edge √2
        Shell box = Solid.Box(10, 20, 30).Value.Shape.AllShells().Single();
        Assert.Equal(Math.Sqrt(3), OffsetLimits.ThickeningReach(box, 1, JoinKind.Intersection), 9);
        // Two faces meeting at a sharp edge: 1 / cos(φ / 2)
        Solid wedge = Solid.Wedge(100, 0.1, 10, new WedgeOptions { TopLength = 0 }).Value.Shape;
        var big = wedge.AllFaces().OrderByDescending(f => f.IntegrateArea()).Take(2).Select(f => (Shape)f);
        Shell two = Kerf.Healing.HealingOperations.Sew(big).Value.Shape.AllShells().Single();
        double mitre = 1 / Math.Sin(Math.Atan(0.1 / 100) / 2);
        Assert.Equal(mitre, OffsetLimits.ThickeningReach(two, 1, JoinKind.Intersection), 1e-6 * mitre);
    }

    // The result's box as a solid from (0, 0, -low) to (1, 1, high), past the square's box by high or low
    private static Shape Reaching(double low, double high) => Solid.Box(new Point3D(0, 0, -low), new Point3D(1, 1, high)).Value.Shape;

    [Theory]
    [InlineData(JoinKind.Intersection)]
    [InlineData(JoinKind.Arc)]
    public void A_result_just_inside_the_reach_passes_and_just_past_it_is_wrong(JoinKind join)
    {
        // A flat face's reach is the thickness, 2, either join; its loose box allows a quarter of its diagonal on top: 2.354
        Face square = Square();
        double reach = OffsetLimits.ThickeningReach(square, 2, join);
        double slack = 0.25 * Math.Sqrt(2);
        Assert.Null(OffsetVolumes.ThickeningReaches(square, reach, Reaching(0, 2 + 0.9 * slack), "The thickened solid"));
        var wrong = OffsetVolumes.ThickeningReaches(square, reach, Reaching(0, 2 + 1.2 * slack), "The thickened solid");
        Assert.Equal(DiagnosticCode.InvalidResult, wrong!.Code);
        Assert.Null(OffsetVolumes.ThickeningReaches(square, reach, Reaching(2 + 0.9 * slack, 0), "The thickened solid"));
        Assert.NotNull(OffsetVolumes.ThickeningReaches(square, reach, Reaching(2 + 1.2 * slack, 0), "The thickened solid"));
        // A cone's side, mitred, may reach its sharp tip, 2 / sin(atan ½) = 4.47 above the apex, and no further
        Face cone = ConeSide(Solid.Cone(10, 0, 20).Value.Shape);
        double tip = join == JoinKind.Arc ? 2 : 2 / Math.Sin(Math.Atan(0.5));
        double coneSlack = 0.25 * Math.Sqrt(20 * 20 + 20 * 20 + 20 * 20);
        double coneReach = OffsetLimits.ThickeningReach(cone, 2, join);
        Shape Tip(double above) => Solid.Box(new Point3D(-10, -10, 0), new Point3D(10, 10, 20 + above)).Value.Shape;
        Assert.Null(OffsetVolumes.ThickeningReaches(cone, coneReach, Tip(tip + 0.9 * coneSlack), "The thickened solid"));
        Assert.NotNull(OffsetVolumes.ThickeningReaches(cone, coneReach, Tip(tip + 1.1 * coneSlack), "The thickened solid"));
    }

    [Fact]
    public void Only_a_face_coming_to_a_cones_apex_is_named_at_one()
    {
        // A frustum's side doesn't come to its apex: a result too far from it is wrong, but not at an apex
        Face frustum = ConeSide(Solid.Cone(10, 2, 20).Value.Shape);
        Assert.Empty(OffsetLimits.Apexes(frustum));
        Shape far = Solid.Box(new Point3D(-20, -20, -1e6), new Point3D(20, 20, 1e6)).Value.Shape;
        Assert.Null(OffsetLimits.ApexPassed(frustum, far, OffsetLimits.ThickeningReach(frustum, 2, JoinKind.Intersection)));
        // Of two pointed cones, the one whose axis the result runs along is named: one along z, one along x
        Solid up = Solid.Cone(10, 0, 20).Value.Shape;
        Solid across = Solid.Cone(10, 0, 20, new Frame3D(new Point3D(100, 0, 0), new Direction3D(1, 0, 0))).Value.Shape;
        // The other cone first, so that the first found isn't the one named
        Shell both = Shell.Create([ConeSide(across), ConeSide(up)]);
        var named = OffsetLimits.ApexPassed(both, far, 10);
        Assert.NotNull(named);
        Assert.True(named.Value.Face.IsSame(ConeSide(up)));
        Assert.Equal(20, named.Value.Point.Z, 9);
    }
}
