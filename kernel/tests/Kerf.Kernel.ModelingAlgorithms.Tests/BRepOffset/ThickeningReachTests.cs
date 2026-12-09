// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// How far a thickening may reach, from the shape's own geometry (decision 2709; Swarf's request 68): the thickness with round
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
        Solid wedge = Solid.Wedge(100, 0.1, 10, new WedgeOptions { TopLengthX = 0 }).Value.Shape;
        var big = wedge.AllFaces().OrderByDescending(f => f.IntegrateArea().Value).Take(2).Select(f => (Shape)f);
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
        // The cone named is the one the result ran along, whichever comes first
        foreach (Shell both in new[] { Shell.Create([ConeSide(across), ConeSide(up)]), Shell.Create([ConeSide(up), ConeSide(across)]) })
        {
            var named = OffsetLimits.ApexPassed(both, far, 10);
            Assert.NotNull(named);
            Assert.True(named.Value.Face.IsSame(ConeSide(up)));
            Assert.Equal(20, named.Value.Point.Z, 9);
        }
        // Past along y alone, along neither cone's axis: no cone is named
        Shape wide = Solid.Box(new Point3D(-10, -1e6, -10), new Point3D(120, 1e6, 20)).Value.Shape;
        Assert.Null(OffsetLimits.ApexPassed(Shell.Create([ConeSide(up), ConeSide(across)]), wide, 10));
    }

    // As Kerf.Modeling thickens: mitred joins
    private static readonly OffsetOptions Mitred = new() { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };

    [Fact]
    public void Built_whole_across_a_cones_apex_the_thickening_is_wrong_and_said_so()
    {
        // With the split into halves turned off, OCCT's whole turn: offset.cone-apex, carrying what was made
        Face side = ConeSide(Solid.Cone(10, 0, 20).Value.Shape);
        var whole = OffsetOperations.Thickened(side, 2, Mitred, null, default, splitAtApexes: false);
        Assert.False(whole.IsSuccess);
        Assert.Equal(OffsetDiagnostics.ConeApex, whole.Error!.Code);
        Assert.Equal("The thickened solid is wrong: a conical face comes to a point at (0, 0, 20), its apex, and the offset couldn't be "
                     + "built across it, whole or split in two halves along the cone; it came out reaching further from the face than a "
                     + "thickening of 2 can. A thick cone can be made as one cone less another.", whole.Error.Message);
        Assert.True(whole.Error.Shapes.Single().IsSame(side));
        Assert.True(whole.TryGetInvalid(out ShapeWithHistory<Solid>? made));
        Assert.True(made.Shape.IntegrateVolume().Value > 1e100);
    }

    [Fact]
    public void The_halves_are_checked_as_any_thickening_is()
    {
        // So thin that the check of faces left out can't be made beside the faces' tolerances: the halves' thickening says
        // so (offset.unverified), which only a checked thickening does
        Face side = ConeSide(Solid.Cone(10, 0, 20).Value.Shape);
        var fine = Mitred with { Tolerance = 1e-6 };
        Assert.Equal(OffsetDiagnostics.ConeApex, OffsetOperations.Thickened(side, 1e-5, fine, null, default, splitAtApexes: false).Error!.Code);
        var thin = side.Thicken(1e-5, fine);
        Assert.True(thin.IsSuccess, thin.Error?.Message);
        Assert.Contains(thin.Diagnostics, d => d.Code == OffsetDiagnostics.Unverified);
    }

    [Fact]
    public void A_mitre_along_a_curved_edge_is_read_where_it_is_sharpest()
    {
        // A cylinder of radius 5 cut by a plane at 45°: along the ellipse the faces' normals are from 45° to 135° apart, the
        // mitre sharpest where the plane meets the cylinder at its narrowest, 1 / cos(67.5°) = 2.61; at its ends (the same
        // point, where the edge starts) the edge's mitre is 1 / cos(22.5°) = 1.08. Read at nine points, it is near the sharpest
        Solid cylinder = Solid.Cylinder(5, 30).Value.Shape;
        double h = Math.Sqrt(0.5);
        var frame = new Frame3D(new Point3D(-50 * h, -50, 15 + 50 * h), new Direction3D(h, 0, h), new Direction3D(h, 0, -h));
        Solid cut = cylinder.Cut(Solid.Box(100, 100, 50, frame).Value.Shape).Value.Shape.AllSolids().Single();
        var faces = cut.AllFaces().Where(f => f.TryGetSurface(out Surface? s) && (s is CylindricalSurface || s is PlaneSurface p && Math.Abs(p.CoordinateSystem.ZDirection.Z) < 0.9)).ToList();
        Assert.Equal(2, faces.Count);
        double reach = OffsetLimits.ThickeningReach(Shell.Create(faces), 1, JoinKind.Intersection);
        Assert.InRange(reach, 2.39, 1 / Math.Cos(3 * Math.PI / 8) + 1e-6);
    }

    [Fact]
    public void A_fillets_tangent_end_is_a_mitre_of_two()
    {
        // A box with one edge rounded: where the round ends, its face, the face it runs tangent into and the end face meet,
        // two of their normals the same, so the corner is the right-angled mitre of two, √2; the box's other corners, √3
        Solid box = Solid.Box(10, 20, 30).Value.Shape;
        Edge edge = box.AllEdges().First(e => e.AllVertices().All(v => v.Point.X > 9 && v.Point.Y > 19));
        Shape rounded = box.Fillet([edge], 2).Value.Shape;
        Assert.Equal(Math.Sqrt(3), OffsetLimits.ThickeningReach(rounded.AllShells().Single(), 1, JoinKind.Intersection), 9);
    }

    [Fact]
    public void A_mitre_not_well_fixed_is_allowed_a_thousand_times_the_thickness()
    {
        // A wedge's floor and slope 1e-4 apart over 100: folded so nearly flat back that the mitre, 2e6 times the thickness,
        // isn't well fixed; the fallback, a thousand, stands for it
        Solid wedge = Solid.Wedge(100, 1e-4, 10, new WedgeOptions { TopLengthX = 0 }).Value.Shape;
        var big = wedge.AllFaces().OrderByDescending(f => f.IntegrateArea().Value).Take(2).Select(f => (Shape)f);
        Shell two = Kerf.Healing.HealingOperations.Sew(big).Value.Shape.AllShells().Single();
        Assert.Equal(1000, OffsetLimits.ThickeningReach(two, 1, JoinKind.Intersection), 9);
    }
}
