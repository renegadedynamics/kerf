// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A mitred offset of a curved face is the straight mitre (decision 2893, the owner's decision 9 of 5 December 2026): each
/// face is carried on along its tangent past its edge until it meets its neighbour's offset, as flat faces are mitred, where
/// OCCT carried it on along its own curve. Each figure is the exact straight mitre (Pappus on the straight profile, or the
/// section's area by hand), placed every way; where the straight mitre can't be built exactly, the offset is refused
/// (<c>offset.miter-not-straight</c>, decision 2895); a pole a hair off its axis is refused quickly (decision 2894).
/// </summary>
public class StraightMitreTests
{
    private static readonly OffsetOptions Mitred = new() { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };
    private static readonly MassOptions Measured = new() { Tolerance = 1e-11 };
    private static readonly Axis3D Z = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));

    public static TheoryData<string> Places => ["none", "moved", "turned", "mirrored", "inside out"];

    // The shape placed, or inside out (then offset by -d, its volume negative)
    private static (Shape Shape, double Sign) Place(Shape shape, string how)
    {
        Transform3D turn = Transform3D.Translation(new Vector3D(-4, 5, 2)) * Transform3D.Rotation(new Axis3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 1)), Angle.FromRadians(0.7));
        return how switch
        {
            "none" => (shape, 1),
            "moved" => (shape.Moved(new Placement(Transform3D.Translation(new Vector3D(1, 2, 3)))), 1),
            "turned" => (shape.Moved(new Placement(turn)), 1),
            "mirrored" => (shape.Transformed(Transform3D.Mirror(new Frame3D(new Point3D(3, 0, 0), new Direction3D(1, 0.3, 0.2))), copyGeometry: true).Value.Shape, 1),
            "inside out" => (shape.Reversed(), -1),
            _ => throw new ArgumentException(how, nameof(how)),
        };
    }

    private static void Exactly(double expected, Shape shape, string how, double distance, string what)
    {
        var (placed, sign) = Place(shape, how);
        Result<ShapeWithHistory<Shape>> made = placed.Offset(sign * distance, Mitred);
        Assert.True(made.IsSuccess, $"{what} {how}: {made.Error?.Code} {made.Error?.Message}");
        Assert.Equal(sign * expected, made.Value.Shape.IntegrateVolume(Measured).Value, 1e-7 * expected);
    }

    // The ogive (0, 10), (6, 6), (10, 0) revolved: its tip carried on to the axis along its tangent, its rim straight down to
    // the base's plane; review 4's figures (OCCT's: 1516.5936641649 and 2221.1773624933)
    private static Shape Ogive()
    {
        var curve = new BezierCurve3D([new Point3D(0, 0, 10), new Point3D(6, 0, 6), new Point3D(10, 0, 0)]);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(curve).Value, ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(0, 0, 0)).Value,
                                            ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10)).Value]).Value;
        Shape solid = ShapeFactory.FromWire(wire, planarOnly: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume().Value < 0 ? solid.Reversed() : solid;
    }

    [Theory]
    [MemberData(nameof(Places))]
    public void The_ogive_is_mitred_straight(string place)
    {
        Exactly(1516.6100909869, Ogive(), place, 0.3, "ogive +0.3");
        Exactly(2221.4875531500, Ogive(), place, 1, "ogive +1");
    }

    // A quarter of a cylinder r 10, h 10, +d: the quarter disc of radius 10 + d, the strips d wide along each flat side carried
    // on to the cylinder's tangent plane, and the corner square, times 10 + 2d (OCCT carried the circle round: 1416.0340447454)
    [Theory]
    [MemberData(nameof(Places))]
    public void A_quarter_cylinder_is_mitred_straight(string place)
    {
        Shape quarter = Solid.Cylinder(10, 10, Angle.FromRadians(Math.PI / 2)).Value.Shape;
        foreach (double d in new[] { 1.0, 0.3 })
        {
            double r = 10 + d;
            Exactly((Math.PI * r * r / 4 + 2 * r * d + d * d) * (10 + 2 * d), quarter, place, d, $"quarter cylinder +{d}");
        }
    }

    // A hemisphere r 10 on its flat, +1: the hemisphere of radius 11 and the band of it carried straight down to the flat's
    // plane moved down by 1 (OCCT carried the sphere on round itself: 3166.7253948185); a quarter turn of a torus R 10 r 3,
    // +1: the quarter of the torus r 4 and its tube carried on straight 1 past each end
    [Theory]
    [MemberData(nameof(Places))]
    public void A_hemisphere_and_a_quarter_torus_are_mitred_straight(string place)
    {
        Exactly(2 * Math.PI / 3 * 1331 + Math.PI * 121, Solid.Sphere(10, new SphereOptions { MinLatitude = Angle.FromRadians(0) }).Value.Shape, place, 1, "hemisphere +1");
        Exactly(Math.PI * Math.PI / 2 * 10 * 16 + 2 * Math.PI * 16, Solid.Torus(10, 3, new TorusOptions { MajorAngle = Angle.FromRadians(Math.PI / 2) }).Value.Shape, place, 1, "torus quarter +1");
    }

    // A tip-down cone mitred is the tip-up cone's offset turned over (decision 2897): both are the cone grown along its axis
    [Theory]
    [InlineData(1.0)]
    [InlineData(-1.0)]
    [InlineData(0.3)]
    public void A_tip_down_cone_is_mitred_as_the_tip_up_cone(double distance)
    {
        double up = Solid.Cone(10, 0, 20).Value.Shape.Offset(distance, Mitred).Value.Shape.IntegrateVolume(Measured).Value;
        Result<ShapeWithHistory<Shape>> down = Solid.Cone(0, 10, 20).Value.Shape.Offset(distance, Mitred);
        Assert.True(down.IsSuccess, down.Error?.Message);
        Assert.Equal(up, down.Value.Shape.IntegrateVolume(Measured).Value, 1e-9 * up);
    }

    // A sphere cut by an oblique plane: its edge is no iso of the sphere's parameters, so between the edge and the bound the
    // face would be carried on round itself, not straight: refused before anything is made, naming the face and the edge
    [Fact]
    public void A_mitre_that_cant_be_straight_is_refused()
    {
        Shape sphere = Solid.Sphere(10).Value.Shape;
        Shape slab = Solid.Box(40, 40, 40).Value.Shape.Moved(new Placement(
            Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)), Angle.FromRadians(0.5)) * Transform3D.Translation(new Vector3D(-20, -20, 3))));
        Shape cut = Kerf.Booleans.BooleanOperations.Cut([sphere], [slab]).Value.Shape;

        Result<ShapeWithHistory<Shape>> mitred = cut.Offset(1, Mitred);

        Assert.False(mitred.IsSuccess);
        Assert.Equal(OffsetDiagnostics.MiterNotStraight, mitred.Error!.Code);
    }

    // Review 5's ogive whose meridian starts 1e-9 or 1e-8 off its axis (closed by tolerance), +0.3 mitred: it ran for more than
    // 300 s and said nothing. Its offset isn't whole at the pole, so it is refused, at once
    [Theory]
    [InlineData(1e-9)]
    [InlineData(1e-8)]
    public void A_pole_a_hair_off_its_axis_is_refused_at_once(double delta)
    {
        var curve = new BezierCurve3D([new Point3D(delta, 0, 10), new Point3D(6, 0, 6), new Point3D(10, 0, 0)]);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(curve).Value, ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(0, 0, 0)).Value,
                                            ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10)).Value]).Value;
        Shape solid = ShapeFactory.FromWire(wire, planarOnly: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();
        solid = solid.IntegrateVolume().Value < 0 ? solid.Reversed() : solid;
        using var cancel = new CancellationTokenSource(TimeSpan.FromSeconds(120));

        Result<ShapeWithHistory<Shape>> made = solid.Offset(0.3, Mitred, cancellationToken: cancel.Token);

        Assert.False(made.IsSuccess);
        Assert.Equal(OffsetDiagnostics.ConeApex, made.Error!.Code);
    }

    // Review 1's MUST 1: prisms (height 10) of the region bounded by a B-spline from (0, 0) to (10, 0) with a C1 knot (degree 2
    // with single knots, degree 3 with a double one) and the polyline (10, 0), (3, -5), (0, 0), offset +d closed: A_d (10 + 2d),
    // A_d the 2D straight-mitred offset's area (Green's theorem, Gauss-Legendre per knot span: review 1's rv_exact.py). The
    // branch's first approximation of the offset surface was 3.4e-3 out here, unsaid; the base, OCCT's, exact
    [Theory]
    [InlineData(2, new[] { 0.0, 2, 6, 10 }, new[] { 0.0, 10, 8, 0 }, new[] { 0.0, 0.5, 1 }, new[] { 3, 1, 3 }, 1.0, 1448.8560254823)]
    [InlineData(2, new[] { 0.0, 2, 6, 10 }, new[] { 0.0, 10, 8, 0 }, new[] { 0.0, 0.5, 1 }, new[] { 3, 1, 3 }, 0.3, 979.5054463503)]
    [InlineData(2, new[] { 0.0, 2, 5, 8, 10 }, new[] { 0.0, 10, 7, 3, 0 }, new[] { 0.0, 0.5, 0.98, 1 }, new[] { 3, 1, 1, 3 }, 1.0, 1366.0332861741)]
    [InlineData(2, new[] { 0.0, 2, 5, 8, 10 }, new[] { 0.0, 10, 7, 3, 0 }, new[] { 0.0, 0.5, 0.98, 1 }, new[] { 3, 1, 1, 3 }, 0.3, 911.9110366866)]
    [InlineData(2, new[] { 0.0, 2, 5, 8, 10 }, new[] { 0.0, 10, 7, 3, 0 }, new[] { 0.0, 0.3, 0.7, 1 }, new[] { 3, 1, 1, 3 }, 1.0, 1375.7481764402)]
    [InlineData(3, new[] { 0.0, 2, 4, 6, 8, 10 }, new[] { 0.0, 10, 8, 6, 3, 0 }, new[] { 0.0, 0.5, 1 }, new[] { 4, 2, 4 }, 1.0, 1328.8478850512)]
    [InlineData(3, new[] { 0.0, 2, 4, 6, 8, 10 }, new[] { 0.0, 10, 8, 6, 3, 0 }, new[] { 0.0, 0.5, 1 }, new[] { 4, 2, 4 }, 0.3, 888.3521149128)]
    public void A_prism_of_a_spline_with_a_C1_knot_is_mitred_straight(int degree, double[] x, double[] y, double[] knots, int[] mults, double distance, double expected)
    {
        var spline = new BSplineCurve3D([.. x.Zip(y, (a, b) => new Point3D(a, b, 0))], knots, mults, degree);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(spline).Value, ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(3, -5, 0)).Value,
                                            ShapeFactory.Line(new Point3D(3, -5, 0), new Point3D(0, 0, 0)).Value]).Value;
        Shape prism = ShapeFactory.FromWire(wire, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 10)).Value.Shape.AllSolids().Single();
        prism = prism.IntegrateVolume().Value < 0 ? prism.Reversed() : prism;

        Exactly(expected, prism, "none", distance, $"C1 prism +{distance}");
    }

    // Review 1's MUST 2: the bead (a sphere r 15 from its south pole to latitude 60 degrees) open at its top. Outwards its wall is the
    // sphere r 15 + t cut by the opening's plane, nothing carried on: built, exact, and still a sphere. Inwards the wall must be
    // carried on past its rim to reach the opening's plane, towards the axis, which isn't built straight yet: refused, as the
    // same carried on past a parting edge is (it built OCCT's sphere carried on round itself, 2505.0673948 for the straight
    // 2502.3466957, unsaid)
    [Theory]
    [InlineData(1.0)]
    [InlineData(0.3)]
    [InlineData(-1.0)]
    [InlineData(-0.3)]
    public void A_bead_open_at_its_top_is_built_straight_or_refused(double thickness)
    {
        Shape bead = Solid.Sphere(15, new SphereOptions { MinLatitude = Angle.FromRadians(-Math.PI / 2), MaxLatitude = Angle.FromRadians(Math.PI / 3) }).Value.Shape;
        Face top = bead.AllFaces().Single(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface);
        double zt = 15 * Math.Sin(Math.PI / 3), r = 15 + thickness, h = r - zt;
        double below = 4.0 / 3 * Math.PI * r * r * r - Math.PI * h * h * (3 * r - h) / 3;

        Result<ShapeWithHistory<Shape>> thick = bead.ThickSolid([top], thickness, Mitred);
        Result<ShapeWithHistory<Solid>> hollow = ((Solid)bead).Hollow([top], thickness, Mitred);

        if (thickness > 0)
        {
            Assert.True(thick.IsSuccess, thick.Error?.Message);
            Assert.Equal(below - bead.IntegrateVolume(Measured).Value, thick.Value.Shape.IntegrateVolume(Measured).Value, 1e-7 * below);
            Assert.Contains(thick.Value.Shape.AllFaces(), f => f.TryGetSurface(out Surface? s) && (s is SphericalSurface || (s is TrimmedSurface t && t.BasisSurface is SphericalSurface)));
        }
        else
        {
            Assert.Equal(OffsetDiagnostics.MiterNotStraight, thick.Error?.Code);
            Assert.Equal(OffsetDiagnostics.MiterNotStraight, hollow.Error?.Code);
        }
    }

    // Review 1's SHOULD 6: a quarter of a cylinder whose curved face runs across the cylinder's seam (u from -pi/4 to pi/4) is
    // mitred as any quarter (it failed, offset.failed: the face's range was cut at the seam)
    [Fact]
    public void A_quarter_cylinder_across_its_seam_is_mitred_straight()
    {
        Shape cylinder = Solid.Cylinder(10, 10).Value.Shape;
        Wire triangle = ShapeFactory.FromEdges([ShapeFactory.Line(new Point3D(0, 0, -1), new Point3D(30, -30, -1)).Value,
                                                ShapeFactory.Line(new Point3D(30, -30, -1), new Point3D(30, 30, -1)).Value,
                                                ShapeFactory.Line(new Point3D(30, 30, -1), new Point3D(0, 0, -1)).Value]).Value;
        Shape wedge = ShapeFactory.FromWire(triangle, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 12)).Value.Shape;
        Shape quarter = Kerf.Booleans.BooleanOperations.Intersect([cylinder], [wedge]).Value.Shape.AllSolids().Single();

        foreach (double d in new[] { 1.0, 0.3 })
        {
            double r = 10 + d;
            Exactly((Math.PI * r * r / 4 + 2 * r * d + d * d) * (10 + 2 * d), quarter, "none", d, $"quarter across the seam +{d}");
        }
    }

    // Review 1's MUST 3: the lofts to a point lo0.5_0.2 and lo2.5_1.5 (r4loftfam) +1 mitred ran without end in the result's
    // crossing check, its walk along a face checked against itself deaf to Cancel. Each now finishes in moments, and an
    // operation cancelled while checking stops
    [Theory]
    [InlineData(0.5, 0.2)]
    [InlineData(2.5, 1.5)]
    public void A_loft_to_a_point_mitred_finishes(double a, double b)
    {
        static Shape Ring(double r, double z) => ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1)), r)).Value]).Value;
        Shape loft = Kerf.Construction.Sweeps.Loft([ShapeFactory.VertexAt(new Point3D(0, 0, 10)), Ring(a, 10 - b), Ring(6, 6.5), Ring(8.5, 3), Ring(10, 0)],
                                                   LoftOptions.Default with { MakeSolid = true }).Value.Shape.AllSolids().Single();
        loft = loft.IntegrateVolume().Value < 0 ? loft.Reversed() : loft;
        using var cancel = new CancellationTokenSource(TimeSpan.FromSeconds(120));

        Result<ShapeWithHistory<Shape>> made = loft.Offset(1, Mitred, cancellationToken: cancel.Token);

        Assert.False(cancel.IsCancellationRequested, "the offset ran for 120 s");
        Assert.True(made.IsSuccess || made.Error!.Code == OffsetDiagnostics.MiterNotStraight || made.Error.Code == DiagnosticCode.InvalidResult,
                    made.Error?.Code.ToString());
    }

    // Review 2's SHOULD 3: a ring revolved from a degree-2 spline with two C1 knots (poles (0, 0), (1, 6), (5, 9), (9, 6), (10, 0),
    // knots 0.3 and 0.6; r = y + 4, z = x) and two cones: its curved face carried on towards the axis at both ends, along its
    // meridian's tangent (a tangent cone). The base built +0.3 exactly (OCCT's continuation of a spline is straight); round 2
    // refused it; now exact again. Exact figures by review 2's exact_r2.py (Green's theorem per knot span); the solid measured
    // by Pappus on its section, as its own volume integration is out by about 1e-6 over such faces
    [Theory]
    [InlineData(0.3, 3425.6024770959)]
    [InlineData(1.0, 4520.2868119461)]
    public void A_ring_of_a_spline_carried_on_towards_its_axis_is_mitred_straight(double distance, double expected)
    {
        (double X, double Y)[] p = [(0, 0), (1, 6), (5, 9), (9, 6), (10, 0)];
        var meridian = new BSplineCurve3D([.. p.Select(q => new Point3D(q.Y + 4, 0, q.X))], [0, 0.3, 0.6, 1], [3, 1, 1, 3], 2);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(meridian).Value, ShapeFactory.Line(new Point3D(4, 0, 10), new Point3D(3, 0, 5)).Value,
                                            ShapeFactory.Line(new Point3D(3, 0, 5), new Point3D(4, 0, 0)).Value]).Value;
        Shape ring = ShapeFactory.FromWire(wire, planarOnly: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();
        ring = ring.IntegrateVolume().Value < 0 ? ring.Reversed() : ring;

        Result<ShapeWithHistory<Shape>> made = ring.Offset(distance, Mitred);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(expected, Pappus(made.Value.Shape), 1e-7 * expected);
    }

    // Review 3's SHOULD 1: a prism (height 10) whose profile has a corner of 6 degrees between a plane and a short concave arc
    // (radius 5, length 2) is carried on past the corner d cot(3 degrees), 9.5 at +0.5, to meet the plane's offset; ten offsets
    // fell short (offset.failed). Exact figure: the straight-mitred profile's area (review 3's exact_r3.py, Green's theorem)
    // times 10 + 2d; measured by the top face's area, as the prism's
    [Theory]
    [InlineData(6.0, 0.5, 1288.113290076361)]
    [InlineData(6.0, 0.3, 1066.5234059203165)]
    [InlineData(10.0, 0.5, 1290.1491227501097)]
    public void A_sharp_corner_beside_a_short_arc_is_mitred_straight(double degrees, double distance, double expected)
    {
        double a = degrees * Math.PI / 180, r = 5;
        var centre = new Point3D(-r * Math.Sin(a), r * Math.Cos(a), 0);
        double fA = Math.Atan2(-centre.Y, -centre.X), fC = fA + 2 / r;
        var c = new Point3D(centre.X + r * Math.Cos(fC), centre.Y + r * Math.Sin(fC), 0);
        Edge arc = ShapeFactory.Arc(new Circle3D(new Frame3D(centre, new Direction3D(0, 0, 1)), r), Angle.FromRadians(fA), Angle.FromRadians(fC)).Value;
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(30, 0, 0)).Value,
                                            ShapeFactory.Line(new Point3D(30, 0, 0), new Point3D(30, 5, 0)).Value,
                                            ShapeFactory.Line(new Point3D(30, 5, 0), c).Value, arc]).Value;
        Shape prism = ShapeFactory.FromWire(wire, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 10)).Value.Shape.AllSolids().Single();

        Result<ShapeWithHistory<Shape>> made = prism.Offset(distance, Mitred);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Face top = made.Value.Shape.AllFaces().Where(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface)
                                         .OrderByDescending(f => f.Measure(Dimension.Area).Value.CenterOfMass.Z).First();
        double area = top.Measure(Dimension.Area, new MassOptions { Tolerance = 1e-12 }).Value.Mass;
        Assert.Equal(expected, area * (10 + 2 * distance), 1e-9 * expected);
    }

    // Review 3's SHOULD 2: a sphere carried on past its edge towards its axis is its tangent cone, built exactly by the engine
    // (decision 2895, since round 4; refused before): the domed button, Sphere(15) from 0 to 60 degrees, offset mitred. Exact:
    // the cylinder r R below z 0, the sphere r R to 60 degrees, then its tangent cone up to the offset top plane; by Pappus
    [Theory]
    [InlineData(1.0)]
    [InlineData(0.3)]
    public void A_domed_button_is_mitred_straight(double distance)
    {
        Shape dome = Solid.Sphere(15, new SphereOptions { MinLatitude = Angle.FromRadians(0), MaxLatitude = Angle.FromRadians(Math.PI / 3) }).Value.Shape;
        double big = 15 + distance, zt = 15 * Math.Sin(Math.PI / 3) + distance, z60 = big * Math.Sin(Math.PI / 3), r60 = big * Math.Cos(Math.PI / 3);
        double rt = r60 - Math.Tan(Math.PI / 3) * (zt - z60);
        double expected = Math.PI * big * big * distance + Math.PI * (big * big * z60 - z60 * z60 * z60 / 3)
                          + Math.PI * (zt - z60) * (r60 * r60 + r60 * rt + rt * rt) / 3;

        Result<ShapeWithHistory<Shape>> made = dome.Offset(distance, Mitred);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(expected, Pappus(made.Value.Shape), 1e-8 * expected);
    }

    // A solid of revolution about z by Pappus on its section by the half-plane y = 0, x > 0: 2 pi A x-bar (a planar face's area
    // and centre integrate reliably)
    private static double Pappus(Shape solid)
    {
        Wire rectangle = ShapeFactory.FromEdges([ShapeFactory.Line(new Point3D(0, 0, -100), new Point3D(200, 0, -100)).Value,
                                                 ShapeFactory.Line(new Point3D(200, 0, -100), new Point3D(200, 0, 100)).Value,
                                                 ShapeFactory.Line(new Point3D(200, 0, 100), new Point3D(0, 0, 100)).Value,
                                                 ShapeFactory.Line(new Point3D(0, 0, 100), new Point3D(0, 0, -100)).Value]).Value;
        Shape half = ShapeFactory.FromWire(rectangle, planarOnly: true).Value;
        Shape section = Kerf.Booleans.BooleanOperations.Intersect([solid], [half]).Value.Shape;
        double moment = 0;
        foreach (Face face in section.AllFaces())
        {
            MassProperties props = face.Measure(Dimension.Area, new MassOptions { Tolerance = 1e-12 }).Value;
            moment += props.Mass * props.CenterOfMass.X;
        }
        return 2 * Math.PI * moment;
    }
}
