// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A mitred offset of a curved face is the straight mitre (decision 5001, the owner's decision 9 of 5 December 2026): each
/// face is carried on along its tangent past its edge until it meets its neighbour's offset, as flat faces are mitred, where
/// OCCT carried it on along its own curve. Each figure is the exact straight mitre (Pappus on the straight profile, or the
/// section's area by hand), placed every way; where the straight mitre can't be built exactly, the offset is refused
/// (<c>offset.mitre-not-straight</c>, decision 5003); a pole a hair off its axis is refused quickly (decision 5002).
/// </summary>
public class StraightMitreTests
{
    private static readonly OffsetOptions Mitred = new() { Tolerance = 1e-5, Intersection = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };
    private static readonly MassOptions Measured = new() { Tolerance = 1e-11 };
    private static readonly Axis3D Z = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));

    public static TheoryData<string> Places => ["none", "moved", "turned", "mirrored", "inside out"];

    // The shape placed, or inside out (then offset by -d, its volume negative)
    private static (Shape Shape, double Sign) Place(Shape shape, string how)
    {
        Transform3D turn = Transform3D.Translation(new Vector3D(-4, 5, 2)) * Transform3D.Rotation(new Axis3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 1)), 0.7);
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
        Result<Built<Shape>> made = placed.Offset(sign * distance, Mitred);
        Assert.True(made.IsSuccess, $"{what} {how}: {made.Error?.Code} {made.Error?.Message}");
        Assert.Equal(sign * expected, made.Value.Shape.IntegrateVolume(Measured), 1e-7 * expected);
    }

    // The ogive (0, 10), (6, 6), (10, 0) revolved: its tip carried on to the axis along its tangent, its rim straight down to
    // the base's plane; review 4's figures (OCCT's: 1516.5936641649 and 2221.1773624933)
    private static Shape Ogive()
    {
        var curve = new BezierCurve3D([new Point3D(0, 0, 10), new Point3D(6, 0, 6), new Point3D(10, 0, 0)]);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(curve).Value, ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(0, 0, 0)).Value,
                                            ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10)).Value]).Value;
        Shape solid = ShapeFactory.FromWire(wire, onlyPlane: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume() < 0 ? solid.Reversed() : solid;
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
        Shape quarter = Solid.Cylinder(10, 10, Math.PI / 2).Value.Shape;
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
        Exactly(2 * Math.PI / 3 * 1331 + Math.PI * 121, Solid.Sphere(10, new SphereOptions { MinLatitude = 0 }).Value.Shape, place, 1, "hemisphere +1");
        Exactly(Math.PI * Math.PI / 2 * 10 * 16 + 2 * Math.PI * 16, Solid.Torus(10, 3, new TorusOptions { Angle = Math.PI / 2 }).Value.Shape, place, 1, "torus quarter +1");
    }

    // A tip-down cone mitred is the tip-up cone's offset turned over (decision 5005): both are the cone grown along its axis
    [Theory]
    [InlineData(1.0)]
    [InlineData(-1.0)]
    [InlineData(0.3)]
    public void A_tip_down_cone_is_mitred_as_the_tip_up_cone(double distance)
    {
        double up = Solid.Cone(10, 0, 20).Value.Shape.Offset(distance, Mitred).Value.Shape.IntegrateVolume(Measured);
        Result<Built<Shape>> down = Solid.Cone(0, 10, 20).Value.Shape.Offset(distance, Mitred);
        Assert.True(down.IsSuccess, down.Error?.Message);
        Assert.Equal(up, down.Value.Shape.IntegrateVolume(Measured), 1e-9 * up);
    }

    // A sphere cut by an oblique plane: its edge is no iso of the sphere's parameters, so between the edge and the bound the
    // face would be carried on round itself, not straight: refused before anything is made, naming the face and the edge
    [Fact]
    public void A_mitre_that_cant_be_straight_is_refused()
    {
        Shape sphere = Solid.Sphere(10).Value.Shape;
        Shape slab = Solid.Box(40, 40, 40).Value.Shape.Moved(new Placement(
            Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)), 0.5) * Transform3D.Translation(new Vector3D(-20, -20, 3))));
        Shape cut = Kerf.Booleans.BooleanOperations.Cut([sphere], [slab]).Value.Shape;

        Result<Built<Shape>> mitred = cut.Offset(1, Mitred);

        Assert.False(mitred.IsSuccess);
        Assert.Equal(OffsetOperations.MitreNotStraight, mitred.Error!.Code);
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
        Shape solid = ShapeFactory.FromWire(wire, onlyPlane: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();
        solid = solid.IntegrateVolume() < 0 ? solid.Reversed() : solid;
        using var cancel = new CancellationTokenSource(TimeSpan.FromSeconds(120));

        Result<Built<Shape>> made = solid.Offset(0.3, Mitred, cancellationToken: cancel.Token);

        Assert.False(made.IsSuccess);
        Assert.Equal(OffsetOperations.ConeApex, made.Error!.Code);
    }
}
