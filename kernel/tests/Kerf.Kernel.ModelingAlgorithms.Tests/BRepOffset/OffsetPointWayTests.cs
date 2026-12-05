// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Offsets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The way a face's offset goes at a point it comes to (<c>Offset.WayAtItsPoint</c>, decision 6805), read at the point itself
/// from the surface's derivatives there, and refused where it can't be read soundly. Review 3 found the earlier reading, a
/// quarter of the face away from the point, fooled by a meridian that turns over before that quarter (a "volcano").
/// </summary>
public class OffsetPointWayTests
{
    private static readonly Axis3D Z = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));

    private static Edge Line(double r0, double z0, double r1, double z1) =>
        ShapeFactory.Line(new Point3D(r0, 0, z0), new Point3D(r1, 0, z1)).Value;

    // A solid of revolution whose meridian is a Bezier curve from the apex (0, 10) to the rim (10, 0), closed by its base and
    // its axis; the material lies below the curve
    private static Shape Revolved(double[] weights, params (double R, double Z)[] poles)
    {
        var curve = new BezierCurve3D([.. poles.Select(p => new Point3D(p.R, 0, p.Z))], weights.Length == 0 ? default : weights);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(curve).Value, Line(10, 0, 0, 0), Line(0, 0, 0, 10)]).Value;
        Shape solid = ShapeFactory.FromWire(wire, onlyPlane: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume() < 0 ? solid.Reversed() : solid;
    }

    private static Face Pointed(Shape shape) => shape.AllFaces().First(f => f.AllEdges().Any(e => e.IsDegenerated));

    private static Shape Ring(double r, double z, double x = 0) =>
        ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(x, 0, z), new Direction3D(0, 0, 1)), r)).Value]).Value;

    private static Shape Lofted(params Shape[] rings)
    {
        Shape solid = Sweeps.Loft([ShapeFactory.At(new Point3D(0, 0, 10)), .. rings], LoftOptions.Default with { MakeSolid = true }).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume() < 0 ? solid.Reversed() : solid;
    }

    [Theory]
    // The volcano: its meridian rises from the apex and falls from a fifth of the way along. At the apex +0.3 goes towards the
    // axis (into the crater); the reading at a quarter said away. With +1 the rim (1.4 from the apex) lies within the offset's
    // reach of the apex, so it isn't read
    [InlineData("volcano", 0.3, "Towards")]
    [InlineData("volcano", -0.3, "Away")]
    [InlineData("volcano", 1.0, "Unread")]
    // Its rim turns after the quarter: read right before, and now
    [InlineData("deep volcano", 0.3, "Towards")]
    // A pointed tip, convex: away for a positive offset
    [InlineData("ogive", 0.3, "Away")]
    [InlineData("ogive", -0.3, "Towards")]
    [InlineData("ogive", 1.0, "Away")]
    // A rim 0.09 from the apex: inside the reach either way
    [InlineData("close volcano", 0.3, "Unread")]
    [InlineData("close volcano", -0.3, "Unread")]
    // A wiggle within the reach
    [InlineData("wiggle", 0.3, "Unread")]
    // Rational
    [InlineData("rational volcano", 0.3, "Towards")]
    [InlineData("rational ogive", 0.3, "Away")]
    // A meridian leaving the apex along the axis: the way across has no part away from it to read
    [InlineData("axis tangent up", 0.3, "Unread")]
    [InlineData("axis tangent down", 0.3, "Unread")]
    public void A_surface_of_revolution_is_read_at_its_apex(string name, double offset, string way)
    {
        // The way by name, as the enumeration is internal
        PointWay expected = Enum.Parse<PointWay>(way);
        Shape solid = name switch
        {
            "volcano" => Revolved([], (0, 10), (3, 13), (10, 0)),
            "deep volcano" => Revolved([], (0, 10), (3, 20), (10, 0)),
            "ogive" => Revolved([], (0, 10), (6, 6), (10, 0)),
            "close volcano" => Revolved([], (0, 10), (0.6, 10.6), (10, 0)),
            "wiggle" => Revolved([], (0, 10), (0.3, 10.3), (0.6, 9.7), (1, 10.4), (5, 6), (10, 0)),
            "rational volcano" => Revolved([1, 3, 1], (0, 10), (3, 13), (10, 0)),
            "rational ogive" => Revolved([1, 0.5, 1], (0, 10), (6, 6), (10, 0)),
            "axis tangent up" => Revolved([], (0, 10), (0, 12), (10, 0)),
            "axis tangent down" => Revolved([], (0, 10), (0, 8), (10, 0)),
            _ => throw new ArgumentException(name, nameof(name)),
        };
        Face face = Pointed(solid);
        Assert.Equal(expected, Offset.WayAtItsPoint(face, offset));
        // Turned round, the other way, or unread alike
        PointWay turned = expected switch { PointWay.Away => PointWay.Towards, PointWay.Towards => PointWay.Away, _ => expected };
        Assert.Equal(turned, Offset.WayAtItsPoint((Face)face.Reversed(), offset));
        // Moved and turned, the same
        Shape moved = solid.Moved(new Placement(Transform3D.Translation(new Vector3D(-4, 5, 2))
                                                * Transform3D.Rotation(new Axis3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 1)), 0.7)));
        Assert.Equal(expected, Offset.WayAtItsPoint(Pointed(moved), offset));
    }

    [Fact]
    public void A_loft_to_a_point_is_read_at_its_apex()
    {
        // A B-spline face: the crater of review 3 (read away at a quarter, truly towards), and the same rings off its axis, about
        // which the face's normals round the apex turn no single way
        Assert.Equal(PointWay.Towards, Offset.WayAtItsPoint(Pointed(Lofted(Ring(1.5, 10.8), Ring(4, 9), Ring(7, 5), Ring(10, 0))), 0.3));
        Assert.Equal(PointWay.Away, Offset.WayAtItsPoint(Pointed(Lofted(Ring(1.5, 10.8), Ring(4, 9), Ring(7, 5), Ring(10, 0))), -0.3));
        // Rings falling away from the point make a loft that rises a little first (its meridian's second pole is above the
        // point): a shallow crater whose rim lies within the offset's reach of the point
        Assert.Equal(PointWay.Unread, Offset.WayAtItsPoint(Pointed(Lofted(Ring(3, 9.2), Ring(6, 6.5), Ring(8.5, 3), Ring(10, 0))), 0.3));
        Assert.Equal(PointWay.Unread, Offset.WayAtItsPoint(Pointed(Lofted(Ring(1.5, 10.8, 0.4), Ring(4, 9, 0.8), Ring(7, 5, 0.3), Ring(10, 0))), 0.3));
    }

    [Fact]
    public void Smooth_poles_and_cones_are_read_as_before()
    {
        // A sphere's poles, analytic or as a surface of revolution, are no point the offset turns at; a cone's apex is read from
        // its geometry
        Assert.Equal(PointWay.None, Offset.WayAtItsPoint(Solid.Sphere(5).Value.Shape.AllFaces()[0], 1));
        var half = new TrimmedCurve3D(new CircleCurve3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 5), -Math.PI / 2, Math.PI / 2);
        Face sphere = Face.FromSurface(new RevolutionSurface(half, Z), (new Interval(0, 2 * Math.PI), new Interval(-Math.PI / 2, Math.PI / 2))).Value;
        Assert.Equal(PointWay.None, Offset.WayAtItsPoint(sphere, 1));
        Face side = Solid.Cone(10, 0, 20).Value.Shape.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is ConicalSurface);
        Assert.Equal(PointWay.Away, Offset.WayAtItsPoint(side, 1));
        Assert.Equal(PointWay.Towards, Offset.WayAtItsPoint(side, -1));
        Assert.Equal(PointWay.Towards, Offset.WayAtItsPoint((Face)side.Reversed(), 1));
    }
}
