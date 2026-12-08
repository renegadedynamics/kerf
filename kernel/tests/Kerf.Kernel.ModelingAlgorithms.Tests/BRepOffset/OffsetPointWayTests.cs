// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Offsets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The way a face's offset goes at a point it comes to (<c>Offset.WayAtItsPoint</c>, decision 2819), read at the point itself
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
        Shape solid = ShapeFactory.FromWire(wire, planarOnly: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume().Value < 0 ? solid.Reversed() : solid;
    }

    private static Face Pointed(Shape shape) => shape.AllFaces().First(f => f.AllEdges().Any(e => e.IsDegenerate));

    private static Shape Ring(double r, double z, double x = 0) =>
        ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(x, 0, z), new Direction3D(0, 0, 1)), r)).Value]).Value;

    private static Shape Lofted(params Shape[] rings)
    {
        Shape solid = Sweeps.Loft([ShapeFactory.VertexAt(new Point3D(0, 0, 10)), .. rings], LoftOptions.Default with { MakeSolid = true }).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume().Value < 0 ? solid.Reversed() : solid;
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
                                                * Transform3D.Rotation(new Axis3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 1)), Angle.FromRadians(0.7))));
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

    [Fact]
    public void A_point_whose_offset_isnt_a_circle_is_not_round()
    {
        // Review 4: ruled lofts of a point and an ellipse, or a circle off the point's axis, are read (away for a positive
        // offset), but their limits round the point make different angles with any axis, so their offset there isn't a circle
        // OCCT's round cap or cut can make: not round, whichever way
        Shape Ruled(Point3D apex, Curve3D section)
        {
            Shape solid = Sweeps.Loft([ShapeFactory.VertexAt(apex), ShapeFactory.FromEdges([ShapeFactory.FromCurve(section).Value]).Value],
                                      LoftOptions.Default with { MakeSolid = true, Ruled = true }).Value.Shape.AllSolids().Single();
            return solid.IntegrateVolume().Value < 0 ? solid.Reversed() : solid;
        }
        Face elliptic = Pointed(Ruled(new Point3D(0, 0, 20), new EllipseCurve3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 10, 6)));
        Face oblique = Pointed(Ruled(new Point3D(3, 0, 20), new CircleCurve3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 10)));
        foreach (Face face in new[] { elliptic, oblique, (Face)elliptic.Reversed(), (Face)oblique.Reversed() })
        {
            foreach (double offset in new[] { 0.3, -0.3, 1.0 })
            {
                Assert.Equal(PointWay.NotRound, Offset.WayAtItsPoint(face, offset));
            }
        }
        // A loft of coaxial circles, approximated by polynomials of degree 14, is round to 3e-8 at its point: read as before
        Face crater = Pointed(Lofted(Ring(1.5, 10.8), Ring(4, 9), Ring(7, 5), Ring(10, 0)));
        Assert.Equal(PointWay.Towards, Offset.WayAtItsPoint(crater, 0.3));
        Assert.Equal(PointWay.Away, Offset.WayAtItsPoint(crater, -0.3));
    }

    [Theory]
    // (0, 10), (0.2, 9), (10, 0): its radius of curvature at the point 0.265, a tip flaring outwards
    [InlineData(0.2, 0.1, "Away")]
    [InlineData(0.2, 0.3, "NotRound")]
    [InlineData(0.2, 1.0, "NotRound")]
    // (0, 10), (0.4, 9), (10, 0): 0.416
    [InlineData(0.4, 0.3, "Away")]
    [InlineData(0.4, 1.0, "NotRound")]
    // (0, 10), (0.8, 9), (10, 0): 0.78 at the point, bending less further out
    [InlineData(0.8, 1.0, "Away")]
    public void A_tip_bending_more_tightly_than_the_offset_away_from_its_axis_is_not_round(double r, double offset, string way)
    {
        // Review 4: a tip whose meridian bends within the offset's reach more tightly than the offset keeps OCCT's swallowtail.
        // Away from the axis it is refused; towards it (turned round) it is read as before, cut at the axis and checked
        Face face = Pointed(Revolved([], (0, 10), (r, 9), (10, 0)));
        Assert.Equal(Enum.Parse<PointWay>(way), Offset.WayAtItsPoint(face, offset));
        Assert.Equal(PointWay.Towards, Offset.WayAtItsPoint((Face)face.Reversed(), offset));
    }

    // Review 5's dimple: the meridian line (0, 10) to (10, 0) as a cubic B-spline whose knots are a 640th apart within one 64th,
    // three poles there moved across it, so it turns one way and back (a radius of curvature of 0.163 or 0.0245) between two
    // of the 64 points the bend rule read: read away and built off by up to 0.099, silently. Read on each knot span, the bend
    // is found (decision 2896): not round
    [Theory]
    [InlineData(2.5 / 64, 0.02)]
    [InlineData(31.5 / 64, -0.02)]
    [InlineData(62.5 / 64, 0.003)]
    [InlineData(62.5 / 64, -0.003)]
    public void A_dimple_between_the_bend_rules_points_is_found_on_its_knot_spans(double centre, double amplitude)
    {
        var inner = new List<double>();
        for (int i = 1; i < 64; i++)
        {
            if (Math.Abs(i / 64.0 - centre) > 0.5 / 64)
            {
                inner.Add(i / 64.0);
            }
        }
        for (int i = -4; i <= 4; i++)
        {
            inner.Add(centre + i * 0.1 / 64);
        }
        double[] knots = [0, .. inner.Where(x => x > 0 && x < 1).Distinct().Order(), 1];
        var flat = new List<double> { 0, 0, 0 };
        flat.AddRange(knots);
        flat.AddRange([1, 1, 1]);
        int n = flat.Count - 4;
        var poles = new Point3D[n];
        for (int i = 0; i < n; i++)
        {
            double g = (flat[i + 1] + flat[i + 2] + flat[i + 3]) / 3;
            poles[i] = new Point3D(10 * g, 0, 10 - 10 * g);
        }
        var inside = Enumerable.Range(0, n).Where(i => flat[i] >= centre - 0.41 / 64 && flat[i + 4] <= centre + 0.41 / 64).ToList();
        int mid = inside[inside.Count / 2];
        double[] shape = [0.5, 1, 0.5];
        for (int k = -1; k <= 1; k++)
        {
            Point3D q = poles[mid + k];
            double a = amplitude * shape[k + 1] * Math.Sqrt(0.5);
            poles[mid + k] = new Point3D(q.X + a, 0, q.Z + a);
        }
        int[] mults = [4, .. Enumerable.Repeat(1, knots.Length - 2), 4];
        var curve = new BSplineCurve3D(poles, knots, mults, 3);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(curve).Value, Line(10, 0, 0, 0), Line(0, 0, 0, 10)]).Value;
        Shape solid = ShapeFactory.FromWire(wire, planarOnly: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();

        Assert.Equal(PointWay.NotRound, Offset.WayAtItsPoint(Pointed(solid), 0.3));
        Assert.Equal(PointWay.NotRound, Offset.WayAtItsPoint(Pointed(solid), 1));
    }

    [Fact]
    public void A_rational_tip_with_a_weight_near_nought_is_not_round()
    {
        // Review 4's rational ogive, weights 1, 1e-4, 1: its radius of curvature at the point is about 4e-7, and OCCT's offset
        // there came out 0.8 off, tolerances of 0.6 closing it. Its convex side bends away from the offset, but as tightly
        Face face = Pointed(Revolved([1, 1e-4, 1], (0, 10), (6, 6), (10, 0)));
        Assert.Equal(PointWay.NotRound, Offset.WayAtItsPoint(face, 0.3));
        Assert.Equal(PointWay.NotRound, Offset.WayAtItsPoint(face, 1));
        // Inwards its offset turns round within a millionth of the face of the point, so isn't whole there: unread (decision
        // 2894; it was read towards its axis, and the offset failed, engine.undefined-value)
        Assert.Equal(PointWay.Unread, Offset.WayAtItsPoint(face, -0.3));
        // With a weight of 0.5 it is round and gently bent: read away
        Assert.Equal(PointWay.Away, Offset.WayAtItsPoint(Pointed(Revolved([1, 0.5, 1], (0, 10), (6, 6), (10, 0))), 1));
    }

    [Fact]
    public void The_crossing_check_leaves_out_openings_and_takes_mitred_poles_read_away()
    {
        // Review 4's NIT 6: an opening isn't offset, so its point needn't be checked for faces crossing; and SHOULD 3: with mitred
        // joins a pole read away from its axis is carried on to it along OCCT's extension, and checked
        Shape cone = Solid.Cone(10, 0, 20).Value.Shape;
        Face side = cone.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is ConicalSurface);
        Assert.Contains(OffsetLimits.Pointed(cone, -0.3, JoinKind.Arc, []), f => f.IsSame(side));
        Assert.DoesNotContain(OffsetLimits.Pointed(cone, -0.3, JoinKind.Arc, [side]), f => f.IsSame(side));
        Shape ogive = Revolved([], (0, 10), (6, 6), (10, 0));
        Face tip = Pointed(ogive);
        Assert.DoesNotContain(OffsetLimits.Pointed(ogive, 0.3, JoinKind.Arc, []), f => f.IsSame(tip));
        Assert.Contains(OffsetLimits.Pointed(ogive, 0.3, JoinKind.Intersection, []), f => f.IsSame(tip));
        Assert.Contains(OffsetLimits.Pointed(ogive, -0.3, JoinKind.Arc, []), f => f.IsSame(tip));
    }
}
