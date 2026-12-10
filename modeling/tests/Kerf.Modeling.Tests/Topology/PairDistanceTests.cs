// Kernel decisions 2719 to 2723: the distance between two faces, or an edge and a face, searched over both shapes'
// parameters where OCCT's extrema are sampled. A ball touching an ordinary revolved spline was measured 0.12 apart, and a
// gap of 0.05 as 0.17, with no warning; the fit checks Swarf makes (pegs, slots, trays, balls in cups, a spline peg in its
// offset hole) are unchanged or now right.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Measurement;
using Kerf.Modeling;

public class PairDistanceTests
{
    // A vase: an ordinary spline revolved about Z, closed by lines
    private static Solid Vase()
    {
        var profile = new Spline([new Point3D(3, 0, 0), new Point3D(5, 0, 4), new Point3D(2, 0, 9), new Point3D(3.5, 0, 14)]).Edge;
        // Solid.Revolve of a wire, deleted (decision 3039): the face of the wire, as Face.Make made it, revolved
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(3, 0, 0)).Value, profile,
                                  global::Kerf.Construction.ShapeFactory.Line(new Point3D(3.5, 0, 14), new Point3D(0, 0, 14)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 14), new Point3D(0, 0, 0)).Value]).Value, planarOnly: true, fix: true).Value;
        return (Solid)global::Kerf.Construction.Sweeps.Revolve(face, Axis3D.ZAxis, Angle.FromDegrees(360), copyProfile: true).Value.Shape;
    }

    // A ball of radius r a gap off the vase's side at the face's parameters (u, v), along its outward normal
    private static Solid Ball(Solid vase, double u, double v, double r, double gap)
    {
        Face side = vase.Faces().Single(f => f.GeometryKind == GeometryKind.Revolution);
        var surface = side.AsSurface();
        Point3D at = surface.Evaluate(u, v);
        SurfaceDerivatives d = surface.Derivatives(u, v, 1);
        Vector3D n = d.DerivativeU.Cross(d.DerivativeV);
        n /= n.Magnitude;
        if (vase.IsInside(at.Translated(n * 0.002)))
            n = -n;
        return global::Kerf.Construction.Primitives.Sphere(r).Value.Shape.Moved(Placement.At(at.Translated(n * (gap + r))));
    }

    private static void AssertDistance(Shape a, Shape b, double expected, double tolerance = 1e-9)
    {
        Result<DistanceResult> result = MeasureOperations.Distance(a, b);
        Assert.True(result.IsSuccess);
        Assert.Empty(result.Diagnostics);
        Assert.True(Math.Abs(result.Value.Value - expected) < tolerance, $"{result.Value.Value} isn't {expected}");
    }

    [Theory]
    // The review's figures: OCCT gave 0.120 and 0.126 for the touches, 0.170 and 0.176 for the gaps of 0.05
    [InlineData(0.318872, 0.447198, 0.0)]
    [InlineData(0.318872, 0.447198, 0.05)]
    [InlineData(0.650057, 15.1836, 0.0)]
    [InlineData(0.650057, 15.1836, 0.05)]
    public void A_ball_by_a_revolved_spline_is_its_gap_away(double u, double v, double gap)
    {
        Solid vase = Vase();
        AssertDistance(vase, Ball(vase, u, v, 0.5, gap), gap);
    }

    [Fact]
    public void A_ball_into_a_revolved_spline_is_no_distance_away()
    {
        Solid vase = Vase();
        Result<DistanceResult> result = MeasureOperations.Distance(vase, Ball(vase, 0.318872, 0.447198, 0.5, -0.01));
        Assert.True(result.Value.Value < 1e-9);
    }

    [Fact]
    public void A_spline_peg_in_its_offset_hole_is_the_offset_away()
    {
        Edge profile = new Spline([new Point3D(0, 0, 0), new Point3D(6, -1, 0), new Point3D(9, 4, 0), new Point3D(4, 8, 0), new Point3D(-1, 5, 0)], periodic: true).Edge;
        Wire wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([profile]).Value;
        var outer = (Wire)wire.Offset2D(0.2).AsShape();
        Shape peg = ((Solid)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromWire(wire).Value, new Vector3D(0, 0, 14)).Value.Shape).Moved(Placement.At(new Point3D(0, 0, -2)));
        Shape hole = ((Solid)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromWire(outer).Value, new Vector3D(0, 0, 12)).Value.Shape).Moved(Placement.At(new Point3D(0, 0, -1)));
        Shape block = global::Kerf.Construction.Primitives.Box(20, 20, 10).Value.Shape.Moved(Placement.At(new Point3D(-5, -5, 0))) - hole;
        // The offset is a B-spline within a micron of 0.2 from the profile
        AssertDistance(block, peg, 0.2, 1e-6);
        AssertDistance(block, peg.Moved(Placement.At(new Point3D(0.1, 0, 0))), 0.1, 1e-6);
    }

    [Fact]
    public void Ordinary_fits_are_as_they_were()
    {
        Shape block = global::Kerf.Construction.Primitives.Box(20, 20, 10).Value.Shape - global::Kerf.Construction.Primitives.Cylinder(5, 12).Value.Shape.Moved(Placement.At(new Point3D(10, 10, -1)));
        AssertDistance(block, global::Kerf.Construction.Primitives.Cylinder(4.9, 14).Value.Shape.Moved(Placement.At(new Point3D(10, 10, -2))), 0.1);
        AssertDistance(block, global::Kerf.Construction.Primitives.Cylinder(4.9, 14).Value.Shape.Moved(Placement.At(new Point3D(10.1, 10, -2))), 0);
        Shape slotted = global::Kerf.Construction.Primitives.Box(30, 20, 10).Value.Shape - global::Kerf.Construction.Primitives.Box(10.2, 22, 12).Value.Shape.Moved(Placement.At(new Point3D(9.9, -1, -1)));
        AssertDistance(slotted, global::Kerf.Construction.Primitives.Cylinder(5, 14).Value.Shape.Moved(Placement.At(new Point3D(15, 10, -2))), 0.1);
        Shape cup = global::Kerf.Construction.Primitives.Box(12, 12, 12).Value.Shape.Moved(Placement.At(new Point3D(-6, -6, -6))) - global::Kerf.Construction.Primitives.Sphere(5).Value.Shape;
        AssertDistance(cup, global::Kerf.Construction.Primitives.Sphere(4.9).Value.Shape.Moved(Placement.At(new Point3D(0.05, 0, 0))), 0.05);
    }

    // Kernel decisions 2726 to 2729: analytic pairs whose extrema OCCT samples (a tube against a torus, nearly parallel
    // cylinders, a ball in a race), in closed form or searched along a core; a race's ball measured 0.010 for 0.050, and
    // touches read 2.4e-5, with no warning
    private static Solid Cylinder(double r, double h, Point3D mid, Vector3D dir, Vector3D x) =>
        global::Kerf.Construction.Primitives.Cylinder(r, h, Frame3D.At(mid.Translated(dir / dir.Magnitude * (-h / 2)), x, dir / dir.Magnitude)).Value.Shape;

    [Theory]
    [InlineData(0.0, 0.0, 0.05)]
    [InlineData(0.03, 0.0, 0.02)]
    // Above the groove: the whole torus comes to 0.01, but the groove is its lower half, whose rim is 0.0504 away
    [InlineData(0.0, 0.04, 0.0503902067655308)]
    public void A_ball_in_a_toroidal_race_is_its_clearance_away(double dr, double dz, double expected)
    {
        Shape ring = global::Kerf.Construction.Primitives.Cylinder(25, 6, Frame3D.At(new Point3D(0, 0, -3))).Value.Shape - global::Kerf.Construction.Primitives.Cylinder(15, 8, Frame3D.At(new Point3D(0, 0, -4))).Value.Shape
                     - global::Kerf.Construction.Primitives.Torus(20, 2.05, Frame3D.At(new Point3D(0, 0, 3))).Value.Shape;
        foreach (double phi in new[] { 0.0, 41.0 })
        {
            double a = phi * Math.PI / 180;
            var center = new Point3D((20 + dr) * Math.Cos(a), (20 + dr) * Math.Sin(a), 3 + dz);
            AssertDistance(ring, global::Kerf.Construction.Primitives.Sphere(2).Value.Shape.Moved(Placement.At(center)), expected);
        }
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(0.001)]
    [InlineData(0.01)]
    public void A_pin_lying_on_a_torus_is_its_gap_away(double gap)
    {
        Solid torus = global::Kerf.Construction.Primitives.Torus(20, 2).Value.Shape;
        // Along the torus's top, tangent to its core circle: first order, the search split the whole pin down to its proof
        AssertDistance(torus, Cylinder(0.5, 4, new Point3D(20, 0, 2.5 + gap), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0)), gap, 1e-7);
    }

    [Theory]
    [InlineData(0.001)]
    [InlineData(0.01)]
    public void Nearly_parallel_cylinders_are_their_gap_apart(double gap)
    {
        Solid big = global::Kerf.Construction.Primitives.Cylinder(3, 20).Value.Shape;
        double a = 0.5 * Math.PI / 180;
        AssertDistance(big, Cylinder(1, 4, new Point3D(4 + gap, 0, 10), new Vector3D(0, Math.Sin(a), Math.Cos(a)), new Vector3D(1, 0, 0)), gap, 1e-7);
    }

    [Fact]
    public void A_tilted_peg_in_a_hole_is_its_clearance_away()
    {
        // The peg's ends are past the hole's rims, where the whole cylinder would come nearer than the hole does
        Shape block = global::Kerf.Construction.Primitives.Box(20, 20, 10).Value.Shape.Moved(Placement.At(new Point3D(-10, -10, 0))) - global::Kerf.Construction.Primitives.Cylinder(5, 12, Frame3D.At(new Point3D(0, 0, -1))).Value.Shape;
        double beta = 0.3 * Math.PI / 180;
        AssertDistance(block, Cylinder(4.9, 14, new Point3D(0.08, 0, 5), new Vector3D(0, -Math.Sin(beta), Math.Cos(beta)), new Vector3D(1, 0, 0)),
                       0.01581864369, 1e-9);
    }

    [Fact]
    public void Lofts_side_by_side_on_a_bed_are_their_gap_apart()
    {
        // Their bottoms in one plane, as parts sit on a print bed: the spline edges along the other's bottom face
        var top = Frame3D.At(new Point3D(0, 0, 20));
        Shape loft = (Solid)global::Kerf.Construction.Sweeps.Loft([.. new Shape[] { global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / 2.0, 0))], closed: true).Value.AsShape(), global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(0, 0, 10)), 4)).Value]).Value.AsShape(), global::Kerf.Construction.ShapeFactory.Polygon([top.FromLocalCoordinates(new Point3D(6 / 2.0, 6 / 2.0, 0)), top.FromLocalCoordinates(new Point3D(6 / 2.0, 6 / -2.0, 0)), top.FromLocalCoordinates(new Point3D(6 / -2.0, 6 / -2.0, 0)), top.FromLocalCoordinates(new Point3D(6 / -2.0, 6 / 2.0, 0))], closed: true).Value.AsShape() }]).Value.Shape;
        AssertDistance(loft, loft.Moved(Placement.Translation(new Vector3D(10.3, 0, 0))), 0.3);
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(1.0)]
    [InlineData(2.5)]
    public void A_ball_touching_a_fillet_is_no_distance_away(double phi)
    {
        // Decision 2726: a boss on a plate, its base filleted r2 (a concave quarter torus); a ball touching the fillet
        // inside it measured 0.000119, its touching foot passed over, with no warning
        Shape body = global::Kerf.Construction.Primitives.Cylinder(30, 2, Frame3D.At(new Point3D(0, 0, -2))).Value.Shape + global::Kerf.Construction.Primitives.Cylinder(5, 10).Value.Shape;
        Edge baseEdge = body.Edges().First(e =>
        {
            BoundingBox b = Kerf.Measurement.MeasureOperations.Bounds(e, optimal: false).Value;
            return Math.Abs(b.Maximum.Z) < 1e-6 && Math.Abs(b.Minimum.Z) < 1e-6 && b.Maximum.X < 5.5 && b.Maximum.X > 4.5;
        });
        Shape part = Operations.Fillet(body, [baseEdge], 2).Value;
        double th = 1.5 * Math.PI - 0.03, rho = 7 + Math.Cos(th);
        var center = new Point3D(rho * Math.Cos(phi), rho * Math.Sin(phi), 2 + Math.Sin(th));
        Result<DistanceResult> result = MeasureOperations.Distance(global::Kerf.Construction.Primitives.Sphere(1).Value.Shape.Moved(Placement.At(center)), part);
        Assert.Empty(result.Diagnostics);
        Assert.True(result.Value.Value <= result.Value.Uncertainty, $"{result.Value.Value} isn't 0");
    }

    [Theory]
    // Decision 2733: a point on an edge near its end measured the vertex's distance. OCCT took a spline's foot within
    // its parameter tolerance of the end to be the end, and lost a line's foot 1e-7 along to the vertex by a comparison
    [InlineData(false, 1e-7)]
    [InlineData(false, 5e-8)]
    [InlineData(true, 5.687e-8)]
    public void A_point_on_an_edge_by_its_end_is_on_it(bool spline, double offset)
    {
        Edge edge = spline
            ? new Spline([new Point3D(0, offset, 0), new Point3D(0.3, 4, 0), new Point3D(0, 8, 0)]).Edge
            : global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, offset, 0), new Point3D(0, 10, 0)).Value;
        Point3D on = spline ? edge.PositionAt(offset / edge.Length) : new Point3D(0, 2 * offset, 0);
        var (distance, onEdge, _) = edge.DistanceToWithClosestPoints(on);
        Assert.True(distance < 1e-12, $"{distance} isn't 0");
        Assert.True(onEdge.DistanceTo(on) < 1e-12, $"the closest point {onEdge} isn't {on}");
    }

    [Fact]
    public void A_point_past_an_edge_s_end_is_its_distance_from_the_end()
    {
        // Decision 2733: within the vertex's tolerance too, the distance is the geometry's (it was 0, past a line's end)
        Edge edge = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 5e-8, 0), new Point3D(0, 10, 0)).Value;
        Assert.Equal(5e-8, edge.DistanceTo(new Point3D(0, 0, 0)), 15);
    }
}

