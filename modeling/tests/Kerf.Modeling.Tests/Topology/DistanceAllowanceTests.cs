// Kernel decision 2795: a distance's Allowance is what the method that settled it proves. It was flat, the deflection or a
// thousandth of the value, so a Ø5.6 pin in a Ø6 hole, exactly 0.2 by construction, read as 0.2 give or take 0.0002, and
// Swarf, treating a gap within the allowance of its threshold as undecided, called it borderline. Closed forms give the
// model's tolerance; a search, what its bounds proved (decisions 2852 to 2854).
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Measurement;
using Kerf.Modeling;

public class DistanceAllowanceTests
{
    private static DistanceResult Measured(Shape a, Shape b)
    {
        Result<DistanceResult> result = MeasureOperations.Distance(a, b);
        Assert.True(result.IsSuccess);
        Assert.Empty(result.Diagnostics);
        return result.Value;
    }

    public static TheoryData<string> Exact => ["pin in a hole", "cubes", "line and plane", "sphere and plane", "cylinders side by side"];

    [Theory]
    [MemberData(nameof(Exact))]
    public void A_distance_settled_in_closed_form_is_proved_to_the_models_tolerance(string name)
    {
        var at = (double x, double y, double z) => Placement.At(new Point3D(x, y, z));
        (Shape a, Shape b, double expected) = name switch
        {
            "pin in a hole" => ((Shape)(global::Kerf.Construction.Primitives.Box(20, 20, 10).Value.Shape.Moved(at(-10, -10, 0)) - global::Kerf.Construction.Primitives.Cylinder(3, 12).Value.Shape.Moved(at(0, 0, -1))),
                                (Shape)global::Kerf.Construction.Primitives.Cylinder(2.8, 14).Value.Shape.Moved(at(0, 0, -2)), 0.2),
            "cubes" => (global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape, global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape.Moved(at(10.2, 0, 0)), 0.2),
            "line and plane" => (global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 3), new Point3D(5, 2, 3)).Value, global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value, 3.0),
            "sphere and plane" => (global::Kerf.Construction.Primitives.Sphere(2).Value.Shape.Moved(at(1, 1, 2.2)), global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value, 0.2),
            _ => (global::Kerf.Construction.Primitives.Cylinder(1, 5).Value.Shape, global::Kerf.Construction.Primitives.Cylinder(1, 5).Value.Shape.Moved(at(2.2, 0, 0)), 0.2),
        };
        DistanceResult result = Measured(a, b);
        Assert.Equal(expected, result.Value, 9);
        Assert.InRange(result.Uncertainty, 0, 1e-6);
    }

    [Fact]
    public void A_ball_in_a_cup_is_proved_by_searching_its_skew_circles()
    {
        // The ball's seam (half a meridian circle) against the cup's rim circle are two skew circles, whose extrema OCCT
        // iterates to: right here, but not proved, so they are searched over both circles, which proves them to the
        // tolerance (decision 2853; it was the share, decision 2795 as amended)
        var at = (double x, double y, double z) => Placement.At(new Point3D(x, y, z));
        DistanceResult result = Measured(global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape.Moved(at(-5, -5, -10)) - global::Kerf.Construction.Primitives.Sphere(3).Value.Shape, global::Kerf.Construction.Primitives.Sphere(2.8).Value.Shape);
        Assert.Equal(0.2, result.Value, 9);
        // The tolerance, and the edges' proved gaps from their pcurves, which the pair's proof doesn't take in (decision
        // 2949): 1e-8 here, their proofs' sampling
        Assert.InRange(result.Uncertainty, 1e-7, 1e-6);
    }

    [Fact]
    public void A_distance_reached_all_along_a_curve_keeps_what_its_search_could_prove()
    {
        // A spline peg in its offset hole: reached all along the curve, settled to a thousandth of the gap (decision 2721)
        // and tightened only as far as its budget goes (decision 2854): about a third of the share
        Edge profile = new Spline([new Point3D(0, 0, 0), new Point3D(6, -1, 0), new Point3D(9, 4, 0), new Point3D(4, 8, 0), new Point3D(-1, 5, 0)], periodic: true).Edge;
        Wire wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([profile]).Value;
        var outer = (Wire)wire.Offset2D(0.2).AsShape();
        Shape peg = ((Solid)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromWire(wire).Value, new Vector3D(0, 0, 14)).Value.Shape).Moved(Placement.At(new Point3D(0, 0, -2)));
        Shape hole = ((Solid)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromWire(outer).Value, new Vector3D(0, 0, 12)).Value.Shape).Moved(Placement.At(new Point3D(0, 0, -1)));
        Shape block = global::Kerf.Construction.Primitives.Box(20, 20, 10).Value.Shape.Moved(Placement.At(new Point3D(-5, -5, 0))) - hole;
        DistanceResult result = Measured(block, peg);
        Assert.Equal(0.2, result.Value, 6);
        // What was proved, and the edges' proved gaps from their pcurves (decision 2949): 1.3e-7 here, the offset's
        // approximation
        Assert.InRange(result.Uncertainty, 1e-5, 0.2e-3 * (1 + 1e-9) + 2e-7);
    }
}
