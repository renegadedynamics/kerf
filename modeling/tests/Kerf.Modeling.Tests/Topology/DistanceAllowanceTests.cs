// Kernel decision 11305: a distance's Allowance is what the method that settled it proves. It was flat, the deflection or a
// thousandth of the value, so a Ø5.6 pin in a Ø6 hole, exactly 0.2 by construction, read as 0.2 give or take 0.0002, and
// Swarf, treating a gap within the allowance of its threshold as undecided, called it borderline. Closed forms give the
// model's tolerance; a search, what its bounds proved (decisions 11901 to 11903).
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
        var at = (double x, double y, double z) => new Location(new Point3D(x, y, z));
        (Shape a, Shape b, double expected) = name switch
        {
            "pin in a hole" => ((Shape)(Solid.MakeBox(20, 20, 10).Moved(at(-10, -10, 0)) - Solid.MakeCylinder(3, 12).Moved(at(0, 0, -1))),
                                (Shape)Solid.MakeCylinder(2.8, 14).Moved(at(0, 0, -2)), 0.2),
            "cubes" => (Solid.MakeBox(10, 10, 10), Solid.MakeBox(10, 10, 10).Moved(at(10.2, 0, 0)), 0.2),
            "line and plane" => (Edge.MakeLine(new Point3D(0, 0, 3), new Point3D(5, 2, 3)), Face.MakeRect(10, 10), 3.0),
            "sphere and plane" => (Solid.MakeSphere(2).Moved(at(1, 1, 2.2)), Face.MakeRect(10, 10), 0.2),
            _ => (Solid.MakeCylinder(1, 5), Solid.MakeCylinder(1, 5).Moved(at(2.2, 0, 0)), 0.2),
        };
        DistanceResult result = Measured(a, b);
        Assert.Equal(expected, result.Value, 9);
        Assert.InRange(result.Allowance, 0, 1e-6);
    }

    [Fact]
    public void A_ball_in_a_cup_is_proved_by_searching_its_skew_circles()
    {
        // The ball's seam (half a meridian circle) against the cup's rim circle are two skew circles, whose extrema OCCT
        // iterates to: right here, but not proved, so they are searched over both circles, which proves them to the
        // tolerance (decision 11902; it was the share, decision 11305 as amended)
        var at = (double x, double y, double z) => new Location(new Point3D(x, y, z));
        DistanceResult result = Measured(Solid.MakeBox(10, 10, 10).Moved(at(-5, -5, -10)) - Solid.MakeSphere(3), Solid.MakeSphere(2.8));
        Assert.Equal(0.2, result.Value, 9);
        // The tolerance, and the edges' proved gaps from their pcurves, which the pair's proof doesn't take in (decision
        // 11601): 1e-8 here, their proofs' sampling
        Assert.InRange(result.Allowance, 1e-7, 1e-6);
    }

    [Fact]
    public void A_distance_reached_all_along_a_curve_keeps_what_its_search_could_prove()
    {
        // A spline peg in its offset hole: reached all along the curve, settled to a thousandth of the gap (decision 10703)
        // and tightened only as far as its budget goes (decision 11903): about a third of the share
        Edge profile = Edge.MakeSpline([new Point3D(0, 0, 0), new Point3D(6, -1, 0), new Point3D(9, 4, 0), new Point3D(4, 8, 0), new Point3D(-1, 5, 0)], periodic: true);
        Wire wire = Wire.Make([profile]);
        var outer = (Wire)wire.Offset2D(0.2).AsShape();
        Shape peg = Solid.Extrude(Face.Make(wire), new Vector3D(0, 0, 14)).Moved(new Location(new Point3D(0, 0, -2)));
        Shape hole = Solid.Extrude(Face.Make(outer), new Vector3D(0, 0, 12)).Moved(new Location(new Point3D(0, 0, -1)));
        Shape block = Solid.MakeBox(20, 20, 10).Moved(new Location(new Point3D(-5, -5, 0))) - hole;
        DistanceResult result = Measured(block, peg);
        Assert.Equal(0.2, result.Value, 6);
        // What was proved, and the edges' proved gaps from their pcurves (decision 11601): 1.3e-7 here, the offset's
        // approximation
        Assert.InRange(result.Allowance, 1e-5, 0.2e-3 * (1 + 1e-9) + 2e-7);
    }
}
