using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Fillets on spline outlines past their tightest curvature (the kernel's decisions 6101 to 6104; review 1's finding 3 of lane
/// U4): a rounded rectangle whose corners are splines through five points of a circle of radius 5, as the review built it,
/// whose least radius of curvature is 1.7569 (near its ends, where the interpolation's tangents are short). OCCT built its top
/// loop valid and 0.80 to 13.4 mm³ low from 1.1 times that up, FilletLimit said 20 (the face's width) and MaxFillet hadn't
/// finished in 15 minutes, each try past the bend taking ChFi3d from seconds to minutes.
/// </summary>
public class FilletSplineBendTests
{
    // The review's least radius, by 20,000 samples of each corner (never below the true one), and the kernel's to nine places
    private const double Least = 1.756903081;

    private static Curve Corner(double cx, double cy, double a0, double rho = 5)
    {
        var points = Enumerable.Range(0, 5).Select(i => { double t = (a0 + 90.0 * i / 4) * Math.PI / 180; return new Point3D(cx + rho * Math.Cos(t), cy + rho * Math.Sin(t), 0); }).ToList();
        double t0 = a0 * Math.PI / 180, t1 = (a0 + 90) * Math.PI / 180;
        return new Spline(points, [new Vector3D(-Math.Sin(t0), Math.Cos(t0), 0), new Vector3D(-Math.Sin(t1), Math.Cos(t1), 0)]);
    }

    private static Sketch Outline(double rho = 5, double x = 20, double y = 15)
    {
        Curve[] curves =
        [
            new Line(new Point3D(-x + rho, -y, 0), new Point3D(x - rho, -y, 0)), Corner(x - rho, -y + rho, -90, rho),
            new Line(new Point3D(x, -y + rho, 0), new Point3D(x, y - rho, 0)), Corner(x - rho, y - rho, 0, rho),
            new Line(new Point3D(x - rho, y, 0), new Point3D(-x + rho, y, 0)), Corner(-x + rho, y - rho, 90, rho),
            new Line(new Point3D(-x, y - rho, 0), new Point3D(-x, -y + rho, 0)), Corner(-x + rho, -y + rho, 180, rho),
        ];
        return MakeFace(curves).Value;
    }

    private static readonly Part Plate = Extrude(Outline(), 20).Value;

    private static Edge[] TopAt(Part part, double z) =>
        [.. part.Edges().Where(e => Math.Abs(e.StartPoint().Z - z) < 1e-7 && Math.Abs(e.EndPoint().Z - z) < 1e-7)];

    // The top loop filleted r, by Pappus: the section r²(1 - π/4) swept round the convex outline, its centroid r(10 - 3π)/(12 - 3π)
    // in from it, along the perimeter less 2π times that
    private static double Pappus(Part part, double r)
    {
        double perimeter = TopAt(part, 20).Sum(e => e.Length);
        double section = r * r * (1 - Math.PI / 4), centroid = r * (10 - 3 * Math.PI) / (12 - 3 * Math.PI);
        return part.Volume - section * (perimeter - 2 * Math.PI * centroid);
    }

    [Fact]
    public void FilletLimit_and_MaxFillet_give_the_least_radius_of_curvature()
    {
        Edge seed = TopAt(Plate, 20)[0];
        Assert.Equal(Least, Plate.Shape.FilletLimit([seed])!.Value, 1e-12);
        // Its first try, at the limit, builds; before, every try past the bend reached ChFi3d
        Result<double> most = Plate.MaxFillet([seed], 1e-3);
        Assert.True(most.IsSuccess, most.Error?.Message);
        Assert.Equal(Least, most.Value, 1e-12);
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(0.99)]
    [InlineData(1.0)]
    public void Within_the_least_radius_the_top_loop_is_right(double share)
    {
        double r = share * Least;
        Result<Part> made = Fillet(Plate, TopAt(Plate, 20)[0], r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Pappus(Plate, r), made.Value.Volume, 1e-5);
    }

    [Theory]
    [InlineData(1.001)]
    [InlineData(1.1)]
    [InlineData(2.8)]
    public void Past_it_the_fillet_is_refused_with_the_most_that_fits(double share)
    {
        Result<Part> made = Fillet(Plate, TopAt(Plate, 20)[0], share * Least);
        Assert.True(made.IsFailure);
        Assert.Contains("the most that fits is 1.756903081", made.Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void After_a_STEP_round_trip_the_limit_is_the_same()
    {
        string path = Path.Combine(Path.GetTempPath(), $"kerf-spline-bend-{Guid.NewGuid():N}.step");
        try
        {
            Assert.True(Exporters3D.ExportStep(Plate, path).IsSuccess);
            var back = new Part(Importers.ImportStep(path).Value.Shape);
            Edge seed = TopAt(back, 20)[0];
            Assert.Equal(Least, back.Shape.FilletLimit([seed])!.Value, 1e-9);
            Assert.True(Fillet(back, seed, 1.1 * Least).IsFailure);
            Assert.True(Fillet(back, seed, 0.99 * Least).IsSuccess);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void A_tapered_spline_plate_is_judged_by_its_ruled_sides()
    {
        // The sides are ruled B-splines at 5°: the top's corners have a least radius of 0.882, the corner's rate tan(42.5°), so
        // the ball's contact closes at 0.882/0.9163 = 0.9625 (decision 6103, where the ball touches the side)
        Part tapered = Extrude(Outline(), 10, new ExtrudeOptions { Taper = 5 }).Value;
        Edge seed = TopAt(tapered, 10)[0];
        double limit = tapered.Shape.FilletLimit([seed])!.Value;
        Assert.InRange(limit, 0.9625, 0.96254);
        Assert.True(Fillet(tapered, seed, 0.9 * limit).IsSuccess);
        Assert.True(Fillet(tapered, seed, 1.01 * limit).IsFailure);
    }

    [Fact]
    public void Every_edge_of_the_plate_takes_a_fillet_within_its_curvature()
    {
        // No false refusal of the ordinary case
        Result<Part> made = Fillet(Plate, Plate.Edges(), 1);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_loft_is_judged_where_the_ball_touches_its_side(bool ruled)
    {
        // The outline lofted to the same scaled 0.8, 10 above: the side curves more tightly where the ball touches it than at
        // the edge, so the limit, 1.4871, is well below ρ/k at the edge (2.06). Below it the probes found the fillet a true
        // rolling ball to 2.3e-6; ChFi3d at 1.01 times it made an invalid solid, at 1.1 one 0.031 off as a ball. A first form of
        // the judge said 1.723, and 1.55 built wrong with the check on
        Sketch top = Outline(4, 16, 12);
        Part loft = Loft(new IShape[] { Outline(), top.Moved(new Location(new Vector3D(0, 0, 10))) }, ruled).Value;
        Edge seed = TopAt(loft, 10)[0];
        double limit = loft.Shape.FilletLimit([seed])!.Value;
        Assert.InRange(limit, 1.4870, 1.4872);
        Assert.True(Fillet(loft, seed, 0.99 * limit).IsSuccess);
        Assert.True(Fillet(loft, seed, 1.01 * limit).IsFailure);
        Assert.True(Fillet(loft, seed, 1.55).IsFailure);
    }
}
