// Two rounds that meet at a corner and touch the upright edge there at heights a little apart (kernel decision 86501,
// placeholder). A gap of 10 to about 30 times the fit tolerance was refused, or built with a face too many.
namespace Kerf.Modeling.Tests;

using Kerf.Fillets;
using Kerf.Modeling;

public class FilletCornerGapTests
{
    private const double Half = 5;

    // A 10 mm square block whose top is z = 10 + 0.2 (x-5) + (0.2 + tilt) (y-5) - 0.01 (x-5)^2 - 0.01 (y-5)^2: with no tilt the
    // corner at (5, 5) is symmetric and its two rounds touch the upright edge at one height; with a tilt they are about
    // tilt x radius apart. The sides are extrusions of the top's outline, or planes
    internal static Part Block(double tilt, bool flatSides)
    {
        double[] x = [-Half, 0, Half], xx = [Half * Half, -Half * Half, Half * Half]; // the blossoms of x and x^2
        var poles = new Point3D[9];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                double Fall(int k) => 0.01 * (xx[k] - 2 * Half * x[k] + Half * Half);
                poles[3 * i + j] = new(x[i], x[j], 10 + 0.2 * (x[i] - Half) + (0.2 + tilt) * (x[j] - Half) - Fall(i) - Fall(j));
            }
        }
        var top = new global::Kerf.Engine.Construction.Api.MakeFace(new BezierSurface(new Grid<Point3D>(poles, 3, 3)), 1e-7).Face();
        Part prism = Extrude((Sketch)top, 10, new ModelExtrudeOptions { Direction = new Vector3D(0, 0, -1) }).Value;
        return flatSides ? prism.Intersect(new Box(8, 8, 60)).Value : prism;
    }

    internal static Result<ShapeWithHistory<global::Kerf.Topology.Shape>> Round(Part block, double radius, double tolerance, bool flatSides)
    {
        double half = flatSides ? 4 : Half;
        var edges = block.Edges().Where(e => e.PositionAt(0.5) is var c && c.Z > 5
            && ((Math.Abs(c.X - half) < 1e-6 && Math.Abs(c.Y) < 2) || (Math.Abs(c.Y - half) < 1e-6 && Math.Abs(c.X) < 2))).ToList();
        Assert.Equal(2, edges.Count);
        return FilletOperations.Fillet((global::Kerf.Topology.Shape)block, edges.Select(e => new EdgeFillet((global::Kerf.Topology.Edge)e, radius)),
                                       new FilletOptions { Tolerances = new FilletTolerances { Approximation3D = tolerance } });
    }

    [Fact(Skip = "Fails until the corner is mended (step 1 of lane FCR: the reproduction)")]
    public void A_gap_a_little_over_ten_tolerances_builds_its_corner()
    {
        var made = Round(Block(12e-6, flatSides: false), 1, 1e-6, flatSides: false);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(8, new Part(made.Value.Shape).Faces().Count);
    }
}
