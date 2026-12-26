using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Fillets and chamfers at their limits on prisms whose faces don't meet at right angles, through the public operations (unit 18D):
/// the limit sweep's hexagonal and triangular prisms, which failed at their limits, or said a limit that wasn't one. Each answer is
/// the geometry's, worked out here from the polygon.
/// </summary>
public class AngledPrismLimitTests
{
    private static Part Prism(double height, params (double X, double Y)[] points) =>
        Extrude(new Polygon(points.Select(p => new Point3D(p.X, p.Y, 0))), height).Value;

    private static ShapeList<Edge> TopLoop(Part part) => part.Edges().GroupBy(Axis3D.ZAxis).Last();

    private static Edge TopEdge(Part part, double x, double y) =>
        TopLoop(part).OrderBy(e => Math.Pow(e.Center().X - x, 2) + Math.Pow(e.Center().Y - y, 2)).First();

    private static void Same(Result<Part> made, double volume)
    {
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.IsValid);
        Assert.Equal(volume, made.Value.Volume, 1e-6 * volume);
    }

    private static void Refused(Result<Part> made, string most)
    {
        Assert.True(made.IsFailure);
        Assert.False(made.TryGetInvalid(out _));
        Assert.Contains($"the most that fits is {most}, ", made.Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_hexagonal_prisms_top_at_its_apothem()
    {
        // The top shrinks to its centre at the apothem, 4.330127019, not the sides' 8: the roof is two thirds of the top's area by it
        Part hex = Extrude(new RegularPolygon(5, 6), 8).Value;
        double apothem = 2.5 * Math.Sqrt(3), area = 37.5 * Math.Sqrt(3);
        foreach (double r in new[] { 4.330127019, 4.330127019 - 1e-9, 4.330127019 + 1e-9 })
        {
            Same(Fillet(hex, TopLoop(hex), r), area * (8 - apothem / 3));
        }

        // ChFi3d built 4.4, with no top left for a fillet to be tangent to; it's refused now, as 8 was
        Refused(Fillet(hex, TopLoop(hex), 4.4), "4.330127019");
        Refused(Fillet(hex, TopLoop(hex), 8), "4.330127019");
        Assert.Equal(4.330127019, hex.FindMaximumFilletRadius(TopLoop(hex)).Value, 1e-9);
    }

    [Fact]
    public void A_triangular_prisms_edges_all_round_to_a_capsule()
    {
        // The acute triangle (0, 0), (10, 0), (2, 8), 6 high: its inradius, 80 over its perimeter, rounds its sides to one cylinder
        Part prism = Prism(6, (0, 0), (10, 0), (2, 8));
        double r = 80 / (10 + Math.Sqrt(68) + Math.Sqrt(128));
        Same(Fillet(prism, prism.Edges(), Math.Round(r, 9)), Math.PI * r * r * (6 - 2 * r) + 4 * Math.PI * r * r * r / 3);
        Refused(Fillet(prism, prism.Edges(), r + 1e-6), Math.Round(r, 9).ToString("G12", System.Globalization.CultureInfo.InvariantCulture));
    }

    [Fact]
    public void One_top_edge_of_the_obtuse_triangle_at_its_height_fillet_and_chamfer()
    {
        // (0, 0), (10, 0), (14, 4), 6 high: the top's far corner is 4 from the edge on y = 0, and the chord along it 10 - 2.5 w at depth
        // w. The fillet takes 2.5 times the integral of u (4 - sqrt(16 - u^2)), 80 / 3; the chamfer the integral of (4 - w)(10 - 2.5 w)
        Part prism = Prism(6, (0, 0), (10, 0), (14, 4));
        Edge edge = TopEdge(prism, 5, 0);
        Same(Fillet(prism, [edge], 4), 120 - 80.0 / 3);
        Same(Chamfer(prism, [edge], 4), 120 - 160.0 / 3);
        Refused(Fillet(prism, [edge], 4.5), "4");
        Refused(Chamfer(prism, [edge], 4.5), "4");
    }

    [Fact]
    public void One_top_edge_of_the_acute_triangle_chamfered_down_its_whole_side()
    {
        // The side is 6 high and the top 8 deep there: the chord along y = 0 is 10 - 1.25 w, so 240 less the integral of (6 - w) by it
        Part prism = Prism(6, (0, 0), (10, 0), (2, 8));
        Same(Chamfer(prism, [TopEdge(prism, 5, 0)], 6), 105);
        Same(Chamfer(prism, [TopEdge(prism, 5, 0)], 6 - 1e-9), 105);
    }

    [Fact]
    public void An_upright_and_a_top_edge_at_a_hexagons_corner_past_where_OCCTs_corner_goes_wrong()
    {
        // From 4.33 OCCT's corner left more at a longer length (436.03 at 4.4 after 418.53 at 4.3): the chamfer is built from its
        // planes now, what the two edges' own have in common, falling as it should; and the fillet as what its two rounds have in common
        Part hex = Extrude(new RegularPolygon(5, 6), 8).Value;
        var corner = hex.Vertices().OrderBy(v => v.X + v.Y + v.Z).Last();
        var at = hex.Edges().Where(e => e.Vertices().Any(w => w.IsSame(corner))).ToList();
        List<Edge> edges = [at.First(e => Math.Abs(e.TangentAt(0.5).Z) > 0.5), at.First(e => Math.Abs(e.TangentAt(0.5).Z) < 0.5)];
        Same(Chamfer(hex, edges, 4.3), 418.527040);
        Same(Chamfer(hex, edges, 4.4), 413.994452);
        Same(Chamfer(hex, edges, 4.9), 390.084221);

        // The fillet's volumes by one integral over the distance in from the top edge: the kernel's FilletAngledLimitTests has the formula
        Same(Fillet(hex, edges, 4.3), 490.006396);
        Same(Fillet(hex, edges, 4.4), 488.568960);
        Same(Fillet(hex, edges, 4.9), 480.839649);
    }
}
