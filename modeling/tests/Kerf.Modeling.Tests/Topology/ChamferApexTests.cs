using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Chamfers at their limit where their faces meet at a point or a line (unit 18C): a box's every edge, its top loop, two or three
/// edges at a corner, a prism's top. Built, valid, of the volume the geometry gives, the same within the tolerance either way, and
/// refused past the limit.
/// </summary>
public class ChamferApexTests
{
    // A square pyramid of side 10 and height 6, from its faces
    internal static Part Pyramid()
    {
        Point3D[] points = [new(-5, -5, 0), new(5, -5, 0), new(5, 5, 0), new(-5, 5, 0), new(0, 0, 6)];
        int[][] faces = [[0, 3, 2, 1], [0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]];
        var polygons = faces.Select(f => (new Plane3D(points[f[0]], new Direction3D(new Vector3D(points[f[0]], points[f[1]]).Cross(new Vector3D(points[f[0]], points[f[2]])))), f));
        Kerf.Topology.Shape solid = Kerf.Topology.Solid.FromShells([Kerf.Topology.Shell.FromPolygons(points, polygons).Value]).Value;
        return new Part(solid);
    }

    private static ShapeList<Edge> TopLoop(Part part) => part.Faces().OrderBy(f => f.Center().Z).Last().Edges();

    private static void AtAndAbout(Part part, IEnumerable<Edge> edges, double limit, double volume, int faces)
    {
        Edge[] own = [.. edges];
        foreach (double length in new[] { limit - 1e-9, limit, limit + 1e-9 })
        {
            Result<Part> made = Chamfer(part, own, length);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(made.Value.IsValid);
            Assert.Equal(volume, made.Value.Volume, 1e-6);
            Assert.Equal(faces, made.Value.Faces().Count);
        }
        Assert.Equal(limit, part.FindMaximumChamferDistance(own).Value, 1e-9);
        Result<Part> past = Chamfer(part, own, limit + 0.01);
        Assert.True(past.IsFailure);
        Assert.False(past.TryGetInvalid(out _));
        Assert.Equal(ModelingDiagnostics.ChamferFailed, past.Error!.Code);
        Assert.Contains("too large", past.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_cubes_every_edge_at_half_its_side_is_an_octahedron()
    {
        // About the cube's centre each edge's plane is |x| + |y| <= 10 - 5 and each corner's |x| + |y| + |z| <= 15 - 2 * 5: the
        // octahedron of the faces' centres, 4/3 * 5^3, its faces the corners' triangles
        var cube = new Box(10, 10, 10);
        AtAndAbout(cube, cube.Edges(), 5, 4.0 / 3 * 125, 8);
    }

    [Fact]
    public void A_cubes_top_loop_at_half_its_side_is_a_pyramid_on_a_box()
    {
        // The top closes to its centre: the 10 by 10 by 5 box below, and the pyramid of height 5 on it
        var cube = new Box(10, 10, 10);
        AtAndAbout(cube, TopLoop(cube), 5, 500 + 100 * 5 / 3.0, 9);
    }

    [Fact]
    public void Two_or_three_edges_at_a_cubes_corner_at_its_side()
    {
        // Three: the corner's plane x + y + z <= 10 from the far corner leaves the tetrahedron, 1000 / 6. Two: x + y <= 10 and
        // x + z <= 10, the integral of (10 - x)^2, 1000 / 3
        var cube = new Box(10, 10, 10);
        Vertex corner = cube.Vertices().OrderBy(v => v.X + v.Y + v.Z).Last();
        Edge[] three = [.. cube.Edges().Where(e => e.Vertices().Any(v => v.IsSame(corner)))];
        AtAndAbout(cube, three, 10, 1000 / 6.0, 4);
        AtAndAbout(cube, three.Take(2), 10, 1000 / 3.0, 5);
    }

    [Fact]
    public void A_box_whose_sides_differ_closes_its_top_to_a_ridge()
    {
        // 20 by 10 by 6, its top loop at 5: a slab 1 high under a hip roof, b^2 / 4 (a - b / 3); every edge at 3, by sections
        var box = new Box(20, 10, 6);
        AtAndAbout(box, TopLoop(box), 5, 200 + 25 * (20 - 10 / 3.0), 9);
        AtAndAbout(box, box.Edges(), 3, 8 * (150 - 15 * 9 / 2.0 + 9 - 27 / 6.0), 18);
    }

    [Fact]
    public void A_hexagonal_prisms_top_closes_at_its_apothem_not_at_its_sides_height()
    {
        // The regular hexagon of radius 5 has an apothem of 2.5 sqrt(3): the top closes to its centre there, a hexagonal pyramid on the
        // rest. Its sides are 8 high, which is what the limit said before, and past the apothem nothing is the chamfer asked
        Part hex = Extrude(new RegularPolygon(5, 6), 8).Value;
        ShapeList<Edge> top = TopLoop(hex);
        double apothem = 2.5 * Math.Sqrt(3), area = 37.5 * Math.Sqrt(3);
        Assert.Equal(4.330127019, hex.Shape.ChamferDistanceBound(top).Value?.Value);
        AtAndAbout(hex, top, 4.330127019, area * (8 - apothem) + area * apothem / 3, 13);
        Assert.Equal("The chamfer with a length of 6 is too large for these 6 edges: the most that fits is 4.330127019, where its edge on a face beside "
                     + "them closes to a point.", Chamfer(hex, top, 6).Error!.Message);
    }

    [Fact]
    public void A_triangular_prisms_top_closes_at_its_inradius()
    {
        Part prism = Extrude(new Polygon([new(0, 0, 0), new(10, 0, 0), new(2, 8, 0)]), 6).Value;
        double r = 80 / (10 + Math.Sqrt(128) + Math.Sqrt(68));
        AtAndAbout(prism, TopLoop(prism), Math.Round(r, 9), 40 * (6 - r) + 40 * r / 3, 7);
    }

    [Fact]
    public void A_pyramids_base_closes_to_its_centre()
    {
        // The square pyramid's base at 5: each chamfer's plane rises from the base's centre line at cot(t / 2), t its sides' slope, and
        // what's left is a square double pyramid (the limit sweep's expectation, worked out there)
        Part pyramid = Pyramid();
        ShapeList<Edge> foot = pyramid.Faces().OrderBy(f => f.Center().Z).First().Edges();
        double c = 5 / Math.Sqrt(61), s = 6 / Math.Sqrt(61), k1 = s / (1 - c), k2 = 1.2, zc = 5 * s;
        double volume = 4 * (zc * zc * zc / (3 * k1 * k1) + Math.Pow(6 - zc, 3) / (3 * k2 * k2));
        AtAndAbout(pyramid, foot, 5, volume, 8);
    }

    // Unit 19E: corners of three that aren't square, filled as ChFi3d fills them below the limit. No volume is derived here: each is held
    // to ChFi3d's own results below the limit, carried on to it by the quadratic through three lengths short of it, as the limit sweep
    // checks, and must be valid, the same within the tolerance either way, of the faces expected, and refused past the limit
    private static void CarriesOn(Part part, IEnumerable<Edge> edges, double limit, int faces)
    {
        Edge[] own = [.. edges];
        double[] below = [.. new[] { 1e-2, 5e-3, 1e-3 }.Select(h => Chamfer(part, own, limit - h).Value.Volume)];
        double carried = below[0] * (5e-3 * 1e-3) / ((-1e-2 + 5e-3) * (-1e-2 + 1e-3)) + below[1] * (1e-2 * 1e-3) / ((-5e-3 + 1e-2) * (-5e-3 + 1e-3))
                         + below[2] * (1e-2 * 5e-3) / ((-1e-3 + 1e-2) * (-1e-3 + 5e-3));
        Assert.Equal(carried, Chamfer(part, own, limit).Value.Volume, 1e-5);
        AtAndAbout(part, own, limit, Chamfer(part, own, limit).Value.Volume, faces);
    }

    private static Edge[] AtCorner(Part part)
    {
        Vertex corner = part.Vertices().OrderBy(v => v.X + v.Y + v.Z).Last();
        return [.. part.Edges().Where(e => e.Vertices().Any(v => v.IsSame(corner)))];
    }

    [Fact]
    public void A_hexagonal_or_pentagonal_prisms_corner_of_three_is_filled_by_a_plane_at_the_limit()
    {
        // Its upright edge is ChFi3d's pivot, across from the top's wider angle, and the fill between the top edges' ends is a plane:
        // the corner at its upright edge's limit, the side faces' width, and every edge at half that
        Part hex = Extrude(new RegularPolygon(5, 6), 8).Value;
        CarriesOn(hex, AtCorner(hex), 5, 10);
        CarriesOn(hex, hex.Edges(), 2.5, 20);
        Part pentagon = Extrude(new RegularPolygon(5, 5), 8).Value;
        CarriesOn(pentagon, AtCorner(pentagon), 5.877852523, 9);
        CarriesOn(pentagon, pentagon.Edges(), 2.938926261, 27);
    }

    [Fact]
    public void A_pyramids_or_tapered_boxs_corner_of_three_is_filled_by_a_plane_at_the_limit()
    {
        // The pyramid's base corner: its sloping edge is the pivot, across from the base's square corner. The tapered box's top corner:
        // its two top edges tie as the pivot, and either way the fill is the triangle of the points where the contacts meet
        Part pyramid = Pyramid();
        CarriesOn(pyramid, pyramid.Edges().Where(e => e.Vertices().Any(v => Math.Abs(v.X - 5) < 1e-9 && Math.Abs(v.Y - 5) < 1e-9 && Math.Abs(v.Z) < 1e-9)), 4.05230065, 7);
        Part tapered = Extrude(new Rectangle(12, 10), 6, new ModelExtrudeOptions { Taper = Angle.FromDegrees(Math.Atan(2.0 / 6) * 180 / Math.PI) }).Value;
        CarriesOn(tapered, AtCorner(tapered), 6, 9);
        CarriesOn(tapered, tapered.Edges(), 3, 25);
    }

    [Fact]
    public void A_corner_of_three_that_ChFi3d_fills_with_a_surface_still_fails_at_the_limit()
    {
        // The acute triangular prism's corner: its two side faces tie as the widest, and the fill isn't a plane
        Part prism = Extrude(new Polygon([new(0, 0, 0), new(10, 0, 0), new(2, 8, 0)]), 6).Value;
        Result<Part> made = Chamfer(prism, AtCorner(prism), 4.08999633);
        Assert.True(made.IsFailure);
        Assert.False(made.TryGetInvalid(out _));
        Assert.Contains("this case can't be built yet", made.Error!.Message, StringComparison.Ordinal);
    }
}
