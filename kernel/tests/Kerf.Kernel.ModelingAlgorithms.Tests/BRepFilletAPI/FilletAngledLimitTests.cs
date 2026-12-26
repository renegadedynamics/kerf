// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Fillets and chamfers at their limits on prisms whose faces don't meet at right angles (unit 18D): a hexagonal prism and an acute
/// and an obtuse triangular one. A face that's a convex polygon (a triangle's or a hexagon's top) is used up when the contact lines of
/// the edges on it leave nothing of it, which the limit now says; at the limit each is built, and checked here apart from how it's
/// built: by closed forms from the polygon, or the section's integral along the edge, and the band either side of it gives the same.
/// </summary>
public class FilletAngledLimitTests
{
    private static readonly MassOptions Precise = new() { Tolerance = 1e-12 };

    private static readonly (double X, double Y)[] Hexagon = [.. Enumerable.Range(0, 6).Select(k => (5 * Math.Cos(k * Math.PI / 3), 5 * Math.Sin(k * Math.PI / 3)))];

    private static readonly (double X, double Y)[] Acute = [(0, 0), (10, 0), (2, 8)];

    private static readonly (double X, double Y)[] Obtuse = [(0, 0), (10, 0), (14, 4)];

    private static Shape Prism(double height, (double X, double Y)[] points)
    {
        var polygon = new MakePolygon();
        foreach ((double x, double y) in points)
        {
            polygon.Add(new Point3D(x, y, 0));
        }
        polygon.Close();
        return new ApiMakePrism(new MakeFace(polygon.Wire()).Shape(), new Vector3D(0, 0, height)).Shape();
    }

    private static bool Upright(Edge e) => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[^1].Point.Z) > 1e-9;

    private static Edge[] TopLoop(Shape shape, double height) => [.. shape.AllEdges().Where(e => !Upright(e) && e.AllVertices().All(v => Math.Abs(v.Point.Z - height) < 1e-9))];

    // The top edge from one point of the polygon to the next
    private static Edge TopEdge(Shape shape, double height, (double X, double Y) a, (double X, double Y) b) =>
        TopLoop(shape, height).First(e => e.AllVertices().All(v => (Math.Abs(v.Point.X - a.X) < 1e-9 && Math.Abs(v.Point.Y - a.Y) < 1e-9)
                                                                    || (Math.Abs(v.Point.X - b.X) < 1e-9 && Math.Abs(v.Point.Y - b.Y) < 1e-9)));

    // The three edges at the top corner over a point of the polygon
    private static Edge[] AtCorner(Shape shape, double height, (double X, double Y) at) =>
        [.. shape.AllEdges().Where(e => e.AllVertices().Any(v => Math.Abs(v.Point.X - at.X) < 1e-9 && Math.Abs(v.Point.Y - at.Y) < 1e-9 && Math.Abs(v.Point.Z - height) < 1e-9))];

    private static double Area((double X, double Y)[] p) => Enumerable.Range(0, p.Length).Sum(i => p[i].X * p[(i + 1) % p.Length].Y - p[(i + 1) % p.Length].X * p[i].Y) / 2;

    private static double Perimeter((double X, double Y)[] p) =>
        Enumerable.Range(0, p.Length).Sum(i => Math.Sqrt(Math.Pow(p[(i + 1) % p.Length].X - p[i].X, 2) + Math.Pow(p[(i + 1) % p.Length].Y - p[i].Y, 2)));

    // Each of these polygons has a circle inside it touching every side (any triangle, a regular hexagon), of radius 2A / P
    private static double Inradius((double X, double Y)[] p) => 2 * Area(p) / Perimeter(p);

    // The polygon's chord along an edge at depth w in from it
    private static double Chord((double X, double Y)[] p, (double X, double Y) a, (double X, double Y) b, double w)
    {
        double l = Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y)), ux = (b.X - a.X) / l, uy = (b.Y - a.Y) / l;
        double cx = p.Average(q => q.X), cy = p.Average(q => q.Y);
        double nx = -uy, ny = ux;
        if ((cx - a.X) * nx + (cy - a.Y) * ny < 0)
        {
            (nx, ny) = (-nx, -ny);
        }
        double lo = double.MaxValue, hi = double.MinValue;
        for (int i = 0; i < p.Length; i++)
        {
            (double X, double Y) s = p[i], e = p[(i + 1) % p.Length];
            double ws = (s.X - a.X) * nx + (s.Y - a.Y) * ny, we = (e.X - a.X) * nx + (e.Y - a.Y) * ny;
            if ((ws - w) * (we - w) > 0 || ws == we)
            {
                continue;
            }
            double t = (w - ws) / (we - ws), along = (s.X + t * (e.X - s.X) - a.X) * ux + (s.Y + t * (e.Y - s.Y) - a.Y) * uy;
            (lo, hi) = (Math.Min(lo, along), Math.Max(hi, along));
        }
        return hi > lo ? hi - lo : 0;
    }

    // What a fillet of r (or a chamfer of r) on one top edge of a prism with upright sides takes: the section's height at depth w into
    // the top, times the chord there. For the fillet in the angle w = r (1 - cos phi), where it's smooth; Gauss-Legendre between the
    // depths of the polygon's vertices, where the chord bends
    private static double TakenFromTopEdge((double X, double Y)[] p, (double X, double Y) a, (double X, double Y) b, double r, bool chamfer)
    {
        double[] x = [-0.9739065285171717, -0.8650633666889845, -0.6794095682990244, -0.4333953941292472, -0.1488743389816312, 0.1488743389816312, 0.4333953941292472, 0.6794095682990244, 0.8650633666889845, 0.9739065285171717];
        double[] w = [0.0666713443086881, 0.1494513491505806, 0.2190863625159820, 0.2692667193099963, 0.2955242247147529, 0.2955242247147529, 0.2692667193099963, 0.2190863625159820, 0.1494513491505806, 0.0666713443086881];
        double l = Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y));
        double nx = -(b.Y - a.Y) / l, ny = (b.X - a.X) / l, cx = p.Average(q => q.X), cy = p.Average(q => q.Y);
        double side = (cx - a.X) * nx + (cy - a.Y) * ny < 0 ? -1 : 1;
        List<double> breaks = [.. p.Select(q => side * ((q.X - a.X) * nx + (q.Y - a.Y) * ny)).Where(d => d > 0 && d < r).Append(0).Append(r).Distinct().Order()];
        double taken = 0;
        for (int k = 0; k + 1 < breaks.Count; k++)
        {
            double from = chamfer ? breaks[k] : Math.Acos(1 - breaks[k] / r), to = chamfer ? breaks[k + 1] : Math.Acos(Math.Clamp(1 - breaks[k + 1] / r, -1, 1));
            for (int sub = 0; sub < 40; sub++)
            {
                double s0 = from + (to - from) * sub / 40, s1 = from + (to - from) * (sub + 1) / 40;
                for (int g = 0; g < 10; g++)
                {
                    double t = (s0 + s1) / 2 + (s1 - s0) / 2 * x[g];
                    taken += (s1 - s0) / 2 * w[g] * (chamfer ? (r - t) * Chord(p, a, b, t) : r * (1 - Math.Sin(t)) * Chord(p, a, b, r * (1 - Math.Cos(t))) * r * Math.Sin(t));
                }
            }
        }
        return taken;
    }

    private static Shape Made(Result<ShapeWithHistory<Shape>> made, string what)
    {
        Assert.True(made.IsSuccess, $"{what}: {(made.IsFailure ? made.Error!.Message : "")}");
        Shape shape = made.Value.Shape;
        Assert.True(shape.Validate().IsValid, what + ": not valid");
        return shape;
    }

    private static void Refused(Result<ShapeWithHistory<Shape>> made, double limit, string what)
    {
        Assert.True(made.IsFailure, what + ": built past its limit");
        Assert.False(made.TryGetInvalid(out _), what);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.Contains($"the most that fits is {limit.ToString("G12", System.Globalization.CultureInfo.InvariantCulture)}, ", made.Error.Message, StringComparison.Ordinal);
    }

    // At the limit and a hair either side, the same answer, the geometry's; past the band, refused, saying the limit
    private static void AtTheLimit(Shape shape, Edge[] edges, double limit, double expected, bool chamfer, string what)
    {
        double stated = Math.Round(limit, 9);
        Result<ShapeWithHistory<Shape>> Make(double size) => chamfer ? shape.Chamfer(edges, size) : shape.Fillet(edges, size);
        foreach (double size in new[] { stated, stated - 1e-9, stated + 1e-9 })
        {
            Assert.Equal(expected, Made(Make(size), $"{what} at {size:R}").IntegrateVolume(Precise).Value, 1e-6 * expected);
        }
        foreach (double size in new[] { stated + 1e-6, stated + 0.01 })
        {
            Refused(Make(size), stated, $"{what} at {size:R}");
        }
        SizeBound? claimed = chamfer ? shape.ChamferDistanceBound(edges).Value : shape.FilletRadiusBound(edges).Value;
        Assert.NotNull(claimed);
        Assert.Equal(limit, claimed.Value.Value, 1e-9);
    }

    [Fact]
    public void A_hexagons_top_loop_is_used_up_at_its_apothem_not_the_sides_height()
    {
        // It said 8, the sides' height, and ChFi3d built 4.4 with no top face left, though no fillet fits tangent to it past 4.33
        Shape hex = Prism(8, Hexagon);
        double rho = Inradius(Hexagon);
        Assert.Equal(2.5 * Math.Sqrt(3), rho, 1e-12);
        AtTheLimit(hex, TopLoop(hex, 8), rho, Area(Hexagon) * (8 - rho / 3), chamfer: false, "hexagon's top");
        Refused(hex.Fillet(TopLoop(hex, 8), 4.4), Math.Round(rho, 9), "hexagon's top at 4.4");
    }

    [Theory]
    [InlineData("acute")]
    [InlineData("obtuse")]
    public void A_triangles_top_loop_goes_to_its_incircles_centre(string which)
    {
        // Each layer of the roof, t below where it starts, is the triangle offset by r - sqrt(r^2 - t^2): A (1 - t^2 / r^2) at r = rho
        (double X, double Y)[] triangle = which == "acute" ? Acute : Obtuse;
        Shape prism = Prism(6, triangle);
        double rho = Inradius(triangle);
        AtTheLimit(prism, TopLoop(prism, 6), rho, Area(triangle) * (6 - rho / 3), chamfer: false, which + " top");
    }

    [Theory]
    [InlineData("acute")]
    [InlineData("obtuse")]
    public void All_of_a_triangular_prisms_edges_make_a_capsule(string which)
    {
        // At the inradius the upright fillets make one cylinder and the corners' balls the ends: the Steiner formula on a line
        (double X, double Y)[] triangle = which == "acute" ? Acute : Obtuse;
        Shape prism = Prism(6, triangle);
        double r = Inradius(triangle);
        AtTheLimit(prism, [.. prism.AllEdges()], r, Math.PI * r * r * (6 - 2 * r) + 4 * Math.PI * r * r * r / 3, chamfer: false, which + " all");
    }

    [Fact]
    public void One_top_edge_of_the_obtuse_triangle_is_used_up_at_the_triangles_height()
    {
        // The top's far vertex is 4 from the edge, under the sides' 6: past 4 the contact misses the top, and ChFi3d failed from 4.2
        Shape prism = Prism(6, Obtuse);
        Edge edge = TopEdge(prism, 6, Obtuse[0], Obtuse[1]);
        AtTheLimit(prism, [edge], 4, 120 - 80.0 / 3, chamfer: false, "obtuse top edge");
        Assert.Equal(120 - 80.0 / 3, 120 - TakenFromTopEdge(Obtuse, Obtuse[0], Obtuse[1], 4, chamfer: false), 1e-9);
    }

    [Fact]
    public void One_top_edge_of_the_hexagon_runs_out_through_two_faces_at_each_end()
    {
        // At 8 the contact on the top is past the next side's far edge: each end of the fillet is on that side near the edge and on
        // the one past it further in
        Shape hex = Prism(8, Hexagon);
        Edge edge = TopEdge(hex, 8, Hexagon[0], Hexagon[1]);
        AtTheLimit(hex, [edge], 8, Area(Hexagon) * 8 - TakenFromTopEdge(Hexagon, Hexagon[0], Hexagon[1], 8, chamfer: false), chamfer: false, "hexagon's top edge");
    }

    [Theory]
    [InlineData("hexagon")]
    [InlineData("acute")]
    [InlineData("obtuse")]
    public void Three_edges_at_a_corner_build_at_the_limit_and_run_on_from_below_it(string which)
    {
        // The limit: the sides' height on the hexagon; on the acute triangle, the top used up at the foot of the corner's bisector,
        // 80 / (AB + AC) from both its edges (it said 4.669, where the upright's contact reaches the next upright); on the obtuse,
        // the upright's contact reaching the next upright, the shorter side over the cotangent of half the corner's angle
        (double X, double Y)[] polygon = which == "hexagon" ? Hexagon : which == "acute" ? Acute : Obtuse;
        double height = which == "hexagon" ? 8 : 6;
        (double X, double Y) at = which == "hexagon" ? Hexagon[1] : which == "acute" ? Acute[2] : Obtuse[2];
        double limit = which == "hexagon" ? 8 : which == "acute" ? 80 / (Math.Sqrt(68) + Math.Sqrt(128)) : Math.Sqrt(32) * Math.Tan(Math.Acos(72 / Math.Sqrt(212 * 32)) / 2);
        Shape prism = Prism(height, polygon);
        Edge[] edges = AtCorner(prism, height, at);
        Assert.Equal(3, edges.Length);

        // Below it ChFi3d builds, with a sphere at the corner: what's built at the limit carries on from those, within what a
        // quadratic through three radii below can say
        double[] below = [.. new[] { 1e-2, 5e-3, 1e-3 }.Select(d => Made(prism.Fillet(edges, limit - d), $"{which} at {limit - d}").IntegrateVolume(Precise).Value)];
        double extrapolated = below[0] * (5e-3 * 1e-3) / ((1e-2 - 5e-3) * (1e-2 - 1e-3)) - below[1] * (1e-2 * 1e-3) / ((1e-2 - 5e-3) * (5e-3 - 1e-3)) + below[2] * (1e-2 * 5e-3) / ((1e-2 - 1e-3) * (5e-3 - 1e-3));
        Shape made = Made(prism.Fillet(edges, Math.Round(limit, 9)), which);
        Assert.Equal(extrapolated, made.IntegrateVolume(Precise).Value, 1e-3);
        AtTheLimit(prism, edges, limit, made.IntegrateVolume(Precise).Value, chamfer: false, which + " corner");
    }

    [Theory]
    [InlineData("hexagon")]
    [InlineData("acute")]
    [InlineData("obtuse")]
    public void A_chamfer_on_one_top_edge_is_built_at_the_limit(string which)
    {
        // A plane cut on a convex solid: the triangle of the section along the chord, by the same integral. The acute triangle's sides
        // set its limit, 6; the obtuse triangle's top, 4; the hexagon's sides, 8
        (double X, double Y)[] polygon = which == "hexagon" ? Hexagon : which == "acute" ? Acute : Obtuse;
        double height = which == "hexagon" ? 8 : 6, limit = which == "obtuse" ? 4 : height;
        Shape prism = Prism(height, polygon);
        Edge edge = TopEdge(prism, height, polygon[0], polygon[1]);
        double expected = Area(polygon) * height - TakenFromTopEdge(polygon, polygon[0], polygon[1], limit, chamfer: true);
        AtTheLimit(prism, [edge], limit, expected, chamfer: true, which + " chamfer");
        if (which != "hexagon")
        {
            Assert.Equal(which == "acute" ? 105 : 200.0 / 3, expected, 1e-9);
        }
    }

    [Fact]
    public void A_chamfers_limit_on_a_polygon_is_where_its_contacts_leave_nothing_of_it()
    {
        // At one length on both faces the contacts are the polygon's sides stepped in by it: the top loop's limit is the inradius; three
        // at the obtuse corner, the top used up at the foot of the corner's bisector (it said 5.66, the upright's on the next side)
        Shape obtuse = Prism(6, Obtuse);
        Assert.Equal(Inradius(Obtuse), obtuse.ChamferDistanceBound(TopLoop(obtuse, 6)).Value!.Value.Value, 1e-9);
        double ab = Math.Sqrt(212), ac = Math.Sqrt(32);
        double foot = 10 * ab / (ab + ac); // from (0, 0) along the base, by the bisector theorem
        double expected = DistanceToLine((foot, 0), Obtuse[2], Obtuse[1]);
        Assert.Equal(expected, obtuse.ChamferDistanceBound(AtCorner(obtuse, 6, Obtuse[2])).Value!.Value.Value, 1e-9);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Two_edges_meeting_at_different_angles_where_ChFi3ds_corner_goes_wrong_a_chamfer_by_its_planes_a_fillet_by_the_common(bool chamfer)
    {
        // A hexagon's upright edge (its faces at 120 degrees) and a top edge (at 90) at one corner: to 4.3 ChFi3d's answer is what each
        // edge's own has in common; from about 4.33 it's valid and wrong, a chamfer of 4.4 leaving more than one of 4.3 did (decision 2554's
        // finding). The chamfer is built from its planes now, and the fillet, whose corner was a patch off the ball (decision 86505), as what its two
        // rounds have in common (87306)
        Shape hex = Prism(8, Hexagon);
        Edge[] edges = [.. AtCorner(hex, 8, Hexagon[1]).Where(e => Upright(e) || e.AllVertices().Any(v => Math.Abs(v.Point.X - Hexagon[0].X) < 1e-9 && Math.Abs(v.Point.Y - Hexagon[0].Y) < 1e-9))];
        Assert.Equal(2, edges.Length);
        Result<ShapeWithHistory<Shape>> Make(IEnumerable<Edge> on, double size) => chamfer ? hex.Chamfer(on, size) : hex.Fillet(on, size);
        double Common(double size)
        {
            Shape a = Made(Make([edges[0]], size), "first alone"), b = Made(Make([edges[1]], size), "second alone");
            return Kerf.Booleans.BooleanOperations.Intersect([a], [b]).Value.Shape.IntegrateVolume(Precise).Value;
        }
        Assert.Equal(Common(4.3), Made(Make(edges, 4.3), "at 4.3").IntegrateVolume(Precise).Value, 1e-6 * 418);
        Result<ShapeWithHistory<Shape>> wrong = Make(edges, 4.4);
        if (chamfer)
        {
            // The chamfer from its planes in ChFi3d's place (unit 18C's construction): what the two have in common, 413.994452
            Assert.Equal(Common(4.4), Made(wrong, "chamfer at 4.4").IntegrateVolume(Precise).Value, 1e-6 * 414);
            return;
        }
        foreach (double size in new[] { 4.3, 4.35, 4.4, 4.9 })
        {
            Shape made = Made(Make(edges, size), "fillet at " + size);
            Assert.Equal(HexagonsTwoRounds(size), made.IntegrateVolume(Precise).Value, 1e-6 * 480);
            Assert.Equal(HexagonsTwoRounds(size), Made(Make(Enumerable.Reverse(edges), size), "the other way round").IntegrateVolume(Precise).Value, 1e-6 * 480);
        }
    }

    // The hexagonal prism, sides 5 and 8 high, with an upright edge and a top one at its corner rounded by r. The chord along the top edge, d in
    // from it, is 5 + 2 d / sqrt 3 to the middle, less what the upright's round takes at one end while d < r / 2; over it the top round leaves
    // r - sqrt(r^2 - (r - d)^2) less than 8. With d = r (1 - cos t), by Simpson's rule
    private static double HexagonsTwoRounds(double r)
    {
        double root = Math.Sqrt(3), middle = 2.5 * root;
        double Chord(double d) => 5 + 2 * Math.Min(d, 2 * middle - d) / root;
        double AtEnd(double d, double t) => (r + d) / root - r * Math.Sin(t);
        double Over(Func<double, double, double> width, double from, double to)
        {
            const int Steps = 2000;
            double step = (to - from) / Steps, sum = 0;
            for (int k = 0; k <= Steps; k++)
            {
                double t = from + k * step, d = r * (1 - Math.Cos(t));
                sum += (k is 0 or Steps ? 1 : k % 2 == 1 ? 4 : 2) * width(d, t) * r * (1 - Math.Sin(t)) * r * Math.Sin(t);
            }
            return sum * step / 3;
        }
        double turn = r > middle ? Math.Acos(1 - middle / r) : Math.PI / 2;
        double top = Over((d, _) => Chord(d), 0, turn) + Over((d, _) => Chord(d), turn, Math.PI / 2);
        return 8 * (37.5 * root - r * r * (1 / root - Math.PI / 6)) - top + Over(AtEnd, 0, Math.PI / 3);
    }

    [Fact]
    public void A_corner_of_two_angles_is_held_to_what_every_edge_leaves_not_any_of_them()
    {
        // The same corner with a third edge across the prism, along its foot: the right answer passes and one with an edge left out doesn't. In one
        // Boolean the second and third counted as what either has, and the right answer was refused (decision 87307)
        Shape hex = Prism(8, Hexagon);
        Edge top = TopEdge(hex, 8, Hexagon[0], Hexagon[1]);
        Edge upright = AtCorner(hex, 8, Hexagon[1]).Single(Upright);
        Edge foot = hex.AllEdges().Single(e => e.AllVertices().All(static v => Math.Abs(v.Point.Z) < 1e-9)
                                               && e.AllVertices().All(v => new[] { Hexagon[3], Hexagon[4] }.Any(p => Math.Abs(v.Point.X - p.X) + Math.Abs(v.Point.Y - p.Y) < 1e-9)));
        Edge[] edges = [upright, top, foot];
        Shape Alone(Edge edge) => Made(hex.Chamfer([edge], 4.4), "alone");
        Shape two = Kerf.Booleans.BooleanOperations.Intersect([Alone(upright)], [Alone(top)]).Value.Shape;
        Shape three = Kerf.Booleans.BooleanOperations.Intersect([two], [Alone(foot)]).Value.Shape;
        Assert.True(two.IntegrateVolume(Precise).Value - three.IntegrateVolume(Precise).Value > 1);
        Diagnostic? Wrong(Shape made) => FilletLimits.WrongAtMixedMitre(hex, edges, made, e => Alone(e), "chamfer", "length", 4.4, static _ => 4.4);
        Assert.Null(Wrong(three));
        Assert.NotNull(Wrong(two));
    }

    private static double DistanceToLine((double X, double Y) p, (double X, double Y) a, (double X, double Y) b) =>
        Math.Abs((b.X - a.X) * (a.Y - p.Y) - (a.X - p.X) * (b.Y - a.Y)) / Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y));
}
