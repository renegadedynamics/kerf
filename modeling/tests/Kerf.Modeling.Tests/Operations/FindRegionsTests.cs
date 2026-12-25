// FindRegions (Swarf's request 9): every bounded region of curves in a plane, as Fusion's profiles. Kerf's own; build123d
// has none.
using Kerf.Geometry;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class FindRegionsTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Curve Frame(double width = 40, double height = 20, double x = 0, double y = 0) =>
        new Polyline([P(x, y), P(x + width, y), P(x + width, y + height), P(x, y + height)], close: true);

    private static Curve Square(double side, double cx = 0, double cy = 0) => Frame(side, side, cx - side / 2, cy - side / 2);

    // A success, valid, every face's normal along the plane's, no face holding an edge only it has on both sides (a tail
    // or a line to a hole), and the faces in the documented order
    private static Sketch Regions(IEnumerable<Shape> curves, Frame3D? plane = null, int warnings = 0)
    {
        var result = FindRegions(curves, plane);
        Assert.True(result.IsSuccess, result.Error?.ToString());
        Assert.Equal(warnings, result.Diagnostics.Length);
        var sketch = result.Value!;
        Assert.True(sketch.IsValid);
        var normal = (plane ?? Frame3D.XY).ZDirection;
        foreach (var face in sketch.Faces())
        {
            Assert.True(face.NormalAt().ToDirection().IsNear(normal, Angle.FromRadians(1e-9)), $"normal {face.NormalAt()}");
            foreach (var edge in face.Edges())
            {
                Assert.NotEqual(Orientation.Internal, edge.Orientation);
                Assert.Single(face.Edges(), e => e.IsSame(edge));   // no edge on both sides of one face
            }
        }
        var areas = sketch.Faces().Select(f => f.Area).ToList();
        for (int i = 1; i < areas.Count; i++)
            Assert.True(areas[i] <= areas[i - 1] * (1 + 1e-9), "ordered by area, largest first");
        return sketch;
    }

    private static double[] Areas(Sketch sketch) => [.. sketch.Faces().Select(f => f.Area)];

    private static Diagnostic Stray(IEnumerable<Shape> curves) =>
        Assert.Single(FindRegions(curves).Diagnostics, d => d.Code == ModelingDiagnostics.CurvesEncloseNothing);

    // The area the curves enclose all together, as one face per outer loop with its holes, to check that the regions tile it
    private static void TilesTheUnion(Sketch regions, double union) => Assert.Equal(union, Areas(regions).Sum(), 6);

    // ---- Swarf's examples ----

    [Fact]
    public void A_frame_a_divider_and_a_tail_make_two_regions_and_a_warning()
    {
        Curve tail = new Line(P(40, 10), P(50, 10));
        var result = FindRegions([Frame(), new Line(P(25, 0), P(25, 20)), tail]);
        var sketch = Regions([Frame(), new Line(P(25, 0), P(25, 20)), tail], warnings: 1);
        Assert.Equal([500, 300], Areas(sketch).Select(a => Math.Round(a, 9)));
        Assert.All(sketch.Faces(), f => Assert.Equal(4, f.Edges().Count));   // the tail's end doesn't stay as a vertex

        var warning = Assert.Single(result.Diagnostics);
        Assert.Equal(ModelingDiagnostics.CurvesEncloseNothing, warning.Code);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.Contains("(40, 10, 0) to (50, 10, 0)", warning.Message);
        Assert.True(Assert.Single(warning.Shapes).IsSame(tail.Shape));

        // and the left region extruded by 5
        Assert.Equal(2500, Extrude(sketch.Faces().OrderBy(Axis3D.XAxis).First(), 5).Value!.Volume, 6);
    }

    [Fact]
    public void Two_crossing_circles_make_a_lens_and_two_crescents()
    {
        var sketch = Regions([new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360)), new CenterArc(P(12, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360))]);
        double lens = 2 * 100 * Math.Acos(0.6) - 2 * 6 * 8;
        Assert.Equal(89.459, lens, 3);
        var areas = Areas(sketch);
        Assert.Equal(3, areas.Length);
        Assert.Equal(Math.PI * 100 - lens, areas[0], 9);
        Assert.Equal(Math.PI * 100 - lens, areas[1], 9);
        Assert.Equal(lens, areas[2], 9);
        TilesTheUnion(sketch, 2 * Math.PI * 100 - lens);
        // the crescents, equal in area, by position: the left one first
        Assert.True(sketch.Faces()[0].Center().X < 0 && sketch.Faces()[1].Center().X > 12);
    }

    [Fact]
    public void The_regions_of_crossing_circles_tile_their_union()
    {
        var random = new Random(16);
        var circles = Enumerable.Range(0, 12)
            .Select(_ => (Shape)new CenterArc(P(random.NextDouble() * 50, random.NextDouble() * 50), 8 + random.NextDouble() * 8, Angle.FromDegrees(0), Angle.FromDegrees(360)))
            .ToList();
        var sketch = Regions(circles);
        Assert.True(sketch.Faces().Count > 12);
        var discs = circles.Select(c => FillOutline(c).Value.Faces()[0]).ToList();
        TilesTheUnion(sketch, discs[0].Fuse(discs.Skip(1)).Area);
    }

    // ---- holes ----

    [Fact]
    public void A_closed_curve_inside_a_region_is_a_face_and_a_hole_in_it()
    {
        var sketch = Regions([Frame(), Frame(5, 4, 5, 8)]);
        Assert.Equal([780, 20], Areas(sketch).Select(a => Math.Round(a, 9)));
        Assert.Equal(2, sketch.Faces()[0].Wires().Count);
        Assert.Single(sketch.Faces()[1].Wires());
        TilesTheUnion(sketch, 800);
    }

    [Fact]
    public void Regions_nested_three_deep_are_two_rings_and_a_square()
    {
        var sketch = Regions([Square(40), Square(20), Square(10)]);
        Assert.Equal([1200, 300, 100], Areas(sketch).Select(a => Math.Round(a, 9)));
        Assert.Equal([2, 2, 1], sketch.Faces().Select(f => f.Wires().Count));
        TilesTheUnion(sketch, 1600);
    }

    [Fact]
    public void A_line_from_an_outline_to_a_hole_inside_it_encloses_nothing()
    {
        Curve bridge = new Line(P(0, 10), P(5, 10));
        var sketch = Regions([Frame(), Frame(5, 4, 5, 8), bridge], warnings: 1);
        Assert.Equal([780, 20], Areas(sketch).Select(a => Math.Round(a, 9)));
        Assert.Equal(2, sketch.Faces()[0].Wires().Count);
        Assert.Equal(8, sketch.Faces()[0].Edges().Count);
        Assert.Contains("(0, 10, 0) to (5, 10, 0)", Stray([Frame(), Frame(5, 4, 5, 8), bridge]).Message);
    }

    // ---- the hard cases ----

    [Fact]
    public void A_tail_inside_a_region_is_left_out_of_it()
    {
        var sketch = Regions([Frame(), new Line(P(5, 5), P(15, 5)), new Line(P(0, 10), P(8, 10))], warnings: 1);
        Assert.Equal(800, Assert.Single(Areas(sketch)), 9);
        Assert.Equal(4, sketch.Faces()[0].Edges().Count);
        Assert.Contains("2 curves enclose nothing", Stray([Frame(), new Line(P(5, 5), P(15, 5)), new Line(P(0, 10), P(8, 10))]).Message);
    }

    [Fact]
    public void A_line_lying_along_part_of_an_edge_adds_nothing()
    {
        var sketch = Regions([Frame(), new Line(P(0, 0), P(20, 0))]);
        Assert.Equal(800, Assert.Single(Areas(sketch)), 9);
        Assert.Equal(4, sketch.Faces()[0].Edges().Count);

        // and one running along an edge and past the frame's corner
        sketch = Regions([Frame(), new Line(P(10, 0), P(60, 0))]);
        Assert.Equal(800, Assert.Single(Areas(sketch)), 9);
    }

    [Fact]
    public void Two_frames_sharing_an_edge_make_two_regions()
    {
        var sketch = Regions([Frame(20, 20), Frame(20, 20, 20, 0)]);
        Assert.Equal([400, 400], Areas(sketch).Select(a => Math.Round(a, 9)));
        Assert.True(sketch.Faces()[0].Center().X < sketch.Faces()[1].Center().X);
    }

    [Fact]
    public void A_circle_touching_a_line_is_one_region_and_the_line_a_tail()
    {
        Curve line = new Line(P(-20, -10), P(20, -10));
        var sketch = Regions([new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360)), line], warnings: 1);
        Assert.Equal(Math.PI * 100, Assert.Single(Areas(sketch)), 9);
    }

    [Fact]
    public void A_circle_touching_both_long_sides_of_a_frame_divides_it_in_three()
    {
        var sketch = Regions([Frame(), new CenterArc(P(20, 10), 10, Angle.FromDegrees(0), Angle.FromDegrees(360))]);
        var areas = Areas(sketch);
        Assert.Equal(3, areas.Length);
        Assert.Equal(Math.PI * 100, areas[0], 6);
        Assert.Equal((800 - Math.PI * 100) / 2, areas[1], 6);
        Assert.Equal((800 - Math.PI * 100) / 2, areas[2], 6);
        TilesTheUnion(sketch, 800);
    }

    [Fact]
    public void A_curve_ending_on_a_corner_or_inside_an_edge_divides_the_region()
    {
        var diagonal = Regions([Frame(), new Line(P(0, 0), P(40, 20))]);
        Assert.Equal([400, 400], Areas(diagonal).Select(a => Math.Round(a, 9)));
        Assert.All(diagonal.Faces(), f => Assert.Equal(3, f.Edges().Count));

        // from a corner to the middle of the far edge, and on from there to the middle of the bottom
        var corner = Regions([Frame(), new Line(P(0, 20), P(40, 10)), new Line(P(40, 10), P(20, 0))]);
        Assert.Equal([500, 200, 100], Areas(corner).Select(a => Math.Round(a, 9)));
        TilesTheUnion(corner, 800);
    }

    [Fact]
    public void A_line_through_a_circles_seam_halves_it()
    {
        // the circle's one vertex is at (10, 0), where the line crosses it
        var sketch = Regions([new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360)), new Line(P(-10, 0), P(10, 0))]);
        var areas = Areas(sketch);
        Assert.Equal(2, areas.Length);
        Assert.All(areas, a => Assert.Equal(Math.PI * 50, a, 9));
        Assert.True(sketch.Faces()[0].Center().Y < 0, "equal areas, then by x, then y: the lower half first");

        // and one through the seam and on past it
        sketch = Regions([new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360)), new Line(P(-20, 0), P(20, 0))]);
        Assert.All(Areas(sketch), a => Assert.Equal(Math.PI * 50, a, 9));
    }

    [Fact]
    public void Arcs_and_splines_bound_regions()
    {
        // a half-disc of an arc and its chord
        var half = Regions([new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(180)), new Line(P(-10, 0), P(10, 0))]);
        Assert.Equal(Math.PI * 50, Assert.Single(Areas(half)), 9);

        // a spline over a line, divided by a line across it
        Curve spline = new Spline(P(0, 0), P(10, 8), P(20, 10), P(30, 8), P(40, 0));
        var spl = Regions([spline, new Line(P(0, 0), P(40, 0)), new Line(P(20, -5), P(20, 15))]);
        var areas = Areas(spl);
        Assert.Equal(2, areas.Length);
        Assert.Equal(areas[0], areas[1], 6);   // symmetric
        var whole = Regions([spline, new Line(P(0, 0), P(40, 0))]);
        TilesTheUnion(spl, Assert.Single(Areas(whole)));
        Assert.Equal(2, whole.Faces()[0].Edges().Count);   // the spline's pieces are joined again
    }

    [Fact]
    public void Groups_of_curves_far_apart_each_make_their_regions()
    {
        var sketch = Regions([Square(10), Square(10, 1000, 1000), new CenterArc(P(-500, 300), 5, Angle.FromDegrees(0), Angle.FromDegrees(360))]);
        Assert.Equal([100, 100, Math.Round(Math.PI * 25, 9)], Areas(sketch).Select(a => Math.Round(a, 9)));
        Assert.True(sketch.Faces()[0].Center().X < sketch.Faces()[1].Center().X);
    }

    [Fact]
    public void A_polyline_that_crosses_itself_makes_a_region_each_side_of_the_crossing()
    {
        Curve bowtie = new Polyline([P(0, 0), P(20, 10), P(20, 0), P(0, 10)], close: true);
        var sketch = Regions([bowtie]);
        Assert.Equal([50, 50], Areas(sketch).Select(a => Math.Round(a, 9)));
    }

    [Fact]
    public void A_spline_that_crosses_itself_is_split_where_it_does()
    {
        // a figure of eight, one closed spline through a lemniscate's points: one edge, which the general fuse doesn't split
        var points = Enumerable.Range(0, 16).Select(k =>
        {
            double t = 2 * Math.PI * k / 16, d = 1 + Math.Sin(t) * Math.Sin(t);
            return P(20 * Math.Cos(t) / d, 20 * Math.Sin(t) * Math.Cos(t) / d);
        });
        var eight = new Spline(points, periodic: true);
        Assert.Single(eight.Edges());
        var sketch = Regions([eight]);
        var areas = Areas(sketch);
        Assert.Equal(2, areas.Length);

        // each lobe's area as a polygon of 20000 points along the curve, which crosses itself near the origin: the spline
        // is as symmetric as its points (decision 84507), so the lobes are alike, and the left one comes first
        var edge = eight.Edges()[0];
        var along = Enumerable.Range(0, 20000).Select(k => edge.PositionAt(k / 20000.0)).ToList();
        double right = 0, left = 0;
        for (int k = 0; k < along.Count; k++)
        {
            Point3D a = along[k], b = along[(k + 1) % along.Count];
            double twice = a.X * b.Y - b.X * a.Y;
            if (a.X + b.X > 0) right += twice / 2; else left -= twice / 2;
        }
        Assert.Equal(left, right, 9);
        Assert.Equal(left, areas[0], 3);
        Assert.Equal(right, areas[1], 3);
        Assert.True(sketch.Faces()[0].Center().X < 0 && sketch.Faces()[1].Center().X > 0);
    }

    [Fact]
    public void A_gap_inside_the_curves_tolerance_closes_and_a_wider_one_does_not()
    {
        static Shape[] Box(double gap) =>
            [new Line(P(0, 0), P(40, 0)), new Line(P(40, 0), P(40, 20)), new Line(P(40, 20), P(0, 20)), new Line(P(0, 20), P(0, gap))];

        Assert.Equal(800, Assert.Single(Areas(Regions(Box(1e-8)))), 6);

        var open = FindRegions(Box(1e-5));
        Assert.True(open.IsFailure);
        Assert.Equal(ModelingDiagnostics.NoRegions, open.Error!.Code);
        Assert.Contains(open.Diagnostics, d => d.Code == ModelingDiagnostics.CurvesEncloseNothing && d.Shapes.Length == 4);
    }

    // ---- planes ----

    [Fact]
    public void Curves_in_another_plane_make_faces_facing_along_its_normal()
    {
        Frame3D plane = Frame3D.XZ.WithOrigin(P(0, 7, 0));
        var curves = new Shape[] { plane * Frame(), plane * new Line(P(25, 0), P(25, 20)) };
        var given = Regions(curves, plane);
        Assert.Equal([500, 300], Areas(given).Select(a => Math.Round(a, 9)));
        Assert.All(given.Faces(), f => Assert.Equal(7, f.Center().Y, 9));

        // found from the curves: XZ's normal is -y, and the found plane faces +y, as it has no z to face up with
        var found = FindRegions(curves).Value!;
        Assert.All(found.Faces(), f => Assert.True(f.NormalAt().ToDirection().IsNear(Direction3D.UnitY, Angle.FromRadians(1e-9))));

        // a tilted plane
        var tilted = Frame3D.At(P(1, 2, 3), new Vector3D(1, 0, 0), new Vector3D(0, -1, 1));
        Regions([tilted * Frame(), tilted * new CenterArc(P(40, 20), 5, Angle.FromDegrees(0), Angle.FromDegrees(360))], tilted);
    }

    [Fact]
    public void Curves_not_in_one_plane_fail_naming_those_off_it()
    {
        Curve off = new Line(P(10, 0, 0), P(10, 20, 5));
        var result = FindRegions([Frame(), off]);
        Assert.True(result.IsFailure);
        Assert.Equal(ModelingDiagnostics.RegionsNotPlanar, result.Error!.Code);
        Assert.Contains("curve 2, from (10, 0, 0) to (10, 20, 5)", result.Error.Message);
        Assert.True(Assert.Single(result.Error.Shapes).IsSame(off.Shape));

        // in one plane, but not the one given
        var given = FindRegions([Frame()], Frame3D.XY.Offset(1));
        Assert.Equal(ModelingDiagnostics.RegionsNotPlanar, given.Error!.Code);
        Assert.Contains("curve 1, closed, through (0, 0, 0)", given.Error.Message);
    }

    [Fact]
    public void Curves_that_enclose_nothing_fail()
    {
        var one = FindRegions([new Line(P(0, 0), P(10, 0))]);
        Assert.Equal(ModelingDiagnostics.NoRegions, one.Error!.Code);
        Assert.Contains("one line", one.Error.Message);
        var two = FindRegions([new Line(P(0, 0), P(10, 0)), new Line(P(10, 0), P(20, 0))]);
        Assert.Equal(ModelingDiagnostics.NoRegions, two.Error!.Code);

        var open = FindRegions([new Polyline(P(0, 0), P(10, 0), P(10, 10))]);
        Assert.Equal(ModelingDiagnostics.NoRegions, open.Error!.Code);
        Assert.Contains("enclose no region", open.Error.Message);

        Assert.Equal(ModelingDiagnostics.NoRegions, FindRegions(Array.Empty<Shape>()).Error!.Code);
    }

    [Fact]
    public void Faces_and_nulls_are_refused()
    {
        KerfAssert.Throws<ArgumentException>(() => FindRegions([new Rectangle(1, 1).Shape]));
        KerfAssert.Throws<ArgumentNullException>(() => FindRegions((IEnumerable<Shape>)null!));
        KerfAssert.Throws<ArgumentNullException>(() => FindRegions([default(Shape)]));
    }

    // ---- order, overloads, the area check ----

    [Fact]
    public void The_order_is_the_same_whatever_order_the_curves_come_in()
    {
        Shape[] curves = [Frame(), new Line(P(25, 0), P(25, 20)), new Line(P(10, 0), P(10, 20)), new CenterArc(P(32, 10), 3, Angle.FromDegrees(0), Angle.FromDegrees(360))];
        var first = Regions(curves).Faces().Select(f => (Math.Round(f.Area, 6), Math.Round(f.Center().X, 6), Math.Round(f.Center().Y, 6))).ToList();
        var reversed = Regions(curves.Reverse()).Faces().Select(f => (Math.Round(f.Area, 6), Math.Round(f.Center().X, 6), Math.Round(f.Center().Y, 6))).ToList();
        Assert.Equal(first, reversed);
        // the middle strip, the right one round the circle, the left one, the circle
        Assert.Equal([300, Math.Round(300 - Math.PI * 9, 6), 200, Math.Round(Math.PI * 9, 6)], first.Select(f => f.Item1));
    }

    [Fact]
    public void Equal_areas_are_ordered_by_x_then_y_in_the_plane()
    {
        // four squares of 100 in a grid, given in no particular order
        var sketch = Regions([Square(10, 20, 20), Square(10, 0, 0), Square(10, 20, 0), Square(10, 0, 20)]);
        Assert.Equal([(0.0, 0.0), (0.0, 20.0), (20.0, 0.0), (20.0, 20.0)],
                     sketch.Faces().Select(f => (Math.Round(f.Center().X, 9), Math.Round(f.Center().Y, 9))));
    }

    [Fact]
    public void The_overloads_take_one_shape_or_curves_of_a_type()
    {
        Assert.Single(FindRegions(Frame().Shape).Value!.Faces());
        Assert.Equal(3, FindRegions(new List<Curve> { new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360)), new CenterArc(P(12, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360)) }).Value!.Faces().Count);
        Assert.Equal(2, FindRegions([Frame().Wires()[0], global::Kerf.Construction.ShapeFactory.Line(P(25, 0), P(25, 20)).Value]).Value!.Faces().Count);
    }
}
