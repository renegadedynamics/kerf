// A sketch's offset that lost sides, or had a gap between two of them half its distance wide, and was called valid (issue 119).
// Three causes in the kernel, all at a corner of a curve that isn't a circle (decision 83306), and none of its checks looked for
// a side or a gap (decision 83307). Here each profile is given with its sides in every order, both ways round, as one order was
// wrong where another was right, and held to the same profile with its curves as many short lines.
using Kerf.Construction;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class OffsetWholeTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    // The issue's two: a Bézier curve closed by five lines, a corner outside the shape where it starts; and a band between two
    // curves of degree 9
    private static readonly Point3D[][] Hump =
        [[P(0.5, 0.3), P(1.2, 0.6), P(2, 1.1), P(3, 1.8)], [P(3, 1.8), P(3, 5)], [P(3, 5), P(-3, 5)], [P(-3, 5), P(-3, 0)], [P(-3, 0), P(0, 0)], [P(0, 0), P(0.5, 0.3)]];

    private static readonly Point3D[] Top = [P(-0.196116, 0.980581), P(3.200075, 1.659819), P(6.591128, 2.083316), P(9.97494, 2.287915), P(13.350217, 2.311054),
        P(16.716805, 2.190103), P(20.074875, 1.961784), P(23.424627, 1.662525), P(26.76617, 1.32837), P(30.099504, 0.995037)];

    private static readonly Point3D[] Bottom = [P(0.196116, -0.980581), P(3.466592, -0.326486), P(6.742205, 0.083351), P(10.02506, 0.283514), P(13.31645, 0.307994),
        P(16.616528, 0.190849), P(19.925125, -0.033213), P(23.24204, -0.329192), P(26.567163, -0.661704), P(29.900496, -0.995037)];

    private static readonly Point3D[][] Band = [Top, [Top[^1], Bottom[^1]], [.. Bottom.Reverse()], [Bottom[0], Top[0]]];

    // Two curves meeting at a notch, the corner outside the shape between them
    private static readonly Point3D[][] Notch =
        [[P(0, 0), P(12, 0)], [P(12, 0), P(12, 6)], [P(12, 6), P(9, 6.5), P(7, 5), P(6, 3)], [P(6, 3), P(5, 5), P(3, 6.5), P(0, 6)], [P(0, 6), P(0, 0)]];

    private static Point3D At(Point3D[] poles, double t)
    {
        var p = poles.ToArray();
        for (int k = p.Length - 1; k > 0; k--)
            for (int i = 0; i < k; i++)
                p[i] += t * (p[i + 1] - p[i]);
        return p[0];
    }

    private static Edge Side(Point3D[] poles, bool reversed)
    {
        Point3D[] p = reversed ? [.. poles.Reverse()] : poles;
        return p.Length == 2 ? ShapeFactory.Line(p[0], p[1]).Value : ShapeFactory.FromCurve(new BezierCurve3D(p)).Value;
    }

    private static Sketch Region(IEnumerable<Edge> sides) => new([(Shape)ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([.. sides]).Value, true, true).Value]);

    private static IEnumerable<Sketch> EveryOrder(Point3D[][] sides)
    {
        var n = sides.Length;
        foreach (var reversed in new[] { false, true })
            for (int start = 0; start < n; start++)
                yield return Region(Enumerable.Range(0, n).Select(i => Side(sides[((reversed ? start - i : start + i) + n) % n], reversed)));
    }

    private static double AsLines(Point3D[][] sides, double distance, JoinKind join)
    {
        // With mitres the first and last pieces are short, along the curve's tangents, as a mitre runs on along them (with round
        // corners pieces so short beside the others are refused, and aren't needed)
        const int Pieces = 200;
        double[] ends = join == JoinKind.Intersection ? [1e-4, 1 - 1e-4] : [];
        double[] at = [.. Enumerable.Range(0, Pieces + 1).Select(i => i / (double)Pieces).Concat(ends).Order()];
        var lines = sides.SelectMany(s => s.Length == 2 ? [Side(s, false)]
            : at.Zip(at.Skip(1), (a, b) => Side([At(s, a), At(s, b)], false)));
        return Offset(Region(lines), distance, new ModelOffsetOptions { Join = join }).Value.Area;
    }

    // The furthest the ends of two sides that follow one another are apart, by their curves alone
    private static double Gap(Sketch offset)
    {
        var sides = offset.Faces()[0].OuterWire().Value.OrderEdges();
        Point3D[] Ends(Edge e) => [e.StartPoint(), e.EndPoint()];
        return Enumerable.Range(0, sides.Count).Max(i => Ends(sides[i]).Min(p => Ends(sides[(i + 1) % sides.Count]).Min(q => p.DistanceTo(q))));
    }

    [Theory]
    [InlineData("hump", JoinKind.Intersection, 2)]
    [InlineData("hump", JoinKind.Arc, 2)]
    [InlineData("band", JoinKind.Arc, 2)]
    [InlineData("band", JoinKind.Intersection, 2)]
    [InlineData("notch", JoinKind.Intersection, 4)]
    [InlineData("notch", JoinKind.Arc, 4)]
    public void A_profile_of_curves_is_offset_whole_whatever_the_order_of_its_sides(string name, JoinKind join, int curves)
    {
        var sides = name switch { "hump" => Hump, "band" => Band, _ => Notch };
        foreach (var distance in new[] { -0.1, -0.2, -0.5 })
        {
            var lines = AsLines(sides, distance, join);
            foreach (var region in EveryOrder(sides))
            {
                var offset = Offset(region, distance, new ModelOffsetOptions { Join = join });
                Assert.True(offset.IsSuccess, offset.Error?.Message);
                Assert.True(offset.Value.IsValid);
                Assert.Equal(lines, offset.Value.Area, 1e-3);
                Assert.InRange(Gap(offset.Value), 0, 1e-6);
                // The notch's two curves are each cut at their inflection
                Assert.Equal(name == "hump" ? 1 : curves, offset.Value.Edges().Count(e => e.GeometryKind == GeometryKind.BSpline));
            }
        }
    }

    [Fact]
    public void Sides_that_rightly_go_are_not_missed()
    {
        // A step 1 deep offset inwards by 3: its short side goes, an arc round the corner inside in its place
        Point3D[] step = [P(0, 0), P(10, 0), P(10, 10), P(5, 10), P(5, 9), P(0, 9)];
        var made = Offset(Region(Enumerable.Range(0, 6).Select(i => Side([step[i], step[(i + 1) % 6]], false))), -3);
        Assert.Equal(4 * 3 + 6 - Math.Sqrt(5) - 4.5 * Math.Asin(2 / 3.0), made.Value.Area, 1e-6);
        // A rounded corner past its radius, and a waist that parts in two
        Assert.Equal(14 * 14, Offset(new RectangleRounded(20, 20, 2), -3).Value.Area, 1e-6);
        var dumbbell = Offset(new Rectangle(20, 4) + new Circle(6).Moved(Placement.Translation(-10, 0, 0)) + new Circle(6).Moved(Placement.Translation(10, 0, 0)), -2.5);
        Assert.Equal(2, dumbbell.Value.Faces().Count);
        Assert.Equal(77.927, dumbbell.Value.Area, 0.002);      // by a grid of 0.002: past the disks of 3.5, out to 2.5 from the waist's corners
        // A waist exactly twice the distance wide
        var waist = Offset(new Rectangle(20, 4) + new Circle(6).Moved(Placement.Translation(-10, 0, 0)) + new Circle(6).Moved(Placement.Translation(10, 0, 0)), -2);
        Assert.True(waist.IsSuccess ? Math.Abs(waist.Value.Area - 102.436) < 0.002 : waist.Error!.Code != OffsetDiagnostics.Incomplete, "a waist closing up isn't a side left out");
    }

    private static double WidestGap(Sketch offset) => offset.Faces().SelectMany(f => f.SubShapes<Wire>()).Max(w =>
    {
        var sides = w.OrderEdges();
        Point3D[] Ends(Edge e) => [e.StartPoint(), e.EndPoint()];
        return Enumerable.Range(0, sides.Count).Max(i => Ends(sides[i]).Min(p => Ends(sides[(i + 1) % sides.Count]).Min(q => p.DistanceTo(q))));
    });

    // The areas of these tests are Clipper2's, of the profiles as dense polygons
    [Theory]
    [InlineData("a", 3, -0.015, 0.994693)]
    [InlineData("a", 10, -0.02, 12.07434)]
    [InlineData("4", 3, -0.006, 1.028176)]
    public void Small_offsets_of_text_meet_at_their_corners(string text, double size, double distance, double area)
    {
        // Each had a gap of 1e-5 to 7e-5 mm where a curve met its neighbor
        var made = Offset(new Text(text, size), distance);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(area, made.Value.Area, 3e-5);
        Assert.InRange(WidestGap(made.Value), 0, 1e-6);
    }

    [Theory]
    [InlineData("4", 25, -0.125, 65.296407)]
    [InlineData("4", 10, -0.05, 10.447425)]
    [InlineData("p", 25, -0.5, 44.041118)]
    public void A_mitre_past_a_tight_bend_runs_along_the_curves_tangent(string text, double size, double distance, double area)
    {
        // A polyline stands in for the bend, and the mitre ran along its last chord: 0.0855 off for the first, said to be 0.000109
        var made = Offset(new Text(text, size), distance, new ModelOffsetOptions { Join = JoinKind.Intersection });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, d => d.Code == OffsetDiagnostics.Approximated);
        Assert.Equal(area, made.Value.Area, 1e-3);
        if (text == "4" && size == 25)
        {
            Assert.InRange(made.Value.Vertices().Min(v => v.Point.DistanceTo(P(1.8523, 7.2339))), 0, 2e-4);
        }
    }

    // Three rings of Bezier curves, each lofted to a circle and cut across
    private static readonly (Point3D[][] Sides, double Radius, double Height, double Area)[] Rings =
    [
        ([[P(9.5680, 0), P(6.4894, 4.8996), P(4.8935, 6.8134), P(0, 10.6235)], [P(0, 10.6235), P(-4.1533, 6.5511), P(-8.8422, 4.5816), P(-10.3652, 0)],
          [P(-10.3652, 0), P(-6.0658, -4.8418), P(-5.1245, -8.8248), P(0, -11.5565)], [P(0, -11.5565), P(3.6066, -7.0675), P(5.7535, -3.2190), P(9.5680, 0)]],
         4.219943295335371, 6.567127876247804, 70.9454),
        ([[P(13.1672, 0), P(7.2850, 3.0785), P(2.1605, 3.5308), P(-4.4492, 7.7063)], [P(-4.4492, 7.7063), P(-5.8987, 2.5625), P(-3.8890, -5.0080), P(-5.8709, -10.1686)],
          [P(-5.8709, -10.1686), P(0.0094, -5.7584), P(8.3866, -3.2103), P(13.1672, 0)]],
         8.863438266265875, 2.2914201599971484, 127.0136),
        ([[P(9.5601, 0), P(4.5019, 3.8956), P(-1.2374, 6.6509), P(-5.6867, 9.8497)], [P(-5.6867, 9.8497), P(-4.8764, 1.2766), P(-5.7128, -2.0909), P(-6.0652, -10.5052)],
          [P(-6.0652, -10.5052), P(-2.6149, -8.4025), P(4.6768, -2.6776), P(9.5601, 0)]],
         5.654893004640421, 5.810050713741244, 85.5382),
    ];

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void Sections_of_lofts_from_curved_rings_are_offset_inwards_with_mitres(int ring)
    {
        // Refused where the half-line at a corner went to the side asked for, and right where it went OCCT's way
        var (sides, radius, height, area) = Rings[ring];
        foreach (var region in EveryOrder(sides))
        {
            var solid = Loft([region.Shape, new Circle(radius).Moved(Placement.Translation(0, 0, 10)).Shape]).Value.Part;
            var section = Section(solid.Shape, Frame3D.XY.Offset(height)).Value;
            var made = Offset(section, -1, new ModelOffsetOptions { Join = JoinKind.Intersection });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(area, made.Value.Area, 2e-3);
        }
    }

    [Theory]
    [InlineData("i", JoinKind.Arc, 0.0895, 0)]
    [InlineData("e", JoinKind.Arc, 0, 0.9534)]
    [InlineData("j", JoinKind.Intersection, 0.1600, 0)]
    [InlineData("?", JoinKind.Intersection, 0.7020, 0)]
    public void Faces_that_grow_into_each_other_are_warned_of(string text, JoinKind join, double shared, double gap)
    {
        // The dot and the stem overlap, and count twice in the area; an e's mouth closes round a gap, which is a face and not a hole
        var letter = new Text(text, 10);
        var made = Offset(letter, 0.6, new ModelOffsetOptions { Join = join });
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.OffsetFacesOverlap);
        Assert.Equal(shared, warning.Values.Single(v => v.Name == "area").Value, 1e-3);
        Assert.Equal(gap, warning.Values.Single(v => v.Name == "gap-area").Value, 1e-3);
        Assert.DoesNotContain("at least", warning.Message, StringComparison.Ordinal);
        Assert.DoesNotContain(Offset(letter, 0.1).Diagnostics, d => d.Code == ModelingDiagnostics.OffsetFacesOverlap);
        // A disc inside a ring: their boxes meet, they don't
        Sketch target = new Circle(10) - new Circle(8) + new Circle(5);
        Assert.Empty(Offset(target, 1).Diagnostics);
        Assert.Contains(Offset(target, 1.6).Diagnostics, d => d.Code == ModelingDiagnostics.OffsetFacesOverlap);
    }

    [Fact]
    public void What_three_faces_share_is_said_pair_by_pair()
    {
        // Three squares of 4 grown to 7: the pairs share 9, 9 and 14, and the area is over by 28, as 4 is in all three
        var three = new Sketch([.. new[] { 0.0, 5, 0 }.Select((x, i) => new Rectangle(4, 4).Moved(Placement.Translation(x, i * 2.5, 0)).Faces()[0])]);
        var made = Offset(three, 1.5, new ModelOffsetOptions { Join = JoinKind.Intersection });
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.OffsetFacesOverlap);
        Assert.Equal(3, warning.Values.Single(v => v.Name == "count").Value);
        Assert.Equal(32, warning.Values.Single(v => v.Name == "area").Value, 1e-6);
        Assert.Contains("pair by pair", warning.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Many_overlapping_faces_are_warned_of_with_the_least_there_is()
    {
        // 144 discs by 4 make thousands of pairs, at about a millisecond each: 18 are looked at
        var discs = new Sketch([.. Enumerable.Range(0, 144).Select(i => new Circle(1).Moved(Placement.Translation(i % 12 * 3, i / 12 * 3, 0)).Faces()[0])]);
        var made = Offset(discs, 4);
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.OffsetFacesOverlap);
        Assert.Contains("at least", warning.Message, StringComparison.Ordinal);
        Assert.InRange(warning.Values.Single(v => v.Name == "count").Value, 10, 18);
        Assert.Equal(1, warning.Values.Single(v => v.Name == "cut-short").Value);

        // Boxes that overlap where the discs don't, 40 pairs of them, then two discs that do: found, however many come before
        var apart = Enumerable.Range(0, 40).SelectMany(i => new[] { P(i * 10, 0), P(i * 10 + 1.7, 1.7) }).Append(P(500, 0)).Append(P(502.1, 0));
        var last = Offset(new Sketch([.. apart.Select(at => new Circle(1).Moved(Placement.Translation(at.X, at.Y, 0)).Faces()[0])]), 0.1);
        warning = Assert.Single(last.Diagnostics, d => d.Code == ModelingDiagnostics.OffsetFacesOverlap);
        Assert.Equal(1, warning.Values.Single(v => v.Name == "count").Value);
        Assert.Equal(0, warning.Values.Single(v => v.Name == "cut-short").Value);
        Assert.Equal(2, warning.Shapes.Count());
    }

    [Theory]
    [InlineData(33, 0.3)]
    [InlineData(33, 1)]
    [InlineData(51, 0.3)]
    public void An_arc_the_medial_axis_made_a_spline_isnt_mitred_along_its_tangent(int seed, double distance)
    {
        // A box less a sphere and a torus, cut across: the sphere's arc and the torus's spline end 1e-7 apart, so a spline stood in for
        // the arc, and its corner was up to 1.78 from where its circle meets the next side, with nothing said
        var r = new Random(seed * 17 + 3);
        double U(double a, double b) => a + (b - a) * r.NextDouble();
        double z = U(2, 8);
        var part = (Part)(new Box(20, 20, 30) - new Sphere(U(4, 9)).Moved(Placement.Translation(10, U(-6, 6), z + 1))
            - new Torus(9, U(1, 3)).Moved(Placement.Translation(0, 0, z) * Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(U(5, 60)))));
        var section = Section(part.Shape, Frame3D.XY.Offset(z)).Value;
        var made = Offset(section, distance, new ModelOffsetOptions { Join = JoinKind.Intersection });
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.OffsetFailed && d.IsError);
    }

    [Theory]
    [InlineData(-8.0187)]
    [InlineData(-8.6424)]
    public void A_gap_at_a_corner_no_arcs_make_is_refused(double distance)
    {
        // Mixed ring 772, turned and moved as it was found: gaps wider than 1e-4 aren't closed, so its 0.04 is found and refused
        var r = new Random(772 * 7919 + 13);
        double U(double a, double b) => a + (b - a) * r.NextDouble();
        int start = r.Next(20), corners = r.Next(4, 9);
        Point3D[] c = [.. Enumerable.Range(0, corners).Select(i => { double radius = U(8, 14); double a = i * 2 * Math.PI / corners; return P(radius * Math.Cos(a), radius * Math.Sin(a)); })];
        Edge[] sides = [.. c.Select((a, i) =>
        {
            var b = c[(i + 1) % corners];
            var d = b - a;
            var bulge = new Vector3D(-d.Y, d.X, 0) * U(-.18, .18);
            return (i % 3) switch
            {
                0 => ShapeFactory.Line(b, a).Value,
                1 => new ThreePointArc(b, a + d * .5 + bulge, a).Edges()[0],
                _ => ShapeFactory.FromCurve(new BezierCurve3D([b, a + d * .4 + bulge, a])).Value,
            };
        })];
        sides = [.. sides.Reverse()];
        start %= corners;
        sides = [.. sides.Skip(start), .. sides.Take(start)];
        var ring = new Sketch([(Shape)ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder(sides).Value, true, true).Value])
            .Moved(Placement.Translation(new Vector3D(120, -75, 40)) * Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(37)));
        Assert.True(ring.IsValid);
        var made = Offset(ring, distance, new ModelOffsetOptions { Join = JoinKind.Intersection });
        Assert.Contains(made.Diagnostics, d => d.Code == OffsetDiagnostics.Incomplete);
    }

    [Fact]
    public void Arcs_whose_circles_dont_meet_past_a_corner_are_refused()
    {
        // Two circles and two rectangles as one: inwards by 2.8037 an area of 0.141 was made, for 8.52 in two parts
        var region = new Rectangle(14.8786, 5.5341) + new Circle(2.2057).Moved(Placement.Translation(-6.6016, 4.1067, 0))
            + new Rectangle(3.7001, 5.8848).Moved(Placement.Translation(3.1227, -1.1743, 0) * Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(65.7256)))
            + new Circle(4.0063).Moved(Placement.Translation(-4.5355, 2.6953, 0));
        var made = Offset(region, -2.8037, new ModelOffsetOptions { Join = JoinKind.Intersection });
        Assert.Contains(made.Diagnostics, d => d.Code == OffsetDiagnostics.Incomplete);
        Assert.Equal(9.0916, Offset(region, -2.8037).Value.Area, 0.01);
    }

    // One of the review's sketches fused and cut at random, by its number
    private static Sketch Fused(int number)
    {
        var r = new Random(number * 15485863 + 3);
        double U(double a, double b) => a + (b - a) * r.NextDouble();
        Sketch One(double size, int kind)
        {
            var turned = Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(U(0, 180)));
            switch (kind)
            {
                case 0:
                    return new Rectangle(U(1, 2) * size, U(1, 2) * size).Moved(turned);
                case 1:
                    return new Circle(U(.5, 1) * size);
                case 2:
                    return new Ellipse(U(.8, 1.2) * size, U(.4, .7) * size).Moved(turned);
                case 3:
                    double w = U(1.2, 2) * size, h = U(1.2, 2) * size;
                    return new RectangleRounded(w, h, U(.1, .45) * Math.Min(w, h)).Moved(turned);
                default:
                    int points = r.Next(4, 8);
                    Point3D[] round = [.. Enumerable.Range(0, points).Select(i => { double radius = U(.6, 1.1) * size; double a = i * 2 * Math.PI / points; return P(radius * Math.Cos(a), radius * Math.Sin(a)); })];
                    return new Sketch([(Shape)ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([new Spline(round, true).Edges()[0]]).Value, true, true).Value]);
            }
        }
        Placement Aside(double most) => Placement.Translation(U(-most, most), U(-most, most), 0);
        var made = One(r.Next(2) == 0 ? 8 : 12, r.Next(5));
        if (number % 3 != 1)
            for (int i = r.Next(1, 4); i > 0; i--)
                made = made + One(U(3, 8), r.Next(5)).Moved(Aside(9));
        if (number % 3 != 0)
            for (int i = r.Next(1, 4); i > 0; i--)
                made = made - One(U(1.5, 5), r.Next(5)).Moved(Aside(10));
        return made;
    }

    [Theory]
    [InlineData(700017, -5.018383026123047)]
    [InlineData(700581, -4.953068447113037)]
    public void No_second_try_is_made_where_polylines_stood_in(int number, double distance)
    {
        // The second try made both, 0.704 and 0.821 from where they should be, and said 0.0136 and 0.373
        var made = Offset(Fused(number), distance, new ModelOffsetOptions { Join = JoinKind.Intersection });
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.OffsetFailed && d.IsError);
    }

    [Theory]
    [InlineData(700391, -5.198505020141602, 0.593047)]
    [InlineData(700391, -3.3538742065429688, 41.145126)]
    public void A_second_try_is_made_past_a_smooth_joint_no_corner_is_made_at(int number, double distance, double area)
    {
        // Where an arc runs on smoothly into its neighbour there is no corner to meet at, so none that can't be made: taken for one,
        // it stopped the second try, and the offset was refused. The areas are Clipper2's, of the outline as short lines
        var made = Offset(Fused(number), distance, new ModelOffsetOptions { Join = JoinKind.Intersection });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(area, made.Value.Area, 1e-5);
    }
}
