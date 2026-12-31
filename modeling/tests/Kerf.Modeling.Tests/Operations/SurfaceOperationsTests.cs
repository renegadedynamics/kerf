using Kerf.Construction;
using Kerf.Drawing;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// Faces split by curves and by other shapes' faces, a sheet extended past an edge, a face's holes filled (kernel decisions 4132 to
/// 4136): volumes, areas and counts against closed forms, what is refused, tags, and all of it far from the origin.
/// </summary>
public class SurfaceOperationsTests
{
    private const double Tol = 1e-6;

    private static Placement At(double x, double y, double z) => Placement.At(new Point3D(x, y, z));
    private static T Get<T>(Result<T> r) => r.IsSuccess ? r.Value : throw new Xunit.Sdk.XunitException(r.Error!.ToString());
    private static Edge Line(double x0, double y0, double z0, double x1, double y1, double z1) => Edge.Line(new(x0, y0, z0), new(x1, y1, z1)).Value;
    private static Edge Ring(double x, double y, double z, double r) => Edge.FromCurve(new CircleCurve3D(new Frame3D(new Point3D(x, y, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r)).Value;
    private static Curve Of(params Edge[] edges) => new(edges);

    // 40 x 30 x 10, from the origin
    private static Part Block() => new Box(40, 30, 10, align: Align.Minimum);
    private static Face Top(ModelShape p) => p.Faces().MaxBy(f => f.Center().Z);

    // A tube's side as a sheet: radius 10, 0 to 20 high, over an angle
    private static Sketch Side(double from = 0, double to = 2 * Math.PI, double radius = 10, double height = 20) =>
        new([Face.FromSurface(new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), radius), (new Interval(from, to), new Interval(0, height))).Value]);

    // A sheet with a window through it by a part standing across it
    private static Sketch Holed(Sketch sheet, Part by) => Get(sheet.Subtract(by));

    // The pieces at the top are one face each, and nothing else changed
    private static void Divided(ModelShape before, ModelShape after, int faces, double? volume = null)
    {
        Assert.True(after.IsValid);
        Assert.Equal(faces, after.Faces().Count);
        Assert.Equal(before.Area, after.Area, Tol);
        if (volume is { } v)
            Assert.Equal(v, after.Volume, Tol);
    }

    private static void Near(double want, double got, double by) => Assert.InRange(got, want - by, want + by);
    private static double Limit<T>(Result<T> made) => Convert.ToDouble(made.Error!.Values.Single(v => v.Name == DiagnosticValue.Limit).Value, System.Globalization.CultureInfo.InvariantCulture);

    private static void Refused<T>(Result<T> made, DiagnosticCode code, string says)
    {
        Assert.True(made.IsFailure, "it was built");
        Assert.Equal(code, made.Error!.Code);
        Assert.Contains(says, made.Error.Message, StringComparison.Ordinal);
    }

    // ---- split ----

    [Fact]
    public void A_circle_on_a_blocks_top_makes_a_disc_and_the_face_round_it()
    {
        Part block = Block();
        Part made = Get(SplitFaces(block, [Top(block)], Of(Ring(20, 15, 10, 5))));
        Divided(block, made, 7, 12000);
        Assert.Equal(13, made.Edges().Count);
        Assert.Contains(made.Faces(), f => Math.Abs(f.Area - 25 * Math.PI) < Tol);
        Assert.Contains(made.Faces(), f => Math.Abs(f.Area - (1200 - 25 * Math.PI)) < Tol);
        // The other five are the same faces
        Assert.Equal(5, made.Faces().Count(f => block.Faces().Any(o => o.IsSame(f))));
    }

    [Fact]
    public void Another_parts_faces_split_where_they_meet_a_face_as_they_stand()
    {
        Part block = Block();
        // Standing on it, and going through it: only the top is divided
        foreach (double z in new[] { 10.0, 5.0, -5.0 })
        {
            Part post = At(20, 15, z) * (Part)new Cylinder(5, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
            if (z + 20 <= 10)
                continue;
            Divided(block, Get(SplitFaces(block, [Top(block)], post)), 7, 12000);
        }
        // Not reaching it: refused, saying how far
        Part above = At(20, 15, 12) * (Part)new Cylinder(5, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Refused(SplitFaces(block, [Top(block)], above), ModelingDiagnostics.NotSplit, "2 away");
    }

    public static TheoryData<string, int> Cuts => new()
    {
        { "right across", 7 }, { "past the edges", 7 }, { "corner to corner", 7 }, { "from a corner to a side", 7 },
        { "a circle touching a side inside", 7 }, { "a square with a side on the edge", 7 }, { "a triangle at a corner", 7 },
        { "two lines crossing", 9 }, { "a circle half off", 7 }, { "a circle about a corner", 7 }, { "two circles side by side", 8 },
        { "a circle touching a corner's two sides", 8 }, { "a circle in a circle", 8 }, { "an arc from side to side", 7 },
    };

    [Theory]
    [MemberData(nameof(Cuts))]
    public void A_top_split_by_curves_that_touch_run_along_or_leave_it(string cut, int faces)
    {
        Part block = Block();
        Curve by = cut switch
        {
            "right across" => Of(Line(15, 0, 10, 15, 30, 10)),
            "past the edges" => Of(Line(15, -7, 10, 18, 44, 10)),
            "corner to corner" => Of(Line(0, 0, 10, 40, 30, 10)),
            "from a corner to a side" => Of(Line(0, 0, 10, 40, 12, 10)),
            "a circle touching a side inside" => Of(Ring(5, 15, 10, 5)),
            "a square with a side on the edge" => Of(Line(0, 10, 10, 8, 10, 10), Line(8, 10, 10, 8, 20, 10), Line(8, 20, 10, 0, 20, 10), Line(0, 20, 10, 0, 10, 10)),
            "a triangle at a corner" => Of(Line(9, 0, 10, 0, 6, 10)),
            "two lines crossing" => Of(Line(15, 0, 10, 15, 30, 10), Line(0, 12, 10, 40, 12, 10)),
            "a circle half off" => Of(Ring(0, 15, 10, 6)),
            "a circle about a corner" => Of(Ring(40, 30, 10, 6)),
            "two circles side by side" => Of(Ring(10, 15, 10, 4), Ring(30, 15, 10, 4)),
            "a circle touching a corner's two sides" => Of(Ring(5, 5, 10, 5)),
            "a circle in a circle" => Of(Ring(20, 15, 10, 8), Ring(20, 15, 10, 4)),
            _ => Of(Edge.Arc(new Circle3D(new Frame3D(new Point3D(20, 0, 10), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 9), Angle.FromRadians(0), Angle.FromRadians(Math.PI)).Value),
        };
        Divided(block, Get(SplitFaces(block, [Top(block)], by)), faces, 12000);
    }

    [Fact]
    public void A_curve_that_bounds_nothing_is_refused()
    {
        Part block = Block();
        Refused(SplitFaces(block, [Top(block)], Of(Line(0, 15, 10, 20, 15, 10))), ModelingDiagnostics.NotSplit, "ends inside the face, at (20, 15, 10)");
        // One that crosses and one that doesn't: the stray one isn't dropped
        Refused(SplitFaces(block, [Top(block)], Of(Line(10, 0, 10, 10, 30, 10), Line(20, 5, 10, 30, 9, 10))), ModelingDiagnostics.NotSplit, "ends inside the face");
        Refused(SplitFaces(block, [Top(block)], Of(Line(0, 0, 10, 40, 0, 10))), ModelingDiagnostics.NotSplit, "along edges");
        Refused(SplitFaces(block, [Top(block)], Of(Line(5, 5, 10.5, 30, 5, 10.5))), ModelingDiagnostics.NotSplit, "0.5 away");
        Refused(SplitFaces(block, [Top(block)], Of(Line(5, 5, 0, 5, 5, 20))), ModelingDiagnostics.NotSplit, "doesn't lie on it, being up to 10 away");
        // From the outline to a hole
        Part holed = Get(block.Subtract(At(20, 15, 5) * (Part)new Cylinder(5, 30)));
        Refused(SplitFaces(holed, [Top(holed)], Of(Line(0, 15, 10, 15, 15, 10))), ModelingDiagnostics.NotSplit, "to a hole");
        // And right past it, which divides
        Divided(holed, Get(SplitFaces(holed, [Top(holed)], Of(Line(0, 15, 10, 40, 15, 10)))), 8, 12000 - 250 * Math.PI);
    }

    [Theory]
    [InlineData("unreached")]
    [InlineData("along its edge")]
    [InlineData("at a point")]
    public void A_face_given_that_isnt_divided_while_another_is_is_warned_of(string how)
    {
        Part block = Block();
        Face top = Top(block), side = block.Faces().MinBy(f => f.Center().Y), far = block.Faces().MaxBy(f => f.Center().Y);
        (Curve by, Face left) = how switch
        {
            "unreached" => (Of(Ring(20, 15, 10, 5)), side),
            // A square on the top with a side along the edge it shares with the side face
            "along its edge" => (Of(Line(10, 0, 10, 10, 8, 10), Line(10, 8, 10, 20, 8, 10), Line(20, 8, 10, 20, 0, 10), Line(20, 0, 10, 10, 0, 10)), side),
            // Across the top, ending on the far face's edge
            _ => (Of(Line(10, 30, 10, 0, 12, 10)), far),
        };
        Result<Part> made = SplitFaces(block, [top, left], by);
        Divided(block, Get(made), 7, 12000);
        Diagnostic warning = Assert.Single(made.Diagnostics, d => d.Severity == Severity.Warning);
        Assert.Equal(ModelingDiagnostics.FaceNotSplit, warning.Code);
        Assert.True(Assert.Single(warning.Shapes).IsSame(left));
        // The two codes are never one
        Assert.NotEqual(ModelingDiagnostics.NotSplit, ModelingDiagnostics.FaceNotSplit);
    }

    // A curve from one face onto the next divides each given, and only those
    [Fact]
    public void A_curve_over_an_edge_divides_the_faces_given()
    {
        Part block = Block();
        Face top = Top(block), side = block.Faces().MinBy(f => f.Center().Y);
        Curve over = Of(Line(12, 30, 10, 12, 0, 10), Line(12, 0, 10, 12, 0, 0));
        Divided(block, Get(SplitFaces(block, [top, side], over)), 8, 12000);
        Divided(block, Get(SplitFaces(block, [top], over)), 7, 12000);
    }

    // Where a cylinder's seam lies is no matter: every answer the same whatever the angle
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(Math.PI)]
    [InlineData(6)]
    public void A_seam_is_no_cut(double angle)
    {
        Part rod = new Cylinder(10, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Face side = rod.Faces().Where(GeometryKind.Cylinder).Single();
        Edge Up(double a) => Line(10 * Math.Cos(a), 10 * Math.Sin(a), 0, 10 * Math.Cos(a), 10 * Math.Sin(a), 20);
        // One line along it doesn't divide a tube; two do, a ring does
        Assert.Equal(ModelingDiagnostics.NotSplit, SplitFaces(rod, [side], Of(Up(angle))).Error?.Code);
        Divided(rod, Get(SplitFaces(rod, [side], Of(Up(angle), Up(angle + 2)))), 4, 2000 * Math.PI);
        Divided(rod, Get(SplitFaces(rod, [side], Of(Ring(0, 0, 7, 10)))), 4, 2000 * Math.PI);
        // A round window across the seam or away from it: the same two pieces
        Part post = Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * (Part)new Cylinder(3, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        post = Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromRadians(angle)) * (At(0, 0, 10) * post);
        Part window = Get(SplitFaces(rod, [side], post));
        Divided(rod, window, 4, 2000 * Math.PI);
    }

    [Fact]
    public void A_sheet_is_split_as_a_part_is()
    {
        Sketch sheet = Side(0, Math.PI / 2);
        Sketch made = Get(SplitFaces(sheet, sheet.Faces(), Of(Edge.FromCurve(new CircleCurve3D(new Frame3D(new Point3D(0, 0, 5), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10), new Interval(0, Math.PI / 2)).Value)));
        Divided(sheet, made, 2);
        Assert.Contains(made.Faces(), f => Math.Abs(f.Area - 25 * Math.PI) < Tol);
    }

    [Fact]
    public void Pieces_keep_the_faces_tags_and_the_rest_theirs()
    {
        Part block = Block();
        block = (Part)block.WithTag("top", Top(block)).WithTag("foot", block.Faces().MinBy(f => f.Center().Z));
        Result<Part> made = SplitFaces(block, [Top(block)], Of(Ring(20, 15, 10, 5)));
        Assert.Equal(2, Get(made).Tagged("top").Value.Count);
        Assert.Single(Get(made).Tagged("foot").Value);
        Assert.DoesNotContain(made.Diagnostics, d => d.Severity == Severity.Warning);
    }

    [Fact]
    public void Faces_of_another_part_and_nothing_to_split_by_are_the_callers_fault()
    {
        Part block = Block(), other = Block();
        Assert.Equal(ModelingDiagnostics.ForeignSelection, SplitFaces(block, [Top(other)], Of(Ring(20, 15, 10, 5))).Error?.Code);
        Assert.ThrowsAny<ArgumentException>(() => SplitFaces(block, [], Of(Ring(20, 15, 10, 5))));
        Assert.ThrowsAny<ArgumentException>(() => SplitFaces(block, [Top(block)], new Curve()));
    }

    // ---- extend ----

    private static Edge NearestTo(ModelShape s, double x, double y, double z) => s.Edges().MinBy(e => e.DistanceTo(new Point3D(x, y, z)));

    [Fact]
    public void A_quarter_cylinder_goes_on_along_its_axis_and_round_it()
    {
        Sketch sheet = Side(0, Math.PI / 2);
        Edge arc = NearestTo(sheet, 10 * Math.Cos(0.7), 10 * Math.Sin(0.7), 20), side = NearestTo(sheet, 0, 10, 10);
        Sketch up = Get(ExtendSheet(sheet, arc, 5));
        Assert.Equal(Math.PI / 2 * 10 * 25, up.Area, Tol);
        Assert.Equal((1, 4), (up.Faces().Count, up.Edges().Count));
        Assert.Equal(GeometryKind.Cylinder, up.Faces()[0].GeometryKind);
        Sketch round = Get(ExtendSheet(sheet, side, 5));
        Assert.Equal((Math.PI / 2 * 10 + 5) * 20, round.Area, Tol);
        Assert.Equal((1, 4), (round.Faces().Count, round.Edges().Count));
        // All the way round is 3/4 of the turn, 47.12: past it is refused, naming it, and just short of it builds
        Result<Sketch> far = ExtendSheet(sheet, side, 48);
        Refused(far, ConstructionDiagnostics.ExtendFailed, "the face again, round its surface");
        Assert.Equal(15 * Math.PI, Limit(far), Tol);
        Assert.Equal(20 * (20 * Math.PI - 0.1), Get(ExtendSheet(sheet, side, 15 * Math.PI - 0.1)).Area, Tol);
    }

    [Fact]
    public void A_tubes_end_goes_on()
    {
        Sketch tube = Side();
        Sketch made = Get(ExtendSheet(tube, NearestTo(tube, 0, 10, 20), 4));
        Assert.Equal(20 * Math.PI * 24, made.Area, Tol);
        Assert.Single(made.Faces());
        Refused(ExtendSheet(tube, tube.Edges().Single(e => e.GeometryKind == GeometryKind.Line), 4), ConstructionDiagnostics.ExtendFailed, "seam");
    }

    [Fact]
    public void A_flat_sheet_goes_on_square_to_a_straight_edge()
    {
        Sketch square = new Rectangle(20, 10);
        Sketch made = Get(ExtendSheet(square, NearestTo(square, 10, 0, 0), 5));
        Assert.Equal(250, made.Area, Tol);
        Assert.Equal((1, 4), (made.Faces().Count, made.Edges().Count));
        // Facing down it goes the same way
        Sketch down = new([(Face)(-square.Faces()[0])]);
        made = Get(ExtendSheet(down, NearestTo(down, 10, 0, 0), 5));
        Assert.Equal(250, made.Area, Tol);
        Assert.Equal(15, made.Bounds().Value.Maximum.X, Tol);
        Assert.True(made.Faces()[0].NormalAt().Z < -0.99);
        // A triangle's side: square to it, a rectangle on it
        Sketch triangle = Get(FillOutline(Of(Line(0, 0, 0, 12, 0, 0), Line(12, 0, 0, 0, 9, 0), Line(0, 9, 0, 0, 0, 0))));
        Assert.Equal(54 + 15 * 2, Get(ExtendSheet(triangle, NearestTo(triangle, 6, 4.5, 0), 2)).Area, Tol);
        // A round edge has no sides to go on by
        Sketch disc = new Circle(5);
        Refused(ExtendSheet(disc, disc.Edges()[0], 1), ConstructionDiagnostics.ExtendFailed, "isn't straight");
    }

    [Fact]
    public void A_cone_stops_at_its_tip_and_a_sphere_at_its_pole()
    {
        var frame = new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        // A cone of 45 degrees, radius 10 at the foot, 5 at the top: the tip is 5 sqrt 2 further along it
        var cone = new ConicalSurface(frame, Angle.FromRadians(-Math.PI / 4), 10);
        Sketch sheet = new([Face.FromSurface(cone, (new Interval(0, 2), new Interval(0, 5 * Math.Sqrt(2)))).Value]);
        Edge top = NearestTo(sheet, 5 * Math.Cos(1), 5 * Math.Sin(1), 5);
        double reach = 3;
        double r = 5 - reach / Math.Sqrt(2);
        Assert.Equal((10 + r) / 2 * (5 * Math.Sqrt(2) + reach) * 2, Get(ExtendSheet(sheet, top, reach)).Area, Tol);
        Result<Sketch> past = ExtendSheet(sheet, top, 8);
        Refused(past, ConstructionDiagnostics.ExtendFailed, "tip");
        Assert.Equal(5 * Math.Sqrt(2), Limit(past), Tol);
        Refused(ExtendSheet(sheet, NearestTo(sheet, 7.5, 0, 2.5), 1), ConstructionDiagnostics.ExtendFailed, "different distances");

        // A band of a sphere of 10 from its equator to 30 degrees, and on to 60: Archimedes
        var ball = new SphericalSurface(frame, 10);
        Sketch band = new([Face.FromSurface(ball, (new Interval(0, 2), new Interval(0, Math.PI / 6))).Value]);
        Edge edge = NearestTo(band, 10 * Math.Cos(Math.PI / 6) * Math.Cos(1), 10 * Math.Cos(Math.PI / 6) * Math.Sin(1), 5);
        Assert.Equal(2 * 100 * Math.Sin(Math.PI / 3), Get(ExtendSheet(band, edge, 10 * Math.PI / 6)).Area, Tol);
        Refused(ExtendSheet(band, edge, 11), ConstructionDiagnostics.ExtendFailed, "pole");
    }

    [Fact]
    public void An_extruded_curve_stops_where_the_curve_does()
    {
        var spline = new BSplineCurve3D([new(0, 0, 0), new(5, 8, 0), new(12, -3, 0), new(20, 4, 0)], [0, 1], [4, 4], 3);
        var drawn = new ExtrusionSurface(spline, new Direction3D(0, 0, 1));
        Sketch sheet = new([Face.FromSurface(drawn, (new Interval(0, 0.6), new Interval(0, 10))).Value]);
        double whole = Edge.FromCurve(spline).Value.ToCurve().Length, had = Edge.FromCurve(spline, new Interval(0, 0.6)).Value.ToCurve().Length;
        Point3D at = spline.Evaluate(0.6), mid = spline.Evaluate(0.3);
        Edge side = NearestTo(sheet, at.X, at.Y, 5), top = NearestTo(sheet, mid.X, mid.Y, 10);
        Assert.Equal((had + 2) * 10, Get(ExtendSheet(sheet, side, 2)).Area, 1e-5);
        Assert.Equal(had * 13, Get(ExtendSheet(sheet, top, 3)).Area, 1e-5);
        Result<Sketch> past = ExtendSheet(sheet, side, whole);
        Refused(past, ConstructionDiagnostics.ExtendFailed, "end of the surface's own curve");
        Assert.Equal(whole - had, Limit(past), 1e-5);
    }

    [Fact]
    public void A_sheet_that_would_meet_itself_isnt_extended()
    {
        // A U: its inner side moved across the gap meets the other leg, 10 away
        Sketch u = Get(new Rectangle(30, 30).Subtract(At(0, 5, 0) * (Sketch)new Rectangle(10, 20)));
        Edge inner = NearestTo(u, -5, 6, 0);
        Refused(ExtendSheet(u, inner, 12), ConstructionDiagnostics.ExtendFailed, "meet the sheet away from the edge");
        // Within the gap it still runs along the gap's foot
        Refused(ExtendSheet(u, inner, 3), ConstructionDiagnostics.ExtendFailed, "running along another of its edges");
        // A free edge of an L of two faces, and the edge they share
        Part box = new Box(10, 10, 10, align: Align.Minimum);
        Sketch corner = Get(Sew([.. box.Faces().Where(f => f.Center().Z < 1e-6 || f.Center().X < 1e-6).Select(f => (IShape)f)]));
        Assert.Equal(2, corner.Faces().Count);
        Refused(ExtendSheet(corner, NearestTo(corner, 0, 5, 0), 3), ConstructionDiagnostics.ExtendFailed, "a face on each side");
        Sketch longer = Get(ExtendSheet(corner, NearestTo(corner, 10, 5, 0), 3));
        Assert.Equal(230, longer.Area, Tol);
        Assert.Equal((2, 7), (longer.Faces().Count, longer.Edges().Count));
    }

    [Fact]
    public void A_holes_edge_isnt_extended()
    {
        Sketch holed = Get(new Rectangle(30, 30).Subtract(new Rectangle(8, 8)));
        Refused(ExtendSheet(holed, NearestTo(holed, 4, 0, 0), 2), ConstructionDiagnostics.ExtendFailed, "The edge is a hole's");
        Assert.Equal(900 - 64 + 30 * 6, Get(ExtendSheet(holed, NearestTo(holed, 15, 0, 0), 6)).Area, Tol);
    }

    [Fact]
    public void An_extended_face_and_its_edge_keep_their_tags()
    {
        Sketch sheet = Side(0, Math.PI / 2);
        Edge arc = NearestTo(sheet, 10 * Math.Cos(0.7), 10 * Math.Sin(0.7), 20);
        sheet = (Sketch)sheet.WithTag("side", sheet.Faces()[0]).WithTag("rim", arc);
        Result<Sketch> made = ExtendSheet(sheet, arc, 5);
        Assert.Single(Get(made).Tagged("side").Value);
        Assert.Equal(25, Get(made).TaggedEdge("rim").Value.Center().Z, Tol);
        Assert.DoesNotContain(made.Diagnostics, d => d.Severity == Severity.Warning);
        Assert.ThrowsAny<ArgumentException>(() => ExtendSheet(sheet, arc, 0));
        Assert.ThrowsAny<ArgumentException>(() => ExtendSheet(sheet, arc, double.NaN));
        Assert.Equal(ModelingDiagnostics.ForeignSelection, ExtendSheet(sheet, Side().Edges()[0], 1).Error?.Code);
    }

    // ---- untrim ----

    [Fact]
    public void A_flat_sheets_holes_are_filled_all_or_one()
    {
        Sketch sheet = Get(new Rectangle(20, 20).Subtract([(IShape)(At(4, 0, 0) * (Sketch)new Circle(3)), At(-5, 0, 0) * (Sketch)new Rectangle(4, 4)]));
        Sketch whole = Get(UntrimFace(sheet, sheet.Faces()[0]));
        Assert.Equal(400, whole.Area, Tol);
        Assert.Equal((1, 4), (whole.Faces().Count, whole.Edges().Count));
        Sketch one = Get(UntrimFace(sheet, sheet.Faces()[0], [sheet.Edges().Single(e => e.GeometryKind == GeometryKind.Circle)]));
        Assert.Equal(400 - 16, one.Area, Tol);
        Refused(UntrimFace(whole, whole.Faces()[0]), ConstructionDiagnostics.UntrimFailed, "no holes");
        Refused(UntrimFace(sheet, sheet.Faces()[0], [NearestTo(sheet, 10, 0, 0)]), ConstructionDiagnostics.UntrimFailed, "isn't on a hole");
    }

    [Theory]
    [InlineData(0)]
    [InlineData(45)]
    [InlineData(170)]
    public void A_cylinders_window_is_filled_whether_or_not_it_crosses_the_seam(double degrees)
    {
        // Through one wall only, at any angle to the seam
        Part bar = Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(degrees)) * (At(10, 0, 10) * (Part)new Box(10, 6, 6));
        foreach (Sketch sheet in new[] { Side(), Side(-1, Math.PI + 1) })
        {
            Sketch holed = Holed(sheet, bar);
            Assert.True(holed.Area < sheet.Area - 30);
            Assert.Single(holed.Faces());
            Sketch made = Get(UntrimFace(holed, holed.Faces()[0]));
            Assert.Equal(sheet.Area, made.Area, Tol);
            Assert.True(made.IsValid);
            Assert.Equal(sheet.Edges().Count, made.Edges().Count);
        }
    }

    // Windows up a tube, two of them across its seam: filled one by one or all at once
    [Fact]
    public void Windows_across_a_seam_are_filled_one_by_one()
    {
        Sketch tube = Side();
        Part Bar(double z, double degrees) => Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(degrees)) * (At(10, 0, z) * (Part)new Box(10, 4, 3));
        Sketch holed = Get(tube.Subtract([(IShape)Bar(4, 0), Bar(10, 5), Bar(16, 180)]));
        Assert.Single(holed.Faces());
        // Each is as wide as the bar on the circle: 2 asin(4 / 20) of a turn of radius 10
        double window = 3 * 10 * 2 * Math.Asin(0.2);
        Assert.Equal(400 * Math.PI - 3 * window, holed.Area, Tol);
        Sketch whole = Get(UntrimFace(holed, holed.Faces()[0]));
        Assert.Equal((400 * Math.PI, 3), (Math.Round(whole.Area, 6) == Math.Round(400 * Math.PI, 6) ? 400 * Math.PI : whole.Area, whole.Edges().Count));
        foreach (double z in new[] { 4.0, 10, 16 })
        {
            Edge of = holed.Edges().Where(GeometryKind.Circle).MinBy(e => Math.Abs(e.Center().Z - (z + 1.5)));
            Sketch one = Get(UntrimFace(holed, holed.Faces()[0], [of]));
            Assert.Equal(400 * Math.PI - 2 * window, one.Area, Tol);
            Assert.True(one.IsValid);
            Refused(ExtendSheet(holed, of, 1), ConstructionDiagnostics.ExtendFailed, "The edge is a hole's");
        }
    }

    [Fact]
    public void A_solids_face_is_copied_out_and_not_filled_in_place()
    {
        Part block = Get(((Part)new Box(20, 20, 10, align: Align.Minimum)).Subtract(At(10, 10, 5) * (Part)new Cylinder(4, 30)));
        Sketch lid = Get(UntrimFace(Top(block)));
        Assert.Equal(400, lid.Area, Tol);
        Assert.Equal((1, 4), (lid.Faces().Count, lid.Edges().Count));
        Assert.Equal(4000 - 160 * Math.PI, block.Volume, Tol);
        Sketch shell = new(block.Faces());
        Refused(UntrimFace(shell, Top(shell)), ConstructionDiagnostics.UntrimFailed, "another face uses its edge");
        // A tube's rings go round it: outlines, not holes
        Refused(UntrimFace(Side().Faces()[0]), ConstructionDiagnostics.UntrimFailed, "no holes");
    }

    [Fact]
    public void A_hole_another_face_stands_in_isnt_filled()
    {
        Sketch plate = Get(new Rectangle(20, 20).Subtract(new Circle(5)));
        // A post's side through the hole, clear of its edge; a disc lying in it; and one well above it
        Sketch post = new([Face.FromSurface(new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, -5), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 2), (new Interval(0, 2 * Math.PI), new Interval(0, 10))).Value]);
        foreach (Sketch other in new[] { post, new Circle(2) })
        {
            Sketch both = new([.. plate.Faces(), .. other.Faces()]);
            Refused(UntrimFace(both, both.Faces().First(f => f.InnerWires().Count > 0)), ConstructionDiagnostics.UntrimFailed, "another face of the sheet");
        }
        Sketch clear = new([.. plate.Faces(), .. (At(0, 0, 3) * (Sketch)new Circle(2)).Faces()]);
        Assert.Equal(400 + 4 * Math.PI, Get(UntrimFace(clear, clear.Faces().First(f => f.InnerWires().Count > 0))).Area, Tol);
    }

    // ---- where a seam, a pole or a tip lies ----

    private static Placement Turned(double degrees) => Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(degrees));

    // A circle about any axis through its middle
    private static Edge Circle(double x, double y, double z, double r, double nx, double ny, double nz) =>
        Edge.FromCurve(new CircleCurve3D(new Frame3D(new Point3D(x, y, z), new Direction3D(nx, ny, nz), Math.Abs(nz) > 0.9 ? new Direction3D(1, 0, 0) : new Direction3D(0, 0, 1)), r)).Value;

    private static void Pieces(ModelShape before, ModelShape after, params double[] areas)
    {
        Assert.True(after.IsValid);
        double[] made = [.. after.Faces().Select(f => f.Area).Order()], wanted = [.. areas.Order()];
        Assert.Equal(wanted.Length, made.Length);
        for (int i = 0; i < made.Length; i++)
            Assert.Equal(wanted[i], made[i], 1e-4);
        Assert.Equal(before.Volume, after.Volume, 1e-4);
    }

    public static TheoryData<double> Seams => new() { 0, 30, 90, 180, 271 };

    // A ball is the same wherever its seam lies: cuts through both poles, through one, and round neither
    [Theory]
    [MemberData(nameof(Seams))]
    public void A_ball_is_split_alike_wherever_its_seam_is(double seam)
    {
        Part ball = Turned(seam) * (Part)new Sphere(10);
        double all = 400 * Math.PI;
        Edge equator = Ring(0, 0, 0, 10), across = Circle(0, 0, 0, 10, 0, 1, 0), along = Circle(0, 0, 0, 10, 1, 0, 0);
        Pieces(ball, Get(SplitFaces(ball, ball.Faces(), Of(across))), all / 2, all / 2);
        Pieces(ball, Get(SplitFaces(ball, ball.Faces(), Of(equator, across))), all / 4, all / 4, all / 4, all / 4);
        Pieces(ball, Get(SplitFaces(ball, ball.Faces(), Of(equator, across, along))), [.. Enumerable.Repeat(all / 8, 8)]);
        Pieces(ball, Get(SplitFaces(ball, ball.Faces(), Of(Ring(0, 0, 5, Math.Sqrt(75))))), all / 4, all * 3 / 4);
        // Viviani's curve touches itself, wherever the seam: two lunes and the rest
        Part post = At(5, 0, -20) * (Part)new Cylinder(5, 40, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Pieces(ball, Get(SplitFaces(ball, ball.Faces(), post)), 100 * (Math.PI - 2), 100 * (Math.PI - 2), all - 200 * (Math.PI - 2));
        // Half a circle joins the poles and parts nothing, along the seam or not
        Edge half = Edge.FromCurve(new CircleCurve3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, -1, 0), new Direction3D(0, 0, -1)), 10), new Interval(0, Math.PI)).Value;
        Assert.Equal(ModelingDiagnostics.NotSplit, SplitFaces(ball, ball.Faces(), Of(half)).Error?.Code);
    }

    // A post that touches a ball from inside, moved in and out: three pieces, two, or refused; never two where there are three
    [Fact]
    public void A_cut_that_touches_itself_is_right_or_refused()
    {
        double lune = 100 * (Math.PI - 2);
        foreach (double seam in new[] { 0.0, -10, -90, 40, 75, 133 })
            foreach (Placement place in new[] { Placement.Translation(0, 0, 0), At(1.2e6, 3.4e6, -0.7e6) * Placement.Rotation(Angle.FromDegrees(17), Angle.FromDegrees(-33), Angle.FromDegrees(59)) })
            {
                Part ball = place * (Turned(seam) * (Part)new Sphere(10));
                Part post = place * (At(5, 0, -20) * (Part)new Cylinder(5, 40, align: new Alignment(Align.Center, Align.Center, Align.Minimum)));
                Result<Part> made = SplitFaces(ball, ball.Faces(), post);
                if (made.IsSuccess)
                    Pieces(ball, made.Value, lune, lune, 400 * Math.PI - 2 * lune);
                else if (OperatingSystem.IsWindows() || made.Error?.Code != DiagnosticCode.InvalidResult) // Linux refuses one as an invalid result
                    Refused(made, ModelingDiagnostics.NotSplit, "touches it, or all but does, at");
            }
    }

    // A piece that keeps its seam and bulges out over it, beside a neck and through a mouth; and what is built on it after
    [Theory]
    [InlineData(-10)]
    [InlineData(20)]
    [InlineData(25)]
    [InlineData(100)]
    [InlineData(150)]
    public void A_piece_that_bulges_over_its_seam_can_be_built_on(double seam)
    {
        Part ball = Turned(seam) * (Part)new Sphere(10);
        Part post = At(5.1, 0, -20) * (Part)new Cylinder(5, 40, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Part necked = Get(SplitFaces(ball, ball.Faces(), post));
        Assert.Equal(2, necked.Faces().Count);
        Assert.Equal(ball.Area, necked.Area, 1e-3);

        Part rod = Turned(seam) * (Part)new Cylinder(10, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Edge Round(double z, double from, double to) => Edge.FromCurve(new CircleCurve3D(new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10), new Interval(from, to)).Value;
        Edge Up(double a, double from, double to) => Line(10 * Math.Cos(a), 10 * Math.Sin(a), from, 10 * Math.Cos(a), 10 * Math.Sin(a), to);
        Curve hook = Of(Round(5, -0.2, 2.8), Up(2.8, 5, 7), Round(7, -0.1, 2.8), Up(-0.1, 7, 13), Round(13, -0.1, 2.8), Up(2.8, 13, 15), Round(15, -0.2, 2.8), Up(-0.2, 5, 15));
        Part marked = Get(SplitFaces(rod, [rod.Faces().Where(GeometryKind.Cylinder).Single()], hook));
        double piece = 10 * (3 * 10 - 2.9 * 6);
        Pieces(rod, marked, 100 * Math.PI, 100 * Math.PI, piece, 400 * Math.PI - piece);
        foreach ((Part whole, Part split) in new[] { (ball, necked), (rod, marked) })
            foreach (Part cut in new[] { At(25, 0, 0) * (Part)new Box(50, 50, 50), At(9, 1, 9) * (Part)new Box(6, 6, 6), At(-9, 1, 3) * (Part)new Box(6, 6, 6) })
            {
                Part left = Get(split.Subtract(cut));
                Assert.True(left.IsValid);
                Assert.Equal(Get(whole.Subtract(cut)).Volume, left.Volume, 1e-3);
            }
    }

    // One that winds past a turn is refused: a Boolean couldn't cut it after
    [Fact]
    public void A_piece_that_winds_more_than_a_turn_is_refused()
    {
        Part rod = new Cylinder(10, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Face side = rod.Faces().Where(GeometryKind.Cylinder).Single();
        Curve Two(double turns)
        {
            Edge Helix(double from) => Edge.FromCurve(new LineCurve2D(new Point2D(from, 0), new Direction2D(2 * Math.PI * turns, 20)),
                new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10),
                new Interval(0, Math.Sqrt(4 * Math.PI * Math.PI * turns * turns + 400))).Value;
            return Of(Helix(0), Helix(Math.PI));
        }
        Assert.Equal(4, Get(SplitFaces(rod, [side], Two(0.4))).Faces().Count);
        Assert.Contains("wind round it more than once", SplitFaces(rod, [side], Two(1)).Error?.Message, StringComparison.Ordinal);
    }

    [Theory]
    [MemberData(nameof(Seams))]
    public void A_cone_and_a_ring_are_split_alike_wherever_their_seams_are(double seam)
    {
        Part cone = Turned(seam) * (Part)new Cone(10, 0, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Face side = cone.Faces().Where(GeometryKind.Cone).Single();
        double area = side.Area;
        Sketch wall = Placement.Rotation(Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)) * (Sketch)new Rectangle(50, 50);
        Pieces(cone, Get(SplitFaces(cone, [side], wall)), area / 2, area / 2, 100 * Math.PI);
        Part ring = Turned(seam) * (Part)new Torus(10, 3);
        double all = 120 * Math.PI * Math.PI;
        Pieces(ring, Get(SplitFaces(ring, ring.Faces(), wall)), all / 2, all / 2);
        Pieces(ring, Get(SplitFaces(ring, ring.Faces(), Of(Circle(10, 0, 0, 3, 0, 1, 0), Circle(0, 10, 0, 3, 1, 0, 0)))), all / 4, all * 3 / 4);
        // One ring round the tube opens it and parts nothing
        Assert.Equal(ModelingDiagnostics.NotSplit, SplitFaces(ring, ring.Faces(), Of(Circle(10, 0, 0, 3, 0, 1, 0))).Error?.Code);
    }

    // A cut that touches a hole at one point, with a seam to close: the hole stays a loop of its own
    [Theory]
    [InlineData(0)]
    [InlineData(25)]
    [InlineData(90)]
    public void A_cut_that_touches_a_hole_is_made(double seam)
    {
        Sketch tube = Get((Turned(seam) * Side()).Subtract(At(0, 0, 10) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * (Part)new Cylinder(3, 50)));
        foreach (double y in new[] { -3.0, 3, -2, 0, 5 })
        {
            Sketch made = Get(SplitFaces(tube, tube.Faces(), At(0, y, 5) * Placement.Rotation(Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)) * (Sketch)new Rectangle(90, 90)));
            Assert.Equal(2, made.Faces().Count);
            Assert.Equal(tube.Area, made.Area, 1e-5);
            Assert.True(made.IsValid);
        }
    }

    // A sheet of 13 x 13 poles, 40 wide, by the height of each
    private static Sketch Poles(Func<int, int, double> height, double from = 0, double to = 1)
    {
        const int n = 13;
        Point3D[] poles = [.. Enumerable.Range(0, n * n).Select(k => new Point3D(40.0 * (k / n) / (n - 1), 40.0 * (k % n) / (n - 1), height(k / n, k % n)))];
        double[] knots = [.. Enumerable.Range(0, n - 2).Select(i => i / (n - 3.0))];
        int[] times = [.. Enumerable.Range(0, n - 2).Select(i => i == 0 || i == n - 3 ? 4 : 1)];
        return new([Face.FromSurface(new BSplineSurface(new Grid<Point3D>(poles, n, n), knots, knots, times, times, 3, 3), (new Interval(from, to), new Interval(from, to))).Value]);
    }

    // Two free-form sheets whose crossing the section finds three quarters of, where the split gave nine pieces in silence: the whole of it is as
    // long as a walk over a fine grid of the two makes it
    [Theory]
    [InlineData(2, 156.194)]
    [InlineData(1, 150.456)]
    [InlineData(0.3, 148.657)]
    public void A_crossing_of_free_form_faces_is_whole(double height, double crossing)
    {
        Sketch sheet = Poles((i, _) => height * Math.Sin(1.6 * i), 0.1, 0.9), by = Poles((_, j) => height * Math.Sin(1.7 * j));
        Sketch made = Get(SplitFaces(sheet, sheet.Faces(), by));
        Assert.Equal(10, made.Faces().Count);
        Assert.Equal(crossing, made.Edges().Sum(e => e.Length) - sheet.Edges().Sum(e => e.Length), 0.01);
        Assert.Equal(sheet.Area, made.Area, 1e-4);
        Assert.True(made.IsValid);
    }

    // Corrugated sheets, one across the other: as many pieces as a fine grid of their closed form counts, where up to 16 were lost
    [Theory]
    [InlineData(2, 6, 0.5, 24)]
    [InlineData(3, 3, 0.5, 15)]
    [InlineData(5, 2, 0.5, 17)]
    public void A_thick_corrugated_sheet_across_another_leaves_no_piece_out(int waves, int across, double height, int pieces)
    {
        BSplineCurve3D Wave(int count, double length) => BSplineCurve3D.Interpolate([.. Enumerable.Range(0, count * 12 + 1).Select(i =>
            new Point3D(length * i / (count * 12), 0, height * Math.Sin(2 * Math.PI * i / 12)))]).Value;
        BSplineCurve3D one = Wave(waves, 40), other = Wave(across, 44);
        Sketch sheet = new([Face.FromSurface(new ExtrusionSurface(one, new Direction3D(0, 1, 0)), (new Interval(one.FirstParameter, one.LastParameter), new Interval(0, 30))).Value]);
        Edge low = Edge.FromCurve(other).Value, high = Edge.FromCurve((Curve3D)other.Transformed(Transform3D.Translation(new Vector3D(0, 0, 0.8)))).Value;
        Point3D a = other.Evaluate(other.FirstParameter), b = other.Evaluate(other.LastParameter);
        Sketch section = Get(FillOutline(Of(low, high, Line(a.X, 0, a.Z, a.X, 0, a.Z + 0.8), Line(b.X, 0, b.Z, b.X, 0, b.Z + 0.8))));
        Part slab = Get(Extrude(section, 44));
        slab = At(0, slab.Center().Y > 0 ? -44 : 0, 0) * slab;
        Part thick = At(-2, -3.1, 0.13) * (Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(90)) * slab);
        Sketch made = Get(SplitFaces(sheet, sheet.Faces(), thick));
        Assert.Equal(pieces, made.Faces().Count);
        Assert.Equal(sheet.Area, made.Area, 1e-4);
    }

    // A small ball in the middle of a smooth free-form sheet, whose crossing the section of the whole sheet knew only roughly
    [Fact]
    public void A_small_ball_cuts_a_wide_dome()
    {
        double[] knots = [0, 1];
        int[] times = [4, 4];
        Point3D[] poles = [.. Enumerable.Range(0, 16).Select(k => new Point3D(40.0 * (k / 4) / 3, 40.0 * (k % 4) / 3, k is 5 or 6 or 9 or 10 ? 12 : 0))];
        var surface = new BSplineSurface(new Grid<Point3D>(poles, 4, 4), knots, knots, times, times, 3, 3);
        Sketch dome = new([Face.FromSurface(surface).Value]);
        foreach (double radius in new[] { 0.2, 0.5, 1 })
        {
            Point3D p = surface.Evaluate(0.3, 0.6);
            Sketch made = Get(SplitFaces(dome, dome.Faces(), At(p.X, p.Y, p.Z) * (Part)new Sphere(radius)));
            Assert.Equal(2, made.Faces().Count);
            // A disc of that radius, all but flat
            Assert.InRange(made.Faces().Min(f => f.Area) / (Math.PI * radius * radius), 0.995, 1.005);
        }
        // Letters whose edges lie off the dome by more than its own tolerance
        Part letters = At(20, 20, -5) * Get(Extrude((Sketch)new Text("Kerf", 6), 25));
        Assert.Equal(6, Get(SplitFaces(dome, dome.Faces(), letters)).Faces().Count);
    }

    // A tiny cut beside a good one is made too: alone or with it, on a free-form sheet
    [Fact]
    public void A_tiny_cut_beside_another_is_not_dropped()
    {
        Sketch sheet = Poles((i, j) => 2 * Math.Sin(1.15 * i) * Math.Cos(j));
        sheet.Faces()[0].TryGetSurface(out Surface? surface);
        Part Egg(double u, double v, double size)
        {
            Point3D p = surface!.Evaluate(u, v);
            return At(p.X, p.Y, p.Z) * Scale((Part)new Sphere(1), new Vector3D(size, 0.7 * size, 0.5 * size));
        }
        foreach (double size in new[] { 0.2, 0.05, 0.02 })
        {
            Assert.Equal(2, Get(SplitFaces(sheet, sheet.Faces(), Egg(0.31, 0.42, size))).Faces().Count);
            Assert.Equal(3, Get(SplitFaces(sheet, sheet.Faces(), new Part([Egg(0.31, 0.42, size), Egg(0.72, 0.61, 3)]))).Faces().Count);
        }
    }

    private static readonly Frame3D Ground = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
    private static bool Stands(Face f) => Math.Abs(f.NormalAt(f.Center()).Z) < 0.5;
    private static bool IsRound(Face f) => f.GeometryKind != GeometryKind.Plane;
    private static Sketch Sheet(double x, double y, double z, double aboutX = 0, double aboutY = 0, double aboutZ = 0) =>
        At(x, y, z) * (Placement.Rotation(Angle.FromDegrees(aboutX), Angle.FromDegrees(aboutY), Angle.FromDegrees(aboutZ)) * (Sketch)new Rectangle(1000, 1000));

    // One side of a parting line drafted, the other left as it was: a draft goes on over an edge marked smooth, so the cut's edges aren't
    // marked so. With the mark every piece leaned, in silence (12000 for 11980.3471 in the first case)
    [Theory]
    [InlineData(40, 30, 10, 5, 3)]
    [InlineData(40, 30, 10, 3, 3)]
    [InlineData(40, 30, 10, 7.5, 1)]
    [InlineData(25, 60, 20, 8, 5)]
    [InlineData(400, 300, 100, 35, 10)]
    [InlineData(4, 3, 1, 0.4, 0.5)]
    public void A_draft_of_one_piece_of_a_split_face_leans_that_piece_alone(double length, double width, double height, double cut, double degrees)
    {
        Part block = new Box(length, width, height, align: Align.Minimum);
        Part split = Get(SplitFaces(block, [block.Faces().MaxBy(f => f.Center().X)], Sheet(length, 0, cut)));
        Face[] ends = [.. split.Faces().Where(f => f.Center().X > length - 1e-9).OrderBy(f => f.Center().Z)];
        Assert.Equal(2, ends.Length);
        double tangent = Math.Tan(degrees * Math.PI / 180);
        foreach (int way in new[] { 1, -1 })
        {
            foreach ((Face piece, double tall, int sign) in new[] { (ends[0], cut, 1), (ends[1], height - cut, -1) })
            {
                Part drafted = Get(Draft(split, [piece], new Frame3D(new Point3D(0, 0, cut), new Direction3D(0, 0, 1)), Angle.FromDegrees(way * degrees)));
                Assert.True(drafted.IsValid);
                Assert.Equal(1, (block.Volume + way * sign * width * tall * tall * tangent / 2) / drafted.Volume, 1e-9);
            }
        }
    }

    // All the pieces of a flat face drafted at once are refused by the draft, never built wrong; drafted before it is split, the part is right
    [Theory]
    [InlineData("top halved, sides whole")]
    [InlineData("levelled")]
    [InlineData("tilted")]
    [InlineData("in three")]
    [InlineData("in five")]
    public void A_draft_of_all_pieces_of_a_split_face_is_refused(string which)
    {
        (Part whole, Func<Part, Part> cut) = Divided(which);

        Result<Part> after = Drafted(cut(whole));
        Assert.False(after.IsSuccess);
        Assert.Equal(ModelingDiagnostics.DraftFailed, after.Error!.Code);
        Part before = Get(Drafted(whole)), both = cut(before);
        Assert.True(both.IsValid);
        Assert.Equal(before.Volume, both.Volume, 1e-6);
        Assert.Equal(cut(whole).Faces().Count, both.Faces().Count);
    }

    // All the pieces of a round face drafted at once are drafted as one face (decision 3931: faces of one surface that go to one surface move as
    // one): the solid is the drafted whole's, and the split is gone (faces not drafted keep theirs); dividing it again gives the pieces
    [Theory]
    [InlineData("rod levelled")]
    [InlineData("rod halved")]
    [InlineData("rod, lid and side")]
    [InlineData("tube halved")]
    [InlineData("rod in four")]
    public void A_draft_of_all_pieces_of_a_split_round_face_is_the_drafted_wholes_with_the_split_gone(string which)
    {
        (Part whole, Func<Part, Part> cut) = Divided(which);
        Part split = cut(whole);
        split = (Part)split.WithTag("piece", split.Faces().Where(Stands).First());

        Part after = Get(Drafted(split)), before = Get(Drafted(whole));

        Assert.True(after.IsValid);
        Assert.Equal(before.Volume, after.Volume, 1e-6);
        Assert.Equal(before.Faces().Count(Stands), after.Faces().Count(Stands));
        Part again = cut(after);
        Assert.True(again.IsValid);
        Assert.Equal(before.Volume, again.Volume, 1e-6);
        Assert.Equal(split.Faces().Count, again.Faces().Count);
        // (a tag on one piece is on the one face the pieces become, as after the merge at the end of a Boolean)
        Assert.Single(after.Tagged("piece").Value);
    }

    private static Result<Part> Drafted(Part p) => Draft(p, p.Faces().Where(Stands), Ground, Angle.FromDegrees(3));

    // A part and the cut that divides its faces, by name
    private static (Part Whole, Func<Part, Part> Cut) Divided(string which)
    {
        Part box = At(0, 0, 10) * (Part)new Box(20, 16, 20);
        var upright = new Alignment(Align.Center, Align.Center, Align.Minimum);
        Part rod = new Cylinder(10, 20, align: upright), turned = Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(25)) * rod;
        Part tube = Get(rod.Subtract(At(0, 0, -1) * (Part)new Cylinder(6, 30, align: upright)));
        (Part Whole, Func<Face, bool> Cut, Sketch[] By) given = which switch
        {
            "top halved, sides whole" => (box, f => !Stands(f) && f.Center().Z > 10, [Sheet(1, 0, 0, 0, 90)]),
            "levelled" => (box, _ => true, [Sheet(0, 0, 7)]),
            "tilted" => (box, _ => true, [Sheet(0, 0, 10, 20, 15)]),
            "rod levelled" => (turned, IsRound, [Sheet(0, 0, 7)]),
            "rod halved" => (turned, IsRound, [Sheet(0, 0, 7, 90)]),
            "rod, lid and side" => (rod, _ => true, [Sheet(0, 0, 7, 90, 0, 30)]),
            "tube halved" => (tube, _ => true, [Sheet(0, 0, 7, 90, 0, 30)]),
            "in three" => (box, Stands, [Sheet(0, 0, 6), Sheet(0, 0, 13)]),
            "in five" => (box, Stands, [Sheet(0, 0, 4), Sheet(0, 0, 8), Sheet(0, 0, 12), Sheet(0, 0, 16)]),
            _ => (rod, IsRound, [Sheet(0, 0, 6), Sheet(0, 0, 13), Sheet(0, 0, 7, 90, 0, 30)]),
        };
        (Part whole, Func<Face, bool> cut, Sketch[] by) = given;
        return (whole, p => by.Aggregate(p, (now, sheet) => Get(SplitFaces(now, now.Faces().Where(cut), sheet))));
    }

    private static Part Upright(double radius, double height) => new Cylinder(radius, height, align: new Alignment(Align.Center, Align.Center, Align.Minimum));

    // A cone with a ball through its side, and a ball thousands of times smaller whose cut the kernel's section loses: alone it is refused, and beside
    // the good one it is said
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void A_body_whose_cut_is_lost_beside_a_good_one_is_warned_of(int lost)
    {
        Part cone = new Cone(1.2, 0.6, 2.4, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Face side = cone.Faces().Single(IsRound);
        Part good = At(0.9, 0, 1.2) * (Part)new Sphere(0.3);
        // Places on the side tried until so many are refused alone
        var small = new List<Part>();
        for (int k = 0; k < 400 && small.Count < lost; k++)
        {
            double turn = 1.7 + 0.0071 * k, z = 0.3 + 0.0043 * k, r = 1.2 - z / 4;
            Part ball = At(r * Math.Cos(turn), r * Math.Sin(turn), z) * (Part)new Sphere(0.00012);
            Result<Part> alone = SplitFaces(cone, [side], ball);
            if (!alone.IsSuccess && alone.Error!.Message.Contains("no crossing of them", StringComparison.Ordinal))
                small.Add(ball);
        }
        Assert.True(small.Count == lost, "The section found every one of 400 tiny cuts: this test needs others.");
        Result<Part> made = SplitFaces(cone, [side], new Part([good, .. small]));
        Assert.Equal(cone.Faces().Count + 1, Get(made).Faces().Count);
        Diagnostic said = Assert.Single(made.Diagnostics, d => d.Severity == Severity.Warning);
        Assert.Equal(ModelingDiagnostics.FaceNotSplit, said.Code);
        Assert.True(Assert.Single(said.Shapes).IsSame(side));
        Assert.Contains(lost == 1 ? "Body 2, at " : "2 of the 3 bodies", said.Message, StringComparison.Ordinal);
        if (lost == 2)
            Assert.Contains("; 3, at ", said.Message, StringComparison.Ordinal);
    }

    // On a seam or a pole a hair-thin pin divides the face or is warned of, whether centred there, to one side or only grazing it: a pin along X
    // meets a cylinder just on its seam, and one of radius 0.0001 was lost there with nothing said
    [Theory]
    [InlineData("rod")]
    [InlineData("cone")]
    [InlineData("ball")]
    [InlineData("ball by its pole")]
    [InlineData("ball at its pole")]
    [InlineData("ring, inner seam")]
    [InlineData("ring, tube's seam")]
    [InlineData("ring, both seams")]
    public void A_cut_lost_on_a_seam_is_warned_of(string which)
    {
        var upright = new Alignment(Align.Center, Align.Center, Align.Minimum);
        (Part Body, Point3D Place, Vector3D Out, ModelShape Good) Ball(double up) =>
            (new Sphere(15), new Point3D(15 * Math.Cos(up), 0, 15 * Math.Sin(up)), new Vector3D(Math.Cos(up), 0, Math.Sin(up)), Sheet(0, 0, -6));
        Part ring = new Torus(14, 4), far = At(-14, 0, 0) * (Part)new Sphere(5);
        (Part Body, Point3D Place, Vector3D Out, ModelShape Good) given = which switch
        {
            "rod" => (Upright(10, 30), new Point3D(10, 0, 8), new Vector3D(1, 0, 0), Sheet(0, 0, 20)),
            "cone" => (new Cone(12, 6, 24, align: upright), new Point3D(10, 0, 8), new Vector3D(1, 0, 0), Sheet(0, 0, 18)),
            "ball" => Ball(0.4),
            "ball by its pole" => Ball(Math.PI / 2 - 1e-3),
            "ball at its pole" => Ball(Math.PI / 2),
            "ring, inner seam" => (ring, new Point3D(0, 18, 0), new Vector3D(0, 1, 0), At(14, 0, 0) * (Part)new Sphere(5)),
            "ring, tube's seam" => (ring, new Point3D(14 + 4 * Math.Cos(1), 0, 4 * Math.Sin(1)), new Vector3D(Math.Cos(1), 0, Math.Sin(1)), far),
            _ => (ring, new Point3D(18, 0, 0), new Vector3D(1, 0, 0), far),
        };
        Face side = given.Body.Faces().Single(IsRound);
        int whole = Get(SplitFaces(given.Body, [side], given.Good)).Faces().Count;
        Vector3D along = which == "ring, inner seam" ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        foreach (double radius in new[] { 1e-3, 1e-4, 1e-5 })
        {
            foreach (double beside in new[] { 0, 0.5, 0.999, 1, 1.5 })
            {
                Part pin = Placement.FromFrame(new Frame3D(given.Place - given.Out + beside * radius * along, new Direction3D(given.Out.X, given.Out.Y, given.Out.Z))) * Upright(radius, 2);
                Result<Part> made = SplitFaces(given.Body, [side], (ModelShape)Compound.Create([given.Good is Sketch sheet ? (Shape)sheet : (Shape)(Part)given.Good, (Shape)pin]));
                if (!made.IsSuccess)
                    continue;
                bool said = made.Diagnostics.Any(d => d.Code == ModelingDiagnostics.FaceNotSplit && d.Message.Contains("given to split by", StringComparison.Ordinal));
                Assert.True(made.Value.Faces().Count == whole + (said ? 0 : 1), $"{which}, a pin of radius {radius}, {beside} radii beside: {made.Value.Faces().Count} faces, {(said ? "warned" : "nothing said")}");
            }
        }
    }

    // The same over a face's real edge, the pin's middle a little outside it or inside
    [Theory]
    [InlineData(1)]
    [InlineData(100)]
    public void A_cut_lost_over_an_edge_is_warned_of(double scale)
    {
        Part rod = Upright(10 * scale, 30 * scale), block = new Box(40 * scale, 40 * scale, 30 * scale, align: Align.Minimum);
        foreach ((Part body, Point3D edge) in new[] { (rod, new Point3D(10 * scale, 0, 30 * scale)), (block, new Point3D(40 * scale, 17 * scale, 30 * scale)) })
        {
            Face side = body == rod ? body.Faces().Single(IsRound) : body.Faces().MaxBy(f => f.Center().X);
            Sketch level = At(0, 0, 12 * scale) * (Sketch)new Rectangle(1000 * scale, 1000 * scale);
            int whole = Get(SplitFaces(body, [side], level)).Faces().Count;
            foreach (double radius in new[] { 1e-3, 1e-4, 3e-5 })
            {
                foreach (double inside in new[] { -0.5, 0.5, 1.2, 5 })
                {
                    Part pin = At(edge.X - 3 * scale, edge.Y, edge.Z - inside * radius * scale) * (Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * Upright(radius * scale, 8 * scale));
                    Result<Part> made = SplitFaces(body, [side], (ModelShape)Compound.Create([(Shape)level, (Shape)pin]));
                    if (!made.IsSuccess)
                        continue;
                    bool said = made.Diagnostics.Any(d => d.Code == ModelingDiagnostics.FaceNotSplit && d.Message.Contains("given to split by", StringComparison.Ordinal));
                    Assert.True(made.Value.Faces().Count == whole + (said ? 0 : 1), $"A pin of radius {radius * scale}, {inside} radii inside: {made.Value.Faces().Count} faces, {(said ? "warned" : "nothing said")}");
                }
            }
        }
    }

    // A body that touches a face, stands on it, meets its outline or cuts another of the faces misses nothing
    [Theory]
    [InlineData("a ball resting")]
    [InlineData("a ball under")]
    [InlineData("a rod lying")]
    [InlineData("a thin rod lying")]
    [InlineData("a cone on its tip")]
    [InlineData("a cone lying")]
    [InlineData("a cube on its corner")]
    [InlineData("a block standing")]
    [InlineData("a block beside, flush")]
    [InlineData("a pin that stops short")]
    [InlineData("a slab over all of it")]
    [InlineData("cuts the side, touches the top")]
    [InlineData("a pin and its double")]
    [InlineData("a wall shared")]
    [InlineData("panels, one touching")]
    [InlineData("a hair's cut")]
    public void A_body_that_only_touches_a_face_is_not_warned_of(string which)
    {
        Part block = Block(), pin = At(30, 20, 5) * Upright(3, 10);
        Face top = Top(block), side = block.Faces().MaxBy(f => f.Center().X);
        Placement Lying(double x, double y, double z) => At(x, y, z) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0));
        // The panels: down to touch the top along x = 8, up, and down through it at x = 18
        Sketch panels = new(Get(Extrude(Get(FillOutline(Of(Line(2, 0, 18, 8, 0, 10), Line(8, 0, 10, 13, 0, 20), Line(13, 0, 20, 18, 0, 5), Line(18, 0, 5, 23, 0, 25), Line(23, 0, 25, 2, 0, 25), Line(2, 0, 25, 2, 0, 18)))), 100, new ModelExtrudeOptions { BothDirections = true }))
            .Faces().Where(f => Math.Abs(f.NormalAt(f.Center()).Y) < 0.5 && f.Center().Z < 21 && f.Center().X > 2.5));
        (IShape Other, int More, Face[] Faces) given = which switch
        {
            "a ball resting" => (At(10, 10, 12) * (Part)new Sphere(2), 1, [top]),
            "a ball under" => (At(10, 10, 8) * (Part)new Sphere(2), 1, [top]),
            "a rod lying" => (Lying(5, 10, 12) * Upright(2, 8), 1, [top]),
            "a thin rod lying" => (Lying(5, 10, 10.001) * Upright(0.001, 2), 1, [top]),
            "a cone on its tip" => (At(10, 10, 10) * (Part)new Cone(0, 2, 5, align: new Alignment(Align.Center, Align.Center, Align.Minimum)), 1, [top]),
            "a cone lying" => (At(10, 10, 10) * (Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(45), Angle.FromDegrees(0)) * (Part)new Cone(0, 3, 3, align: new Alignment(Align.Center, Align.Center, Align.Minimum))), 1, [top]),
            "a cube on its corner" => (At(10, 10, 10) * (Placement.Rotation(Angle.FromDegrees(0), Angle.FromRadians(-Math.Atan(Math.Sqrt(2))), Angle.FromDegrees(0)) * (Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(-45)) * (Part)new Box(2, 2, 2, align: Align.Minimum))), 1, [top]),
            "a block standing" => (At(5, 5, 10) * (Part)new Box(4, 4, 4, align: Align.Minimum), 2, [top]),
            "a block beside, flush" => (At(-5, 5, 0) * (Part)new Box(5, 5, 20, align: Align.Minimum), 1, [top]),
            "a pin that stops short" => (At(10, 10, 2) * Upright(2, 5), 1, [top]),
            "a slab over all of it" => (At(0, 0, 10) * (Part)new Box(40, 30, 2, align: Align.Minimum), 1, [top]),
            "cuts the side, touches the top" => (At(39, 10, 6) * (Part)new Box(4, 4, 4, align: Align.Minimum), 3, [top, side]),
            "a pin and its double" => (At(30, 20, 5) * Upright(3, 10), 1, [top]),
            "a wall shared" => (new Part([At(5, 5, 5) * (Part)new Box(4, 4, 10, align: Align.Minimum), At(9, 5, 5) * (Part)new Box(4, 4, 10, align: Align.Minimum)]), 3, [top]),
            "panels, one touching" => (panels, 0, [top]),
            _ => (At(10, 10, 5) * Upright(0.0001, 10), 2, [top]),
        };
        Result<Part> made = SplitFaces(block, given.Faces, (ModelShape)Compound.Create([(Shape)pin, given.Other is Sketch sheet ? (Shape)sheet : (Shape)(Part)given.Other]));
        Part split = Get(made);
        Assert.Equal(block.Volume, split.Volume, 1e-6);
        Assert.DoesNotContain(made.Diagnostics, d => d.Message.Contains("given to split by", StringComparison.Ordinal));
        if (given.More > 0 && which != "cuts the side, touches the top")
            Assert.Equal(block.Faces().Count + given.More, split.Faces().Count);
    }

    // Read back from STEP every piece leans, by a fault of the draft's own; cleaned and split again, one does
    [Fact]
    public void A_split_part_from_STEP_is_cleaned_and_split_again_to_draft_one_piece()
    {
        Part block = Block();
        Part Cut(Part p) => Get(SplitFaces(p, [p.Faces().MaxBy(f => f.Center().X)], Sheet(40, 0, 5)));
        using var file = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(Cut(block), file).IsSuccess);
        file.Position = 0;
        var read = new Part([.. Get(Importers.ImportStep(file)).Solids()]);
        Assert.Equal(7, read.Faces().Count);
        Part again = Cut(read.Clean());
        Face upper = again.Faces().Where(f => f.Center().X > 40 - 1e-6).MaxBy(f => f.Center().Z);
        Part drafted = Get(Draft(again, [upper], new Frame3D(new Point3D(0, 0, 5), new Direction3D(0, 0, 1)), Angle.FromDegrees(3)));
        Assert.Equal(12000 - 375 * Math.Tan(3 * Math.PI / 180), drafted.Volume, 1e-6);
    }

    // The line a cut makes is drawn as an edge, not as a seam
    [Fact]
    public void A_cut_is_drawn_sharp()
    {
        Part block = Block(), rod = new Cylinder(10, 20);
        foreach ((Part whole, Part split) in new[]
        {
            (block, Get(SplitFaces(block, block.Faces().Where(Stands), Sheet(0, 0, 5)))),
            (block, Get(SplitFaces(block, [Top(block)], Of(Ring(20, 15, 10, 4))))),
            (rod, Get(SplitFaces(rod, rod.Faces().Where(IsRound), Sheet(0, 0, 3)))),
        })
        {
            Edge[] made = [.. split.Edges().Where(e => !e.IsDegenerate && !whole.Edges().Any(o => !o.IsDegenerate && o.DistanceTo(e.PositionAt(0.3)) < 1e-6 && o.DistanceTo(e.PositionAt(0.6)) < 1e-6))];
            Assert.NotEmpty(made);
            foreach (HiddenLineMethod method in new[] { HiddenLineMethod.Exact, HiddenLineMethod.Polygonal })
            {
                var lines = Get(((Shape)split).ProjectLines(Camera.Isometric, new DrawingOptions { Method = method })).Edges;
                foreach (Edge edge in made)
                {
                    var drawn = lines.Where(l => l.Source.IsSame(edge)).ToArray();
                    Assert.NotEmpty(drawn);
                    Assert.All(drawn, l => Assert.Equal(LineKind.Sharp, l.Kind));
                }
            }
        }
    }

    // What doesn't ask how a cut's edge is marked gives the unsplit part's result
    [Fact]
    public void A_split_part_is_filleted_chamfered_and_hollowed_as_the_whole_one()
    {
        Part block = Block(), rod = At(20, 0, 0) * (Part)new Cylinder(10, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        foreach ((Part whole, Part split) in new[]
        {
            (block, Get(SplitFaces(block, [Top(block)], Sheet(20, 0, 0, 0, 90)))),
            (block, Get(SplitFaces(block, block.Faces().Where(Stands), Sheet(0, 0, 5)))),
            (rod, Get(SplitFaces(rod, rod.Faces().Where(IsRound), Sheet(0, 0, 8)))),
            (rod, Get(SplitFaces(rod, rod.Faces().Where(IsRound), Sheet(20, 0, 0, 0, 90)))),
        })
        {
            Assert.Equal(Get(Hollow(whole, -1)).Volume, Get(Hollow(split, -1)).Volume, 1e-4);
            Edge rim = whole.Edges().Where(e => !e.IsDegenerate).MaxBy(e => e.Center().Z);
            Edge[] same = [.. split.Edges().Where(e => !e.IsDegenerate && rim.DistanceTo(e.Center()) < 1e-6 && rim.DistanceTo(e.PositionAt(0.2)) < 1e-6)];
            Assert.Equal(Get(Fillet(whole, [rim], 1)).Volume, Get(Fillet(split, same, 1)).Volume, 1e-4);
            Assert.Equal(Get(Chamfer(whole, [rim], 1)).Volume, Get(Chamfer(split, same, 1)).Volume, 1e-4);
        }
    }

    // A fitted sheet that runs steeply near its sides, where the post passes through it five times and the section of it whole finds two: six
    // pieces, or refused, where it gave three in silence
    [Theory]
    [InlineData(1)]
    [InlineData(3)]
    public void A_crossing_the_section_loses_is_refused(double radius)
    {
        const int n = 25;
        var points = new Point3D[n * n];
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                double x = 20.0 * i / (n - 1), y = 20.0 * j / (n - 1);
                points[i * n + j] = new Point3D(x, y, Math.Sin(0.6 * x + 0.3) * Math.Sin(0.6 * y + 0.7));
            }
        Sketch sheet = new([Face.FromSurface(BSplineSurface.Approximate(new Grid<Point3D>(points, n, n)).Value).Value]);
        Result<Sketch> made = SplitFaces(sheet, sheet.Faces(), At(10, 9, -10) * (Part)new Cylinder(radius, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum)));
        if (made.IsSuccess)
            Assert.Equal(6, made.Value.Faces().Count);
        else
            Assert.Equal(ModelingDiagnostics.NotSplit, made.Error!.Code);
    }

    // Nor is a crossing that was found whole taken for a lost one: free-form sheets by a level plane, with the pieces a fine grid counts
    [Theory]
    [InlineData(3, 9, -0.9, 7)]
    [InlineData(6, 8, -0.9, 5)]
    [InlineData(9, 7, 0.4, 5)]
    public void A_crossing_found_whole_is_not_refused(int seed, int n, double level, int pieces)
    {
        var random = new Random(seed);
        var poles = new Point3D[n * n];
        double[] heights = [.. Enumerable.Range(0, n * n).Select(_ => random.NextDouble() * 5 - 2.5)];
        for (int i = 0; i < n * n; i++)
            poles[i] = new Point3D(20.0 * (i / n) / (n - 1), 20.0 * (i % n) / (n - 1), heights[i]);
        double[] knots = [.. Enumerable.Range(0, n - 2).Select(i => i / (n - 3.0))];
        int[] times = [.. Enumerable.Range(0, n - 2).Select(i => i == 0 || i == n - 3 ? 4 : 1)];
        Sketch sheet = new([Face.FromSurface(new BSplineSurface(new Grid<Point3D>(poles, n, n), knots, knots, times, times, 3, 3)).Value]);
        Assert.Equal(pieces, SplitFaces(sheet, sheet.Faces(), At(10, 10, level) * (Sketch)new Rectangle(60, 60)).Value.Faces().Count);
    }

    // A folded sheet of steps, some a thousandth as long in the parameters as the rest, has every crossing found or none kept
    [Theory]
    [InlineData(1)]
    [InlineData(0.03)]
    [InlineData(0.001)]
    public void Uneven_knots_hide_no_crossing(double span)
    {
        var steps = new BSplineCurve3D([new(0, -1, 0), new(5, 1, 0), new(10, -1, 0), new(15, 1, 0), new(20, -1, 0)], [0, span, 2 * span, 1 + 2 * span, 2 + 2 * span], [2, 1, 1, 1, 2], 1);
        Sketch sheet = new([Face.FromSurface(new ExtrusionSurface(steps, new Direction3D(0, 0, 1)), (new Interval(0, 2 + 2 * span), new Interval(0, 20))).Value]);
        Result<Sketch> made = SplitFaces(sheet, sheet.Faces(), At(10, 0, 10) * (Placement.Rotation(Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)) * (Sketch)new Rectangle(90, 90)));
        if (made.IsSuccess)
            Assert.Equal(5, made.Value.Faces().Count);
        else
            Refused(made, ModelingDiagnostics.NotSplit, "that part of the crossing wasn't found");
    }

    // The pieces of a revolved spline cover it, wherever the cut crosses its seam
    [Theory]
    [InlineData(35, 15)]
    [InlineData(20, -40)]
    public void A_slanting_plane_splits_a_revolved_spline(double a, double b)
    {
        var profile = new BSplineCurve3D([.. Enumerable.Range(0, 6).Select(i => new Point3D(i % 2 == 0 ? 14 : 10, 0, 4 * i))], [0, 1, 2, 3], [4, 1, 1, 4], 3);
        Sketch sheet = new([Face.FromSurface(new RevolutionSurface(profile, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)))).Value]);
        Placement place = At(0, 0, 9) * Placement.Rotation(Angle.FromDegrees(a), Angle.FromDegrees(b), Angle.FromDegrees(0));
        Sketch split = Get(SplitFaces(sheet, sheet.Faces(), place * (Sketch)new Rectangle(90, 90)));
        Assert.InRange(split.Faces().Count, 2, 4);
        Near(sheet.Area, split.Area, 1e-5 * sheet.Area);
        Assert.True(split.IsValid);
    }

    // A crossing the section knows only to within a large part of the size makes slivers
    [Fact]
    public void A_crossing_found_only_roughly_is_refused()
    {
        const double k = 30;
        Edge side = Edge.FromCurve(BSplineCurve3D.Interpolate([new(8 * k, 0, 0), new(11 * k, 0, 7 * k), new(6 * k, 0, 14 * k), new(9 * k, 0, 20 * k)]).Value).Value;
        Sketch half = Get(FillOutline(Of(side, Line(9 * k, 0, 20 * k, 0, 0, 20 * k), Line(0, 0, 20 * k, 0, 0, 0), Line(0, 0, 0, 8 * k, 0, 0))));
        Part vase = Get(Revolve(half, Axis3D.ZAxis));
        Part bar = At(-30 * k, 0.5 * k, 5 * k) * (Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * (Part)new Cylinder(2 * k, 60 * k, align: new Alignment(Align.Center, Align.Center, Align.Minimum)));
        Face round = vase.Faces().Single(f => f.GeometryKind != GeometryKind.Plane);
        Result<Part> made = SplitFaces(vase, [round], bar);
        if (made.IsSuccess)
            Assert.Equal(5, made.Value.Faces().Count);
        else
            Refused(made, ModelingDiagnostics.NotSplit, "too roughly");
    }

    [Fact]
    public void A_long_line_passing_over_a_face_is_seen()
    {
        Part block = Block();
        Refused(SplitFaces(block, [Top(block)], Of(Ring(20, 20, 10, 3), Line(-448.75, 7, 11, 551.25, 7, 11))), ModelingDiagnostics.NotSplit, "passes over it without lying on it");
    }

    [Fact]
    public void A_long_helix_splits_a_rod()
    {
        Part rod = new Cylinder(10, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Face side = rod.Faces().Single(f => f.GeometryKind != GeometryKind.Plane);
        // One helix from rim to rim leaves one piece, winding round: nothing is divided
        Assert.Equal(ModelingDiagnostics.NotSplit, SplitFaces(rod, [side], Placement.Translation(0, 0, -2) * new Curve(new Helix(24.0 / 25, 24, 10).Edges())).Error?.Code);
    }

    // A face whose surface folds over inside the hole isn't filled, whatever its outline or other holes
    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    public void A_hole_isnt_filled_over_a_fold(bool clipped, bool another)
    {
        foreach (double push in new[] { 0.0, 25 })
        {
            var poles = new Point3D[81];
            for (int i = 0; i < 81; i++)
                poles[i] = new Point3D(2.5 * (i / 9) + (i == 40 ? push : 0), 2.5 * (i % 9), 0);
            double[] knots = [.. Enumerable.Range(0, 7).Select(i => i / 6.0)];
            int[] times = [4, 1, 1, 1, 1, 1, 4];
            var net = new BSplineSurface(new Grid<Point3D>(poles, 9, 9), knots, knots, times, times, 3, 3);
            Wire Loop(params double[] at)
            {
                Point2D[] corners = [.. at.Chunk(2).Select(static p => new Point2D(p[0], p[1]))];
                return Wire.FromEdges([.. corners.Select((a, i) =>
                {
                    Vector2D way = corners[(i + 1) % corners.Length] - a;
                    return Edge.FromCurve(new LineCurve2D(a, new Direction2D(way.X, way.Y)), net, new Interval(0, way.Magnitude)).Value;
                })]).Value;
            }
            Wire outline = clipped ? Loop(0, 0, 1, 0, 1, 0.98, 0.98, 1, 0, 1) : Loop(0, 0, 1, 0, 1, 1, 0, 1);
            Wire large = Loop(0.1, 0.1, 0.1, 0.9, 0.9, 0.9, 0.9, 0.1);
            Wire[] holes = another ? [large, Loop(0.02, 0.02, 0.02, 0.05, 0.05, 0.05, 0.05, 0.02)] : [large];
            Point3D beside = net.Evaluate(0.1, 0.5);
            // The clipped corner's edge is straight in the parameters, not in space
            double corner = Enumerable.Range(0, 2000).Sum(i => (net.Evaluate(0.98 + 1e-5 * (i + 1), 0).X - net.Evaluate(0.98 + 1e-5 * i, 0).X) * (20 - net.Evaluate(0, 1 - 1e-5 * (i + 0.5)).Y));
            Sketch sheet = new([Face.FromSurface(net, null, outline, holes).Value]);
            Result<Sketch> made = UntrimFace(sheet, sheet.Faces()[0], [NearestTo(sheet, beside.X, beside.Y, 0)]);
            if (push > 0)
                Refused(made, ConstructionDiagnostics.UntrimFailed, "crosses itself");
            else
                Near(400 - (clipped ? corner : 0) - (another ? Math.Pow(net.Evaluate(0.05, 0).X - net.Evaluate(0.02, 0).X, 2) : 0), Get(made).Area, 1e-4);
        }
    }

    // An extruded curve that crosses itself further on isn't extended round to there, holed or not
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_sheet_isnt_extended_through_itself(bool holed)
    {
        var curve = new BSplineCurve3D([new(0, 0, 0), new(24, 16, 0), new(-8, 16, 0), new(16, 0, 0)], [0, 1], [4, 4], 3);
        Sketch sheet = new([Face.FromSurface(new ExtrusionSurface(curve, new Direction3D(0, 0, 1)), (new Interval(0, 0.1), new Interval(0, 10))).Value]);
        Point3D end = curve.Evaluate(0.1), middle = curve.Evaluate(0.05);
        if (holed)
            sheet = Holed(sheet, At(middle.X, middle.Y, 5) * (Part)new Sphere(1));
        // Nearly to the curve's far end, past where it crosses its beginning
        double round = Enumerable.Range(0, 4000).Sum(i => curve.Evaluate(0.1 + 0.88 * i / 4000).DistanceTo(curve.Evaluate(0.1 + 0.88 * (i + 1) / 4000)));
        Refused(ExtendSheet(sheet, NearestTo(sheet, end.X, end.Y, 5), round), ConstructionDiagnostics.ExtendFailed, "crosses itself");
    }

    // An offset curve's narrow wave is seen in its spline's own span
    [Fact]
    public void An_offset_curves_narrow_wave_isnt_square()
    {
        var spline = new BSplineCurve3D([new(0, 0, 0), new(5, 0, 0), new(9.95, 0, 0), new(9.97, 0, 0.02), new(10.03, 0, 0.02), new(10.05, 0, 0), new(15, 0, 0), new(20, 0, 0)],
            [0, 0.4975, 0.4985, 0.5015, 0.5025, 1], [4, 1, 1, 1, 1, 4], 3);
        Sketch sheet = new([Face.FromSurface(new ExtrusionSurface(new OffsetCurve3D(spline, 1, new Direction3D(0, 0, 1)), new Direction3D(0, 0, 1)), (new Interval(0, 1), new Interval(0, 10))).Value]);
        Refused(ExtendSheet(sheet, sheet.Edges().MaxBy(e => e.Center().Z), 4), ConstructionDiagnostics.ExtendFailed, "aren't square to the edge");
    }

    // The coverage sweep's stand-ins can't call these (a box's face has no hole to fill), so AssuranceCoverageTests lists them as not judged
    [Fact]
    public void What_the_sweep_cant_judge_states_its_assurance()
    {
        Part block = Block();
        Sketch holed = Holed(new Rectangle(20, 20), new Cylinder(5, 10));
        foreach (ModelShape made in new ModelShape[] { Get(SplitFaces(block, [Top(block)], Of(Ring(20, 15, 10, 5)))), Get(UntrimFace(holed, holed.Faces()[0])), Get(UntrimFace(holed.Faces()[0])) })
        {
            Assert.NotSame(ShapeAssurance.Unstated, made.Assurance);
            Assert.DoesNotContain("states no figures", made.Assurance.Reason);
        }
    }

    // A neighbour that shares only the edge's corner is met by the strip close to the edge
    [Theory]
    [InlineData(40)]
    [InlineData(1)]
    public void A_strip_doesnt_run_through_a_face_that_shares_its_corner(double distance)
    {
        Face square = Get(FillOutline(Of(Line(0, 0, 0, 10, 0, 0), Line(10, 0, 0, 10, 10, 0), Line(10, 10, 0, 0, 10, 0), Line(0, 10, 0, 0, 0, 0)))).Faces()[0];
        Face leaf = Get(FillOutline(Of(Line(10, 10, 0, 0, 10.02, 3), Line(0, 10.02, 3, 0, 10.02, -3), Line(0, 10.02, -3, 10, 10, 0)))).Faces()[0];
        Shape joined = Kerf.Booleans.BooleanOperations.Fuse([square], [leaf], new() { Simplify = false }).Value.Shape;
        Sketch sheet = new([.. joined.AllFaces().Select(static f => (Shape)f)]);
        Edge top = NearestTo(sheet, 5, 10, 0);
        Assert.Equal(1, sheet.Faces().Count(f => f.Edges().Any(e => e.IsSame(top))));
        Refused(ExtendSheet(sheet, top, distance), ConstructionDiagnostics.ExtendFailed, "meet");
    }

    // A body that only touches the face split is left as it was, corner for corner
    [Fact]
    public void A_body_beside_the_cut_is_left_alone()
    {
        Part two = new([Block().Solids()[0], (At(4, 0, 10) * (Part)new Box(6, 12, 10, align: Align.Minimum)).Solids()[0]]);
        Face top = two.Faces().Single(f => Math.Abs(f.Center().Z - 10) < 1e-9 && f.Area > 1000);
        Part split = Get(SplitFaces(two, [top], Of(Line(-20, 5, 10, 60, 5, 10))));
        Assert.Equal(13, split.Faces().Count);
        Assert.Equal(two.Solids()[1].Edges().Count, split.Solids()[1].Edges().Count);
        Assert.True(split.Solids()[1].IsSame(two.Solids()[1]));
        Near(two.Volume, split.Volume, 1e-6);
        // Both touching faces given: each is divided
        Face under = two.Faces().Single(f => Math.Abs(f.Center().Z - 10) < 1e-9 && f.Area < 1000);
        Assert.Equal(14, Get(SplitFaces(two, [top, under], Of(Line(-20, 5, 10, 60, 5, 10)))).Faces().Count);
    }

    [Fact]
    public void A_curve_beside_a_splitting_face_isnt_dropped()
    {
        Part block = Block();
        Sketch wall = At(12, 15, 10) * (Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * (Sketch)new Rectangle(90, 90));
        Shape Both(double z) => Compound.Create([(Shape)wall, (Shape)Ring(25, 15, z, 5)]);
        Refused(SplitFaces(block, [Top(block)], new Curve([Ring(25, 15, 12, 5)])), ModelingDiagnostics.NotSplit, "lie on it");
        Refused(SplitFaces(block, [Top(block)], new Sketch([.. Both(12).AllFaces().Select(static f => (Shape)f), .. Both(12).AllEdges().Where(static e => e.ToCurve().Length > 31 && e.ToCurve().Length < 32).Select(static e => (Shape)e)])),
            ModelingDiagnostics.NotSplit, "passes over it without lying on it");
    }

    // The axis is the limit however much more is asked for
    [Theory]
    [InlineData(29)]
    [InlineData(30)]
    [InlineData(100)]
    [InlineData(28300)]
    public void The_limit_at_the_axis_is_the_same_whatever_is_asked(double distance)
    {
        var line = BSplineCurve3D.Interpolate([new(20, 0, 0), new(5, 0, 15), new(-10, 0, 30)]).Value;
        Sketch sheet = new([Face.FromSurface(new RevolutionSurface(line, Axis3D.ZAxis), (new Interval(0, 2 * Math.PI), new Interval(0, 1.0 / 3))).Value]);
        Near(20 * Math.Sqrt(2) - line.Evaluate(1.0 / 3).DistanceTo(line.Evaluate(0)), Limit(ExtendSheet(sheet, sheet.Edges().MaxBy(e => e.Center().Z), distance)), 1e-4);
    }

    // A closed spline goes on past where its parameters start
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(20)]
    public void A_strip_goes_on_past_a_closed_splines_start(double distance)
    {
        var ring = BSplineCurve3D.Interpolate([.. Enumerable.Range(0, 24).Select(i => new Point3D(10 * Math.Cos(Math.PI * i / 12), 10 * Math.Sin(Math.PI * i / 12), 0))], new InterpolationOptions { Periodic = true }).Value;
        double turn = ring.LastParameter - ring.FirstParameter;
        Sketch sheet = new([Face.FromSurface(new ExtrusionSurface(ring, new Direction3D(0, 0, 1)), (new Interval(0.02 * turn, 0.2 * turn), new Interval(0, 7))).Value]);
        foreach (double end in new[] { 0.02, 0.2 })
        {
            Point3D at = ring.Evaluate(end * turn);
            Sketch longer = Get(ExtendSheet(sheet, NearestTo(sheet, at.X, at.Y, 3.5), distance));
            Near(sheet.Area + 7 * distance, longer.Area, 1e-4 * distance);
            Assert.True(longer.IsValid);
        }
        // Once round but for the part there is
        Point3D start = ring.Evaluate(0.02 * turn);
        Near(0.82 * 20 * Math.PI, Limit(ExtendSheet(sheet, NearestTo(sheet, start.X, start.Y, 3.5), 500)), 0.01);
    }

    [Fact]
    public void A_curve_inside_a_touching_face_cuts_too()
    {
        Part block = Block();
        Sketch lid = At(20, 15, 10) * (Sketch)new Rectangle(20, 16);
        Shape by = Compound.Create([(Shape)lid.Faces()[0], (Shape)Ring(20, 15, 10, 4)]);
        Shape split = Kerf.Features.FaceSplits.SplitFaces(block, [Top(block)], by).Value.Shape;
        Assert.Equal(8, split.AllFaces().Length);
    }

    [Fact]
    public void Bodies_keep_their_order()
    {
        Part a = new Box(10, 10, 10, align: Align.Minimum), b = At(50, 0, 0) * (Part)new Box(5, 5, 5, align: Align.Minimum), c = At(10, 10, 10) * (Part)new Box(7, 7, 7, align: Align.Minimum);
        Part three = new([a.Solids()[0], b.Solids()[0], c.Solids()[0]]);
        Face top = three.Solids()[0].Faces().MaxBy(f => f.Center().Z);
        Part split = Get(SplitFaces(three, [three.Faces().Single(f => f.Center().DistanceTo(top.Center()) < 1e-9)], Of(Line(-5, 4, 10, 15, 4, 10))));
        Assert.Equal([1000, 125, 343], split.Solids().Select(s => Math.Round(s.Volume, 6)));
    }

    // What doesn't split a face is never dropped beside what does: along the face's own seam, or passing over it
    [Fact]
    public void A_stray_beside_a_good_cut_is_refused()
    {
        Part rod = new Cylinder(10, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Face side = rod.Faces().Where(GeometryKind.Cylinder).Single();
        Refused(SplitFaces(rod, [side], Of(Ring(0, 0, 12, 10), Line(10, 0, 3, 10, 0, 8))), ModelingDiagnostics.NotSplit, "bounds nothing");
        Part block = Block();
        Refused(SplitFaces(block, [Top(block)], Of(Line(10, 0, 10, 10, 30, 10), Line(5, 5, 10.5, 30, 5, 10.5))), ModelingDiagnostics.NotSplit, "without lying on it, being 0.5 away");
    }

    // A tool that touches a face along a line, or its seam, is no cut
    [Fact]
    public void A_tools_seam_and_a_contact_cut_nothing()
    {
        Part block = Block();
        Part lying = At(20, 15, 14) * Placement.Rotation(Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)) * (Part)new Cylinder(4, 60);
        Refused(SplitFaces(block, [Top(block)], lying), ModelingDiagnostics.NotSplit, "touch it");
        Part ball = At(20, 15, 15) * (Part)new Sphere(5);
        Refused(SplitFaces(block, [Top(block)], ball), ModelingDiagnostics.NotSplit, "touch it");
        // A round face lying in the top, whose seam ends inside it: its rim cuts, and the seam doesn't
        Part rod = new Cylinder(10, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Sketch sleeve = At(0, 0, 5) * Side(height: 10);
        Pieces(rod, Get(SplitFaces(rod, [rod.Faces().Where(GeometryKind.Cylinder).Single()], sleeve)),
               100 * Math.PI, 100 * Math.PI, 100 * Math.PI, 100 * Math.PI, 200 * Math.PI);
    }

    [Fact]
    public void A_curve_that_crosses_itself_cuts_where_it_does()
    {
        Part block = Block();
        // A loop in the middle of a line right across: the two sides and the loop
        Edge loop = Edge.FromCurve(new BSplineCurve3D([new(0, 5, 10), new(60, 35, 10), new(-20, 35, 10), new(40, 5, 10)], [0, 1], [4, 4], 3)).Value;
        Divided(block, Get(SplitFaces(block, [Top(block)], Of(loop))), 8, 12000);
    }

    // ---- extend: the attack's cases ----

    // Moved and turned sheets of drawn and turned curves, wherever their parameters start
    [Fact]
    public void Extruded_and_revolved_sheets_go_on_wherever_they_are()
    {
        var bent = BSplineCurve3D.Interpolate([new(10, 0, 0), new(12, 0, 5), new(9, 0, 11), new(11, 0, 15)]).Value;
        Edge profile = Edge.FromCurve(bent).Value;
        double length = profile.Length;
        Placement[] places = [Placement.Translation(0, 0, 0), At(3, -7, 11) * Placement.Rotation(Angle.FromDegrees(25), Angle.FromDegrees(40), Angle.FromDegrees(-70))];
        foreach (Placement place in places)
        {
            Sketch drawn = place * new Sketch([Face.FromSurface(new ExtrusionSurface(bent, new Direction3D(0, 1, 0)), (new Interval(bent.FirstParameter, bent.LastParameter), new Interval(0, 8))).Value]);
            Edge top = drawn.Edges().First(e => Math.Abs(e.Length - length) < 1e-6);
            Assert.Equal(length * 11, Get(ExtendSheet(drawn, top, 3)).Area, 1e-5);
            Sketch turned = place * new Sketch([Face.FromSurface(new RevolutionSurface(bent, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), (new Interval(0, 1), new Interval(bent.FirstParameter, bent.LastParameter))).Value]);
            Assert.True(turned.IsValid);
            // The curve ends where the face does
            Assert.Equal(0, Limit(ExtendSheet(turned, turned.Edges().Where(GeometryKind.Circle).First(), 1)), Tol);
        }
    }

    // Past where the surface's parameters start, back over 0
    [Fact]
    public void A_sheet_goes_back_past_its_surfaces_start()
    {
        var torus = new ToroidalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10, 3);
        Sketch patch = new([Face.FromSurface(torus, (new Interval(0, 2), new Interval(0, 1))).Value]);
        double Band(double from, double to) => 2 * 3 * (10 * (to - from) + 3 * (Math.Sin(to) - Math.Sin(from)));
        Edge outer = NearestTo(patch, 13 * Math.Cos(1), 13 * Math.Sin(1), 0);
        Sketch made = Get(ExtendSheet(patch, outer, 3));
        Assert.Equal(Band(-1, 1), made.Area, Tol);
        Assert.Equal(4, made.Edges().Count);
        Sketch side = Side(0, 1);
        Assert.Equal(200 + 20 * 30, Get(ExtendSheet(side, NearestTo(side, 10, 0, 10), 30)).Area, Tol);
    }

    // The most there is, where the face isn't a plain rectangle round its surface
    [Fact]
    public void The_limit_round_a_surface_is_to_what_faces_the_edge()
    {
        // A quarter with a step: beside its lower half the face starts later
        Sketch side = Get(Side(0, 2).Subtract(At(10, 0, 15) * (Part)new Box(12, 12, 10)));
        Assert.Single(side.Faces());
        double cut = Math.Asin(0.6);
        Edge end = NearestTo(side, 10 * Math.Cos(2), 10 * Math.Sin(2), 10);
        Assert.Equal(10 * (2 * Math.PI - 2), Limit(ExtendSheet(side, end, 60)), 1e-5);
        // From the step's own edge, which faces the far end alone
        Edge step = NearestTo(side, 10 * Math.Cos(cut), 10 * Math.Sin(cut), 15);
        Assert.Equal(10 * (2 * Math.PI - (2 - cut)), Limit(ExtendSheet(side, step, 60)), 1e-5);
        // By less it runs along the step's foot
        Refused(ExtendSheet(side, step, 3), ConstructionDiagnostics.ExtendFailed, "running along another of its edges");
    }

    [Fact]
    public void A_strip_that_meets_another_face_at_a_point_is_refused()
    {
        Sketch plate = new Rectangle(10, 10);
        // A ball's face that touches the strip's middle from above, and one clear of it
        foreach ((double up, bool meets) in new[] { (3.0, true), (3.001, false) })
        {
            Sketch both = new([.. plate.Faces(), .. (At(9, 0, up) * (Part)new Sphere(3)).Faces()]);
            Result<Sketch> made = ExtendSheet(both, NearestTo(both, 5, 0, 0), 8);
            if (meets)
                Refused(made, ConstructionDiagnostics.ExtendFailed, "meet the sheet away from the edge");
            else
                Assert.Equal(180 + 36 * Math.PI, Get(made).Area, 1e-5);
        }
    }

    // One pole of 321 off the line: too narrow for points along the edge to find
    [Theory]
    [InlineData(0.02)]
    [InlineData(-1e-3)]
    public void An_edge_with_a_narrow_bump_isnt_straight(double bump)
    {
        Point3D[] poles = [.. Enumerable.Range(0, 321).Select(i => new Point3D(20.0 * i / 320, i == 165 ? bump : 0, 0))];
        var spline = new BSplineCurve3D(poles, [.. Enumerable.Range(0, 321).Select(i => (double)i)], [.. Enumerable.Range(0, 321).Select(i => i is 0 or 320 ? 2 : 1)], 1);
        Sketch sheet = Get(FillOutline(Of(Edge.FromCurve(spline).Value, Line(20, 0, 0, 20, 10, 0), Line(20, 10, 0, 0, 10, 0), Line(0, 10, 0, 0, 0, 0))));
        Refused(ExtendSheet(sheet, NearestTo(sheet, 4, 0, 0), 2), ConstructionDiagnostics.ExtendFailed, "isn't straight");
    }

    // Level at every eighth of its length, where the check once looked
    [Theory]
    [InlineData(4)]
    [InlineData(8)]
    [InlineData(16)]
    public void An_edge_that_waves_isnt_square_to_its_lines(int spans)
    {
        double third = 20.0 / spans / 3;
        List<Point3D> poles = [new(0, 0, 0)];
        for (int i = 0; i < spans; i++)
        {
            Point3D from = new(20.0 * i / spans, 0, i % 2), to = new(20.0 * (i + 1) / spans, 0, (i + 1) % 2);
            poles.AddRange([from + new Vector3D(third, 0, 0), to - new Vector3D(third, 0, 0), to]);
        }
        var wave = new BSplineCurve3D([.. poles], [.. Enumerable.Range(0, spans + 1).Select(i => (double)i)], [.. Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? 4 : 3)], 3);
        Sketch sheet = new([Face.FromSurface(new ExtrusionSurface(wave, new Direction3D(0, 0, 1)), (new Interval(0, spans), new Interval(0, 10))).Value]);
        Refused(ExtendSheet(sheet, sheet.Edges().MaxBy(e => e.Center().Z), 4), ConstructionDiagnostics.ExtendFailed, "aren't square to the edge");
    }

    [Fact]
    public void A_revolved_line_stops_at_its_axis()
    {
        var turned = new RevolutionSurface(new LineCurve3D(new Point3D(10, 0, 0), new Direction3D(-1, 0, 1)), new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        Sketch sheet = new([Face.FromSurface(turned, (new Interval(0, 2), new Interval(0, 5))).Value]);
        Edge top = sheet.Edges().MaxBy(e => e.Center().Z);
        Result<Sketch> made = ExtendSheet(sheet, top, 9.3);
        Refused(made, ConstructionDiagnostics.ExtendFailed, "the surface's axis");
        Assert.Equal(10 * Math.Sqrt(2) - 5, Limit(made), Tol);
        Assert.Equal(2 * 14.1 * (10 - 14.1 / Math.Sqrt(2) / 2), Get(ExtendSheet(sheet, top, 9.1)).Area, Tol);
    }

    // The least there is to go, and the same edge again and again
    [Fact]
    public void A_sheet_goes_on_by_the_least_and_a_hundred_times()
    {
        Sketch flat = new Rectangle(10, 10);
        foreach (double d in new[] { 1.5e-7, 2e-7, 5e-7, 1e-6, 1e-5 })
            Assert.True(ExtendSheet(flat, NearestTo(flat, 5, 0, 0), d).IsSuccess, $"by {d}");
        Sketch side = Side(0, 0.3);
        double at = 0.3;
        for (int i = 0; i < 100; i++, at += 0.05)
            side = Get(ExtendSheet(side, NearestTo(side, 10 * Math.Cos(at), 10 * Math.Sin(at), 10), 0.5));
        Assert.Equal(200 * at, side.Area, 1e-5);
        Assert.Equal(4, side.Edges().Count);
    }

    // The next face and its tag stay when the edge beside them goes on
    [Fact]
    public void A_neighbor_keeps_its_tag_when_a_sheet_goes_on()
    {
        Part can = new Cylinder(10, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Sketch cup = Get(Sew([.. can.Faces().Where(f => f.Center().Z < 19).Select(f => (IShape)f)]));
        cup = (Sketch)cup.WithTag("floor", cup.Faces().Where(GeometryKind.Plane).Single());
        Sketch made = Get(ExtendSheet(cup, NearestTo(cup, 10, 0, 20), 5));
        Assert.Single(made.Tagged("floor").Value);
        Assert.Equal(100 * Math.PI + 500 * Math.PI, made.Area, Tol);
    }

    // ---- untrim: holes a seam touches ----

    // Two sectors cut out of a tube, one either side of its seam, that share part of it, a corner, or one just touching it
    [Theory]
    [InlineData(5, 12, 8, 16)]
    [InlineData(5, 10, 10, 16)]
    [InlineData(5, 12, 5, 12)]
    [InlineData(5, 12, 7, 9)]
    [InlineData(5, 12, 0, 0)]
    public void Holes_that_run_along_a_seam_are_filled(double from, double to, double from2, double to2)
    {
        // On the seam's one side by 6, and on its other
        Part Sector(double low, double high, int side) => At(10, 3 * side, (low + high) / 2) * (Part)new Box(8, 6, high - low);
        Sketch holed = Side();
        holed = Holed(holed, Sector(from, to, 1));
        if (to2 > from2)
            holed = Holed(holed, Sector(from2, to2, -1));
        double wide = 10 * Math.Asin(0.6);
        Assert.Equal(400 * Math.PI - wide * (to - from + to2 - from2), holed.Area, Tol);
        Assert.Single(holed.Faces());
        Sketch whole = Get(UntrimFace(holed, holed.Faces()[0]));
        Assert.Equal(400 * Math.PI, whole.Area, Tol);
        Assert.True(whole.IsValid);
    }

    // A round window whose edge touches the seam, or crosses it by less than rounding shows
    [Theory]
    [InlineData(0)]
    [InlineData(3.1e-6)]
    [InlineData(-3.1e-6)]
    [InlineData(1e-3)]
    public void A_window_that_touches_a_seam_is_filled(double off)
    {
        Part post = At(0, 0, 10) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * (Part)new Cylinder(3, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        foreach (int side in new[] { 1, -1 })
        {
            Sketch holed = Holed(Side(), Turned(side * (Math.Asin(0.3) * 180 / Math.PI + off)) * post);
            Assert.True(holed.Area < 1229);
            Assert.Equal(400 * Math.PI, Get(UntrimFace(holed, holed.Faces()[0])).Area, 1e-5);
        }
    }

    // The guide's and the skill's examples
    [Fact]
    public void The_guides_examples_build()
    {
        Part block = new Box(40, 30, 10, align: Align.Minimum);
        Face top = block.Faces().OrderBy(Axis3D.ZAxis).Last();
        Part marked = SplitFaces(block, [top], Placement.At(new Point3D(20, 15, 10)) * new Curve(new Circle(5).Edges())).Value;
        Assert.Equal((7, 12000), (marked.Faces().Count, Math.Round(marked.Volume, 6)));
        Sketch sheet = new Rectangle(20, 10);
        Sketch longer = ExtendSheet(sheet, sheet.Edges().OrderBy(Axis3D.XAxis).Last(), 5).Value;
        Assert.Equal(250, longer.Area, Tol);
        Sketch holed = new Rectangle(20, 20).Subtract(new Circle(5)).Value;
        Assert.Equal(400, UntrimFace(holed, holed.Faces()[0]).Value.Area, Tol);
    }

    // ---- far from the origin ----

    public static TheoryData<double, double, double> FarPlaces => new() { { 3e5, -2e5, 1e5 }, { 1e6, 1e6, 0 }, { -4e6, 3e6, 2e6 }, { 1.1e7, 7, -3 } };

    /// <summary>The same part 0.4 to 11 km out (in millimetres), turned: volume, area, tags and refusals are the near one's.</summary>
    [Theory]
    [MemberData(nameof(FarPlaces))]
    public void Far_from_the_origin_all_is_as_near_it(double x, double y, double z)
    {
        Placement far = At(x, y, z) * Placement.Rotation(Angle.FromDegrees(20), Angle.FromDegrees(35), Angle.FromDegrees(50));
        // Coordinates at this distance are rounded to about 1e-9, and an area by that along its edges
        double within = 1e-4;

        Part block = Block();
        block = (Part)block.WithTag("top", Top(block)).WithTag("foot", block.Faces().MinBy(f => f.Center().Z));
        Part away = (Part)block.Moved(far);
        Part post = At(20, 15, 2) * (Part)new Cylinder(5, 20);
        foreach (IShape by in new IShape[] { new Curve(Of(Ring(20, 15, 10, 5)).Shape.Moved(far)), new Curve(Of(Line(0, 0, 10, 40, 30, 10)).Shape.Moved(far)), new Part(post.Shape.Moved(far)) })
        {
            Result<Part> made = SplitFaces(away, [away.TaggedFace("top").Value], by);
            Assert.Equal(12000, Get(made).Volume, within);
            Assert.Equal(3800, Get(made).Area, within);
            Assert.Equal(7, Get(made).Faces().Count);
            Assert.Equal(2, Get(made).Tagged("top").Value.Count);
            Assert.Single(Get(made).Tagged("foot").Value);
            Assert.DoesNotContain(made.Diagnostics, d => d.Severity == Severity.Warning);
        }

        Sketch sheet = Side(0, Math.PI / 2);
        sheet = (Sketch)sheet.WithTag("side", sheet.Faces()[0]).WithTag("rim", NearestTo(sheet, 10 * Math.Cos(0.7), 10 * Math.Sin(0.7), 20));
        Sketch quarter = (Sketch)sheet.Moved(far);
        Sketch up = Get(ExtendSheet(quarter, quarter.TaggedEdge("rim").Value, 5));
        Assert.Equal(125 * Math.PI, up.Area, within);
        Assert.Equal((1, 4), (up.Faces().Count, up.Edges().Count));
        Assert.Single(up.Tagged("side").Value);
        Assert.Single(up.Tagged("rim").Value);

        Sketch holed = Get(new Rectangle(20, 20).Subtract(new Circle(4)));
        holed = (Sketch)((Sketch)holed.WithTag("plate", holed.Faces()[0])).Moved(far);
        foreach (Sketch whole in new[] { Get(UntrimFace(holed, holed.Faces()[0])), Get(UntrimFace(holed.Faces()[0])) })
        {
            Assert.Equal(400, whole.Area, within);
            Assert.Equal((1, 4), (whole.Faces().Count, whole.Edges().Count));
        }
        Assert.Single(Get(UntrimFace(holed, holed.Faces()[0])).Tagged("plate").Value);
    }

    // So far out that neighboring numbers are further apart than points may be
    [Fact]
    public void A_sheet_isnt_extended_past_where_places_can_be_told_apart()
    {
        Sketch plate = new Rectangle(20, 10), side = Side(0, Math.PI / 2);
        Edge edge = NearestTo(plate, 10, 0, 0), rim = NearestTo(side, 10 * Math.Cos(0.7), 10 * Math.Sin(0.7), 20);
        Assert.Equal(200 + 10 * 1e6, Get(ExtendSheet(plate, edge, 1e6)).Area, 1);
        foreach (double distance in new[] { 1e9, 1e12, 1e300 })
        {
            Refused(ExtendSheet(plate, edge, distance), ConstructionDiagnostics.ExtendFailed, "so far out");
            Refused(ExtendSheet(side, rim, distance), ConstructionDiagnostics.ExtendFailed, "so far out");
        }
    }

    [Fact]
    public void An_empty_target_is_said_plainly()
    {
        Face face = Block().Faces()[0];
        Assert.Equal("An empty Part has no faces to split", Assert.Throws<InvalidOperationException>(() => SplitFaces(new Part(), [face], Block())).Message);
        Assert.Equal("An empty Sketch has no faces to split", Assert.Throws<InvalidOperationException>(() => SplitFaces(new Sketch(), [face], Block())).Message);
        Assert.Equal("An empty Sketch has no edge to extend", Assert.Throws<InvalidOperationException>(() => ExtendSheet(new Sketch(), Block().Edges()[0], 1)).Message);
        Assert.Equal("An empty Sketch has no face to untrim", Assert.Throws<InvalidOperationException>(() => UntrimFace(new Sketch(), face)).Message);
    }
}
