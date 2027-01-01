// GitHub issues 114 to 118: sweeps that came out wrong, or not as their sections, with nothing said. A sweep through
// several sections keeps their holes, pairs circles without a twist, and says where it strays between its sections and runs
// on past them; a sweep along a rail says where the rail leans its section or turns it over (kernel decisions 3660 to 3664).
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepIssuesTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static readonly Line Straight = new(P(0, 0, 0), P(0, 0, 30));

    private static Sketch Up(double z, Sketch sketch, double turn = 0) => (Sketch)(Placement.Translation(0, 0, z) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(turn)) * sketch);

    private static Sketch Disc(double radius, double x = 0, double y = 0) => (Sketch)(Placement.Translation(x, y) * new Circle(radius));

    private static Sketch Ring(double outer, double inner) => Disc(outer) - Disc(inner);

    private static ModelSweepFrame Turning(double degrees) => ModelSweepFrame.Rail(new Helix(30 * 360 / degrees, 30, 10));

    private static Result<Swept<ModelShape>> Through(IEnumerable<IShape> sections, ModelSweepFrame? frame = null, IShape1D? path = null) =>
        Sweep(sections, path ?? Straight, new ModelSweepOptions { Multisection = true, Frame = frame ?? ModelSweepFrame.MinimalTwist, Corners = SweepCorners.Mitered });

    private static Result<Swept<ModelShape>> Spaced(ModelSweepFrame? frame, params Sketch[] sections) =>
        Through(sections.Select((s, k) => (IShape)Up(30.0 * k / (sections.Length - 1), s)), frame);

    private static double Cone(double a, double b, double height) => Math.PI * height / 3 * (a * a + a * b + b * b);

    private static double Value(Diagnostic d, string name) => d.Values.Single(v => v.Name == name).Value;

    private static Diagnostic Only(Result<Swept<ModelShape>> swept, string code)
    {
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        var said = Assert.Single(swept.Diagnostics, d => d.Code.Value == code);
        Assert.False(said.IsError);
        // The shape carries it too
        Assert.Contains(swept.Value.Shape.Warnings, d => ReferenceEquals(d, said));
        return said;
    }

    private static void Quiet(Result<Swept<ModelShape>> swept)
    {
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Empty(swept.Diagnostics);
    }

    private static double AreaAt(Result<Swept<ModelShape>> swept, double z) =>
        Section((Shape)swept.Value.Shape.Shape, Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Area;

    // ---- 118: circles whose seams the frame turns apart ----

    // 20°, 30° and 35° came out 2308.8, 2251.0 and 2214.2: the pairing took one circle's seam for the other's
    [Theory]
    [InlineData(1)]
    [InlineData(20)]
    [InlineData(30)]
    [InlineData(35)]
    [InlineData(40)]
    [InlineData(90)]
    public void Equal_discs_along_a_turning_rail_make_a_cylinder(double degrees)
    {
        var swept = Spaced(Turning(degrees), Disc(5), Disc(5));
        Quiet(swept);
        // The turning frame is fitted, within 2e-7 of the size
        Assert.Equal(750 * Math.PI, swept.Value.Shape.Volume, 5e-4);
        Assert.Equal(25 * Math.PI, AreaAt(swept, 15), 5e-5);
        // One side and two ends where the seams are near, as before; two sides where they are far apart
        Assert.Equal(degrees < 36 ? 3 : 4, swept.Value.Shape.Faces().Count);
    }

    [Theory]
    [InlineData(5, 5, 25)]
    [InlineData(5, 3, -25)]
    [InlineData(5, 3, 350)]
    public void Discs_whose_own_seams_are_turned_make_a_cone(double first, double second, double turn)
    {
        var swept = Through([Up(0, Disc(first)), Up(30, Disc(second), turn)]);
        Quiet(swept);
        Assert.Equal(Cone(first, second, 30), swept.Value.Shape.Volume, 1e-5);
    }

    [Theory]
    [InlineData(0, 30, 60)]
    [InlineData(0, 50, 60)]
    [InlineData(0, 30, -20)]
    [InlineData(-23, 22, 39)]
    public void Three_discs_with_their_seams_apart_make_a_cylinder(double a, double b, double c)
    {
        var swept = Through([Up(0, Disc(5), a), Up(15, Disc(5), b), Up(30, Disc(5), c)]);
        Quiet(swept);
        Assert.Equal(750 * Math.PI, swept.Value.Shape.Volume, 1e-4);
    }

    // Review 2, H2: turned circles whose sweep then fails are swept as they were given, as before 3660
    [Theory]
    [InlineData(0.0)]
    [InlineData(0.02)]
    [InlineData(0.07)]
    [InlineData(0.1)]
    public void Discs_off_a_ring_turned_right_round_are_swept(double from)
    {
        var swept = Through(Enumerable.Range(0, 8).Select(i => (IShape)On(Round, (from + i / 8.0) % 1, Disc(1.2, 3), 45 * i)), path: Round);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        Assert.Equal(1.44 * Math.PI * 60 * Math.PI, swept.Value.Shape.Volume, 0.2);
    }

    // Review 3: swept as given they swell and thin by their seams, which was said past 5% only: 855.15 for 852.69
    [Theory]
    [InlineData(0.0179, 0.0477, 0.0197, 16.5, 66.84, 68.3, 148.64, 173.69, 232.05, 265.0, 301.07)]
    [InlineData(0.0817, 0.0088, 0.0122, -10.04, 45.44, 95.12, 137.22, 189.11, 215.37, 271.3, 311.35)]
    public void Circles_swept_as_given_after_all_say_how_far_they_stray(double from, double swell, double pinch, params double[] seams)
    {
        var swept = Through(seams.Select((seam, i) => (IShape)On(Round, (from + i / 8.0) % 1,
            (Sketch)(Placement.Translation(3 * Math.Cos(Math.PI * i / 4), 3 * Math.Sin(Math.PI * i / 4))
                * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(seam)) * new Circle(1.2)))), path: Round);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        var said = swept.Diagnostics.Where(d => d.Code == ModelingDiagnostics.SweepOvershoot).ToList();
        Assert.All(said, d => Assert.Contains("seams as given", d.Message, StringComparison.Ordinal));
        Assert.Equal(new[] { swell, pinch }.Count(s => s > 0.01), said.Count);
        Assert.Equal(Math.Max(swell, pinch), said.Max(d => Value(d, "largest")), 1e-3);
    }

    // A turned circle is the caller's still: its edge made the side
    [Fact]
    public void The_history_of_a_turned_circle_is_kept()
    {
        Wire[] rings = [.. new[] { (0.0, 0.0), (30.0, 25.0) }.Select(at => ((Face)Up(at.Item1, Disc(5), at.Item2).Faces()[0]).OuterWire().Value)];
        var swept = Sweeps.Sweep([.. rings.Select(w => (Shape)w)], ShapeFactory.FromEdges([Straight.Edges()[0]]).Value).Value;
        foreach (var ring in rings)
            Assert.Single(swept.History.Generated(ring.Edges().Single()), s => s.Type == ShapeKind.Face);
    }

    // ---- 114: the sections' holes ----

    [Fact]
    public void A_tube_through_two_sections_keeps_its_hole()
    {
        var swept = Spaced(null, Ring(4, 2), Ring(4, 2));
        Quiet(swept);
        Assert.Equal(360 * Math.PI, swept.Value.Shape.Volume, 1e-6);
        Assert.True(swept.Value.Shape.IsValid);
        var taper = Spaced(null, Ring(4, 2), Ring(6, 3));
        Quiet(taper);
        Assert.Equal(Cone(4, 6, 30) - Cone(2, 3, 30), taper.Value.Shape.Volume, 1e-5);
    }

    // As modeling/docs/guide.md writes it
    [Fact]
    public void The_guides_tube_through_two_sections()
    {
        var pipe = new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 30));
        Sketch tube = new Circle(4) - new Circle(2);
        Sketch wider = Placement.Translation(new Vector3D(0, 0, 30)) * (new Circle(6) - new Circle(3));
        var swept = Sweep([tube, wider], pipe, new ModelSweepOptions { Multisection = true });
        Quiet(swept);
        Assert.Equal(Cone(4, 6, 30) - Cone(2, 3, 30), swept.Value.Shape.Volume, 1e-5);
    }

    // The holes are matched by where they stand in the frame, not by their order
    [Fact]
    public void Holes_given_in_another_order_are_matched()
    {
        var one = (Sketch)new Rectangle(20, 20) - Disc(2, 5, 5) - Disc(1, -5, 5) - Disc(1.5, -5, -5);
        var other = (Sketch)new Rectangle(20, 20) - Disc(1.5, -5, -5) - Disc(2, 5, 5) - Disc(1, -5, 5);
        var swept = Spaced(null, one, other);
        Quiet(swept);
        Assert.Equal(30 * (400 - Math.PI * (4 + 1 + 2.25)), swept.Value.Shape.Volume, 1e-5);
        Assert.Equal(400 - Math.PI * (4 + 1 + 2.25), AreaAt(swept, 15), 1e-6);
    }

    [Fact]
    public void Tubes_round_a_closed_path_and_a_miter_keep_their_holes()
    {
        var round = new CenterArc(P(0, 0, 0), 30, Angle.FromDegrees(0), Angle.FromDegrees(360));
        var torus = Through([.. new[] { 0, 1 / 3.0, 2 / 3.0 }.Select(t => (IShape)(Sketch)(round.PlacementAt(t) * Ring(5, 3)))], path: round);
        Quiet(torus);
        Assert.Equal(60 * Math.PI * 16 * Math.PI, torus.Value.Shape.Volume, 0.05);
        var bend = new Polyline(P(0, 0, 0), P(0, 0, 30), P(30, 0, 30));
        var elbow = Through([Up(0, Ring(4, 2)), (Sketch)(bend.PlacementAt(1) * Ring(4, 2))], path: bend);
        Quiet(elbow);
        Assert.Equal(60 * 12 * Math.PI, elbow.Value.Shape.Volume, 1e-4);
    }

    [Fact]
    public void Sections_whose_holes_dont_match_are_refused()
    {
        foreach (var sections in new[] { new[] { Ring(4, 2), Disc(4) }, [Disc(4), Ring(4, 2)], [Ring(4, 2), Ring(4, 2) , Disc(4)] })
            Assert.Equal("modeling.sweep-holes-differ", Spaced(null, sections).Error?.Code.Value);
        Assert.Equal("modeling.sweep-holes-differ", Through([Ring(4, 2), Vertex.VertexAt(P(0, 0, 30))]).Error?.Code.Value);
        // Four holes turned by an eighth of a turn: each stands half-way between two
        var four = (Sketch)new Rectangle(20, 20) - Disc(2, 5, 5) - Disc(2, -5, 5) - Disc(2, -5, -5) - Disc(2, 5, -5);
        Assert.Equal("modeling.sweep-holes-ambiguous", Through([Up(0, four), Up(30, four, 45)]).Error?.Code.Value);
    }

    private static readonly CenterArc Round = new(P(0, 0, 0), 30, Angle.FromDegrees(0), Angle.FromDegrees(360));

    private static Sketch On(IShape1D path, double t, Sketch sketch, double turn = 0) =>
        (Sketch)(path.PlacementAt(t) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(turn)) * sketch);

    // Review 1, H1: the shells crossed, and their volumes added up all the same
    [Theory]
    [InlineData(1.5)]
    [InlineData(1.25)]
    public void Holes_that_run_into_each_other_between_sections_are_refused(double near)
    {
        double[] places = [3.35, 3.35, near, near, 3.35, 3.35];
        Sketch Two(double x) => Disc(8) - Disc(1.2, x) - Disc(1.2, -x);
        foreach (var swept in new[] { Through(places.Select((x, i) => (IShape)On(Round, i / 6.0, Two(x))), path: Round),
                                      Through(places.Select((x, i) => (IShape)Up(6 * i, Two(x)))) })
        {
            Assert.Equal("construction.sweep-failed", swept.Error?.Code.Value);
            Assert.Contains("Holes 1 and 2 run into each other", swept.Error!.Message, StringComparison.Ordinal);
            Assert.True(Value(swept.Error, "wall") < -0.03);
        }
    }

    [Fact]
    public void Holes_that_come_near_round_a_closed_path_and_keep_apart_are_kept()
    {
        double[] places = [3.35, 3.35, 2, 2, 3.35, 3.35];
        var swept = Through(places.Select((x, i) => (IShape)On(Round, i / 6.0, Disc(8) - Disc(1.2, x) - Disc(1.2, -x))), path: Round);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(2 * Math.PI * 30 * Math.PI * (64 - 2 * 1.44), swept.Value.Shape.Volume, 0.1);
        Assert.Contains(swept.Diagnostics, d => d.Code.Value == "modeling.sweep-overshoot" && d.Message.Contains("wall between hole 1 and hole 2", StringComparison.Ordinal));
    }

    [Fact]
    public void A_hole_out_through_the_side_round_a_closed_path_is_refused()
    {
        double[] radii = [1, 1, 4.35, 4.35, 1, 1];
        var swept = Through(radii.Select((r, i) => (IShape)On(Round, i / 6.0, Ring(5, r))), path: Round);
        Assert.Equal("construction.sweep-failed", swept.Error?.Code.Value);
        Assert.Contains("The outline and hole 1", swept.Error!.Message, StringComparison.Ordinal);
        // 5.0076 from the middle, by the reviewer's reading of the solid
        Assert.Equal(-0.0076, Value(swept.Error, "wall"), 2e-3);
    }

    // Review 1, H2: turned by 180° in all, each hole comes to the other's place, and was swept back through the middle
    [Theory]
    [InlineData(4)]
    [InlineData(6)]
    public void Holes_that_wind_round_a_closed_path_are_refused(int count)
    {
        var two = Disc(8) - Disc(1.2, 3) - Disc(1.2, -3);
        var half = Through(Enumerable.Range(0, count).Select(i => (IShape)On(Round, i / (double)count, two, 180.0 * i / count)), path: Round);
        Assert.Equal("modeling.sweep-holes-ambiguous", half.Error?.Code.Value);
        Assert.Contains("comes back in the place of hole 2", half.Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Holes_are_followed_along_the_path_not_in_the_order_given()
    {
        // Once right round, so each comes back to its own place; given out of order
        var two = Disc(8) - Disc(1.2, 3) - Disc(1.2, -3);
        int[] order = [3, 0, 7, 5, 1, 6, 2, 4];
        var whole = Through(order.Select(i => (IShape)On(Round, i / 8.0, two, 45.0 * i)), path: Round);
        Assert.True(whole.IsSuccess, whole.Error?.Message);
        Assert.Equal(2 * Math.PI * 30 * Math.PI * (64 - 2 * 1.44), whole.Value.Shape.Volume, 0.001 * whole.Value.Shape.Volume);
    }

    [Fact]
    public void A_tube_whose_wall_thins_between_sections_says_so()
    {
        double[] holes = [4.7, 4.7, 4.9, 4.9, 4.7];
        var swept = Spaced(null, [.. holes.Select(h => Ring(5, h))]);
        var said = Only(swept, "modeling.sweep-overshoot");
        Assert.Equal(5 - Math.Sqrt(25 - AreaAt(swept, Value(said, "at")) / Math.PI), Value(said, "size"), 1e-5);
        Assert.Equal(0.0656, Value(said, "size"), 1e-4);
        Assert.Equal(0.1, Value(said, "first-size"), 1e-6);
        Assert.Contains("hole 1", said.Message, StringComparison.Ordinal);
    }

    // The walls bound the solid as the sweeps made them, with the holes' ends in its caps
    [Fact]
    public void Holes_that_keep_apart_need_no_cut()
    {
        Sketch Plate(double size, double r) => (Sketch)new Rectangle(size, size) - Disc(r, 5, 5) - Disc(r, -5, 5) - Disc(r, -5, -5) - Disc(r, 5, -5);
        var swept = Spaced(null, Plate(20, 2), Plate(22, 1.5));
        Quiet(swept);
        Assert.Equal(10, swept.Value.Shape.Faces().Count);
        Assert.True(swept.Value.Shape.IsValid);
        Assert.Equal(30 / 3.0 * (400 + 440 + 484) - 4 * Cone(2, 1.5, 30), swept.Value.Shape.Volume, 1e-5);
    }

    // Review 2, H1: a hole that crossed a slot between two places the wall was read at, and at both sections stood clear of it,
    // was called apart and came back valid, with nothing said
    private static Sketch Slotted(double width, double height, double slot, double at, double depth) =>
        (Sketch)new Rectangle(width, height) - (Sketch)(Placement.Translation(at, height / 2 - depth / 2 + 0.05 * height) * new Rectangle(slot, depth));

    private static void Refused(Result<Swept<ModelShape>> swept, string between = "The outline and hole 1")
    {
        Assert.Equal("construction.sweep-failed", swept.Error?.Code.Value);
        string said = swept.Error!.Message.Split("failed: ")[^1];
        Assert.StartsWith(between, said, StringComparison.Ordinal);
        // No depth is given as less than nothing
        Assert.DoesNotContain("about -", said, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(40, 1, 0.5, 2.4, 18.5)]
    [InlineData(60, 2, 1, 3.5, 27.5)]
    [InlineData(100, 3, 2, 5.8, 46.5)]
    [InlineData(20, 0.4, 0.2, 1.1, 9.3)]
    [InlineData(20, 0.05, 0.001, 1.1234, 9.3)]
    [InlineData(20, 0.001, 0.05, 1.1234, 9.3)]
    public void A_hole_that_crosses_a_slot_between_sections_is_refused(double width, double radius, double slot, double at, double off)
    {
        foreach (double scale in new[] { 1, 1e-2, 1e3 })
        {
            Sketch Plate(double x) => Slotted(width * scale, 10 * scale, slot * scale, at * scale, 8 * scale) - Disc(radius * scale, x * scale);
            var line = new Line(P(0, 0, 0), P(0, 0, 30 * scale));
            Refused(Through([Up(0, Plate(-off)), Up(30 * scale, Plate(off))], path: line));
        }

        Refused(Through(new[] { -off, -off, off, off }.Select((x, i) => (IShape)On(Round, i / 4.0, Slotted(width / 4, 2.5, slot / 4, at / 4, 2) - Disc(radius / 4, x / 4))), path: Round));
    }

    [Fact]
    public void A_hole_that_crosses_a_slot_on_a_tight_bend_or_under_a_fast_twist_is_refused()
    {
        Sketch Plate(double x) => Slotted(20, 10, 0.2, 1.1, 8) - Disc(0.4, x);
        var bend = new CenterArc(P(0, 0, 0), 11, Angle.FromDegrees(0), Angle.FromDegrees(90));
        Refused(Through([On(bend, 0, Plate(-9.3)), On(bend, 1, Plate(9.3))], path: bend));
        // Three turns in 30, the sections alike in the frame that turns
        Refused(Spaced(Turning(1080), Plate(-9.3), Plate(9.3)));
        Assert.True(Spaced(Turning(1080), Plate(-9.3), Plate(-8.8)).IsSuccess);
        // Turned by themselves: the slot comes round to the hole and passes it
        Refused(Through([Up(0, Plate(-9.3)), Up(10, Plate(-9.3), 30), Up(20, Plate(9.3), 60), Up(30, Plate(9.3), 90)]));
    }

    // Review 2: the thinnest just beside a section
    [Theory]
    [InlineData(3, 4.998, 2.6)]
    [InlineData(3, 4.995, 2.5)]
    [InlineData(2, 4.99, 1.2)]
    public void A_hole_that_comes_through_the_side_just_beside_a_section_is_refused(double a, double b, double c) =>
        Refused(Spaced(null, Ring(5, a), Ring(5, b), Ring(5, c)));

    // Review 3: a section that stands in no plane of the frame leaves only the cut, and 1e-6 of the plate's volume hid a hole
    // right across a slot
    [Theory]
    [InlineData(1, 0.5)]
    [InlineData(0.1, 0.5)]
    [InlineData(0.1, 0.005)]
    public void A_small_hole_through_a_large_plates_slot_is_refused_by_its_own_volume(double radius, double slot)
    {
        Sketch Plate(double x, double tilt, double z) => (Sketch)(Placement.Translation(0, 0, z) * Placement.Rotation(Angle.FromDegrees(tilt), Angle.FromDegrees(0), Angle.FromDegrees(0))
            * (Slotted(400, 10, slot, 2.4, 8) - Disc(radius, x)));
        Refused(Through([Plate(-198.5, 0, 0), Plate(198.5, 5, 30)]), "A hole of the sections");
        var clear = Through([Plate(-198.5, 0, 0), Plate(-198, 5, 30)]);
        Assert.True(clear.IsSuccess, clear.Error?.Message);
    }

    // Review 3: the hole lies whole in the slot where the closed path closes, which was taken for how it lies in the outline
    [Fact]
    public void How_deep_a_hole_runs_in_is_said_where_a_closed_path_closes()
    {
        var swept = Through([On(Round, 0.25, Slotted(20, 10, 0.3, 0, 8) - Disc(0.2, -8.5)), On(Round, 0.75, Slotted(20, 10, 0.3, 0, 8) - Disc(0.2, 8.5))], path: Round);
        Refused(swept);
        Assert.InRange(Value(swept.Error!, "wall"), -0.2, -0.1);
    }

    // Review 3: the walls must be proved to keep apart by more than the error the fit reached, not the one asked
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Walls_nearer_than_the_fits_error_are_not_taken_as_apart(bool closed)
    {
        var path = ShapeFactory.FromEdges([(closed ? (IShape1D)Round : Straight).Edges()[0]]).Value;
        IShape1D along = closed ? Round : Straight;
        List<(ShapeWithHistory<Shape>, Wire?)> swept = [.. new[] { 5.0, 3 }.Select(r =>
        {
            Wire[] rings = [.. new[] { 0, 0.5 }.Select(t => (On(along, t, Disc(r)).Faces()[0]).OuterWire().Value)];
            return (SolidExtensions.SweepMultiCore(rings.Select(w => (Shape)w), path, new SweepOptions(), null), (Wire?)rings[0]);
        })];
        double reached = swept.SelectMany(s => s.Item1.Shape.Faces()).Max(f => f.Tolerance), whole = swept[0].Item1.Shape.Volume - swept[1].Item1.Shape.Volume;
        Assert.Equal(whole, SolidExtensions.WithHoles(swept, path, 4.01 * reached, 1e-12).Volume, 1e-6);
        if (closed)
            Assert.Contains("the fit is off by up to", Assert.Throws<ModelingException>(() => SolidExtensions.WithHoles(swept, path, 3.99 * reached, 1e-12)).Message, StringComparison.Ordinal);
        else
            Assert.Equal(whole, SolidExtensions.WithHoles(swept, path, 3.99 * reached, 1e-12).Volume, 1e-6);
    }

    // Review 3: where a section's own wall is nothing, the thinnest came back as the next thinnest, or infinite
    [Theory]
    [InlineData(0.0, 0.0, 4.0)]
    [InlineData(-1.0, 0.0, 5.0)]
    [InlineData(-1.0, 5.0, 0.0)]
    [InlineData(-1.0, 0.0, 5.0, 0.0)]
    [InlineData(-1.0, 4.0, 0.0, 5.0)]
    [InlineData(-1.0, 5.0, 5.0)]
    public void The_thinnest_wall_counts_the_sections_own(double least, params double[] across)
    {
        Wire path = ShapeFactory.FromEdges([Straight.Edges()[0]]).Value;
        SweepThrough Of(Func<double, Sketch> made) => Sweeps.Measure([.. across.Select((x, i) =>
            (Shape)((Face)Up(30.0 * i / (across.Length - 1), made(x)).Faces()[0]).OuterWire().Value)], path, new SweepOptions()).Value.Through!;
        var walls = Of(_ => (Sketch)new Rectangle(10, 10)).WallsTo(Of(x => Disc(1, x))).Value;
        Assert.InRange(walls.Least, least - 1e-3, least + 1e-3);
        Assert.True(walls.Proved <= 0);
    }

    // Review 2, M1: bumps of a spline through a flat side by a thousandth, between two of the points they were read at
    [Theory]
    [InlineData(1.0006)]
    [InlineData(0.9994)]
    public void A_bumpy_hole_through_a_flat_side_is_told_from_one_that_keeps_inside(double reach)
    {
        const int points = 24;
        Sketch Bumpy(double grow) => (Sketch)FillOutline((IShape)new Spline([.. Enumerable.Range(0, points).Select(i =>
        {
            double turn = 2 * Math.PI * (i + 0.37) / points;
            return P(7.84 * Math.Cos(turn), grow * Math.Sin(turn) * (i % 2 == 0 ? 4 : 3.6));
        })], periodic: true)).Value;
        double[] grows = [0.95, 1, 1, 0.95];
        var alone = Through(grows.Select((g, i) => (IShape)Up(10 * i, Bumpy(g)))).Value.Shape;
        // The highest is half-way along, as the sections are alike from both ends
        double top = alone.Faces().SelectMany(f => Enumerable.Range(0, 20001).SelectMany(i => new[] { f.PositionAt(0.5, i / 20000.0), f.PositionAt(i / 20000.0, 0.5) }))
            .Where(p => Math.Abs(p.Z - 15) < 1e-6).Max(p => p.Y);
        var swept = Through(grows.Select((g, i) => (IShape)Up(10 * i, (Sketch)new Rectangle(20, 10) - Bumpy(g * 5 * reach / top))));
        if (reach > 1)
        {
            Refused(swept);
            Assert.InRange(Value(swept.Error!, "wall"), -0.0035, -0.0025);
            return;
        }

        var said = Only(swept, "modeling.sweep-overshoot");
        Assert.InRange(Value(said, "size"), 0.0025, 0.0035);
        Assert.InRange(Value(said, "largest"), 0.05, 1);
    }

    // The walls are the holes' own sweeps' faces, each made by its hole's edge
    [Fact]
    public void The_history_of_the_holes_faces_is_kept()
    {
        var path = ShapeFactory.FromEdges([Straight.Edges()[0]]).Value;
        Sketch Plate(double r) => (Sketch)new Rectangle(20, 20) - Disc(r, 5, 5) - Disc(r, -5, -5);
        Face[] sections = [(Face)Up(0, Plate(2)).Faces()[0], (Face)Up(30, Plate(3)).Faces()[0]];
        var swept = sections[0].InnerWires().Zip(sections[1].InnerWires()).Select(h => SolidExtensions.SweepMultiCore([h.First, h.Second], path, new SweepOptions(), null)).ToList();
        foreach (var (made, hole) in swept.Zip(sections[0].InnerWires()))
        {
            var side = Assert.Single(made.History.Generated(hole.Edges().Single()), s => s.Type == ShapeKind.Face);
            Assert.Equal(1, made.Shape.Faces().Count(f => f.IsSame(side)));
        }

        // What the sweep makes is all its own, with holes as without
        var (with, without) = (Spaced(null, Plate(2), Plate(3)).Value.Shape, Spaced(null, new Rectangle(20, 20), new Rectangle(20, 20)).Value.Shape);
        Assert.Equal(without.Faces(Select.New).IsSuccess, with.Faces(Select.New).IsSuccess);
        Assert.Equal(without.Faces().Count + 2, with.Faces().Count);
    }

    [Fact]
    public void Measuring_the_walls_obeys_a_cancelled_token()
    {
        Sketch[] sections = [Up(0, Ring(5, 4)), Up(15, Ring(5, 4.9)), Up(30, Ring(5, 4))];
        using var stop = new CancellationTokenSource();
        stop.Cancel();
        using (Cancellation.Use(stop.Token))
            Assert.ThrowsAny<OperationCanceledException>(() => Through(sections));
        Wire path = ShapeFactory.FromEdges([Straight.Edges()[0]]).Value;
        SweepThrough Of(Func<Face, Wire> wire) => Sweeps.Measure([.. sections.Select(s => (Shape)wire((Face)s.Faces()[0]))], path, new SweepOptions()).Value.Through!;
        var (outline, hole) = (Of(f => f.OuterWire().Value), Of(f => f.InnerWires()[0]));
        using (Cancellation.Use(stop.Token))
            Assert.ThrowsAny<OperationCanceledException>(() => outline.WallsTo(hole));
        Assert.True(outline.WallsTo(hole).IsSuccess);
    }

    // A mitered leg is carried straight on past the corner, and a hole still on its way to the side with it
    [Theory]
    [InlineData(0.45)]
    [InlineData(0.5)]
    [InlineData(0.53)]
    public void A_hole_that_comes_through_the_side_by_a_miter_is_refused(double at)
    {
        var elbow = new Polyline(P(0, 0, 0), P(0, 0, 60), P(60, 0, 60));
        double[] places = [0, at - 0.02, at, 1];
        double[] across = [0, 3.2, 3.5, 0];
        Refused(Through(places.Zip(across, (t, x) => (IShape)On(elbow, t, (Sketch)new Rectangle(10, 10) - Disc(1, x))), path: elbow));
    }

    [Fact]
    public void A_mitered_frame_keeps_its_hole()
    {
        var frame = new Polyline(P(0, 0), P(100, 0), P(100, 60), P(0, 60), P(0, 0));
        Sketch tube = (Sketch)new Rectangle(10, 6) - (Sketch)(Placement.Translation(1, 0) * new Rectangle(2, 2));
        var swept = Through(new[] { 0.1, 0.6 }.Select(t => (IShape)On(frame, t, tube)), path: frame);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(320 * (60 - 4), swept.Value.Shape.Volume, 1e-6);
    }

    // ---- 116: past the first and last sections ----

    [Fact]
    public void A_sweep_that_runs_on_past_its_sections_says_how_far()
    {
        var swept = Through([Up(6, Disc(2)), Up(24, Disc(4))]);
        var said = Only(swept, "modeling.sweep-runs-on");
        Assert.Equal(6, Value(said, "before"), 1e-6);
        Assert.Equal(6, Value(said, "after"), 1e-6);
        // The shape is as it was
        Assert.Equal(935.50, swept.Value.Shape.Volume, 0.01);
        var one = Only(Through([Up(0, Disc(2)), Up(24, Disc(2))]), "modeling.sweep-runs-on");
        Assert.Equal(0, Value(one, "before"), 1e-6);
        Assert.Contains("past its last section", one.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("before its first", one.Message, StringComparison.Ordinal);
        // A hair short of the end is no size to speak of
        Quiet(Through([Up(0, Disc(2)), Up(30 - 1e-3, Disc(2))]));
    }

    // Round a closed path the sweep goes on to its first section again
    [Fact]
    public void Round_a_closed_path_nothing_runs_on()
    {
        var round = new CenterArc(P(0, 0, 0), 30, Angle.FromDegrees(0), Angle.FromDegrees(360));
        Quiet(Through([.. new[] { 0.1, 0.4, 0.7 }.Select(t => (IShape)(Sketch)(round.PlacementAt(t) * new Circle(5)))], path: round));
    }

    // ---- 115: between the sections ----

    [Fact]
    public void Discs_that_swell_between_two_alike_say_so()
    {
        var swept = Spaced(null, [.. new[] { 5.0, 5, 5, 1, 5, 5 }.Select(r => Disc(r))]);
        var swell = Assert.Single(swept.Diagnostics, d => d.Code.Value == "modeling.sweep-overshoot" && d.Message.Contains("swells", StringComparison.Ordinal));
        Assert.Equal(4, Value(swell, "span"));
        Assert.Equal(5, Value(swell, "next"));
        // As measured on the solid itself, where it says
        double radius = Math.Sqrt(AreaAt(swept, Value(swell, "at")) / Math.PI);
        Assert.Equal(2 * radius, Value(swell, "size"), 0.01);
        Assert.Equal(radius / 5 - 1, Value(swell, "largest"), 1e-3);
        Assert.InRange(radius, 8.44, 8.45);

        var slight = Only(Spaced(null, Disc(2), Disc(4), Disc(4)), "modeling.sweep-overshoot");
        Assert.Equal(0.0625, Value(slight, "largest"), 1e-3);
    }

    [Fact]
    public void A_thin_strip_that_pinches_between_two_alike_says_so()
    {
        var swept = Spaced(null, [.. new[] { 6.0, 6, 1, 1, 6 }.Select(t => (Sketch)new Rectangle(40, t))]);
        var pinch = Assert.Single(swept.Diagnostics, d => d.Code.Value == "modeling.sweep-overshoot" && d.Message.Contains("narrows", StringComparison.Ordinal));
        Assert.Equal(2, Value(pinch, "span"));
        Assert.Equal(AreaAt(swept, Value(pinch, "at")) / 40, Value(pinch, "size"), 1e-3);
        Assert.InRange(Value(pinch, "size"), 0.1406, 0.1407);
    }

    public static TheoryData<string> Varied() => ["cone", "vase", "steps", "square to disc", "bar turned", "wide to tall", "ellipse to ellipse", "off to one side"];

    // Sections that vary as they were meant to: nothing said
    [Theory]
    [MemberData(nameof(Varied))]
    public void Sections_that_vary_smoothly_are_quiet(string name)
    {
        static Sketch Turned(double degrees, Sketch s) => Up(0, s, degrees);
        Sketch[] sections = name switch
        {
            "cone" => [Disc(5), Disc(2)],
            "vase" => [Disc(3), Disc(5), Disc(3)],
            "steps" => [.. Enumerable.Range(1, 5).Select(r => Disc(r))],
            "square to disc" => [new Rectangle(8, 8), Disc(5)],
            "bar turned" => [.. Enumerable.Range(0, 5).Select(k => Turned(15 * k, new Rectangle(20, 5)))],
            "wide to tall" => [new Rectangle(20, 5), new Rectangle(5, 20)],
            "ellipse to ellipse" => [new Ellipse(5, 3), new Ellipse(3, 5)],
            _ => [Disc(5), Disc(5, 5), Disc(5)],
        };
        Quiet(Spaced(null, sections));
    }

    // A frame that turns between two upright squares narrows the blend between them by 1 - cos(θ/2): 118's fault in a
    // section with corners, which no choice of seam cures
    [Fact]
    public void Upright_squares_along_a_turning_rail_say_how_far_they_narrow()
    {
        var swept = Spaced(Turning(30), new Rectangle(8, 8), new Rectangle(8, 8));
        var pinch = Only(swept, "modeling.sweep-overshoot");
        Assert.Equal(1 - Math.Cos(Math.PI / 12), Value(pinch, "largest"), 1e-4);
        Assert.Equal(0.01, Value(pinch, "threshold"));
        Assert.Contains("the frame, which turns between them", pinch.Message, StringComparison.Ordinal);
        Quiet(Spaced(Turning(5), new Rectangle(8, 8), new Rectangle(8, 8)));
        // Turned with the frame, they are carried whole
        Quiet(Through([Up(0, new Rectangle(8, 8)), Up(30, new Rectangle(8, 8), 30)], Turning(30)));
    }

    // Review 1, M4: a frame that turns against sections all of one size: more of them made it worse
    [Fact]
    public void Sections_of_one_size_that_the_frame_turns_say_that_the_turn_strays()
    {
        var spring = new Helix(12, 60, 15);
        var up = ModelSweepFrame.Up(new Vector3D(0, 0, 1));
        var swept = Through([.. new[] { 0, 0.5, 1 }.Select(t => (IShape)On(spring, t, new Rectangle(2, 3)))], up, spring);
        var said = Only(swept, "modeling.sweep-overshoot");
        Assert.Contains("all of one size", said.Message, StringComparison.Ordinal);
        Assert.Contains("Sweep one of them alone", said.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("sizes change sharply", said.Message, StringComparison.Ordinal);
        Assert.Equal(6 * spring.Length, Through([On(spring, 0, new Rectangle(2, 3))], up, spring).Value.Shape.Volume, 1e-2);
    }

    // ---- 121: round a closed path ----

    [Theory]
    [InlineData(0)]
    [InlineData(36)]
    [InlineData(108)]
    [InlineData(180)]
    public void Round_a_closed_path_the_crease_is_said(double small)
    {
        var ring = new CenterArc(P(0, 0, 0), 20, Angle.FromDegrees(0), Angle.FromDegrees(360));
        Sketch On(double radius, double degrees) => (Sketch)(ring.PlacementAt(degrees % 360 / 360) * new Circle(radius));
        var swept = Through([On(2, small), On(4, small + 180)], path: ring);
        var said = Only(swept, "modeling.sweep-creases");
        // The edge that runs right round, by its own ends; the crease said is the largest round the outline
        var side = swept.Value.Shape.Edges().MaxBy(e => e.Length)!;
        double crease = ((Vector3D)side.TangentAt(0)).AngleTo((Vector3D)side.TangentAt(1)).Degrees;
        Assert.InRange(crease, 1, 10);
        Assert.InRange(Value(said, "degrees"), crease * 0.99, crease * 1.6);
    }

    [Fact]
    public void Sections_alike_round_a_closed_path_have_no_crease()
    {
        var ring = new CenterArc(P(0, 0, 0), 20, Angle.FromDegrees(0), Angle.FromDegrees(360));
        Quiet(Through([.. new[] { 0.1, 0.5, 0.8 }.Select(t => (IShape)(Sketch)(ring.PlacementAt(t) * new Rectangle(4, 3)))], path: ring));
        // A square ring, whose own corner at the start is no crease of the sweep's
        var square = new Polyline(P(0, 0), P(40, 0), P(40, 40), P(0, 40), P(0, 0));
        Quiet(Through([.. new[] { 0.125, 0.625 }.Select(t => (IShape)(Sketch)(square.PlacementAt(t) * new Rectangle(4, 3)))], path: square));
    }

    // ---- 117: along a rail ----

    private static Result<Swept<Part>> Along(IShape1D rail, Sketch? section = null, IShape1D? path = null) =>
        Sweep(section ?? new Rectangle(10, 6), path ?? Straight, new ModelSweepOptions { Frame = ModelSweepFrame.Rail(rail), Corners = SweepCorners.Mitered });

    // A section drawn facing a rail that starts ahead leans at the start alone, which is said by itself (decision 3675)
    [Theory]
    [InlineData(3, 30, 16.6992, 1)]
    [InlineData(0, 15, 10, 2)]
    [InlineData(0, 15, 0, 1)]
    public void One_lean_is_said_once(double start, double end, double drawn, int times)
    {
        var leaning = (Sketch)(Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(-drawn), Angle.FromDegrees(0)) * new Rectangle(4, 4));
        var swept = Along(new Line(P(10, 0, start), P(10, 0, end)), leaning);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(times, swept.Diagnostics.Count(d => d.Code == ModelingDiagnostics.SweepTilted));
    }

    [Fact]
    public void A_rail_that_leans_the_section_says_by_how_much()
    {
        var half = Along(new Line(P(6, 0, 0), P(6, 0, 15)));
        Assert.True(half.IsSuccess, half.Error?.Message);
        var said = Assert.Single(half.Diagnostics);
        Assert.Equal("modeling.sweep-tilted", said.Code.Value);
        Assert.Equal(Math.Atan2(15, 6) * 180 / Math.PI, Value(said, "degrees"), 1e-6);
        Assert.Contains(half.Value.Shape.Warnings, d => ReferenceEquals(d, said));

        var bend = new Polyline(P(0, 0, 0), P(37.5, 0, 0), P(37.5, 37.5, 0));
        var upright = (Sketch)(Placement.FromFrame(Frame3D.At(P(0, 0, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))) * new Rectangle(6, 4));
        var beside = Along(new Polyline(P(0, -5, 0), P(42.5, -5, 0), P(42.5, 37.5, 0)), upright, bend);
        Assert.Equal(45, Value(Assert.Single(beside.Diagnostics), "degrees"), 1e-6);
        Assert.Empty(Along(new Polyline(P(0, 0, 5), P(37.5, 0, 5), P(37.5, 37.5, 5)), upright, bend).Diagnostics);
        // Level with the path, or within 1° of it
        Assert.Empty(Along(new Line(P(6, 0, 0), P(6, 0, 30))).Diagnostics);
        Assert.Empty(Along(new Line(P(6, 0, 0), P(6, 0, 29.9))).Diagnostics);
    }

    [Theory]
    [InlineData(1e-6)]
    [InlineData(0.005)]
    [InlineData(0.3)]
    [InlineData(0.5)]
    [InlineData(1.9)]
    public void A_rail_passing_near_the_path_says_the_section_turns_over(double distance)
    {
        var swept = Along(new Line(P(10, distance, 0), P(-10, distance, 30)));
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        // Wrung within a hair, its walls take more triangles than the check for crossing faces gives them, and it says it couldn't tell
        var said = Assert.Single(swept.Diagnostics, d => distance > 1e-5 || d.Code != DiagnosticCode.CrossingUndecided);
        Assert.Equal("modeling.sweep-turns-over", said.Code.Value);
        Assert.Equal(distance, Value(said, "distance"), 1e-6);
        Assert.Equal(15, Value(said, "z"), 1e-3);
        Assert.InRange(Value(said, "degrees"), 90, 180);
        // By hand, a quarter turn takes 3 times the distance; the stretch said is within twice the least
        Assert.InRange(Value(said, "within"), 3 * distance * 0.99, 5.84);
    }

    // Review 1, M2: a join that is no corner, where each edge alone turns the section by half
    [Theory]
    [InlineData(0.005, 15)]
    [InlineData(0.1, 15)]
    [InlineData(0.3, 15)]
    [InlineData(0.3, 14.99)]
    [InlineData(0.3, 15.2)]
    [InlineData(1.0, 14)]
    public void A_rail_passing_where_two_lines_join_says_so(double distance, double join)
    {
        var path = new Polyline(P(0, 0, 0), P(0, 0, join), P(0, 0, 30));
        var swept = Along(new Line(P(10, distance, 0), P(-10, distance, 30)), path: path);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        var said = Assert.Single(swept.Diagnostics);
        Assert.Equal("modeling.sweep-turns-over", said.Code.Value);
        Assert.Equal(distance, Value(said, "distance"), 1e-6);
        Assert.Equal(15, Value(said, "at"), 1e-3);
        var whole = Assert.Single(Along(new Line(P(10, distance, 0), P(-10, distance, 30))).Diagnostics);
        Assert.Equal(Value(whole, "within"), Value(said, "within"), 1e-3);
    }

    [Fact]
    public void A_rail_that_turns_the_section_steadily_is_quiet()
    {
        // Further past than the section reaches, steadily round, near the path all along, and from the path's own start
        Assert.Empty(Along(new Line(P(10, 2, 0), P(-10, 2, 30))).Diagnostics);
        Assert.Empty(Along(new Helix(30, 30, 10)).Diagnostics);
        Assert.Empty(Along(new Helix(10, 30, 0.5)).Diagnostics);
        Assert.Empty(Along(new Line(P(0.5, 0, 0), P(0.5, 0, 30))).Diagnostics);
    }

    // A rail wound so tightly that the section turns by 90° in 0.3 all along passes the path nowhere
    [Fact]
    public void A_tight_helix_is_no_rail_passing_the_path()
    {
        var path = Wired(Straight);
        Assert.Null(Pass(new Helix(1.2, 30, 10)));
        Assert.NotNull(Pass(new Line(P(10, 0.3, 0), P(-10, 0.3, 30))));

        static Wire Wired(IShape1D curve) => ShapeFactory.FromEdges([curve.Edges()[0]]).Value;

        SweepRailPass? Pass(IShape1D rail) => Sweeps.Measure([((Face)new Rectangle(10, 6).Faces()[0]).OuterWire().Value], path,
            new SweepOptions { Frame = SweepFrame.Auxiliary, AuxiliaryPath = Wired(rail), MatchAuxiliaryPathByLength = true }).Value.RailPass;
    }
}
