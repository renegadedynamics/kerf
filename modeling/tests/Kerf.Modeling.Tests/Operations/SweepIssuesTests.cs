// GitHub issues 114 to 118: sweeps that came out wrong, or not as their sections, with nothing said (kernel decisions
// 83201 to 83205).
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
}
