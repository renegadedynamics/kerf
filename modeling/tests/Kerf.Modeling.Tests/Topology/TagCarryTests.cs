// What becomes of a tag through an operation, case by case (decisions 77001 to 77004); TagCorpusTests has the random parts
using Kerf.Geometry;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class TagCarryTests
{
    private static readonly Part Block = new Box(20, 20, 10);

    private static Part Lidded { get; } = Block.WithTag("lid", TopOf(Block));

    private static Face TopOf(Part part) => part.Faces().OrderBy(f => f.Center().Z).Last();

    private static Diagnostic Error<T>(Result<T> result)
    {
        Assert.False(result.IsSuccess);
        return result.Error!;
    }

    private static List<Diagnostic> TagWarnings(ModelShape shape) =>
        [.. shape.WarningHistory.All().Where(w => w.Code == ModelingDiagnostics.TagLost || w.Code == ModelingDiagnostics.TagUnknown)];

    // ---- the guide's five programs ----

    [Fact]
    public void The_lid_is_found_after_a_hole()
    {
        Part drilled = Lidded - new Cylinder(3, 30);
        var lid = drilled.TaggedFace("lid").Value;
        Assert.Equal(400 - Math.PI * 9, lid.Area, 6);
        Assert.Equal(5, lid.Center().Z, 9);
        Assert.Empty(TagWarnings(drilled));
    }

    [Fact]
    public void An_extrusions_side_is_found_by_its_profiles_edge_and_a_fillet_by_the_edge_it_rounds()
    {
        Sketch outline = new Rectangle(10, 6);
        outline = outline.WithTag("front", outline.Edges().OrderBy(e => e.Center().Y).First())
            .WithTag("corner", outline.Vertices().OrderBy(v => v.Point.X + v.Point.Y).First());
        Part body = Extrude(outline, 5).Value;
        Assert.Equal(-3, body.TaggedFace("front").Value.Center().Y, 9);
        // The edge itself is still there, and only it: a face's name goes to no edge, and the copy at the top has none
        Assert.Equal(0, body.TaggedEdge("front").Value.Center().Z, 9);
        var upright = body.TaggedEdge("corner").Value;
        Assert.Equal(2.5, upright.Center().Z, 9);
        var filleted = Fillet(body, [upright], 1).Value;
        Assert.Equal(GeometryKind.Cylinder, filleted.TaggedFace("corner").Value.GeometryKind);
        Assert.Equal(-3, filleted.TaggedFace("front").Value.Center().Y, 9);
    }

    [Fact]
    public void A_lid_cut_away_is_a_warning_on_the_cut_and_asking_for_it_says_which_step_took_it()
    {
        Part cut = Lidded - Placement.Translation(0, 0, 8) * new Box(50, 50, 10);
        var warning = Assert.Single(cut.Warnings, w => w.Code == ModelingDiagnostics.TagLost);
        Assert.Equal("The cut left nothing of the face tagged \"lid\".", warning.Message);
        Assert.Equal<string>(["lid"], warning.Ids);
        Assert.True(TopOf(Block).IsSame(Assert.Single(warning.Shapes)));
        var error = Error(cut.TaggedFace("lid"));
        Assert.Equal(ModelingDiagnostics.TagNotFound, error.Code);
        Assert.Contains("The cut left nothing of the face", error.Message, StringComparison.Ordinal);
        // Said once: a later step says nothing more, and asking still tells
        Part drilled = cut - new Cylinder(1, 50);
        Assert.Single(TagWarnings(drilled));
        Assert.Contains("The cut left nothing of the face", Error(drilled.Tagged("lid")).Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Two_flush_tops_joined_are_one_face_with_both_names()
    {
        Part left = Block.WithTag("left", TopOf(Block));
        Part right = Placement.Translation(20, 0, 0) * Block.WithTag("right", TopOf(Block));
        Part both = left + right;
        var top = both.TaggedFace("left").Value;
        Assert.Equal(800, top.Area, 6);
        Assert.True(top.IsSame(both.TaggedFace("right").Value));
        Assert.Equal<string>(["left", "right"], both.TagsOf(top));
    }

    [Fact]
    public void A_shells_outer_wall_keeps_its_name_through_a_turn_and_its_inner_one_has_none()
    {
        var side = Block.Faces().OrderBy(f => f.Center().X).Last();
        var named = Lidded.WithTag("side", side);
        var shell = Offset(named, -1, new ModelOffsetOptions { Openings = [TopOf(Block)] }).Value;
        Part turned = Placement.Rotation(z: Angle.FromDegrees(90)) * shell;
        Assert.Equal(10, turned.TaggedFace("side").Value.Center().Y, 6);
        // The rim is what is left of the lid
        Assert.Equal(400 - 18 * 18, turned.TaggedFace("lid").Value.Area, 6);
        // Hollow's record is milestone 2's: until then it says it can't tell, in a warning and when asked
        var hollow = Hollow(named, -1, new ModelOffsetOptions { Openings = [TopOf(Block)] }).Value;
        var warning = Assert.Single(TagWarnings(hollow));
        Assert.Equal(ModelingDiagnostics.TagUnknown, warning.Code);
        Assert.Equal<string>(["lid", "side"], warning.Ids);
        Assert.Equal(ModelingDiagnostics.TagUnknown, Error(hollow.TaggedFace("side")).Code);
    }

    /// <summary>The rim of a shell grown outwards keeps the opened face's name (the owner's ruling, 24 December 2026).</summary>
    [Fact]
    public void An_outward_shells_rim_has_the_opened_faces_name()
    {
        var shell = Offset(Lidded, 1, new ModelOffsetOptions { Openings = [TopOf(Block)], Join = JoinKind.Intersection }).Value;
        Assert.Equal(22 * 22 - 400, shell.TaggedFace("lid").Value.Area, 6);
    }

    // ---- the rest of the rules ----

    [Fact]
    public void Every_piece_of_a_face_or_edge_cut_in_two_has_its_name()
    {
        var edge = Block.Edges().Where(e => e.Center().Z > 4.9 && e.Center().Y > 9).Single();
        Part slotted = Lidded.WithTag("back", edge) - Placement.Translation(0, 0, 5) * new Box(2, 40, 4);
        Assert.Equal(2, slotted.Tagged("lid").Value.Count);
        Assert.Equal(2, slotted.Tagged("back").Value.Count);
        Assert.Equal(ModelingDiagnostics.TagAmbiguous, Error(slotted.TaggedEdge("back")).Code);
        // The slot's own edges, cut from the lid, haven't its name
        Assert.All(slotted.Edges(), e => Assert.DoesNotContain("lid", slotted.TagsOf(e)));
    }

    [Fact]
    public void An_extrusion_both_ways_puts_the_profiles_name_on_both_ends()
    {
        Sketch outline = new Rectangle(10, 6);
        var body = Extrude(outline.WithTag("base", outline.Faces()[0]), 5, new() { BothDirections = true }).Value;
        Assert.Equal([-5.0, 5.0], body.Tagged("base").Value.Select(f => Math.Round(((Face)f).Center().Z, 9)).Order());
    }

    /// <summary>A profile revolved whole is inside what it makes: its face is gone, and nothing else is.</summary>
    [Fact]
    public void A_profile_revolved_whole_is_lost_and_its_edges_are_not()
    {
        Sketch outline = Placement.Translation(20, 0, 0) * new Rectangle(10, 6);
        var tagged = outline.WithTag("base", outline.Faces()[0]).WithTag("outer", outline.Edges().OrderBy(e => e.Center().X).Last());
        var ring = Revolve(tagged, Axis3D.YAxis).Value;
        Assert.Equal<string>(["base"], Assert.Single(TagWarnings(ring)).Ids);
        Assert.Equal(GeometryKind.Cylinder, ring.TaggedFace("outer").Value.GeometryKind);
    }

    /// <summary>A tool's names come with it, and those it loses are no warning: asking still says where they went.</summary>
    [Fact]
    public void A_tools_names_come_with_it_and_only_the_first_shapes_losses_are_warned_of()
    {
        Part pin = new Cylinder(3, 30);
        pin = pin.WithTag("bore", pin.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder)).WithTag("tip", TopOf(pin));
        Part drilled = Lidded - pin;
        Assert.Equal(Math.PI * 6 * 10, drilled.TaggedFace("bore").Value.Area, 6);
        Assert.Empty(TagWarnings(drilled));
        Assert.Contains("The cut left nothing of the face", Error(drilled.Tagged("tip")).Message, StringComparison.Ordinal);
        // Intersected with, or joined to, the same
        Part common = Lidded & Placement.Translation(0, 0, 20) * pin;
        Assert.Empty(TagWarnings(common).SelectMany(w => w.Ids).Except(["lid"]));
    }

    /// <summary>One name on two objects joined is on both their faces; lost from one of them, it is on the other's.</summary>
    [Fact]
    public void One_name_from_two_objects_is_on_what_is_left_of_either()
    {
        Part apart = Placement.Translation(40, 0, 0) * Lidded;
        Assert.Equal(2, (Lidded + apart).Tagged("lid").Value.Count);
        Part over = Placement.Translation(0, 0, 5) * Lidded;
        Part stacked = Lidded + over;
        Assert.Equal(10, stacked.TaggedFace("lid").Value.Center().Z, 9);
        // The first one's is gone all the same, so it is said: what is found is the other's
        Assert.Equal<string>(["lid"], Assert.Single(TagWarnings(stacked)).Ids);
        // Known on one and not on the other: asking says so, with what is known
        var split = Split(Lidded, Frame3D.YZ, Keep.Top).Value.As<Part>();
        Part partly = apart + split;
        var error = Error(partly.Tagged("lid"));
        Assert.Equal(ModelingDiagnostics.TagUnknown, error.Code);
        Assert.Equal(40, ((Face)Assert.Single(error.Shapes)).Center().X, 9);
    }

    [Fact]
    public void A_pattern_of_one_tagged_part_has_the_name_on_every_copy()
    {
        Part row = Lidded.Add(Enumerable.Range(1, 3).Select(i => Placement.Translation(30 * i, 0, 0) * Lidded).ToArray()).Value;
        Assert.Equal([0.0, 30, 60, 90], row.Tagged("lid").Value.Select(f => Math.Round(((Face)f).Center().X, 6)).Order());
    }

    [Fact]
    public void A_point_part_way_along_an_edge_goes_to_the_piece_that_holds_it()
    {
        var edge = Block.Edges().Where(e => e.Center().Z > 4.9 && e.Center().Y > 9).Single();
        var marked = Block.WithTag("drill", edge, 0.25);
        var at = marked.TaggedPoint("drill").Value.Point;
        // Cut off at the other end: the point stays where it is, at another share of a shorter edge
        Part cut = marked - Placement.Translation(-Math.Sign(at.X) * 10, 0, 0) * new Box(6, 40, 40);
        var point = cut.TaggedPoint("drill").Value;
        Assert.Equal(0, point.Point.DistanceTo(at), 7);
        Assert.Equal(0, ((Edge)point.Edge!).PositionAt(point.Fraction!.Value).DistanceTo(at), 6);
        // Mirrored, scaled: it goes with the geometry
        Assert.Equal(0, marked.Scaled(2, Point3D.Origin).TaggedPoint("drill").Value.Point.DistanceTo(new Point3D(2 * at.X, 2 * at.Y, 2 * at.Z)), 6);
        Assert.Equal(0, Mirror(marked, Frame3D.XY).TaggedPoint("drill").Value.Point.DistanceTo(new Point3D(at.X, at.Y, -at.Z)), 6);
        // Cut away with that end: lost, and warned of
        Part gone = marked - Placement.Translation(Math.Sign(at.X) * 10, 0, 0) * new Box(12, 40, 40);
        Assert.Equal<string>(["drill"], Assert.Single(TagWarnings(gone)).Ids);
        Assert.Equal(ModelingDiagnostics.TagNotFound, Error(gone.TaggedPoints("drill")).Code);
    }

    [Fact]
    public void Everything_cut_away_is_lost_and_not_unknown()
    {
        Part nothing = Lidded - new Box(50, 50, 50);
        Assert.True(nothing.IsEmpty);
        Assert.Equal(ModelingDiagnostics.TagLost, Assert.Single(TagWarnings(nothing)).Code);
        Assert.Contains("The cut left nothing", Error(nothing.Tagged("lid")).Message, StringComparison.Ordinal);
    }

    [Fact]
    public void An_operation_that_changes_nothing_keeps_every_name_without_a_word()
    {
        Part same = Lidded - Placement.Translation(100, 0, 0) * new Box(1, 1, 1);
        Assert.True(TopOf(same).IsSame(same.TaggedFace("lid").Value));
        Assert.Empty(TagWarnings(same));
    }

    [Fact]
    public void Names_on_what_a_loft_is_led_by_and_on_an_extrusions_target_are_no_warning()
    {
        Sketch outline = new Rectangle(10, 6);
        var body = Extrude(outline.WithTag("front", outline.Edges()[0]), Until.Next, Placement.Translation(0, 0, 20) * Lidded).Value;
        Assert.DoesNotContain(TagWarnings(body), w => w.Ids.Contains("lid"));
    }

    /// <summary>What an operation makes of an object with tags is, to the bit, what it makes of it without.</summary>
    [Fact]
    public void Tags_change_no_geometry_but_by_a_clean()
    {
        foreach (int seed in (int[])[3, 7])
        {
            var plain = Digests(seed, tagged: false);
            Assert.Equal(plain, Digests(seed, tagged: true));
            Assert.True(plain.Count > 25);
        }

        static List<string> Digests(int seed, bool tagged) =>
        [
            .. TagCorpusTests.Steps(new Random(seed), tagged).Where(s => !s.Name.StartsWith("clean", StringComparison.Ordinal)).Select(s =>
            {
                using var stream = new MemoryStream();
                Assert.True(Exporters3D.ExportBrep(s.Made, stream).IsSuccess);
                return $"{s.Name} {Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(stream.ToArray()))}";
            }),
        ];
    }
}
