using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Issues;

/// <summary>
/// GitHub issues 254 and 270: a profile as wide as the target, past its side or beside it, extruded up to it. It ran far on beyond the target, or stopped
/// at the wrong face, with nothing said (decisions 81213 and 81214).
/// </summary>
public class ExtrudeUntilIssue254Tests
{
    // 20 x 20 x 5, its foot at 0; the profile is 4 deep and 10 below it
    private static Part Block() => new Box(20, 20, 5, align: new Alignment(Align.Center, Align.Center, Align.Minimum));

    private static Sketch Profile(double wide, double deep, double aside) => (Sketch)(Placement.Translation(aside, 0, -10) * new Rectangle(wide, deep));

    [Theory, InlineData(12), InlineData(19.999), InlineData(20)]
    public void A_profile_no_wider_than_the_target_stops_at_its_first_and_last_face(double wide)
    {
        foreach (var (until, top) in new[] { (Until.Next, 0.0), (Until.Last, 5) })
        {
            var made = Made(Extrude(Profile(wide, 4, 0), until, Block()), wide * 4 * (10 + top));
            Assert.Equal(top, made.Bounds().Value.Maximum.Z, 1e-6);
        }
    }

    [Theory, InlineData(20.001, 4, 0), InlineData(30, 4, 0), InlineData(60, 4, 0), InlineData(12, 4, 7), InlineData(22, 22, 0)]
    public void A_profile_past_the_targets_side_is_refused_or_ends_on_its_face_carried_on(double wide, double deep, double aside)
    {
        foreach (var (until, top) in new[] { (Until.Next, 0.0), (Until.Last, 5) })
        {
            Refused(Extrude(Profile(wide, deep, aside), until, Block()), ModelingDiagnostics.ExtentNotReached, "covers only part", "ExtendTarget");
            var made = Made(Extrude(Profile(wide, deep, aside), until, Block(), new ModelExtrudeOptions { ExtendTarget = true }), wide * deep * (10 + top));
            Assert.Equal(top, made.Bounds().Value.Maximum.Z, 1e-6);
        }
    }

    [Fact]
    public void A_profile_beside_the_target_is_said_to_pass_it()
    {
        foreach (var until in new[] { Until.Next, Until.Last })
            Refused(Extrude(Profile(4, 4, 30), until, Block()), ModelingDiagnostics.ExtentNotReached, "passes beside it");
    }

    // ---- Issue 270: a hole in the target, inside the profile ----

    // 40 x 30 x 10, its foot at 20, with a hole of radius 2 at x from one height to another; the profile is 8 x 4 at 0
    private static Part Holed(double x, double y, double from, double to) =>
        (Part)(Placement.Translation(0, 0, 25) * new Box(40, 30, 10)) - Placement.Translation(x, y, (from + to) / 2) * new Cylinder(2, to - from);

    [Theory, InlineData(0, 0), InlineData(3, 0), InlineData(4, 0), InlineData(5.9, 0), InlineData(4, 2), InlineData(0, 3.9)]
    public void A_target_with_a_hole_through_it_over_the_profile_covers_only_part(double x, double y)
    {
        var target = Holed(x, y, 0, 50);
        foreach (var (until, top) in new[] { (Until.Next, 20), (Until.Last, 30) })
        {
            Refused(Extrude(new Rectangle(8, 4), until, target), ModelingDiagnostics.ExtentNotReached, "a hole in it", "ExtendTarget");
            Made(Extrude(new Rectangle(8, 4), until, target, new ModelExtrudeOptions { ExtendTarget = true }), 32 * top);
        }
    }

    [Theory, InlineData(6, 0), InlineData(0, 4), InlineData(9, 0)]
    public void A_hole_that_only_touches_the_profiles_edge_or_is_beside_it_changes_nothing(double x, double y)
    {
        Made(Extrude(new Rectangle(8, 4), Until.Next, Holed(x, y, 0, 50)), 640);
        Made(Extrude(new Rectangle(8, 4), Until.Last, Holed(x, y, 0, 50)), 960);
    }

    [Fact]
    public void A_blind_hole_is_filled_to_its_floor()
    {
        // From below, 4 deep: over a middle square of the profile wider than the hole, and all of the hole
        Made(Extrude(new Rectangle(8, 4), Until.Next, Holed(0, 0, 10, 24)), 640 + 16 * Math.PI);
        Made(Extrude(new Rectangle(8, 4), Until.Last, Holed(0, 0, 10, 24)), 960);
        // From above, down to 26
        Made(Extrude(new Rectangle(8, 4), Until.Next, Holed(0, 0, 26, 40)), 640);
        Made(Extrude(new Rectangle(8, 4), Until.Last, Holed(0, 0, 26, 40)), 960 - 16 * Math.PI);
        // Half of it off the profile's side
        Made(Extrude(new Rectangle(8, 4), Until.Next, Holed(4, 0, 10, 24)), 640 + 8 * Math.PI);
        // Touching the side from outside
        Made(Extrude(new Rectangle(8, 4), Until.Next, Holed(6, 0, 10, 24)), 640);
    }

    [Fact]
    public void A_taper_is_not_ignored_up_to_a_target()
    {
        var slab = Holed(15, 0, 0, 50);
        Assert.ThrowsAny<ArgumentException>(() => Extrude(new Rectangle(8, 4), Until.Next, slab, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }));
        Made(Extrude(new Rectangle(8, 4), Until.Next, slab, new ModelExtrudeOptions { Taper = Angle.FromDegrees(0) }), 640);
    }
}
