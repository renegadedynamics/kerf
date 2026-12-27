// What the part-design features do with tags (lane PFA; decisions 77001, 77008 and 87204): an edge's tag goes to the faces made from it, and what can't be told is said
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class PartFeatureTagTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Part Box(double x0, double x1, double y0, double y1, double z0, double z1) =>
        (Part)(Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0));

    // A 10 x 6 profile, its side at x = 5 tagged "side" and itself "face"
    private static Sketch Profile()
    {
        Sketch profile = new Rectangle(10, 6);
        return profile.WithTag("side", profile.Edges().MaxBy(e => e.Center().X)).WithTag("face", profile.Faces()[0]);
    }

    private static List<Face> On(Part made, string tag) => [.. made.Tagged(tag).ValueOrFailure().SelectMany(s => s.Faces())];

    private static void SideIs(Part made, double area)
    {
        var on = On(made, "side");
        Assert.All(on, f => Assert.Equal(5, f.Center().X, 1e-9));
        Assert.Equal(area, on.Sum(f => f.Area), 1e-6);
    }

    [Fact]
    public void An_extrusions_two_sides_have_its_profiles_tags()
    {
        var made = Extrude(Profile(), 5, new ModelExtrudeOptions { SecondAmount = 3 }).ValueOrFailure();
        SideIs(made, 6 * 8);
        // As an extrusion both ways': the profile is inside, and its tag on both ends
        Assert.Equal([-3.0, 5.0], On(made, "face").Select(f => Math.Round(f.Center().Z, 9)).Order());
        // A tapered side leans in, and has it too
        var tapered = On(Extrude(Profile(), 5, new ModelExtrudeOptions { SecondAmount = 3, SecondTaper = Angle.FromDegrees(5) }).ValueOrFailure(), "side");
        Assert.Equal([-1.5, 2.5], tapered.Select(f => Math.Round(f.Center().Z, 1)).Order());
        Assert.All(tapered, f => Assert.True(f.Center().X > 4.8));
    }

    [Fact]
    public void An_extrusion_up_to_a_target_has_its_profiles_tags_also_where_an_obstacle_parts_it()
    {
        var slab = Box(-20, 20, -10, 10, 6, 8);
        var plain = Extrude(Profile(), Until.Next, slab).ValueOrFailure();
        SideIs(plain, 36);
        Assert.Equal(0, Assert.Single(On(plain, "face")).Center().Z, 1e-9);
        // A step over the right half, 3 up
        SideIs(Extrude(Profile(), Until.Next, (Part)(slab + Box(0, 20, -10, 10, 3, 4))).ValueOrFailure(), 18);
        // A bar across, which hides what is over it
        SideIs(Extrude(Profile(), Until.Next, (Part)(slab + Box(-20, 20, -1, 1, 2, 3))).ValueOrFailure(), 4 * 6 + 2 * 2);
        SideIs(Extrude(Profile(), Until.Next, Box(-20, 0, -10, 10, 6, 8), new ModelExtrudeOptions { ExtendTarget = true }).ValueOrFailure(), 36);
    }

    [Fact]
    public void A_revolutions_two_sides_have_its_profiles_tags()
    {
        var profile = Placement.FromFrame(Frame3D.At(P(10, 0, 0), zDirection: new Vector3D(0, -1, 0), xDirection: new Vector3D(1, 0, 0))) * Profile();
        var made = Revolve(profile, Axis3D.ZAxis, Angle.FromDegrees(60), new ModelRevolveOptions { SecondAngle = Angle.FromDegrees(30) }).ValueOrFailure();
        var side = Assert.Single(On(made, "side"));
        Assert.Equal(15 * Math.PI / 2 * 6, side.Area, 1e-6);
        Assert.Equal(2, On(made, "face").Count);
    }

    [Theory, InlineData(true), InlineData(false)]
    public void Two_sides_of_which_one_or_both_end_at_a_target_have_the_profiles_tag_on_both_ends(bool clean)
    {
        var both = new ModelExtrudeOptions { BothDirections = true, Clean = clean };
        var slabs = (Part)(Box(-20, 20, -10, 10, 6, 8) + Box(-20, 20, -10, 10, -5, -4));
        foreach (var (made, ends) in new[]
        {
            (Extrude(Profile(), Until.Next, slabs, both), new[] { -4.0, 6 }), (Extrude(Profile(), Until.Last, slabs, both), [-5.0, 8]),
            (Extrude(Profile(), Until.Next, slabs, both with { BothDirections = false, SecondAmount = 3 }), [-3.0, 6]),
        })
        {
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.TagLost || d.Code == ModelingDiagnostics.TagUnknown);
            Assert.Equal(ends, On(made.Value, "face").Select(f => Math.Round(f.Center().Z, 9)).Order());
            SideIs(made.Value, 6 * (ends[1] - ends[0]));
        }
        // Up to a step, each level of it is an end
        var stepped = Extrude(Profile(), Until.Next, (Part)(slabs + Box(0, 20, -10, 10, 3, 4)), both);
        Assert.Equal([-4.0, 3, 6], On(stepped.Value, "face").Select(f => Math.Round(f.Center().Z, 9)).Order());
        // About an axis: up to walls a quarter turn either way, or one and 30 degrees back
        var profile = Placement.FromFrame(Frame3D.At(P(10, 0, 0), zDirection: new Vector3D(0, -1, 0), xDirection: new Vector3D(1, 0, 0))) * Profile();
        var walls = (Part)(Box(-2, 0, 1, 30, -10, 10) + Box(-2, 0, -30, -1, -10, 10));
        var turned = new ModelRevolveOptions { BothDirections = true, Clean = clean };
        foreach (var made in new[] { Revolve(profile, Axis3D.ZAxis, Until.Next, walls, turned), Revolve(profile, Axis3D.ZAxis, Until.Next, walls, turned with { BothDirections = false, SecondAngle = Angle.FromDegrees(30) }) })
        {
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.TagLost || d.Code == ModelingDiagnostics.TagUnknown);
            Assert.Equal(2, On(made.Value, "face").Count);
        }
    }

    [Fact]
    public void A_rib_keeps_the_parts_tags_and_says_it_cannot_tell_its_lines()
    {
        var plate = Box(-20, 20, -20, 20, -5, 0);
        plate = plate.WithTag("top", plate.Faces().MaxBy(f => f.Center().Z)).WithTag("under", plate.Faces().MinBy(f => f.Center().Z));
        Curve line = new Line(P(-10, 0, 5), P(10, 0, 5));
        line = line.WithTag("line", line.Edges()[0]);
        var down = new Vector3D(0, 0, -1);
        foreach (var result in new[] { Rib(plate, line, down, 2), Web(plate, [line, new Line(P(0, -10, 5), P(0, 10, 5))], down, 2), Rib(plate, line, down, 2, new ModelRibOptions { Depth = 5 }) })
        {
            var made = result.Value;
            Assert.All(On(made, "top"), f => Assert.Equal(0, f.Center().Z, 1e-9));
            Assert.Equal(1600, Assert.Single(On(made, "under")).Area, 1e-6);
            Assert.Equal(ModelingDiagnostics.TagUnknown, made.Tagged("line").Error!.Code);
            // The line is a tool, whose tags aren't warned of (the owner's ruling, 24 December 2026)
            Assert.DoesNotContain(result.Diagnostics, d => d.Code == ModelingDiagnostics.TagUnknown);
        }
    }

    [Fact]
    public void A_thin_walls_tags_are_not_told()
    {
        var made = Extrude(Profile(), 5, new ModelExtrudeOptions { Thin = ThinWall.Inside(1) });
        Assert.Equal(ModelingDiagnostics.TagUnknown, made.Value.Tagged("side").Error!.Code);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.TagUnknown);
    }
}
