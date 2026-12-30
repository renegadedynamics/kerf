// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Booleans;
using Kerf.Features;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>
/// The rule for faces moved past what is beside them (decision 88309), on ordinary parts: what the picked faces don't reach stays, at either end of the
/// layer they go through and within a hair of it; a smooth edge is no corner; and what could go as well as stay is refused. Volumes by hand.
/// </summary>
public class FacesThroughRuleTests
{
    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Pin(double radius, double low, double high) => Solid.Cylinder(radius, high - low, new Frame3D(new Point3D(0, 0, low), Direction3D.UnitZ)).Value.Shape;

    private static Shape One(Shape s) => s.Simplify().Value.Shape.AllSolids().Single();

    private static Face[] AtZ(Shape s, double z) => [.. s.AllFaces().Where(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(v => Math.Abs(v.Point.Z - z) < 1e-6))];

    private static Face[] AtX(Shape s, double x) => [.. s.AllFaces().Where(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(v => Math.Abs(v.Point.X - x) < 1e-6))];

    // A tray 40 by 30, from z = -10 to 10, its pocket 34 by 24 down to z = -7, with a round post of radius 3 on the pocket's floor
    private static Shape Tray(double top) => One(Box(-20, -15, -10, 20, 15, 10).Cut(Box(-17, -12, -7, 17, 12, 20)).Value.Shape.Fuse(Pin(3, -8, top)).Value.Shape);

    // The tray with its rim at a height and the post as it was
    private static double TrayVolume(double rim, double top) => 1200 * (rim + 10) - 816 * Math.Max(0, rim + 7) + Math.PI * 9 * (top + 7);

    // The rim moved down to just above, to, and just below the post's top (the far end of the layer at the top of what stands in it), to just above the
    // pocket's floor (the far end at the post's foot), and from just above and just below a post's top (the near end): the post isn't picked and isn't
    // reached, so it stays whole. A ten-millionth either side of an end is the end
    [Theory]
    [InlineData(6, -6)]
    [InlineData(6, -3.999)]
    [InlineData(6, -4)]
    [InlineData(6, -4.001)]
    [InlineData(6, -3.9999999)]
    [InlineData(6, -4.0000001)]
    [InlineData(6, -16.999)]
    [InlineData(6, -16.9999999)]
    [InlineData(9.999, -1)]
    [InlineData(10.001, -1)]
    [InlineData(12, -17)]
    public void A_post_in_a_tray_stays_wherever_the_rim_stops(double top, double by)
    {
        Shape part = Tray(top);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtZ(part, 10), by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(TrayVolume(10 + by, top), Volume(made.Value.Shape), 0.001);
    }

    // The rim moved down to the pocket's floor and past it: the pocket goes, and the post in it could go with it as well as stand on the new top. Neither
    // is given without a word: refused, as before
    [Theory]
    [InlineData(-17)]
    [InlineData(-17.001)]
    [InlineData(-18)]
    public void A_post_in_a_tray_is_not_taken_with_the_pocket(double by)
    {
        Shape part = Tray(6);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtZ(part, 10), by);

        Assert.True(made.IsFailure, made.IsSuccess ? $"{Volume(made.Value.Shape)}" : "");
    }

    // The post's foot blended into the floor at radius 1: the skin runs on smoothly from the floor up the post, and the post still stays. The blend is
    // a ring of the corner's spandrel, (1 - pi/4) in area with its middle 0.2234 out from the post
    [Theory]
    [InlineData(-6)]
    [InlineData(-15.5)]
    [InlineData(-16.5)]
    public void A_post_with_a_blended_foot_stays(double by)
    {
        Shape tray = Tray(6);
        Edge[] foot = [.. tray.AllEdges().Where(static e => e.AllVertices().All(static v => Math.Abs(v.Point.Z + 7) < 1e-6 && Math.Abs(v.Point.X) < 3.1 && Math.Abs(v.Point.Y) < 3.1))];
        Shape part = tray.Fillet(foot, 1).Value.Shape;
        double blend = 2 * Math.PI * (3 + (10 - 3 * Math.PI) / (3 * (4 - Math.PI))) * (1 - Math.PI / 4);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtZ(part, 10), by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(TrayVolume(10 + by, 6) + blend, Volume(made.Value.Shape), 0.001);
    }

    // A slot 6 wide and 3 deep along a wall, the corners of its floor rounded at radius 1. The wall's two lands moved in: short of the rounds, the slot
    // is 1 shallower; into the rounds, the wall cuts through them where it comes; past the floor, the slot is gone, closed in as it was by the
    // faces beside the lands
    [Theory]
    [InlineData(-1)]
    [InlineData(-2.5)]
    [InlineData(-3.5)]
    [InlineData(-5)]
    public void A_wall_moved_in_past_a_slot_with_rounded_floor_corners(double by)
    {
        Shape slotted = One(Box(-20, -15, -10, 20, 15, 10).Cut(Box(17, -20, -3, 30, 20, 3)).Value.Shape);
        Edge[] corners = [.. slotted.AllEdges().Where(static e => e.AllVertices().All(static v => Math.Abs(v.Point.X - 17) < 1e-6) && Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) < 1e-6)];
        Shape part = slotted.Fillet(corners, 1).Value.Shape;
        // the slot's section from its floor to the wall: 6 wide, less what the two rounds fill up to there
        double wall = 20 + by, deep = Math.Max(0, wall - 17), s = Math.Min(deep, 1);
        double filled = s - (Math.PI / 4 - ((1 - s) * Math.Sqrt(1 - (1 - s) * (1 - s)) + Math.Asin(1 - s)) / 2);
        double expected = 600 * (wall + 20) - 30 * (6 * deep - 2 * filled);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtX(part, 20), by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(expected, Volume(made.Value.Shape), 0.001);
    }

    // A block 32 by 28 by 18 whose four sides lean (x = -16 + a z, y = -14 + b z, x = at + c z, y = 14 + d z), with boxes and cylinders added and cut:
    // "+B x0 y0 z0 x1 y1 z1", "-C axis a b radius low high" (axis 0 along x at y = a, z = b; 2 along z at x = a, y = b)
    private static Shape Leaning(double a, double b, double c, double d, string features, double at = 16)
    {
        static Shape Extruded(Point3D[] corners, Vector3D along) => Face.FromWire(Wire.Polygon(corners, closed: true).Value).Value.Extrude(along).Value.Shape;
        Shape part = Extruded([new(-16 - 9 * a, -500, -9), new(at - 9 * c, -500, -9), new(at + 9 * c, -500, 9), new(-16 + 9 * a, -500, 9)], new Vector3D(0, 1000, 0))
            .Intersect(Extruded([new(-500, -14 - 9 * b, -9), new(-500, 14 - 9 * d, -9), new(-500, 14 + 9 * d, 9), new(-500, -14 + 9 * b, 9)], new Vector3D(1000, 0, 0))).Value.Shape;
        foreach (string feature in features.Split('|', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
        {
            double[] v = [.. feature[2..].Split(' ', StringSplitOptions.RemoveEmptyEntries).Select(static t => double.Parse(t, System.Globalization.CultureInfo.InvariantCulture))];
            Shape tool = feature[1] == 'B' ? Box(v[0], v[1], v[2], v[3], v[4], v[5])
                : Solid.Cylinder(v[3], v[5] - v[4], v[0] == 0 ? new Frame3D(new Point3D(v[4], v[1], v[2]), Direction3D.UnitX) : new Frame3D(new Point3D(v[1], v[2], v[4]), Direction3D.UnitZ)).Value.Shape;
            part = (feature[0] == '+' ? part.Fuse(tool) : part.Cut(tool)).Value.Shape;
        }
        return One(part);
    }

    // The faces of the leaning side x = 16 + lean z (not a face across it that only ends on it)
    private static Face[] Wall(Shape part, double lean) =>
        [.. part.AllFaces().Where(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Plane && a.Plane().Axis.Direction is var n && Math.Abs(n.Y) < 1e-9 && Math.Abs(n.X * lean + n.Z) < 1e-9
                                       && f.AllVertices().All(v => Math.Abs(v.Point.X - 16 - lean * v.Point.Z) < 1e-6))];

    // Parts of the fourth review's random family (a leaning block, things across the rim of the face that moves) that one judge or another on the way
    // to decision 88309 got wrong, each against the same part built anew with the wall where it goes. The x side at 16 + lean z is moved (by a
    // distance) or drafted (by degrees about a height). "Made": the right solid is given. "Either": what stands by the wall could go as well as stay,
    // so a refusal is right too; a wrong solid never is
    [Theory]
    // a notch's back, a hair proud of the wall at its top, isn't carried down as the wall (0.5% too much, valid and unsaid)
    [InlineData("made", 0, -0.28, -0.13, 0.35, "+B 4.49 -5.16 3.88 19.46 0.22 8.63|-B 14.89 -1.29 5.22 45 5.23 10.97", "move", -3.223, 0)]
    // a round notch's side goes on out to the wall drafted out
    [InlineData("made", 0.31, 0, -0.23, -0.14, "-C 0 -2.4 9.17 3.12 14.36 45", "draft", -7.01, 3.7)]
    [InlineData("made", -0.29, -0.02, -0.42, -0.27, "+B 6.96 3.57 6.23 18.18 8.79 10.84|-C 0 -0.63 9.48 1.69 12.57 45", "draft", -10.4, 4.21)]
    // a notch's floor goes on out beside a bar, and a notch's side under a log that crosses it (refused by a judge that asked the nearest edge alone)
    [InlineData("made", 0, 0.28, 0, 0.15, "+B 5.83 -8.35 2.78 21.82 -0.83 9.41|-B 11.7 -9.45 4.73 45 -3.42 10.04", "move", 1.4, 0)]
    [InlineData("made", 0.21, 0.1, -0.37, -0.2, "+C 0 2.31 8.66 1.91 7.24 18.94|-B 11.81 -3.02 5.66 45 3.9 11.76", "draft", 4.83, -9)]
    // a log on the top whose end is a hair out of the wall: its side goes on inwards where the wall is drafted in
    [InlineData("made", -0.34, -0.04, 0.11, -0.35, "+C 0 10.75 1.47 2.21 6.25 19.48|+C 0 -6.72 9.06 1.53 2.56 17.04", "draft", 3.98, -3.5)]
    // a log and a bar on the top that end short of the wall: cut off flush with the wall where it goes (1% and 0.4% too little, valid)
    [InlineData("either", 0.33, 0.29, 0.22, 0, "+C 0 4.02 8.68 3.59 4.39 17.01", "move", -4.374, 0)]
    [InlineData("either", -0.06, -0.22, 0.38, 0.24, "-C 0 14.66 2.6 1.45 7.2 45|+B 5.22 -6.96 5.86 17.75 -0.91 11.2", "move", -3.135, 0)]
    public void A_wall_of_a_leaning_block_moved_or_drafted_past_what_crosses_its_rim(string want, double a, double b, double c, double d, string features, string how, double by, double about)
    {
        Shape part = Leaning(a, b, c, d, features);
        Face[] wall = Wall(part, c);
        double lean = -Math.Tan(by * Math.PI / 180);
        Shape anew = how == "move" ? Leaning(a, b, c, d, features, 16 + by * Math.Sqrt(1 + c * c)) : Leaning(a, b, lean, d, features, 16 + (c - lean) * about);
        double expected = Volume(anew);

        Result<ShapeWithHistory<Shape>> made = how == "move"
            ? part.OffsetFaces(wall, by)
            : part.Draft(wall, Direction3D.UnitZ, Angle.FromDegrees(by), new Plane3D(new Point3D(0, 0, about), Direction3D.UnitZ));

        Assert.True(made.IsSuccess || want == "either", made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - expected) < 2e-6 * expected, made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {expected}");
    }

    // A boss that lies wholly inside the body near the top, and comes out of the leaning wall lower down. The wall moved in past where the boss's top
    // would be: the solid has no face there, so the boss's sides are carried on up to the top face, which is still over them. A part built anew
    // from the same boxes has the boss's top 0.16 lower: a known difference, not a fault (decision 88309)
    [Fact]
    public void A_boss_whose_top_the_solid_never_had_runs_up_to_the_top_face()
    {
        const string boss = "+B 5.46 -5.88 4.71 18.37 -1.19 8.84";
        Shape part = Leaning(0.06, 0, 0.35, 0, boss);
        Face[] wall = Wall(part, 0.35);
        double now = 16 - 5.169 * Math.Sqrt(1 + 0.35 * 0.35);
        // (the slab over the boss, from its top at 8.84 to the block's at 9: 4.69 wide, from the new wall out to the boss's end)
        double slab = 4.69 * (0.16 * (18.37 - now) - 0.35 * (81 - 8.84 * 8.84) / 2);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(wall, -5.169);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(Volume(Leaning(0.06, 0, 0.35, 0, boss, now)) + slab, Volume(made.Value.Shape), 0.001);
    }

    // A round pocket across the rim of the top, the wall beside it leaning in: the edge of the pocket's floor lies out past the top's own edge, so
    // it isn't straight behind the top; the pocket is closed in by the faces beside the top all the same, and goes with it (the base makes this;
    // a judge that asked only the place refused it as what "could go as well as stay")
    [Fact]
    public void A_top_moved_down_past_a_pocket_across_its_rim_where_the_wall_leans_in()
    {
        Shape part = Leaning(0, -0.06, -0.14, 0, "-C 2 14.15 -6.89 3.46 7.54 34");
        double expected = Volume(One(Leaning(0, -0.06, -0.14, 0, "").Cut(Box(-100, -100, 9 - 5.464, 100, 100, 100)).Value.Shape));

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtZ(part, 9), -5.464);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(expected, Volume(made.Value.Shape), 2e-6 * expected);
    }

    // The attacker's: a feature thinner than 0.00001 beside the picked face is still a feature, and its side is made longer as any other's is
    // (refused, where the base makes them: the side of a boss 0.0000075 proud of the wall wasn't taken to go on out past it)
    [Theory]
    [InlineData("boss")]
    [InlineData("hole")]
    [InlineData("ledge")]
    public void A_feature_a_hair_proud_or_deep_beside_the_moved_face_is_carried_on(string which)
    {
        static Shape Along(double y, double z, double radius, double low, double high) => Solid.Cylinder(radius, high - low, new Frame3D(new Point3D(low, y, z), Direction3D.UnitX)).Value.Shape;
        Shape block = Box(-20, -15, -10, 20, 15, 10);
        const double proud = 7.52e-6, deep = 1.74e-6, step = 5e-6;
        (Shape part, double by, double expected) = which switch
        {
            "boss" => (One(block.Fuse(Along(7.55, -4.55, 1.38, 14, 20 + proud)).Value.Shape), -2.151, 600 * (40 - 2.151) + Math.PI * 1.38 * 1.38 * (proud + 2.151)),
            "hole" => (One(block.Cut(Along(2.62, 0.36, 1.57, 20 - deep, 25)).Value.Shape), 1.22, 600 * 41.22 - Math.PI * 1.57 * 1.57 * (1.22 + deep)),
            _ => (One(block.Cut(Box(-17, -12, -7, 17, 12, 20)).Value.Shape.Cut(Box(-18, -13, 10 - step, 18, 13, 20)).Value.Shape), 2.0, 10656 - 120 * step),
        };
        Face[] picked = which == "ledge" ? AtZ(part, 10) : AtX(part, 20);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(picked, by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(expected, Volume(made.Value.Shape), 0.001);
    }

    // A tray's outer wall, 3 thick, moved or drafted in through its own thickness: the pocket is open on that side. It is what was asked for,
    // so it is given, and said (offset.through-wall, as a chamfer that cuts through a wall is); short of the pocket nothing is said, nor of a
    // notch that was open to the wall already
    [Theory]
    [InlineData("move", -2.5, false, 8628)]
    [InlineData("move", -3.5, true, 8232)]
    [InlineData("draft", 5, false, 0)]
    [InlineData("draft", 9, true, 0)]
    [InlineData("draft", 10, true, 0)]
    [InlineData("notch", -3, false, 20000)]
    public void A_wall_moved_or_drafted_in_through_its_own_thickness_says_so(string how, double by, bool through, double expected)
    {
        Shape block = Box(-20, -15, -10, 20, 15, 10);
        Shape part = One(block.Cut(how == "notch" ? Box(-5, -5, 0, 25, 5, 20) : Box(-17, -12, -7, 17, 12, 20)).Value.Shape);
        Face[] wall = AtX(part, 20);
        // (drafted about the foot of the wall: the block less the wedge the wall leaves, and the pocket up to where the wall crosses it)
        if (how == "draft")
        {
            double lean = Math.Tan(by * Math.PI / 180);
            Shape drafted = Face.FromWire(Wire.Polygon([new(-20, -15, -10), new(20, -15, -10), new(20 - 20 * lean, -15, 10), new(-20, -15, 10)], closed: true).Value).Value.Extrude(new Vector3D(0, 30, 0)).Value.Shape;
            expected = Volume(drafted.Cut(Box(-17, -12, -7, 17, 12, 20)).Value.Shape);
        }

        Result<ShapeWithHistory<Shape>> made = how == "draft"
            ? part.Draft(wall, Direction3D.UnitZ, Angle.FromDegrees(by), new Plane3D(new Point3D(0, 0, -10), Direction3D.UnitZ))
            : part.OffsetFaces(wall, by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(expected, Volume(made.Value.Shape), 0.001);
        Diagnostic[] said = [.. made.Diagnostics.Where(static d => d.Code == OffsetDiagnostics.ThroughWall)];
        Assert.Equal(through ? 1 : 0, said.Length);
        Assert.All(said, d => Assert.True(!d.IsError && d.Shapes.Any(s => wall.Any(w => w.IsSame(s))), d.Message));
    }

    // Review 5: a rim lowered past the top of something that isn't picked and is joined to the walls beside the rim: a rib from wall to wall of a
    // tray, a bar across a hub's bore. No sharp test tells such a rib from the upper step of a pocket's floor, so one rule for both: it is cut
    // level with the rim, and said (offset.cut-level, naming the face lost), as it could as well have been left standing. A post that stands
    // free in the tray isn't reached, stays, and nothing is said of it; nor of a rim that stops short of the rib's top
    [Theory]
    [InlineData("rib", -6, true)]
    [InlineData("rib", -3, false)]
    [InlineData("bar", -8, true)]
    [InlineData("post", -6, false)]
    public void A_rim_lowered_past_a_rib_between_the_walls_cuts_it_level_and_says_so(string what, double by, bool cut)
    {
        Shape tray = Box(-20, -15, -10, 20, 15, 10).Cut(Box(-17, -12, -7, 17, 12, 20)).Value.Shape;
        (Shape part, double expected) = what switch
        {
            // (the rib 3 by 24, from the floor at -7 to 6)
            "rib" => (One(tray.Fuse(Box(-1.5, -12, -7, 1.5, 12, 6)).Value.Shape), 1200 * (20 + by) - 816 * (17 + by) + 72 * Math.Min(13, 17 + by)),
            // (a disc of radius 30 from -10 to -4, a tube 20 and 16 on it up to 10, a bar 3 wide across the bore up to 5)
            "bar" => (One(Solid.Cylinder(30, 6, new Frame3D(new Point3D(0, 0, -10), Direction3D.UnitZ)).Value.Shape
                              .Fuse(Solid.Cylinder(20, 14, new Frame3D(new Point3D(0, 0, -4), Direction3D.UnitZ)).Value.Shape).Value.Shape
                              .Cut(Pin(16, -4, 20)).Value.Shape
                              .Fuse(Box(-17, -1.5, -4, 17, 1.5, 5).Intersect(Pin(16, -10, 20)).Value.Shape).Value.Shape), 20254.0915),
            _ => (Tray(6), TrayVolume(10 + by, 6)),
        };
        Face[] rim = AtZ(part, 10);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(rim, by);

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(expected, Volume(made.Value.Shape), 0.001);
        Diagnostic[] said = [.. made.Diagnostics.Where(static d => d.Code == OffsetDiagnostics.CutLevel)];
        Assert.Equal(cut ? 1 : 0, said.Length);
        // (the face named is the top that was lost: flat, below the rim, and not picked)
        Assert.All(said, d => Assert.True(!d.IsError && d.Shapes.Any() && d.Shapes.All(s => !rim.Any(r => r.IsSame(s)) && part.AllFaces().Any(f => f.IsSame(s))), d.Message));
    }

    // A block whose wall leans in, and a post across the wall's top edge whose outer side comes out of the wall just under the top. The top is moved down: no
    // strip of it is left at its old height in front of the post (a fin 0.6 wide, 14.29 of volume, valid and unsaid at review 5; the base refuses). The rule
    // is of the picked face itself, whatever closes the strip in: made right or refused
    [Theory]
    [InlineData(-0.1, 15.14, -6.396)]
    [InlineData(-0.1, 15.14, -3)]
    [InlineData(-0.2, 14.5, -5)]
    [InlineData(-0.05, 15.3, -8)]
    // (the post's side a hair past the top's edge: no strip of the top is left there to see, only the wall in front of the post)
    [InlineData(-0.1, 15.101, -6.396)]
    [InlineData(-0.1, 15.1001, -3)]
    [InlineData(-0.1, 15.102, -3)]
    [InlineData(-0.15, 14.6505, -6.4)]
    [InlineData(-0.2, 14.201, -3)]
    [InlineData(-0.2, 14.2, -3)]
    [InlineData(-0.2, 14.198, -3)]
    public void A_top_moved_down_leaves_no_strip_of_itself_in_front_of_a_post_on_its_edge(double lean, double front, double by)
    {
        Shape Part(double top) => One(Face.FromWire(Wire.Polygon(
            [new(-16, -14, -9), new(16 - 9 * lean, -14, -9), new(16 + top * lean, -14, top), new(-16, -14, top)], closed: true).Value).Value.Extrude(new Vector3D(0, 28, 0)).Value.Shape.Fuse(
            Box(front - 4.31, 2.68, -2.82, front, 10.01, 11.76)).Value.Shape);
        Shape part = Part(9);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtZ(part, 9), by);

        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(Part(9 + by))) < 0.001, made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {Volume(Part(9 + by))}");
    }

    // A block with rounded edges, and one or two of its sides moved: the rounds beside them are taken off and put back. Only those come back: where
    // the top's four edges are rounded, the fillet carried the round put back on down the two sharp uprights at that side (84.98 of 76,834 too little,
    // valid, with only offset.unverified said; found on a second machine at ab4ad50cb). Refused there; the uprights alone rounded move right
    [Theory]
    [InlineData(70, 50, 23, 3, -2, "top", false)]
    [InlineData(75, 50, 28, 2, 1, "top", false)]
    [InlineData(65, 40, 14, 3, 2, "top", false)]
    [InlineData(70, 50, 23, 3, -2, "top", true)]
    [InlineData(70, 50, 23, 3, -2, "uprights", false)]
    [InlineData(75, 50, 28, 2, 1, "uprights", true)]
    [InlineData(65, 40, 14, 3, 2, "all", false)]
    public void A_rounded_blocks_side_moves_and_only_its_own_rounds_come_back(double a, double b, double h, double r, double by, string rounded, bool two)
    {
        Shape Block(double x, double y)
        {
            Shape box = Solid.Box(x, y, h).Value.Shape;
            return box.Fillet([.. box.AllEdges().Where(e => (e.AllVertices()[0].Point.Z, e.AllVertices()[1].Point.Z) is var (low, high)
                && (rounded == "all" || (rounded == "top" ? Math.Min(low, high) > h - 1e-9 : Math.Abs(low - high) > 1e-9)))], r).Value.Shape;
        }
        Shape part = Block(a, b);
        double far = part.AllVertices().Max(static v => v.Point.Y), wide = part.AllVertices().Max(static v => v.Point.X);
        Face[] sides = [.. part.AllFaces().Where(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane
            && (f.AllVertices().All(v => Math.Abs(v.Point.Y - far) < 1e-6) || two && f.AllVertices().All(v => Math.Abs(v.Point.X - wide) < 1e-6)))];

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(sides, by);

        if (rounded == "uprights")
        {
            Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        }
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(Block(two ? a + by : a, b + by))) < 0.001,
            made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {Volume(Block(two ? a + by : a, b + by))}");
    }

    // A clevis, its base raised past the lowest point of the pin hole through its lugs. The base adds only where it sweeps, and the hole inside the lugs
    // isn't over any of it: left open there, or refused. It was filled level with the base inside the lugs, with nothing said (review 5; refused before)
    [Theory]
    [InlineData(3, 9.5)]
    [InlineData(3, 11)]
    [InlineData(3, 12)]
    [InlineData(2, 10.5)]
    [InlineData(2, 11)]
    public void A_clevis_base_raised_past_its_pin_holes_lowest_point_doesnt_fill_the_hole_in_the_lugs(double radius, double by)
    {
        Shape Hole(double from, double length) => Solid.Cylinder(radius, length, new Frame3D(new Point3D(0, from, 6), Direction3D.UnitY)).Value.Shape;
        Shape Body(double top) => Box(-15, -10, -10, 15, 10, top).Fuse(Box(-7, -10, -9, 7, -4, 12)).Value.Shape.Fuse(Box(-7, 5, -9, 7, 10, 12)).Value.Shape;
        Shape part = One(Body(-6).Cut(Hole(-30, 60)).Value.Shape);
        double open = Volume(Body(-6 + by).Cut(Hole(-10, 6)).Value.Shape.Cut(Hole(5, 5)).Value.Shape);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(AtZ(part, -6), by);

        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - open) < 0.001, made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {open}");
    }
}
