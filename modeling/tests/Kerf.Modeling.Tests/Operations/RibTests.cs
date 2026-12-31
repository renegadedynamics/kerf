// Ribs and webs (lane PFA, decision 4026), against volumes worked by hand
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class RibTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // Two plates 5 thick meeting along Y, their inside corner at the origin: legs 50 long and 40 wide, 40 (55 5 + 50 5) = 21000
    private static Part Bracket(double s) => (Part)((Placement.Translation(22.5 * s, 0, -2.5 * s) * new Box(55 * s, 40 * s, 5 * s))
                                                    + (Placement.Translation(-2.5 * s, 0, 25 * s) * new Box(5 * s, 40 * s, 50 * s)));

    // A tray 100 x 60 x 20 with 5 walls and floor: its floor at z = 0, its rim at 15, its inside 90 x 50
    private static Part Tray(double s) => (Part)((Placement.Translation(0, 0, 5 * s) * new Box(100 * s, 60 * s, 20 * s))
                                                 - (Placement.Translation(0, 0, 10 * s) * new Box(90 * s, 50 * s, 20 * s)));

    private static Vector3D Way(Placement at, double x, double y, double z) =>
        at.Frame.XDirection.ToVector() * x + at.Frame.YDirection.ToVector() * y + at.Frame.ZDirection.ToVector() * z;

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_gusset_fills_the_corner(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var line = at * new Line(P(0, 0, 30 * s), P(20 * s, 0, 0));
        var made = Made(Rib(at * Bracket(s), line, Way(at, -1, 0, -1), 4 * s), (21000 + 300 * 4) * v);
        Assert.Equal(11, made.Faces().Count);
        // Straight down, the same triangle
        Made(Rib(at * Bracket(s), line, Way(at, 0, 0, -1), 4 * s), (21000 + 300 * 4) * v);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Dividers_of_a_tray_cross(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var tray = at * Tray(s);
        var empty = (120000 - 90 * 50 * 15) * v;
        var along = at * new Line(P(-45 * s, 0, 15 * s), P(45 * s, 0, 15 * s));
        var over = at * new Line(P(0, -25 * s, 15 * s), P(0, 25 * s, 15 * s));
        Made(Rib(tray, along, Way(at, 0, 0, -1), 2 * s), empty + 90 * 2 * 15 * v);
        Made(Web(tray, [along, over], Way(at, 0, 0, -1), 2 * s), empty + (180 + 100 - 4) * 15 * v);
        // Lines that stop short, run on; and lines that run into the walls, which start at their faces
        Made(Web(tray, [at * new Line(P(-20 * s, 0, 15 * s), P(20 * s, 0, 15 * s)), at * new Line(P(0, -5 * s, 15 * s), P(0, 5 * s, 15 * s))],
                 Way(at, 0, 0, -1), 2 * s, new ModelRibOptions { ExtendEnds = true }), empty + (180 + 100 - 4) * 15 * v);
        Made(Rib(tray, at * new Line(P(-48 * s, 0, 15 * s), P(48 * s, 0, 15 * s)), Way(at, 0, 0, -1), 2 * s), empty + 90 * 2 * 15 * v);
        // A bent line stands on its line, its thickness each side of it
        Made(Rib(tray, at * new Polyline([P(-20 * s, -10 * s, 10 * s), P(20 * s, -10 * s, 10 * s), P(20 * s, 10 * s, 10 * s)]), Way(at, 0, 0, -1), 2 * s), empty + 60 * 2 * 10 * v);
    }

    [Fact]
    public void Curved_lines()
    {
        // An arc for a gusset's edge: a quarter circle about the corner, its area over the corner pi 400 / 4
        IShape arc = new ThreePointArc(P(0, 0, 20), P(20 * Math.Sqrt(0.5), 0, 20 * Math.Sqrt(0.5)), P(20, 0, 0));
        Made(Rib(Bracket(1), arc, new Vector3D(-1, 0, -1), 4), 21000 + 400 * Math.PI, 1e-6);
        // Straight down it runs along the direction at its foot, where the wall would lie on itself
        Refused(Rib(Bracket(1), arc, new Vector3D(0, 0, -1), 4), ModelingDiagnostics.RibFailed, "along the direction");
        // A bent line that goes back across the direction
        IShape back = new Polyline([P(5, 0, 30), P(30, 0, 30), P(10, 0, 20)]);
        Refused(Rib(Bracket(1), back, new Vector3D(0, 0, -1), 4), ModelingDiagnostics.RibFailed, "turns back");
    }

    [Fact]
    public void Ends_on_a_round_boss_leave_a_wedge_unless_extended()
    {
        // A boss of radius 10 on a plate, a rib 4 wide from it down to the plate: square-ended at the boss's skin it leaves the wedge
        // between them, which extending closes: 4 * 10 - the disc's sliver, integral over |y| < 2 of 10 - sqrt(100 - y^2), by the height
        var part = (Part)((Placement.Translation(0, 0, -2.5) * new Box(100, 60, 5)) + (Placement.Translation(0, 0, 10) * new Cylinder(10, 20)));
        var sliver = 40 - (2 * Math.Sqrt(96) + 100 * Math.Asin(0.2));
        var line = new Line(P(10, 0, 15), P(30, 0, 15));
        Made(Rib(part, line, new Vector3D(0, 0, -1), 4), part.Volume + 20 * 4 * 15);
        var extended = Rib(part, new Line(P(10, 0, 15), P(30, 0, 15)), new Vector3D(0, 0, -1), 4, new ModelRibOptions { ExtendEnds = true });
        Refused(extended, ModelingDiagnostics.RibNotReached, "extend its ends");   // nothing stands at the other end
        var two = (Part)(part + (Placement.Translation(42.5, 0, 10) * new Box(5, 60, 20)));
        Made(Rib(two, line, new Vector3D(0, 0, -1), 4, new ModelRibOptions { ExtendEnds = true }), two.Volume + (30 * 4 + sliver) * 15, 1e-6);
    }

    // GitHub issue 297: a rib 3 thick, its line ending on a post's near side at x = 18, ran round a post narrower than itself and on to the wall at 38
    // with nothing said, and Web alike. Decision 4189
    [Theory]
    [InlineData(1, false, 0, false)]
    [InlineData(2.9, false, 0, false)]
    [InlineData(1, true, 0, false)]
    [InlineData(2, false, 0.8, false)]    // beside the middle, the rib running past on one side
    [InlineData(3, false, 0, true)]
    [InlineData(8, false, 0, true)]
    [InlineData(8, true, 0, true)]        // a round post as wide or wider stops it, the wedges beside its side filled
    public void Extended_ends_do_not_run_past_a_post_narrower_than_the_rib(double width, bool round, double aside, bool stops)
    {
        Part At(Part p, double x, double y, double z) => (Part)(Placement.Translation(x, y, z) * p);
        Part post = round ? new Cylinder(width / 2, 20) : new Box(4, width, 20);
        var part = (Part)(new Box(100, 40, 5) + At(new Box(4, 40, 20), -40, 0, 12.5) + At(new Box(4, 40, 20), 40, 0, 12.5) + At(post, 20, aside, 12.5));
        var near = round ? 20 - width / 2 : 18;
        var extend = new ModelRibOptions { ExtendEnds = true };
        foreach (var backwards in new[] { false, true })
        {
            var (a, b) = (P(-38, 0, 12.5), P(near, 0, 12.5));
            var line = backwards ? new Line(b, a) : new Line(a, b);
            var made = Rib(part, line, new Vector3D(0, 0, -1), 3, extend);
            if (stops)
            {
                // Beside a round post the end fills to its side: the band's 3 wide segment past the near point, less the circle's
                var r = width / 2;
                var wedge = round ? 3 * r - (1.5 * Math.Sqrt(r * r - 2.25) + r * r * Math.Asin(1.5 / r)) : 0;
                Made(made, part.Volume + ((near + 38) * 3 + wedge) * 10, 1e-6);
            }
            else
            {
                Refused(made, ModelingDiagnostics.RibNotReached, "narrower than the rib");
                Refused(Web(part, [line], new Vector3D(0, 0, -1), 3, extend), ModelingDiagnostics.RibNotReached, "narrower than the rib");
                if (aside == 0 && !round)
                    Made(Rib(part, line, new Vector3D(0, 0, -1), 3), part.Volume + 56 * 3 * 10);
            }
        }
    }

    [Fact]
    public void Extended_ends_go_over_a_low_post_and_down_a_floor_that_falls_away()
    {
        // A post whose top is under the line is no more in the way than the floor is: the rib goes over it to the wall
        var extend = new ModelRibOptions { ExtendEnds = true };
        var tray = Tray(1);
        var low = (Part)(tray + (Placement.Translation(20, 0, 5) * new Box(4, 1, 10)));
        Made(Rib(low, new Line(P(-45, 0, 15), P(18, 0, 15)), new Vector3D(0, 0, -1), 3, extend), low.Volume + 90 * 3 * 15 - 40);
        // A floor falling away along the rib: from 0 at x = -45 to 5 lower at x = 45
        var wedge = Extrude(FillOutline([new Polyline([P(-45, -25, 0), P(45, -25, 0), P(45, -25, -4)], close: true)]).Value, 50, new ModelExtrudeOptions { Direction = new Vector3D(0, 1, 0) }).Value;
        var sloping = (Part)(tray - wedge);
        Assert.Equal(tray.Volume - 90 * 4 / 2.0 * 50, sloping.Volume, 6);
        Made(Rib(sloping, new Line(P(-20, 0, 15), P(20, 0, 15)), new Vector3D(0, 0, -1), 3, extend), sloping.Volume + (90 * 15 + 180) * 3);
    }

    [Fact]
    public void An_end_just_short_of_the_part_is_warned_of()
    {
        var line = new Line(P(-44, 0, 15), P(45, 0, 15));
        var made = Rib(Tray(1), line, new Vector3D(0, 0, -1), 2);
        Assert.True(made.IsSuccess);
        var warning = Assert.Single(made.Diagnostics);
        Assert.Equal(ModelingDiagnostics.RibEndShort, warning.Code);
        Assert.True(warning.TryGetValue(DiagnosticValue.Bound, out double gap));
        Assert.Equal(1, gap, 9);
        // Further off than the rib is thick, it is meant
        Assert.Empty(Rib(Tray(1), new Line(P(-42.9, 0, 15), P(45, 0, 15)), new Vector3D(0, 0, -1), 2).Diagnostics);
    }

    [Theory]
    [InlineData(17)]
    [InlineData(18)]         // flush with the base's side, at 20
    [InlineData(18.01)]      // some of its thickness past it
    [InlineData(21)]
    [InlineData(30)]
    public void A_rib_past_the_side_of_the_part(double y)
    {
        var made = Rib(Bracket(1), new Line(P(0, y, 30), P(20, y, 0)), new Vector3D(-1, 0, -1), 4);
        if (y <= 18)
            Made(made, 21000 + 1200);
        else
            Refused(made, ModelingDiagnostics.RibNotReached, "meets nothing");
    }

    [Fact]
    public void A_line_past_the_end_of_the_part_is_refused()
    {
        // The base ends at x = 50: straight down from 49.9 it meets it, from 50.1 it doesn't
        Made(Rib(Bracket(1), new Line(P(0, 0, 10), P(49.9, 0, 10)), new Vector3D(0, 0, -1), 4), 21000 + 499 * 4);
        Refused(Rib(Bracket(1), new Line(P(0, 0, 10), P(50.1, 0, 10)), new Vector3D(0, 0, -1), 4), ModelingDiagnostics.RibNotReached);
        // Away from the part altogether
        Refused(Rib(Bracket(1), new Line(P(1, 0, 10), P(20, 0, 10)), new Vector3D(0, 0, 1), 4), ModelingDiagnostics.RibNotReached);
    }

    [Theory]
    [InlineData(0, false)]
    [InlineData(5.9, false)]      // the hole's rim 0.1 inside the rib's side
    [InlineData(6.1, true)]
    public void A_rib_over_a_through_hole(double y, bool clear)
    {
        var plate = (Part)(Bracket(1) - (Placement.Translation(25, y, 0) * new Cylinder(4, 40)));
        var made = Rib(plate, new Line(P(0, 0, 10), P(45, 0, 10)), new Vector3D(0, 0, -1), 4);
        if (clear)
            Made(made, plate.Volume + 45 * 10 * 4);
        else
            Refused(made, ModelingDiagnostics.RibNotReached, "through a hole");
    }

    [Fact]
    public void A_blind_hole_under_a_rib_is_filled_where_the_rib_crosses_it()
    {
        // 3 deep and 4 radius, crossed by a rib 4 wide: the disc's middle band, 2 (2 sqrt(12) + 16 asin(1/2)), times 3
        var plate = (Part)(Bracket(1) - (Placement.Translation(25, 0, 0) * new Cylinder(4, 6)));
        Made(Rib(plate, new Line(P(0, 0, 10), P(45, 0, 10)), new Vector3D(0, 0, -1), 4), plate.Volume + 45 * 10 * 4 + 3 * 2 * (2 * Math.Sqrt(12) + 16 * Math.PI / 6), 1e-6);
    }

    [Fact]
    public void Both_ways_and_to_a_depth()
    {
        // A channel: floor and ceiling 40 apart
        var channel = (Part)(new Box(100, 60, 60) - new Box(200, 40, 40));
        var line = new Line(P(-30, 0, 0), P(30, 0, 0));
        Made(Rib(channel, line, new Vector3D(0, 1, 0), 3, new ModelRibOptions { BothDirections = true }), channel.Volume + 60 * 40 * 3);
        Made(Rib(channel, line, new Vector3D(0, 1, 0), 3), channel.Volume + 60 * 20 * 3);
        // A depth past the wall changes nothing; one short of it leaves the rib loose
        Made(Rib(channel, line, new Vector3D(0, 1, 0), 3, new ModelRibOptions { Depth = 25 }), channel.Volume + 60 * 20 * 3);
        Refused(Rib(channel, line, new Vector3D(0, 1, 0), 3, new ModelRibOptions { Depth = 19 }), ModelingDiagnostics.RibNotReached, "loose");
        // Touching along its own end is joined: a fin 10 deep off the wall, over the tray's open side
        Made(Rib(Bracket(1), new Line(P(0, 0, 40), P(20, 0, 40)), new Vector3D(0, 0, -1), 4, new ModelRibOptions { Depth = 10 }), 21000 + 800);
    }

    [Fact]
    public void Lines_that_make_no_rib()
    {
        var part = Bracket(1);
        var down = new Vector3D(0, 0, -1);
        Refused(Rib(part, new Circle(5), down, 4), ModelingDiagnostics.RibFailed, "open line");
        Refused(Rib(part, new Polyline([P(5, 0, 5), P(10, 0, 5), P(10, 5, 5)], close: true), down, 4), ModelingDiagnostics.RibFailed, "closes");
        Refused(Rib(part, new Line(P(5, 0, 5), P(5, 0, 10)), down, 4), ModelingDiagnostics.RibFailed, "along its own line");
        Refused(Rib(part, new Polyline([P(5, 0, 5), P(10, 0, 5), P(10, 5, 5)]), new Vector3D(0, 1, -1), 4), ModelingDiagnostics.RibFailed, "45°");
        Refused(Rib(part, new Line(P(5, 0, -4), P(20, 0, -4)), new Vector3D(0, 0, 1), 0.5), ModelingDiagnostics.RibFailed, "inside the part");
        Refused(Web(part, [new Line(P(0, 0, 30), P(20, 0, 0)), new Line(P(0, 30, 30), P(20, 30, 0))], new Vector3D(-1, 0, -1), 4), ModelingDiagnostics.RibNotReached, "Rib 2 of the web");
        Assert.ThrowsAny<ArgumentException>(() => Web(part, [], down, 4));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Rib(part, new Line(P(0, 0, 30), P(20, 0, 0)), down, 0));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Rib(part, new Line(P(0, 0, 30), P(20, 0, 0)), default, 1));
    }

    [Fact]
    public void On_a_mirrored_part_the_rib_is_mirrored()
    {
        var part = Bracket(1);
        var line = new Line(P(0, 5, 30), P(20, 5, 0));
        var mirrored = (Part)Mirror(part, Frame3D.YZ);
        Made(Rib(mirrored, Mirror(line, Frame3D.YZ), new Vector3D(1, 0, -1), 4), 21000 + 1200);
    }
}
