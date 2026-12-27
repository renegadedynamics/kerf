// Where an extrusion, a revolution and a rib stop (lane PFA, decisions 81205, 81206, 81213 and 81214): each part of the profile at the first
// face it meets, nothing behind an obstacle, and a target that covers only part of the profile refused, or its face carried on
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class StopsAtTheFirstFaceTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Vector3D Down(Placement at) => -at.Frame.ZDirection.ToVector();

    private static Axis3D Z(Placement at) => Axis3D.Through(at.Frame.Origin, at.Frame.ZDirection);

    private static double Radians(double degrees) => degrees * Math.PI / 180;

    private static double Integral(Func<double, double> f, double a, double b)
    {
        const int n = 4000;
        var h = (b - a) / n;
        return Enumerable.Range(0, n + 1).Sum(i => (i is 0 or n ? 1 : i % 2 == 1 ? 4 : 2) * f(a + i * h)) * h / 3;
    }

    private static bool Holds(Part part, Point3D p) => part.Solids().Any(s => s.IsInside(p));

    // ---- Revolving ----

    // From r0 to r1 of the axis, and z0 to z1 high
    private static Sketch Profile(double r0, double r1, double z0, double z1, double s) =>
        Placement.FromFrame(new Frame3D(P((r0 + r1) / 2 * s, 0, (z0 + z1) / 2 * s), new Direction3D(new Vector3D(0, -1, 0)), new Direction3D(new Vector3D(1, 0, 0))))
        * new Rectangle((r1 - r0) * s, (z1 - z0) * s);

    private static Placement Turn(double degrees) => Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(degrees));

    private static Part Wall(double from, double to, double z0, double z1, double s) =>
        (Part)(Turn(from) * Revolve(Profile(0, 12, z0, z1, s), Axis3D.ZAxis, Angle.FromDegrees(to - from)).Value);

    // The profile, 5 to 10 from the axis and 4 high, sweeps 150 for each radian, and each half of its height 75
    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Behind_a_half_wall_nothing_is_filled(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var profile = at * Profile(5, 10, -2, 2, s);
        var walls = at * (Part)(Wall(90, 100, -3, 3, s) + Wall(40, 50, 0, 3, s));
        var made = Made(Revolve(profile, Z(at), Until.Next, walls), 75 * Radians(40 + 90) * v, 1e-6);
        Point3D Turned(double degrees, double z) => at.Frame.FromLocalCoordinates(P(7.5 * s * Math.Cos(Radians(degrees)), 7.5 * s * Math.Sin(Radians(degrees)), z * s));
        Assert.False(Holds(made, Turned(70, 1)));
        Assert.True(Holds(made, Turned(70, -1)));
        // To the last face, going back from behind: 100 degrees below, 210 above
        var other = at * (Part)(Wall(90, 100, -3, 3, s) + Wall(200, 210, 0, 3, s));
        Made(Revolve(profile, Z(at), Until.Last, other), 75 * Radians(100 + 210) * v, 1e-6);
        Made(Revolve(profile, Z(at), Until.Last, other, new ModelRevolveOptions { SecondAngle = Angle.FromDegrees(20) }), 75 * Radians(140 + 210) * v, 1e-6);
    }

    [Fact]
    public void A_low_wall_with_flat_sides_shades_what_is_behind_it()
    {
        // A slab with sides x = -1 and 1 up to z = 1, met later by what is further in, and a wall at 180 degrees: of the 4 of height, 3 stop at
        // acos(1 / r) and 1 goes on to the wall; back from the end, 3 stop at pi - acos(1 / r) unless the wall is there, and all at 190
        var target = (Part)(Placement.Translation(0, 11, -1) * new Box(2, 20, 4) + Wall(180, 190, -3, 3, 1));
        var low = Integral(r => 3 * r * Math.Acos(1 / r), 5, 10);
        Made(Revolve(Profile(5, 10, -2, 2, 1), Axis3D.ZAxis, Until.Next, target), low + 37.5 * Math.PI, 1e-6);
        Made(Revolve(Profile(5, 10, -2, 2, 1), Axis3D.ZAxis, Until.Last, target), 150 * Radians(190), 1e-6);
        // The other way round the slab comes last, to its far side for the 3 below and the wall's for the 1 above
        Made(Revolve(Profile(5, 10, -2, 2, 1), Axis3D.ZAxis, Until.First, target), Integral(r => 3 * r * (2 * Math.PI - Math.Acos(1 / r)), 5, 10) + 37.5 * Math.PI, 1e-6);
        // And with nothing behind, the 1 above isn't stopped
        Refused(Revolve(Profile(5, 10, -2, 2, 1), Axis3D.ZAxis, Until.Next, (Part)(Placement.Translation(0, 11, -1) * new Box(2, 20, 4))), ModelingDiagnostics.ExtentNotReached, "beside it");
    }

    [Theory, InlineData(45, 90), InlineData(10, 170), InlineData(200, 300)]
    public void A_cube_in_the_way_shades_what_is_behind_it(double cube, double wall)
    {
        // A cube 1 on a side with its middle 7.5 out, turned to the angle: a circle of radius r meets it first at its inner side for r
        // to the front corner's, and at its front from there
        var target = (Part)(Wall(wall, wall + 10, -3, 3, 1) + Turn(cube) * (Placement.Translation(7.5, 0, 0) * new Box(1, 1, 1)));
        var (inner, corner, outer) = (7.0, Math.Sqrt(49.25), Math.Sqrt(64.25));
        double Behind(double r) => r * (Radians(wall - cube) + (r < corner ? Math.Acos(Math.Min(1, 7 / r)) : Math.Asin(0.5 / r)));
        // The square root's start is smoothed: r = 7 + (corner - 7) t^2
        var shaded = Integral(t => Behind(inner + (corner - inner) * t * t) * 2 * t * (corner - inner), 0, 1) + Integral(Behind, corner, outer);
        Made(Revolve(Profile(5, 10, -2, 2, 1), Axis3D.ZAxis, Until.Next, target), 150 * Radians(wall) - shaded, 1e-6);
    }

    [Fact]
    public void Past_a_round_obstacle_a_revolution_is_refused_and_onto_one_it_stops()
    {
        var full = Wall(90, 100, -3, 3, 1);
        foreach (var round in new Part[] { new Cylinder(1, 6), new Cylinder(1, 3), new Sphere(1) })
            Refused(Revolve(Profile(5, 10, -2, 2, 1), Axis3D.ZAxis, Until.Next, (Part)(full + Turn(60) * (Placement.Translation(7.5, 0, 0) * round))),
                    ModelingDiagnostics.RevolveFailed, "can't be told", "round or curved");
        // A rod of radius 2.7 along the axis' way about 7.5 out at 60 degrees, which is wider than the profile: met at 60 - acos((r^2 + 7.5^2 - 2.7^2) / 15 r)
        var rod = (Part)(Turn(60) * (Placement.Translation(7.5, 0, 0) * new Cylinder(2.7, 6)));
        Made(Revolve(Profile(5, 10, -2, 2, 1), Axis3D.ZAxis, Until.Next, rod),
             Integral(r => 4 * r * (Radians(60) - Math.Acos((r * r + 7.5 * 7.5 - 2.7 * 2.7) / (15 * r))), 5, 10), 1e-6);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Round_obstacles_are_divided_where_the_way_grazes_them(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        // A rod of radius 1 right across, 4 up, before a slab at 6: over its 2 x 6 the way ends at the rod's underside, 12 less its half section
        var rod = Placement.FromFrame(Frame3D.At(P(1 * s, 0, 4 * s), zDirection: new Vector3D(0, 1, 0))) * new Cylinder(s, 20 * s);
        var profile = at * new Rectangle(10 * s, 6 * s);
        var hidden = 6 * (2 * 2 + Math.PI / 2);
        Made(Extrude(profile, Until.Next, at * (Part)(Slab(-20, 20, 6, s) + rod)), (360 - hidden) * v, 1e-6);
        // A ball of radius 1 there: a hidden column pi (6 - 4), and half the ball
        Made(Extrude(profile, Until.Next, at * (Part)(Slab(-20, 20, 6, s) + Placement.Translation(s, 0, 4 * s) * new Sphere(s))), (360 - 2 * Math.PI - 2 * Math.PI / 3) * v, 1e-6);
        // A cone on its tip, 1 round and 2 high from 3 to 5: only its sides are met, the column 6 less the mean height 3 + 2 (2 / 3)
        Made(Extrude(profile, Until.Next, at * (Part)(Slab(-20, 20, 6, s) + Placement.Translation(s, 0, 4 * s) * new Cone(0, s, 2 * s))), (360 - Math.PI * (3 - 4.0 / 3)) * v, 1e-6);
        // A rib over a rod in a tray: the rod, radius 1 about 5 up, lies across a rib 2 thick with its line 15 up; under it nothing
        var tray = Placement.Translation(0, 0, 5 * s) * new Box(100 * s, 60 * s, 20 * s) - Placement.Translation(0, 0, 10 * s) * new Box(90 * s, 50 * s, 20 * s)
                   + Placement.FromFrame(Frame3D.At(P(0, 0, 5 * s), zDirection: new Vector3D(0, 1, 0))) * new Cylinder(s, 50 * s);
        var held = (Part)(at * (Part)tray);
        Made(Rib(held, at * new Line(P(-45 * s, 0, 15 * s), P(45 * s, 0, 15 * s)), Down(at), 2 * s), held.Volume + (90 * 15 - 2 * 5 - Math.PI / 2) * 2 * v, 1e-6);
    }

    [Fact]
    public void A_wall_in_the_last_quarter_degree_is_said_to_be_too_far_round()
    {
        Made(Revolve(Profile(5, 10, -2, 2, 1), Axis3D.ZAxis, Until.Next, Wall(359.7, 359.9, -3, 3, 1)), 150 * Radians(359.7), 1e-6);
        Refused(Revolve(Profile(5, 10, -2, 2, 1), Axis3D.ZAxis, Until.Next, Wall(359.8, 359.9, -3, 3, 1)), ModelingDiagnostics.ExtentNotReached, "359.75");
    }

    // ---- Ribs ----

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_rib_past_an_edge_hangs_beside_the_part_not_behind_it(string world)
    {
        var (s, at) = Of(world);
        // A plate 40 x 40 x 5, its top at 0, and a line 5 over it that runs 10 past its edge: 20 x 2 x 5 over it, 10 x 2 x 15 beside it
        var plate = at * (Placement.Translation(0, 0, -2.5 * s) * new Box(40 * s, 40 * s, 5 * s));
        var made = Made(Rib((Part)plate, at * new Line(P(0, 0, 5 * s), P(30 * s, 0, 5 * s)), Down(at), 2 * s, new ModelRibOptions { Depth = 15 * s }), (8000 + 200 + 300) * s * s * s);
        Assert.False(Holds(made, at.Frame.FromLocalCoordinates(P(10 * s, 0, -7 * s))));
        Assert.True(Holds(made, at.Frame.FromLocalCoordinates(P(25 * s, 0, -7 * s))));
    }

    [Fact]
    public void Through_a_hole_a_rib_goes_no_wider_than_the_hole()
    {
        // A hole of radius 0.5 under the line: what goes through it is a rod, down to 15 under the line and so 5 under the plate
        var plate = (Part)(Placement.Translation(0, 0, -2.5) * new Box(40, 40, 5) - Placement.Translation(5, 0, 0) * new Cylinder(0.5, 20));
        var made = Made(Rib(plate, new Line(P(-15, 0, 5), P(15, 0, 5)), new Vector3D(0, 0, -1), 2, new ModelRibOptions { Depth = 15 }),
                        8000 + 30 * 2 * 5 + Math.PI * 0.25 * 5);
        Assert.False(Holds(made, P(-10, 0, -8)));
        Assert.True(Holds(made, P(5, 0, -8)));
        // Without a depth the hole is a way right through
        Refused(Rib(plate, new Line(P(-15, 0, 5), P(15, 0, 5)), new Vector3D(0, 0, -1), 2), ModelingDiagnostics.RibNotReached, "hole");
        // The finest hole through a tray's floor: a rib 100 deep, floor 5 thick, rim at 15
        var tray = (Part)(Placement.Translation(0, 0, 5) * new Box(100, 60, 20) - Placement.Translation(0, 0, 10) * new Box(90, 50, 20) - Placement.Translation(10, 0, 0) * new Cylinder(0.01, 40));
        Made(Rib(tray, new Line(P(-45, 0, 15), P(45, 0, 15)), new Vector3D(0, 0, -1), 2, new ModelRibOptions { Depth = 100 }), tray.Volume + 2700 + Math.PI * 1e-4 * 85);
    }

    [Fact]
    public void Under_a_lip_a_rib_goes_straight_down()
    {
        // A T slot along Y in a block 60 x 60 x 20: its neck 6 wide and 10 deep, below it 16 wide and 5 deep. The rib along X, 2 thick,
        // stands 5 over the block and goes down the neck alone
        var block = (Part)(Placement.Translation(0, 0, -10) * new Box(60, 60, 20) - Placement.Translation(0, 0, -5) * new Box(6, 80, 10)
                           - Placement.Translation(0, 0, -12.5) * new Box(16, 80, 5));
        var made = Made(Rib(block, new Line(P(-20, 0, 5), P(20, 0, 5)), new Vector3D(0, 0, -1), 2), block.Volume + 40 * 2 * 5 + 6 * 2 * 15);
        Assert.False(Holds(made, P(5, 0, -12.5)));
        Assert.True(Holds(made, P(2, 0, -12.5)));
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Every_rib_of_a_web_touches_the_part(string world)
    {
        var (s, at) = Of(world);
        // One rib joins two blocks, so that there are no more solids than before with the other hanging loose
        var blocks = (Part)(at * (Part)(new Box(20 * s, 20 * s, 10 * s) + Placement.Translation(40 * s, 0, 0) * new Box(20 * s, 20 * s, 10 * s)));
        var bridge = at * new Line(P(10 * s, 0, 5 * s), P(30 * s, 0, 5 * s));
        var options = new ModelRibOptions { Depth = 4 * s };
        Made(Web(blocks, [bridge], Down(at), 2 * s, options), 8160 * s * s * s);
        Refused(Web(blocks, [bridge, at * new Line(P(-5 * s, 0, 20 * s), P(5 * s, 0, 20 * s))], Down(at), 2 * s, options), ModelingDiagnostics.RibNotReached, "Rib 2", "loose");
        // Just over the block, and just into it
        Refused(Web(blocks, [bridge, at * new Line(P(-5 * s, 0, 9.001 * s), P(5 * s, 0, 9.001 * s))], Down(at), 2 * s, options), ModelingDiagnostics.RibNotReached, "Rib 2");
        Made(Web(blocks, [bridge, at * new Line(P(-5 * s, 0, 8.999 * s), P(5 * s, 0, 8.999 * s))], Down(at), 2 * s, options), (8160 + 10 * 2 * 3.999) * s * s * s);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Bent_lines_run_their_ends_on(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var tray = at * (Part)(Placement.Translation(0, 0, 5 * s) * new Box(100 * s, 60 * s, 20 * s) - Placement.Translation(0, 0, 10 * s) * new Box(90 * s, 50 * s, 20 * s));
        var extend = new ModelRibOptions { ExtendEnds = true };
        // On to x = -45 and y = 25: 65 + 35 along its middle
        var bent = at * new Polyline([P(-20 * s, -10 * s, 15 * s), P(20 * s, -10 * s, 15 * s), P(20 * s, 10 * s, 15 * s)]);
        Made(Rib((Part)tray, bent, Down(at), 2 * s, extend), (52500 + 100 * 2 * 15) * v);
        // One end in the wall already
        var held = at * new Polyline([P(-47 * s, -10 * s, 15 * s), P(20 * s, -10 * s, 15 * s), P(20 * s, 10 * s, 15 * s)]);
        Made(Rib((Part)tray, held, Down(at), 2 * s, extend), (52500 + 100 * 2 * 15) * v);
        // A quarter circle of radius 10 between the same two directions: on from (-20, -10) to x = -45, and from (-10, 0) to y = 25
        var h = 10 * Math.Sqrt(0.5);
        var arc = at * new ThreePointArc(P(-20 * s, -10 * s, 15 * s), P((-20 + h) * s, -h * s, 15 * s), P(-10 * s, 0, 15 * s));
        Made(Rib((Part)tray, arc, Down(at), 2 * s, extend), (52500 + (25 + 5 * Math.PI + 25) * 2 * 15) * v, 1e-6);
        // In the plane of the line: a notched gusset with level ends, 90 x 12 less the notch, 20 wide and 4 deep
        var notched = at * new Polyline([P(-20 * s, 0, 12 * s), P(-10 * s, 0, 12 * s), P(0, 0, 8 * s), P(10 * s, 0, 12 * s), P(20 * s, 0, 12 * s)]);
        Made(Rib((Part)tray, notched, Down(at), 2 * s, extend), (52500 + 2 * (90 * 12 - 40)) * v);
    }

    // ---- Extruding ----

    // A slab 2 thick whose underside is at z
    private static Part Slab(double x0, double x1, double z, double s) => (Part)(Placement.Translation((x0 + x1) / 2 * s, 0, (z + 1) * s) * new Box((x1 - x0) * s, 20 * s, 2 * s));

    private static readonly ModelExtrudeOptions Extend = new() { ExtendTarget = true };

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_target_over_part_of_the_profile_is_refused_or_carried_on(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var profile = at * new Rectangle(10 * s, 6 * s);
        Made(Extrude(profile, Until.Next, at * Slab(-20, 20, 6, s)), 360 * v);
        // Its edge just past the profile's, and on it
        Made(Extrude(profile, Until.Next, at * Slab(-5.001, 20, 6, s)), 360 * v);
        Made(Extrude(profile, Until.Next, at * Slab(-5, 20, 6, s)), 360 * v);
        foreach (var from in new[] { 0, -4, s < 0.1 ? -4.999 : -4.9999 })   // a thousandth of the size, a ten-thousandth is the kernel's tolerance
        {
            var part = at * Slab(from, 20, 6, s);
            foreach (var until in new[] { Until.Next, Until.Last })
                Refused(Extrude(profile, until, part), ModelingDiagnostics.ExtentNotReached, "only part", "ExtendTarget");
            Made(Extrude(profile, Until.Next, part, Extend), 360 * v);
            Made(Extrude(profile, Until.Last, part, Extend), 480 * v);
            Made(Extrude(profile, Until.Next, part, Extend with { EndOffset = -s, StartOffset = 0.5 * s }), 270 * v);
            Made(Extrude(profile, Until.Next, part, Extend with { EndOffset = s, SecondAmount = 2 * s }), 540 * v);
        }
        // Where it covers it all, the same
        Made(Extrude(profile, Until.Next, at * Slab(-20, 20, 6, s), Extend), 360 * v);
        // A hole through it
        var holed = at * (Part)(Slab(-20, 20, 6, s) - new Cylinder(s, 40 * s));
        Refused(Extrude(profile, Until.Next, holed), ModelingDiagnostics.ExtentNotReached, "hole");
        Made(Extrude(profile, Until.Next, holed, Extend), 360 * v);
        // One side covered and not the other
        var sides = at * (Part)(Slab(0, 20, 6, s) + Slab(-20, 20, -8, s));
        Refused(Extrude(profile, Until.Next, sides, new ModelExtrudeOptions { BothDirections = true }), ModelingDiagnostics.ExtentNotReached, "only part");
        Made(Extrude(profile, Until.Next, sides, Extend with { BothDirections = true }), 720 * v);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_block_within_the_profile_is_stopped_at(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var profile = at * new Rectangle(10 * s, 6 * s);
        var cube = Placement.Translation(0, 0, 3 * s) * new Box(s, s, s);
        // Before a slab that covers it all: over the cube the extrusion ends at the cube, 2.5 up
        var both = at * (Part)(Slab(-20, 20, 6, s) + cube);
        var made = Made(Extrude(profile, Until.Next, both), (360 - 3.5) * v);
        Assert.False(Holds(made, at.Frame.FromLocalCoordinates(P(0, 0, 5 * s))));
        Made(Extrude(profile, Until.Next, both, new ModelExtrudeOptions { StartOffset = 0.5 * s }), (330 - 3.5) * v);
        // An offset is from one surface, and here are two
        Refused(Extrude(profile, Until.Next, both, new ModelExtrudeOptions { EndOffset = -s }), ModelingDiagnostics.ExtrudeFailed, "EndOffset");
        // To the last face, past them both
        Made(Extrude(profile, Until.Last, both), 480 * v);
        // The cube alone, which the way passes all round
        Refused(Extrude(profile, Until.Next, at * (Part)cube), ModelingDiagnostics.ExtentNotReached, "only part");
        Made(Extrude(profile, Until.Next, at * (Part)cube, Extend), 150 * v);
        // Behind the slab it is nothing to do with the next face, and the last is its own, which covers part
        var after = at * (Part)(Slab(-20, 20, 6, s) + Placement.Translation(0, 0, 12 * s) * new Box(s, s, s));
        Made(Extrude(profile, Until.Next, after), 360 * v);
        Made(Extrude(profile, Until.Last, after), (480 + 4.5) * v);
    }

    [Fact]
    public void A_stepped_target_stops_each_part()
    {
        // The left half at 9, the right at 6
        var steps = (Part)(Slab(-20, 0, 9, 1) + Slab(0, 20, 6, 1));
        Made(Extrude(new Rectangle(10, 6), Until.Next, steps), 30 * 9 + 30 * 6);
        Made(Extrude(new Rectangle(10, 6), Until.Last, steps), 30 * 11 + 30 * 8);
        // A tunnel under a slab: a block whose underside has a groove 4 wide and 3 deep
        var grooved = (Part)(Placement.Translation(0, 0, 10) * new Box(40, 20, 8) - Placement.Translation(0, 0, 7.5) * new Box(4, 30, 3));
        Made(Extrude(new Rectangle(10, 6), Until.Next, grooved), 360 + 4 * 6 * 3);
        // An undercut: 2 more each side at the groove's top, which the way doesn't go into
        var undercut = (Part)(grooved - Placement.Translation(0, 0, 8.5) * new Box(8, 30, 1));
        Made(Extrude(new Rectangle(10, 6), Until.Next, undercut), 360 + 4 * 6 * 3);
    }

    [Fact]
    public void Planes_and_rounds_are_carried_on()
    {
        var profile = new Rectangle(10, 6);
        // A plane through (0, 0, 6) sloping along x, only its x > 0 half there: as much is over as under
        var slope = new Vector3D(-0.2, 0, 1);
        var slanted = (Part)(Placement.FromFrame(Frame3D.At(P(0, 0, 6), zDirection: slope)) * (Placement.Translation(0, 0, 1) * new Box(40, 20, 2))).Intersect(Placement.Translation(50, 0, 0) * new Box(100, 100, 100)).ValueOrFailure();
        Made(Extrude(profile, Until.Next, slanted, Extend), 360);
        // Under a cylinder of radius 10 along Y whose axis is 20 up, and only half as long as the profile needs
        var rod = (Part)(Placement.FromFrame(Frame3D.At(P(0, 15, 20), zDirection: new Vector3D(0, 1, 0))) * new Cylinder(10, 30));
        var under = 200 - (5 * Math.Sqrt(75) + 100 * Math.Asin(0.5));
        Refused(Extrude(profile, Until.Next, rod), ModelingDiagnostics.ExtentNotReached, "only part");
        Made(Extrude(profile, Until.Next, rod, Extend), 6 * under, 1e-7);
        Made(Extrude(profile, Until.Next, rod, Extend with { EndOffset = -3 }), 6 * (under - 30), 1e-7);
        // Wider than the cylinder, it doesn't cover the profile however far it goes
        Refused(Extrude(new Rectangle(20.1, 6), Until.Next, rod, Extend), ModelingDiagnostics.ExtentNotReached, "carried on");
        // Half a ball of radius 10, and half a cone of 45 degrees standing on its tip, 5 up
        var right = Placement.Translation(50, 0, 20) * new Box(100, 100, 100);
        var ball = (Part)(Placement.Translation(0, 0, 20) * new Sphere(10)).Intersect(right).ValueOrFailure();
        Made(Extrude(profile, Until.Next, ball, Extend), Quick((x, y) => 20 - Math.Sqrt(100 - x * x - y * y)), 1e-6);
        var cone = (Part)(Placement.Translation(0, 0, 15) * new Cone(0, 20, 20)).Intersect(right).ValueOrFailure();
        Made(Extrude(profile, Until.Next, cone, Extend), 300 + 4 * Wedge(), 1e-6);

        static double Quick(Func<double, double, double> z)
        {
            const int n = 200;
            double total = 0;
            for (int i = 0; i <= n; i++)
                for (int j = 0; j <= n; j++)
                    total += (i is 0 or n ? 1 : i % 2 == 1 ? 4 : 2) * (j is 0 or n ? 1 : j % 2 == 1 ? 4 : 2) * z(-5 + 10.0 * i / n, -3 + 6.0 * j / n);
            return total * (10.0 / n) * (6.0 / n) / 9;
        }

        // The integral of r over a 5 x 3 corner: over each triangle, a^3 / 3 times the integral of sec^3
        static double Wedge()
        {
            static double Triangle(double a, double b)
            {
                var (t, sec) = (b / a, Math.Sqrt(1 + b * b / (a * a)));
                return a * a * a / 3 * (sec * t + Math.Log(sec + t)) / 2;
            }
            return Triangle(5, 3) + Triangle(3, 5);
        }
    }

    [Fact]
    public void What_cannot_be_carried_on_is_refused()
    {
        var profile = new Rectangle(10, 6);
        // One face given alone is carried on though the profile misses it; one that runs along the way, or lies behind, ends nothing
        var beside = (Placement.Translation(30, 0, 6) * new Rectangle(4, 4)).Faces()[0];
        Refused(Extrude(profile, Until.Next, beside), ModelingDiagnostics.ExtentNotReached, "doesn't reach");
        Made(Extrude(profile, Until.Next, beside, Extend), 360);
        Refused(Extrude(profile, Until.Next, (Placement.Translation(30, 0, -6) * new Rectangle(4, 4)).Faces()[0], Extend), ModelingDiagnostics.ExtentNotReached);
        var upright = Placement.FromFrame(Frame3D.At(P(3, 0, 6), zDirection: new Vector3D(1, 0, 0))) * new Rectangle(4, 4);
        Refused(Extrude(profile, Until.Next, upright.Faces()[0], Extend), ModelingDiagnostics.ExtentNotReached, "runs along");
        // Two levels met, neither covering
        Refused(Extrude(profile, Until.Next, (Part)(Slab(0, 3, 6, 1) + Slab(3, 20, 7, 1)), Extend), ModelingDiagnostics.ExtentNotReached, "one surface");
        // A free-form face
        Refused(Extrude(profile, Until.Next, Wavy(), Extend), ModelingDiagnostics.ExtentNotReached, "only planes, cylinders, cones and spheres");
        // By an amount there is no target to carry on
        Assert.ThrowsAny<ArgumentException>(() => Extrude(profile, 5, Extend));

        // A block whose underside waves along x, over the right half
        static Part Wavy()
        {
            var outline = FaceExtensions.MakeFromWires(WireExtensions.MakeWire([new Spline([P(0, 0, 6), P(3, 0, 7), P(6, 0, 6), P(9, 0, 7)]).Edges()[0],
                .. new Polyline([P(9, 0, 7), P(9, 0, 12), P(0, 0, 12), P(0, 0, 6)]).Edges()]), null, null);
            return Extrude(outline, 8, new ModelExtrudeOptions { BothDirections = true }).Value;
        }
    }

    [Fact]
    public void A_side_that_ends_at_a_target_takes_no_taper()
    {
        var (profile, slab, five) = (new Rectangle(10, 6), Slab(-20, 20, 6, 1), Angle.FromDegrees(5));
        Assert.ThrowsAny<ArgumentException>(() => Extrude(profile, Until.Next, slab, new ModelExtrudeOptions { Taper = five }));
        Assert.ThrowsAny<ArgumentException>(() => Extrude(profile, Until.Next, slab, new ModelExtrudeOptions { Taper = five, SecondAmount = 4 }));
        var sides = (Part)(slab + Slab(-20, 20, -8, 1));
        Assert.ThrowsAny<ArgumentException>(() => Extrude(profile, Until.Next, sides, new ModelExtrudeOptions { SecondTaper = five, BothDirections = true }));
        // The other side, by an amount, narrows by 4 tan 5 each way: the integral of (10 - 2 z t)(6 - 2 z t)
        var d = 4 * Math.Tan(Radians(5));
        Made(Extrude(profile, Until.Next, slab, new ModelExtrudeOptions { SecondTaper = five, SecondAmount = 4 }), 360 + 4 * (60 - 16 * d + 4 * d * d / 3), 1e-6);
    }
}
