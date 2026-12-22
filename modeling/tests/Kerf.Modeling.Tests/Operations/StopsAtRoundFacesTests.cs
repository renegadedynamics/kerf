// The second review's findings on where an extrusion, a revolution and a rib stop (lane PFA, decisions 81216 to 81219): round targets carried on to the side
// that is met, obstacles that only touch the profile, strips too narrow for points spread over a face, records, and ribs of scaled parts
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class StopsAtRoundFacesTests
{
    private static readonly ModelExtrudeOptions Extend = new() { ExtendTarget = true };

    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Part Box(double x0, double x1, double y0, double y1, double z0, double z1) =>
        (Part)(Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0));

    // A rod along Y whose axis is z up
    private static Part Rod(double radius, double z, double length = 60, double x = 0) =>
        (Part)(Placement.FromFrame(Frame3D.At(P(x, 0, z), zDirection: new Vector3D(0, 1, 0))) * new Cylinder(radius, length));

    private static Part Ball(double radius, double z) => (Part)(Placement.Translation(0, 0, z) * new Sphere(radius));

    // The volume under a height over a rectangle about the origin, by Simpson's rule
    private static double Under(double length, double width, Func<double, double, double> z)
    {
        const int n = 200;
        double total = 0;
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
                total += (i is 0 or n ? 1 : i % 2 == 1 ? 4 : 2) * (j is 0 or n ? 1 : j % 2 == 1 ? 4 : 2) * z(length * ((double)i / n - 0.5), width * ((double)j / n - 0.5));
        return total * (length / n) * (width / n) / 9;
    }

    private static void Is(Result<Part> result, double volume, double relative = 1e-6)
    {
        Assert.True(result.IsSuccess, result.IsFailure ? result.Error!.Message : "");
        Assert.True(result.Value.IsValid, $"invalid, volume {result.Value.Volume:R} of {volume:R}");
        Assert.True(Math.Abs(result.Value.Volume - volume) <= relative * volume, $"expected {volume:R}, was {result.Value.Volume:R}");
    }

    // ---- Carried on ----

    public static TheoryData<string> Kinds => ["plane", "slope", "rod", "ball", "cone", "torus", "groove", "dome", "inside rod", "inside ball"];

    [Theory, MemberData(nameof(Kinds))]
    public void Carrying_on_a_target_that_covers_the_profile_changes_nothing(string kind)
    {
        var profile = Placement.Translation(0, 0, kind.StartsWith("inside", StringComparison.Ordinal) ? 20 : 0) * new Rectangle(8, 6);
        Part target = kind switch
        {
            "plane" => Box(-20, 20, -10, 10, 6, 8),
            "slope" => (Part)(Placement.FromFrame(Frame3D.At(P(0, 0, 12), zDirection: new Vector3D(-0.3, 0.1, 1))) * new Box(40, 40, 2)),
            "rod" or "inside rod" => Rod(10, 20),
            "ball" or "inside ball" => Ball(10, 20),
            "cone" => (Part)(Placement.Translation(0, 0, 20) * new Cone(15, 8, 10)),
            "torus" => (Part)(Placement.Translation(30, 0, 20) * (Placement.FromFrame(Frame3D.At(P(0, 0, 0), zDirection: new Vector3D(0, 1, 0))) * new Torus(30, 10))),
            "groove" => (Part)(Box(-20, 20, -20, 20, 20, 40) - Rod(10, 20)),
            _ => (Part)(Box(-20, 20, -20, 20, 20, 40) - Ball(10, 20)),
        };
        foreach (var until in new[] { Until.Next, Until.Last, Until.Previous, Until.First })
        {
            var start = until is Until.Previous or Until.First && !kind.StartsWith("inside", StringComparison.Ordinal) ? Placement.Translation(0, 0, 60) * profile : profile;
            var plain = Extrude(start, until, target).ValueOrFailure();
            var carried = Extrude(start, until, target, Extend).ValueOrFailure();
            Assert.Equal(plain.Volume, carried.Volume);
            Assert.Equal(plain.Faces().Count, carried.Faces().Count);
        }
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Only_the_side_of_a_round_face_that_is_met_is_carried_on(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var profile = at * new Rectangle(10 * s, 8 * s);
        // Right of the middle only: the profile's left half meets nothing
        Part Half(Part part) => at * (Part)(part.Scaled(s, Point3D.Origin) & (Placement.Translation(50 * s, 0, 0) * new Box(100 * s, 200 * s, 200 * s)));
        double Round(double x, double y) => Math.Sqrt(100 - x * x - y * y);
        double Bar(double x, double y) => Math.Sqrt(100 - x * x);
        var (rod, ball) = (Half(Rod(10, 20)), Half(Ball(10, 20)));
        var (groove, dome) = (Half((Part)(Box(-20, 20, -20, 20, 20, 40) - Rod(10, 20))), Half((Part)(Box(-20, 20, -20, 20, 20, 40) - Ball(10, 20))));
        foreach (var (target, up, height) in new (Part, bool, Func<double, double, double>)[] { (rod, false, Bar), (ball, false, Round), (groove, true, Bar), (dome, true, Round) })
        {
            Refused(Extrude(profile, Until.Next, target), ModelingDiagnostics.ExtentNotReached, "only part");
            Is(Extrude(profile, Until.Next, target, Extend), Under(10, 8, (x, y) => 20 + (up ? 1 : -1) * height(x, y)) * v);
        }
        Is(Extrude(profile, Until.Last, rod, Extend), Under(10, 8, (x, y) => 20 + Bar(x, y)) * v);
        Is(Extrude(profile, Until.Last, ball, Extend), Under(10, 8, (x, y) => 20 + Round(x, y)) * v);
        // From inside it the way leaves by the far side
        Is(Extrude(at * (Placement.Translation(0, 0, 20 * s) * new Rectangle(10 * s, 8 * s)), Until.Next, (at * Rod(10, 20).Scaled(s, Point3D.Origin)).Faces().First(f => f.GeometryKind == GeometryKind.Cylinder), Extend),
           Under(10, 8, Bar) * v);
    }

    [Fact]
    public void A_clamps_groove_shorter_than_the_profile_is_carried_on()
    {
        // 16 x 40 under a groove of radius 10 and 30 long, its axis 20 up
        var groove = (Part)(Box(-20, 20, -15, 15, 20, 40) - Rod(10, 20));
        Is(Extrude(new Rectangle(16, 40), Until.Next, groove, Extend), 40 * (320 + 8 * 6 + 100 * Math.Asin(0.8)));
        // As wide as the rod, and a little wider
        var rod = (Part)(Rod(3, 10) & Box(0, 50, -50, 50, -50, 50));
        Is(Extrude(new Rectangle(6, 6), Until.Next, rod, Extend), 360 - Math.PI * 9 / 2 * 6);
        Is(Extrude(new Rectangle(6, 6), Until.Last, rod, Extend), 360 + Math.PI * 9 / 2 * 6);
        Refused(Extrude(new Rectangle(6.01, 6), Until.Next, rod, Extend), ModelingDiagnostics.ExtentNotReached, "carried on");
    }

    [Fact]
    public void A_ball_or_rod_as_wide_as_the_profile_is_passed_through_to_its_last_face()
    {
        var circle = new Circle(3);
        Is(Extrude(circle, Until.Last, Ball(3, 10)), 90 * Math.PI + 18 * Math.PI);
        Is(Extrude(circle, Until.Next, Ball(3, 10)), 90 * Math.PI - 18 * Math.PI);
        Is(Extrude(new Rectangle(6, 6), Until.Last, Rod(3, 10)), 360 + 27 * Math.PI);
        Is(Extrude(circle, Until.Last, (Part)(Placement.Translation(0, 0, 10) * new Cylinder(3, 4))), 108 * Math.PI);
    }

    // ---- Touching the profile ----

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void An_obstacle_that_touches_the_profile_along_a_line_parts_the_extrusion(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var profile = at * new Rectangle(10 * s, 6 * s);
        // Resting on the profile's plane under a slab 6 up: a bar of radius r hides 2r wide, but for what is under its lower half
        foreach (var (r, x) in new[] { (1.0, 0.0), (2, 0), (1, 2.5), (1, 4) })
        {
            var made = Extrude(profile, Until.Next, at * ((Part)(Box(-20, 20, -10, 10, 6, 8) + Rod(r, r, 16, x))).Scaled(s, Point3D.Origin));
            Is(made, (360 - 6 * (12 * r - (2 * r * r - Math.PI * r * r / 2))) * v);
            Assert.Equal(2, made.Value.Solids().Count);
        }
        // Clear of it by a little, in one
        Assert.Single(Extrude(profile, Until.Next, at * ((Part)(Box(-20, 20, -10, 10, 6, 8) + Rod(1, 1.01, 16))).Scaled(s, Point3D.Origin)).ValueOrFailure().Solids());
    }

    [Fact]
    public void Other_obstacles_that_touch_the_profile()
    {
        var slab = Box(-20, 20, -10, 10, 6, 8);
        // A V bar with its edge on the profile: 2 wide and 1 up
        var bar = (Part)(slab + Extrude(Placement.FromFrame(Frame3D.At(P(0, 8, 0), zDirection: new Vector3D(0, -1, 0), xDirection: new Vector3D(1, 0, 0)))
                                        * new Polygon([P(0, 0, 0), P(1, 1, 0), P(-1, 1, 0)], align: null), 16).ValueOrFailure());
        Is(Extrude(new Rectangle(10, 6), Until.Next, bar), 360 - 6 * (12 - 1));
        // Touching along a line that ends at the profile's own side
        Is(Extrude(new Rectangle(10, 6), Until.Next, (Part)(slab + Rod(1, 1, 16, 4))), 360 - 6 * (12 - (2 - Math.PI / 2)));
        // A ball touching at a point parts nothing
        Assert.Single(Extrude(new Rectangle(10, 6), Until.Next, (Part)(slab + Ball(1, 1))).ValueOrFailure().Solids());
    }

    // ---- Narrow strips ----

    // What a strip across a rod or ball and a slab 20 up holds, by its width and the angle its length makes with X
    private static double Strip(double length, double width, double angle, double radius, double z, bool ball)
    {
        const int n = 20000, m = 8;
        double total = 0;
        var (c, d) = (Math.Cos(angle), Math.Sin(angle));
        for (int i = 0; i < n; i++)
            for (int j = 0; j < m; j++)
            {
                var (a, b) = (((i + 0.5) / n - 0.5) * length, ((j + 0.5) / m - 0.5) * width);
                var (x, y) = (a * c - b * d, a * d + b * c);
                var gone = ball ? x * x + y * y : x * x;
                total += gone < radius * radius ? z - Math.Sqrt(radius * radius - gone) : 20;
            }
        return total / n / m * length * width;
    }

    [Theory, InlineData(0.2), InlineData(0.06), InlineData(0.02), InlineData(1.5)]
    public void Behind_a_round_obstacle_a_narrow_strip_is_not_filled(double width)
    {
        var slab = Box(-60, 60, -60, 60, 20, 22);
        var (rod, ball) = ((Part)(slab + Rod(6, 10, 110)), (Part)(slab + Ball(6, 10)));
        for (int degrees = 3; degrees < 180; degrees += 19)
        {
            var strip = Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(degrees)) * new Rectangle(40, width);
            var angle = degrees * Math.PI / 180;
            // The rule of points is good to a thousandth where the rod's side is passed
            Is(Extrude(strip, Until.Next, rod), Strip(40, width, angle, 6, 10, false), 2e-3);
            Is(Extrude(strip, Until.Next, ball), Strip(40, width, angle, 6, 10, true), 2e-3);
        }
    }

    [Theory, InlineData(1.04, 2.197, 5.3, 0.494, 6.44, 8.724), InlineData(2.74, 1.816, -0.21, 3.55, 3.768, 6.073), InlineData(0.159, 1.178, -3.87, 1.04, 4.642, 14.58)]
    public void A_strip_the_kernel_cannot_divide_where_it_grazes_a_rod_is_divided_before_it_is_cut(double width, double angle, double x, double y, double radius, double z)
    {
        var target = (Part)(Box(-100, 100, -100, 100, 30, 32) + Rod(radius, z, 190));
        var strip = Placement.Translation(x, y, 0) * (Placement.Rotation(Axis3D.ZAxis, Angle.FromRadians(angle)) * new Rectangle(40, width));
        const int n = 40000, m = 40;
        double total = 0;
        for (int i = 0; i < n; i++)
            for (int j = 0; j < m; j++)
            {
                var across = x + ((i + 0.5) / n - 0.5) * 40 * Math.Cos(angle) - ((j + 0.5) / m - 0.5) * width * Math.Sin(angle);
                total += Math.Abs(across) < radius ? z - Math.Sqrt(radius * radius - across * across) : 30;
            }
        Is(Extrude(strip, Until.Next, target), total / n / m * 40 * width, 1e-3);
    }

    [Fact]
    public void A_ring_past_a_ball_is_stopped_all_round()
    {
        var target = (Part)(Box(-30, 30, -30, 30, 20, 22) + Ball(4, 10));
        foreach (var wall in new[] { 0.5, 0.1, 0.02 })
        {
            var ring = (Sketch)(new Circle(3) - new Circle(3 - wall));
            // Over the ball's middle: 10 less the ball's height, round the ring
            double Cap(double r) => -Math.Pow(16 - r * r, 1.5) / 3;
            Is(Extrude(ring, Until.Next, target), 2 * Math.PI * (10 * (9 - (3 - wall) * (3 - wall)) / 2 - (Cap(3) - Cap(3 - wall))));
        }
    }

    // ---- Why ----

    [Fact]
    public void A_target_that_covers_the_profile_is_not_said_not_to()
    {
        // Two steps that together cover it, and a small ring in front, which can't be divided where it is grazed
        var steps = (Part)(Box(-20, -0.5, -10, 10, 8, 14) + Box(-0.5, 20, -10, 10, 9, 14) + Placement.Translation(-3, 0, 3) * new Torus(1, 0.4));
        Refused(Extrude(new Rectangle(10, 6), Until.Next, steps), ModelingDiagnostics.ExtrudeFailed, "can't be told", "round or curved");
        Is(Extrude(new Rectangle(10, 6), Until.Last, steps), 840);
        // With a hole right through, it is so
        Refused(Extrude(new Rectangle(10, 6), Until.Next, (Part)(steps - Placement.Translation(3, 0, 0) * new Cylinder(1, 60))), ModelingDiagnostics.ExtentNotReached, "only part");
    }

    // ---- Records ----

    [Fact]
    public void What_is_cut_away_behind_an_obstacle_is_still_recorded()
    {
        var profile = new Rectangle(10, 6);
        var slab = Box(-20, 20, -10, 10, 6, 8);
        var steps = (Part)(Box(-20, 0, -10, 10, 9, 11) + Box(0, 20, -10, 10, 6, 8));
        foreach (var made in new[]
                 {
                     Extrude(profile, Until.Next, (Part)(slab + Placement.Translation(0, 0, 3) * new Box(1, 1, 1))), Extrude(profile, Until.Next, (Part)(slab + Rod(1, 3))),
                     Extrude(profile, Until.Next, steps), Extrude(profile, Until.Last, steps), Extrude(profile, Until.Next, (Part)(slab + Box(0, 20, -10, 10, 3, 4))),
                     Extrude(profile, Until.Next, Box(0, 20, -10, 10, 6, 8), Extend),
                 }.Select(r => r.ValueOrFailure()))
        {
            // All but the profile, and the edges round it
            Assert.Equal(made.Faces().Count - 1, made.Faces(Select.New).ValueOrFailure().Count);
            Assert.Equal(made.Edges().Count - 4, made.Edges(Select.New).ValueOrFailure().Count);
        }
    }

    [Fact]
    public void A_revolution_up_to_a_target_is_recorded()
    {
        var profile = Placement.FromFrame(Frame3D.At(P(7.5, 0, 0), zDirection: new Vector3D(0, -1, 0), xDirection: new Vector3D(1, 0, 0))) * new Rectangle(5, 4);
        Part Wall(double from, double to, double z0, double z1) => (Part)(Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(from)) * Revolve(
            Placement.FromFrame(Frame3D.At(P(6, 0, (z0 + z1) / 2), zDirection: new Vector3D(0, -1, 0), xDirection: new Vector3D(1, 0, 0))) * new Rectangle(12, z1 - z0),
            Axis3D.ZAxis, Angle.FromDegrees(to - from)).ValueOrFailure());
        foreach (var made in new[]
                 {
                     Revolve(profile, Axis3D.ZAxis, Until.Next, Wall(90, 100, -3, 3)), Revolve(profile, Axis3D.ZAxis, Until.Next, (Part)(Wall(90, 100, -3, 3) + Wall(40, 50, 0, 3))),
                     Revolve(profile, Axis3D.ZAxis, Until.Last, (Part)(Wall(90, 100, -3, 3) + Wall(200, 210, 0, 3))),
                 }.Select(r => r.ValueOrFailure()))
            Assert.Equal(made.Faces().Count - 1, made.Faces(Select.New).ValueOrFailure().Count);
        // Both ways the profile is inside, and gone
        var both = Revolve(profile, Axis3D.ZAxis, Until.Next, Wall(90, 100, -3, 3), new ModelRevolveOptions { SecondAngle = Angle.FromDegrees(20) }).ValueOrFailure();
        Assert.Equal(both.Faces().Count, both.Faces(Select.New).ValueOrFailure().Count);
    }

    [Fact]
    public void A_ribs_new_edges_are_where_it_meets_the_part()
    {
        var plate = Box(-20, 20, -20, 20, -5, 0);
        var ribbed = Rib(plate, new Line(P(-10, 0, 5), P(10, 0, 5)), new Vector3D(0, 0, -1), 2).ValueOrFailure();
        var joint = ribbed.Edges(Select.New).ValueOrFailure();
        Assert.Equal(4, joint.Count);
        Assert.All(joint, e => Assert.Equal(0, e.Center().Z, 1e-9));
        Assert.Equal(5, ribbed.Faces(Select.Last).ValueOrFailure().Count);
        Assert.Empty(ribbed.Faces(Select.New).ValueOrFailure());
        Assert.Equal(5, ribbed.FacesMadeBy(ribbed).ValueOrFailure().Count);
        // So a fillet can follow the rib
        Assert.True(Fillet(ribbed, joint.Where(e => e.Length > 5), 1).ValueOrFailure().Volume > ribbed.Volume);
    }

    // ---- Ribs and webs ----

    [Theory, InlineData(0.01), InlineData(0.1), InlineData(0.5), InlineData(0.9), InlineData(0.99), InlineData(1), InlineData(2), InlineData(25.4)]
    public void A_scaled_part_takes_ribs_with_a_depth(double k)
    {
        var plate = Box(-8, 8, -5, 5, 0, 1).Scaled(k, Point3D.Origin);
        var down = new Vector3D(0, 0, -1);
        var options = new ModelRibOptions { Depth = 6 * k };
        Is(Rib(plate, new Line(P(-4 * k, 0, 5 * k), P(4 * k, 0, 5 * k)), down, 2 * k, options), (160 + 64) * k * k * k);
        Is(Web(plate, [new Line(P(-4 * k, -2.5 * k, 5 * k), P(4 * k, -2.5 * k, 5 * k)), new Line(P(-4 * k, 2.5 * k, 5 * k), P(4 * k, 2.5 * k, 5 * k))], down, 2 * k, options), (160 + 128) * k * k * k);
        Refused(Rib(plate, new Line(P(-4 * k, 0, 5 * k), P(4 * k, 0, 5 * k)), down, 2 * k, new ModelRibOptions { Depth = 3 * k }), ModelingDiagnostics.RibNotReached, "loose");
    }

    [Fact]
    public void A_rib_may_stand_on_another()
    {
        var plate = Box(-20, 20, -20, 20, -5, 0);
        var down = new Vector3D(0, 0, -1);
        var depth = new ModelRibOptions { Depth = 5 };
        Line Across(double z) => new(P(-10, 0, z), P(10, 0, z));
        Line Along(double z) => new(P(0, -10, z), P(0, 10, z));
        // 20 x 2 x 5 on the plate, and one the same across its top, 4 up, 1 into it over 2 x 2
        Made(Web(plate, [Across(5), Along(9)], down, 2, depth), 8000 + 200 + 200 - 4);
        Made(Web(plate, [Along(9), Across(5)], down, 2, depth), 8000 + 200 + 200 - 4);
        // Too high for it, and two that stand on each other alone
        Refused(Web(plate, [Across(5), Along(10.5)], down, 2, depth), ModelingDiagnostics.RibNotReached, "Rib 2", "loose");
        Refused(Web(plate, [Across(15), Along(19)], down, 2, depth), ModelingDiagnostics.RibNotReached, "Rib 1", "loose");
    }

    [Fact]
    public void Behind_a_rod_a_thin_rib_is_not_filled()
    {
        // A rib 0.03 thick from 20 up, over a rod of radius 6 whose axis is 10 up
        foreach (var degrees in new[] { 20, 45, 60 })
        {
            var part = (Part)(Box(-60, 60, -60, 60, -5, 0) + Rod(6, 10, 110));
            var line = Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(degrees)) * new Line(P(-20, 0, 20), P(20, 0, 20));
            var made = Rib(part, line, new Vector3D(0, 0, -1), 0.03).ValueOrFailure();
            Assert.Equal(Strip(40, 0.03, degrees * Math.PI / 180, 6, 10, false), made.Volume - part.Volume, 0.02);
        }
    }

    [Theory, InlineData(30, 0.5), InlineData(45, 0.8), InlineData(60, 0.5)]
    public void A_long_thin_rib_goes_over_a_big_rod_lying_askew(int degrees, double thickness)
    {
        // 1000 long from 400 up, over a rod of radius 150 whose axis is 200 up
        var part = (Part)(Box(-1000, 1000, -1000, 1000, -20, 0) + Rod(150, 200, 1900));
        var line = Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(degrees)) * new Line(P(-500, 0, 400), P(500, 0, 400));
        // The kernel may warn of the gaps where so thin a wall grazes the rod
        var made = Rib(part, line, new Vector3D(0, 0, -1), thickness).Value;
        // Along the line the rod is passed over 300 / cos: 200 less its height there, half a circle's area in all
        var expected = thickness * (400 * 1000 - (200 * 300 + Math.PI * 150 * 150 / 2) / Math.Cos(degrees * Math.PI / 180));
        Assert.True(made.IsValid);
        Assert.Equal(1, (made.Volume - part.Volume) / expected, 1e-4);
    }
}
