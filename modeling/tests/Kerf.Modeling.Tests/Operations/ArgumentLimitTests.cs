// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>Arguments at or past what they can be (issues 256 to 265, 268 and 270): made right where the shape exists, and
/// refused in words that name the argument where it doesn't.</summary>
public class ArgumentLimitTests
{
    private static readonly Point3D O = new(0, 0, 0);

    private static Angle Deg(double degrees) => Angle.FromDegrees(degrees);

    private static readonly Point3D[] Square = [new(-10, -10, 0), new(10, -10, 0), new(10, 10, 0), new(-10, 10, 0)];

    private static CenterArc Circle(double radius, double x = 0) => new(new Point3D(x, 0, 0), radius, Deg(0), Deg(360));

    /// <summary>What a call that isn't to work says.</summary>
    private static string Refused(Func<object> make)
    {
        var e = Record.Exception(() =>
        {
            var made = make();
            if (made is Result<Part> { IsFailure: true } part)
                throw new ModelingFailure(part.Error!.Message);
            if (made is Result<Sketch> { IsFailure: true } sketch)
                throw new ModelingFailure(sketch.Error!.Message);
        });
        Assert.NotNull(e);
        Assert.True(e is ArgumentException or ResultFailureException or ModelingFailure, $"{e.GetType().Name}: {e.Message}");
        return e.Message;
    }

    private sealed class ModelingFailure(string message) : Exception(message);

    // ---- 256: a pot of two cones, grown with sharp corners ----

    [Theory]
    [InlineData(0.2, 0.11, 2, 1)]
    [InlineData(0.2, 0.11, 2, 0.5)]
    [InlineData(0.2, 0.11, 1, 0.5)]
    [InlineData(0.2, 0.13, 2, 0.7)]
    [InlineData(0.09, 0, 3, 1.5)]
    public void A_pot_of_two_cones_grown_is_right_or_says_it_is_not(double lower, double upper, double wall, double grown)
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        double a = 15, b = a + 10 * lower, c = b + 10 * upper;
        Part top = upper == 0 ? new Cylinder(b, 10, align: up) : new Cone(b, c, 10, align: up);
        Part whole = (Part)new Cone(a, b, 10, align: up) + (Part)(Placement.Translation(0, 0, 10) * top);
        // The two cones' walls moved out by `off`, from z0 to z1, in the two pieces either side of where they meet
        double Volume(double off, double z0, double z1)
        {
            double foot = a + off * Math.Sqrt(1 + lower * lower), head = b - 10 * upper + off * Math.Sqrt(1 + upper * upper);
            double meet = (head - foot) / (lower - upper), at = foot + lower * meet;
            return Frustum(foot + lower * z0, at, meet - z0) + Frustum(at, head + upper * z1, z1 - meet);
        }
        static double Frustum(double r, double s, double h) => Math.PI * h * (r * r + r * s + s * s) / 3;

        var pot = Hollow(whole, -wall, new ModelOffsetOptions { Openings = [whole.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!] }).Value;
        var made = Offset(pot, grown, new ModelOffsetOptions { Join = JoinKind.Intersection });
        if (made.IsFailure)
            return;
        var wanted = Volume(grown, -grown, 20 + grown) - Volume(-wall - grown, wall + grown, 20 + grown);
        if (!made.Diagnostics.Any(d => !d.IsError))
            Assert.Equal(wanted, made.Value.Volume, 1e-5 * wanted);
    }

    // ---- 257: a slot round a closed curve ----

    [Fact]
    public void A_slot_round_a_closed_curve_is_a_ring()
    {
        Assert.Equal(80 * Math.PI, new SlotCurve(Circle(10), 4).Area, 6);
        Assert.Equal(160 + 40 * Math.PI, new SlotCurve(new FilletPolyline(Square, 5, true), 4).Area, 6);
        // Sharp corners: round outside, sharp inside
        Assert.Equal(24 * 24 - 16 * 16 - 16 + 4 * Math.PI, new SlotCurve(new Polyline(Square, true), 4).Area, 6);
        Assert.Equal(40 * Math.PI * 330 / 180 + 4 * Math.PI, new SlotCurve(new CenterArc(O, 10, Deg(0), Deg(330)), 4).Area, 6);
    }

    [Fact]
    public void A_slot_that_reaches_across_a_closed_curve_has_no_hole()
    {
        Assert.Equal(22 * 22 * Math.PI, new SlotCurve(Circle(10), 24).Area, 6);
        Assert.Single(new SlotCurve(Circle(10), 20).SingleFace().Wires());
        // An outline with a waist: past half of it, a hole in each end
        Point3D[] dumbbell = [new(-20, -10, 0), new(-10, -10, 0), new(-10, -2, 0), new(10, -2, 0), new(10, -10, 0), new(20, -10, 0),
                              new(20, 10, 0), new(10, 10, 0), new(10, 2, 0), new(-10, 2, 0), new(-10, 10, 0), new(-20, 10, 0)];
        var slot = new SlotCurve(new Polyline(dumbbell, true), 6);
        Assert.True(slot.IsValid);
        Assert.Equal(3, slot.SingleFace().Wires().Count());
    }

    // ---- 258: angles past a full turn, and none ----

    public static TheoryData<string> Swept => new("Revolve", "CenterArc", "EllipticalCenterArc", "EllipticalStartArc", "TangentRadiusArc", "Circle", "Cylinder", "Cone", "Torus");

    private static double Sweep(string what, Angle angle) => what switch
    {
        "Revolve" => Revolve((Sketch)(Placement.FromFrame(Frame3D.XZ) * (Placement.Translation(7, 0, 0) * new Rectangle(4, 6))), Axis3D.ZAxis, angle).Value.Volume / (24 * 14 * Math.PI),
        "CenterArc" => new CenterArc(O, 10, Deg(20), angle).Edge.Length / (20 * Math.PI),
        "EllipticalCenterArc" => new EllipticalCenterArc(O, 10, 10 - 1e-9, Deg(20), angle).Edge.Length / (20 * Math.PI),
        "EllipticalStartArc" => new EllipticalStartArc(O, new Vector3D(1, 0, 0), 10, 10 - 1e-9, angle, Deg(20)).Edge.Length / (20 * Math.PI),
        "TangentRadiusArc" => new TangentRadiusArc(O, new Vector3D(1, 0, 0), 10, angle).Edge.Length / (20 * Math.PI),
        "Circle" => new Circle(10, angle).Area / (100 * Math.PI),
        "Cylinder" => new Cylinder(10, 1, angle).Volume / (100 * Math.PI),
        "Cone" => new Cone(10, 0, 3, angle).Volume / (100 * Math.PI),
        _ => new Torus(10, 1, majorAngle: angle).Volume / (20 * Math.PI * Math.PI),
    };

    [Theory]
    [MemberData(nameof(Swept))]
    public void An_angle_past_a_full_turn_or_of_none_is_refused_everywhere(string what)
    {
        Assert.Equal(1, Sweep(what, Deg(360)), 6);
        Assert.Equal(1, Sweep(what, Angle.FromRadians(2 * Math.PI + 1e-13)), 6);
        Assert.Equal(1, Sweep(what, Angle.FromRadians(Enumerable.Repeat(Math.PI / 6, 12).Sum())), 6);
        Assert.Equal(0.25, Sweep(what, Deg(90)), 6);
        foreach (var bad in new[] { 360.0001, 361, 450, 720, 0, -361, -720 })
            Refused(() => Sweep(what, Deg(bad)));
    }

    [Fact]
    public void An_angle_refused_says_which_and_what_would_do()
    {
        var past = KerfAssert.Throws<ArgumentOutOfRangeException>(() => new CenterArc(O, 10, Deg(0), Deg(361)));
        Assert.Equal("sweepAngle", past.ParamName);
        Assert.Contains("361° is more than a full turn: give at most 360°", past.Message);
        Assert.Contains("0° makes nothing", KerfAssert.Throws<ArgumentOutOfRangeException>(() => new TangentRadiusArc(O, new Vector3D(1, 0, 0), 5, Deg(0))).Message);
        Assert.Contains("0° makes nothing", KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ParabolicCenterArc(O, 2, Deg(0), Deg(0))).Message);
        // It was the whole hyperbola, infinitely long
        Assert.Contains("0° makes nothing", KerfAssert.Throws<ArgumentOutOfRangeException>(() => new HyperbolicCenterArc(O, 2, 1, Deg(0), Deg(0))).Message);
    }

    // ---- 259: superellipses of a high order ----

    [Theory]
    [InlineData(6)]
    [InlineData(10)]
    [InlineData(20)]
    [InlineData(50)]
    [InlineData(100)]
    [InlineData(200)]
    [InlineData(1000)]
    public void A_superellipse_of_a_high_order_follows_its_curve(double order)
    {
        var made = new Superellipse(20, 10, order);
        Assert.True(made.IsValid);
        var wanted = ArgumentSweep.SuperellipseArea(20, 10, order);
        Assert.Equal(wanted, made.Area, 1e-4 * wanted);
        double most = 0;
        foreach (var edge in made.Edges())
            for (int i = 0; i <= 500; i++)
            {
                var p = edge.PositionAt(i / 500.0);
                double x = Math.Abs(p.X) / 10, y = Math.Abs(p.Y) / 5, large = Math.Max(x, y), less = Math.Min(x, y);
                most = Math.Max(most, Math.Abs(1 - 1 / (large * Math.Pow(1 + Math.Pow(less / large, order), 1 / order))) * Math.Sqrt(p.X * p.X + p.Y * p.Y));
            }
        Assert.True(most < 1e-4, $"{most:G3} off its curve");
    }

    [Theory]
    [InlineData(100, 1, 8)]
    [InlineData(1, 100, 8)]
    [InlineData(5e-7, 1, 16)]
    public void A_long_thin_superellipse_of_a_high_order_does_not_run_back(double width, double height, int points)
    {
        // Fitted as it is rather than with its half sides 1, the spline ran back along its long side: 255 round, for 200
        var made = new Superellipse(width, height, 20, points);
        Assert.Equal(1, made.Area / ArgumentSweep.SuperellipseArea(width, height, 20), 1e-5);
        Assert.InRange(made.Edges().Sum(e => e.Length), 2 * Math.Max(width, height), 2 * (width + height));
        // Of an ordinary order it is the spline it always was
        Assert.Equal(92.61512, new Superellipse(100, 1).Area, 4);
    }

    [Fact]
    public void An_ordinary_superellipse_is_the_spline_through_the_points_asked_for()
    {
        Assert.Equal(185.2245, new Superellipse(20, 10).Area, 3);
        Assert.Equal(185.4061, new Superellipse(20, 10, 4, 100).Area, 3);
        Assert.Contains("at least 2", Refused(() => new Superellipse(20, 10, 4, 1)));
    }

    // ---- 260: the hole objects refuse what the operations do ----

    [Fact]
    public void A_hole_whose_head_does_not_fit_is_refused_as_the_operation_refuses_it()
    {
        Part block = new Box(30, 30, 10, align: new Alignment(Align.Center, Align.Center, Align.Maximum));
        Placement[] top = [Placement.Translation(0, 0, 0)];
        Assert.Equal(427.2566, block.Volume - (block - new CounterBoreHole(3, 5, 4, 8)).Volume, 4);
        foreach (var (r, bore, deep, depth) in new[] { (3.0, 2.0, 4.0, 8.0), (3, 3, 4, 8), (3, 5, 9, 8), (3, 5, 8, 8), (3, 5, 0, 8), (0, 5, 4, 8) })
            Assert.Contains(CutCounterBoreHole(block, top, r, bore, deep, depth).Error!.Message, Refused(() => new CounterBoreHole(r, bore, deep, depth)));
        foreach (var (r, sink, depth, angle) in new[] { (3.0, 2.0, 8.0, 90.0), (3, 3, 8, 90), (3, 5, 8, 0), (3, 5, 8, 180) })
            Assert.Contains(CutCounterSinkHole(block, top, r, sink, Deg(angle), depth).Error!.Message, Refused(() => new CounterSinkHole(r, sink, depth, Deg(angle))));
        Assert.Equal(ModelingDiagnostics.HoleFailed, CounterBoreHole.Make(3, 2, 4, 8).Error!.Code);
    }

    // ---- 261 and 263: a helix on a cone ----

    [Theory]
    [InlineData(-60)]
    [InlineData(-10)]
    [InlineData(0)]
    [InlineData(10)]
    [InlineData(45)]
    [InlineData(60)]
    public void A_helix_on_a_cone_has_its_pitch_along_the_axis(double cone)
    {
        var edge = new Helix(2, 10, 20, coneAngle: Deg(cone)).Edge;
        double turned = 0;
        var p = edge.PositionAt(0);
        for (int i = 1; i <= 4000; i++)
        {
            var q = edge.PositionAt(i / 4000.0);
            turned += Math.Atan2(p.X * q.Y - p.Y * q.X, p.X * q.X + p.Y * q.Y);
            p = q;
        }
        Assert.Equal(5, turned / (2 * Math.PI), 4);
        Assert.Equal(10, p.Z, 5);
        Assert.Equal(20 + 10 * Math.Tan(cone * Math.PI / 180), Math.Sqrt(p.X * p.X + p.Y * p.Y), 5);
    }

    [Fact]
    public void A_helix_past_its_cones_tip_is_refused_with_the_most_that_fits()
    {
        var slope = Angle.FromRadians(-Math.Atan(0.5));
        Assert.True(new Helix(2, 9.99, 5, coneAngle: slope).IsValid);
        var refused = KerfAssert.Throws<ArgumentOutOfRangeException>(() => new Helix(2, 12, 5, coneAngle: slope));
        Assert.Equal("height", refused.ParamName);
        Assert.Contains("tip at a height of 10", refused.Message);
        Assert.Equal("coneAngle", KerfAssert.Throws<ArgumentOutOfRangeException>(() => new Helix(2, 1, 5, coneAngle: Deg(90))).ParamName);
    }

    // ---- 262: a line given by a run it hasn't ----

    [Theory]
    [InlineData(90, LengthMode.Horizontal)]
    [InlineData(270, LengthMode.Horizontal)]
    [InlineData(-90, LengthMode.Horizontal)]
    [InlineData(0, LengthMode.Vertical)]
    [InlineData(180, LengthMode.Vertical)]
    [InlineData(360, LengthMode.Vertical)]
    public void A_line_with_no_run_or_rise_is_refused(double angle, LengthMode mode) =>
        Assert.Contains(mode == LengthMode.Horizontal ? "no run along X" : "no rise along Y", Refused(() => new PolarLine(O, 10, Deg(angle), null, mode)));

    [Fact]
    public void A_steep_line_given_by_its_run_is_made()
    {
        Assert.Equal(10 / Math.Cos(89.999 * Math.PI / 180), new PolarLine(O, 10, Deg(89.999), null, LengthMode.Horizontal).Edge.Length, 3);
        Assert.Equal(20, new PolarLine(O, 10, null, new Vector3D(1, Math.Sqrt(3), 0), LengthMode.Horizontal).Edge.Length, 6);
    }

    // ---- 264: the tangent where two circles touch ----

    [Theory]
    [InlineData(20.001, 10, 4)]
    [InlineData(20, 10, 3)]
    [InlineData(19.999, 10, 2)]
    [InlineData(5.001, 5, 2)]
    [InlineData(5, 5, 1)]
    [InlineData(4.999, 5, 0)]
    public void Two_circles_have_every_tangent_they_should(double apart, double radius, int count)
    {
        var made = ConstrainedLines.Make(new Tangent(Circle(10).Edge, Tangency.Any), new Tangent(Circle(radius, apart).Edge, Tangency.Any));
        Assert.Equal(count, made.IsFailure ? 0 : made.Value.Edges().Count());
        if (apart is not (20 or 5))
            return;
        // Square to the line of centres where they touch, centred there and as long as the smaller is across
        var across = Assert.Single(made.Value.Edges(), e => Math.Abs(e.TangentAt(0.5).X) < 1e-6);
        Assert.True(across.PositionAt(0.5).DistanceTo(new Point3D(10, 0, 0)) < 1e-6);
        Assert.Equal(2 * radius, across.Length, 6);
    }

    // ---- 265: limits that exist, and refusals that say why ----

    [Fact]
    public void A_rectangle_rounded_by_half_its_side_is_a_slot_or_a_circle()
    {
        var slot = new RectangleRounded(20, 10, 5);
        Assert.Equal(100 + 25 * Math.PI, slot.Area, 6);
        Assert.Equal(4, slot.Edges().Count());
        var upright = new RectangleRounded(10, 20, 5).Bounds().Value;
        Assert.Equal(20, upright.Maximum.Y - upright.Minimum.Y, 5);
        Assert.True(slot.SingleFace().NormalAt().Z > 0);
        Assert.Equal(25 * Math.PI, new RectangleRounded(10, 10, 5).Area, 6);
        Assert.Contains("at most 5, half its smaller side", Refused(() => new RectangleRounded(20, 10, 5.01)));
    }

    [Fact]
    public void An_extrusion_tapered_to_a_point_is_a_pyramid_or_a_cone()
    {
        var taper = new ModelExtrudeOptions { Taper = Deg(45) };
        var pyramid = Extrude(new Rectangle(10, 10), 5, taper).Value;
        Assert.True(pyramid.IsValid);
        Assert.Equal(500 / 3.0, pyramid.Volume, 6);
        Assert.Equal(5, pyramid.Faces().Count);
        var cone = Extrude(new Circle(5), 5, taper).Value;
        Assert.True(cone.IsValid);
        Assert.Equal(125 * Math.PI / 3, cone.Volume, 6);
        Assert.Contains(cone.Faces(), f => f.GeometryKind == GeometryKind.Cone);
        // A triangle's sides all touch one circle, so it comes to a point too; off the origin and the other way
        var triangle = new Polygon(new Point3D(3, 0, 0), new Point3D(6, 0, 0), new Point3D(3, 4, 0));
        Assert.Equal(6 / 3.0, Extrude(triangle, -1, taper).Value.Volume, 6);
        // One hair more doesn't exist, nor does an oblong's point
        Refused(() => Extrude(new Rectangle(10, 10), 5.01, taper));
        Refused(() => Extrude(new Rectangle(20, 10), 5, taper));
    }

    public static TheoryData<string, string> Words => new()
    {
        { "slot overall", "too short to make its straight sides" },
        { "slot from its centre", "too short to make its straight sides" },
        { "slot of no width", "A slot needs a width" },
        { "bow tie", "sides cross at (5, 5, 0)" },
        { "points in line", "are in one line" },
        { "two points", "at least three points" },
        { "straight tangent arc", "that is a Line" },
        { "radius arc of one point", "ends are the same point" },
        { "wedge turned over", "least before its most" },
        { "cone of no radius", "one of its radii must be above 0" },
        { "revolve across the axis", "crosses the axis" },
        { "offset rectangle to nothing", "leaves nothing" },
        { "offset ball to nothing", "leaves nothing" },
        { "draft past the top", "The most these faces can be drafted" },
        { "top face to the foot", "Nothing would be left behind the face" },
        { "knot not a number", "knot 3 (from 0) is NaN" },
        { "too few knots", "needs 6 knots (points + degree + 1" },
        { "text before its path", "from 0, the path's start, to 1" },
    };

    [Theory]
    [MemberData(nameof(Words))]
    public void What_cannot_be_made_is_refused_in_words_that_say_why(string what, string words)
    {
        Point3D[] three = [new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)];
        Part box = new Box(20, 20, 10, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Assert.Contains(words, Refused(() => what switch
        {
            "slot overall" => new SlotOverall(10.0000001, 10),
            "slot from its centre" => new SlotCenterPoint(O, new Point3D(1e-7, 0, 0), 10),
            "slot of no width" => new SlotCenterToCenter(10, 0),
            "bow tie" => new Polygon(O, new Point3D(10, 10, 0), new Point3D(10, 0, 0), new Point3D(0, 10, 0)),
            "points in line" => new Polygon(O, new Point3D(10, 0, 0), new Point3D(20, 0, 0)),
            "two points" => new Polygon(O, new Point3D(10, 0, 0)),
            "straight tangent arc" => new TangentArc(O, new Point3D(20, 0, 0), new Vector3D(1, 0, 0)),
            "radius arc of one point" => new RadiusArc(O, O, 5),
            "wedge turned over" => new Wedge(10, 10, 10, (8, 2), (2, 8)),
            "cone of no radius" => new Cone(0, 0, 5),
            "revolve across the axis" => Revolve((Sketch)(Placement.FromFrame(Frame3D.XZ) * new Rectangle(4, 6)), Axis3D.ZAxis),
            "offset rectangle to nothing" => Offset(new Rectangle(20, 10), -5),
            "offset ball to nothing" => Offset(new Sphere(5), -5),
            "draft past the top" => Draft(box, box.Faces().Where(f => Math.Abs(f.NormalAt().Z) < 0.5).ToList(), Frame3D.XY, Deg(60)),
            "top face to the foot" => OffsetFaces(box, [box.Faces().MaxBy(f => f.Center().Z)!], -10),
            "knot not a number" => new BSpline(three, [0, 0, 0, double.NaN, 1, 1], 2),
            "too few knots" => new BSpline(three, [0, 0, 1, 1], 2),
            _ => new Text("HAH", 6, new ModelTextOptions { Path = new Line(O, new Point3D(100, 0, 0)), PositionOnPath = -0.1 }),
        }));
    }

    // By the work the refusals say they took, not by a clock: the same words on any machine (kernel decision 88307)
    [Fact]
    public void The_search_for_the_most_a_draft_allows_ends_by_its_work_and_says_so()
    {
        Assert.Contains("is about 12.34°.", Reasons.MostDraft(60, a => (a <= 12.345, 0)), StringComparison.Ordinal);
        Assert.Contains("is about -12.34°.", Reasons.MostDraft(-60, a => (a >= -12.345, 0)), StringComparison.Ordinal);
        // (tried: 0.01, 30, 15, and no more)
        Assert.Contains("to 0.01°, and not to 15°: the most between wasn't looked for to the end, for the work", Reasons.MostDraft(60, a => (a <= 12.345, a > 1 ? 0.03 : 0)), StringComparison.Ordinal);
        Assert.Empty(Reasons.MostDraft(60, a => (false, 0)));
    }

    // ---- found by the sweep ----

    [Fact]
    public void A_taper_draft_or_trapezoid_leaned_flat_or_past_is_refused()
    {
        foreach (var angle in new[] { 90.0, 100, 180, 185, 365, -90 })
        {
            Assert.Contains("between -90° and 90°", Extrude(new Rectangle(10, 10), 3, new ModelExtrudeOptions { Taper = Deg(angle) }).Error!.Message);
            Part box = new Box(10, 10, 10);
            Assert.Contains("between -90° and 90°", Draft(box, box.Faces().MaxBy(f => f.Center().X), Frame3D.XY, Deg(angle)).Error!.Message);
        }
        Assert.Contains("between 0° and 180°", Refused(() => new Trapezoid(10, 3, Deg(240), Deg(60))));
        Assert.Contains("above 0", Refused(() => new CenterArc(O, 0, Deg(0), Deg(90))));
        Assert.Contains("finite", Refused(() => new GridPlacements(double.NaN, 1, 2, 2)));
    }

    // ---- found by the review ----

    [Fact]
    public void A_star_tapered_to_its_point_with_its_corners_rounded_is_no_pyramid()
    {
        // Every side touches a circle of the same radius, so sharp it comes to a point; rounded, its inner corners grow arcs
        var star = new Polygon([.. Enumerable.Range(0, 8).Select(i => { double r = i % 2 == 0 ? 10 : 4, a = i * Math.PI / 4; return new Point3D(r * Math.Cos(a), r * Math.Sin(a), 0); })]);
        var amount = 40 * Math.Sin(Math.PI / 4) / Math.Sqrt(116 - 80 * Math.Cos(Math.PI / 4));   // 3.66891
        var sharp = Extrude(star, amount, new ModelExtrudeOptions { Taper = Deg(45) }).Value;
        Assert.Equal(star.Area * amount / 3, sharp.Volume, 5);
        Refused(() => Extrude(star, amount, new ModelExtrudeOptions { Taper = Deg(45), TaperCorners = TaperCorners.Rounded }));
        // A square has no inner corner to round
        Assert.Equal(500 / 3.0, Extrude(new Rectangle(10, 10), 5, new ModelExtrudeOptions { Taper = Deg(45), TaperCorners = TaperCorners.Rounded }).Value.Volume, 6);
    }

    [Fact]
    public void A_hair_past_a_limit_is_the_limit()
    {
        Point3D[] three = [new(10, 0, 0), new(10, 10, 0), new(0, 10, 0), new(0, 0, 0)];
        Assert.Equal(new BSpline(three, [0, 0, 0, 0.3, 0.3, 1, 1], 2).Edge.Length, new BSpline(three, [0, 0, 0, 0.1 + 0.2, 0.3, 1, 1], 2).Edge.Length, 9);
        var path = new Line(O, new Point3D(100, 0, 0));
        foreach (var at in new[] { 1.0000000001, -1e-10 })
            Assert.True(new Text("H", 6, new ModelTextOptions { Path = path, PositionOnPath = at }).Area > 0);
        Assert.Equal(12.5 * Math.PI, new RadiusArc(O, new Point3D(25, 0, 0), 12.5 * (1 - 1e-10)).Edge.Length, 6);
        Assert.Equal(25 * Math.PI, new SlotOverall(10 * (1 - 1e-10), 10).Area, 6);
        Assert.Equal(20 * Math.PI, new CenterArc(O, 10, Deg(0), Deg(360 * (1 + 1e-10))).Edge.Length, 6);
        Assert.Equal(new Wedge(2, 2, 2, (0.3, 0), (0.3, 2)).Volume, new Wedge(2, 2, 2, (0.1 + 0.2, 0), (0.3, 2)).Volume, 9);
    }

    [Fact]
    public void The_limit_a_refusal_gives_works()
    {
        // Each figure is said in full, or rounded to the side that works, and read back from the words
        static double Said(string words, string before) =>
            double.Parse(System.Text.RegularExpressions.Regex.Match(words, System.Text.RegularExpressions.Regex.Escape(before) + @"(-?[0-9.E+-]*[0-9])").Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
        foreach (var (radius, cone) in new[] { (3.0, -17.0), (1 / 3.0, -41.3), (12.7, -3) })
            Assert.True(new Helix(1, Said(Refused(() => new Helix(1, 1e4, radius, coneAngle: Deg(cone))), "tip at a height of "), radius, coneAngle: Deg(cone)).Edge.Length > 0);
        foreach (var side in new[] { 10.0, 20 / 3.0, 7.1234567890123 })
            Assert.True(new RectangleRounded(20, side, Said(Refused(() => new RectangleRounded(20, side, 9)), "give at most ")).Area > 0);
        foreach (var end in new[] { new Point3D(10 / 3.0, 1.7, 0), new Point3D(1.1, 7.7, 0) })
            Assert.True(new RadiusArc(O, end, Said(Refused(() => new RadiusArc(O, end, 0.5)), "at least ")).Edge.Length > 0);
        var ball = new Sphere(5.0000004);
        Assert.Equal(10.0000008, Said(Refused(() => Offset(ball, -6)), "the solid is "), 7);
        Part box = new Box(20 / 1.7, 20, 10, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        var sides = box.Faces().Where(f => Math.Abs(f.NormalAt().Z) < 0.5).ToList();
        Assert.True(Draft(box, sides, Frame3D.XY, Deg(Said(Refused(() => Draft(box, sides, Frame3D.XY, Deg(60))), "about this plane is about "))).IsSuccess);
    }

    [Fact]
    public void A_draft_prism_leaned_flat_or_past_is_refused()
    {
        Part box = new Box(20, 20, 10, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        var top = box.Faces().MaxBy(f => f.Center().Z)!;
        var sketch = Placement.Translation(0, 0, 10) * new Rectangle(4, 4);
        Shape Prism(double taper) => box.Solids()[0].DraftPrism(top, [sketch.Faces()[0]], 3, Deg(taper), throughAll: false);
        Assert.True(Prism(5).Volume > 4000);
        foreach (var taper in new[] { 90.0, 180, 365, -365 })
            Assert.Contains("between -90° and 90°", Refused(() => Prism(taper)));
    }

    [Theory]
    [InlineData(20 - 1e-6, 3)]   // Within the tolerance they touch: the third is the tangent there
    [InlineData(20 - 1e-5, 2)]
    [InlineData(20 - 1e-3, 2)]
    [InlineData(20, 3)]
    [InlineData(20 + 1e-6, 4)]
    [InlineData(20 + 1e-3, 4)]
    public void Circles_that_nearly_touch_have_only_true_tangents(double apart, int count)
    {
        CenterArc one = new(O, 10, Deg(0), Deg(360)), two = new(new Point3D(apart, 0, 0), 10, Deg(0), Deg(360));
        var lines = new ConstrainedLines(one, two).Edges();
        Assert.Equal(count, lines.Count);
        foreach (var line in lines)
        {
            // Not the 1e-6 between them where they cross, and its distance from each center is the radius
            Assert.True(line.Length > 1e-3);
            var (p, way) = (line.PositionAt(0), line.TangentAt(0));
            Assert.Equal(10, Math.Abs(p.X * way.Y - p.Y * way.X), 1e-5);
            Assert.Equal(10, Math.Abs((p.X - apart) * way.Y - p.Y * way.X), 1e-5);
        }
    }

    // ---- 270 ----

    [Fact]
    public void Text_that_runs_off_its_path_is_said()
    {
        static Text On(double at, double length = 100) => new("HAH", 6, new ModelTextOptions
        {
            Path = new Line(O, new Point3D(length, 0, 0)), PositionOnPath = at, HorizontalAlignment = Kerf.Fonts.TextAlign.Left,
        });
        Assert.Empty(On(0).Warnings);
        Assert.Empty(On(0.5).Warnings);
        Assert.Contains("after its end", Assert.Single(On(0.95).Warnings).Message);
        Assert.Contains("lie off its path", Assert.Single(On(0, 5).Warnings).Message);
        // Round a closed path there is no end to run off
        Assert.Empty(new Text("HAH", 6, new ModelTextOptions { Path = Circle(20), PositionOnPath = 0.99 }).Warnings);
    }
}

/// <summary>The sweep of arguments over the objects and operations, a test so that none goes wrong again.</summary>
public class ArgumentSweepTests
{
    [Fact]
    public void Every_argument_at_past_and_beside_its_limit_is_made_right_or_refused()
    {
        var wrong = ArgumentSweep.All().Select(c => (c.Name, Fault: ArgumentSweep.Fault(c))).Where(c => c.Fault is not null)
                                 .Select(c => $"{c.Name}: {c.Fault}").ToList();
        Assert.True(wrong.Count == 0, string.Join(Environment.NewLine, wrong));
    }
}
