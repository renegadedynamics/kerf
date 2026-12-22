// A tapered extrusion shelled exactly, with no 3D offset (decision 2940): the shell's other side is the taper's own sides
// moved, which are the taper itself carried on past its ends and moved along the extrusion by t / sin α. Each volume here
// is checked against a reference worked out apart from Kerf: each section's area by Green's theorem on its exact outline
// (the profile's edges offset by hand, each corner where two offsets cross), integrated over the height.
using Kerf.Modeling.Tests.Topology;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class TaperHollowTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static Part Tapered(Face face, double length, double taper)
    {
        var made = Extrude([face], length, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        return made.Value;
    }

    // The face of the part on the plane at the far end of its extrusion from `face`
    private static List<Face> Top(Part part, Face face, double length)
    {
        var up = face.NormalAt().Normalized();
        var origin = face.OuterWire().Value.Edges()[0].PositionAt(0);
        return [.. part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && Math.Abs((f.Center() - origin).Dot(up) - length) < 1e-6)];
    }

    private static Result<Part> Shelled(Part part, List<Face> openings, double thickness, JoinKind kind) =>
        Offset(part, thickness, new ModelOffsetOptions { Openings = [.. openings], Join = kind });

    // ---- The references ----

    private static readonly double[] GaussX = [-0.9739065285171717, -0.8650633666889845, -0.6794095682990244, -0.4333953941292472, -0.1488743389816312,
                                               0.1488743389816312, 0.4333953941292472, 0.6794095682990244, 0.8650633666889845, 0.9739065285171717];
    private static readonly double[] GaussW = [0.0666713443086881, 0.1494513491505806, 0.2190863625159820, 0.2692667193099963, 0.2955242247147529,
                                               0.2955242247147529, 0.2692667193099963, 0.2190863625159820, 0.1494513491505806, 0.0666713443086881];

    private static double Integral(Func<double, double> f, double a, double b, int pieces = 64)
    {
        double sum = 0;
        for (int i = 0; i < pieces; i++)
        {
            var (lo, hi) = (a + (b - a) * i / pieces, a + (b - a) * (i + 1) / pieces);
            for (int k = 0; k < 10; k++)
                sum += GaussW[k] * (hi - lo) / 2 * f((lo + hi) / 2 + (hi - lo) / 2 * GaussX[k]);
        }
        return sum;
    }

    // The shell of a taper open at its far end, inwards by `t`: the taper (its outline moved in by z·tan α at height z) less
    // its inside (its sides moved in by t, the outline moved in by z·tan α + t / cos α), from the floor at t to the top, or
    // to the roof at height − t where it is closed
    private static double Hollowed(Func<double, double> area, double height, double taper, double t, bool closed = false)
    {
        var a = taper * Math.PI / 180;
        return Integral(z => area(z * Math.Tan(a)), 0, height) - Integral(z => area(z * Math.Tan(a) + t / Math.Cos(a)), t, closed ? height - t : height);
    }

    // The Bézier arch's section moved in by d: the line moved up to y = d, the Bézier along its normal, trimmed where they
    // cross (each by Newton's method), its area ½∮(x dy − y dx)
    private static double ArchArea(double d)
    {
        static (double X, double Y) B(double u) { var v = 1 - u; return (30 * v * v * u + 90 * v * u * u + 40 * u * u * u, 60 * v * v * u + 60 * v * u * u); }
        static (double X, double Y) B1(double u) { var v = 1 - u; return (30 * v * v + 120 * v * u + 30 * u * u, 60 * v * v - 60 * u * u); }
        static (double X, double Y) B2(double u) => (60 * (1 - u) - 60 * u, -120.0);
        ((double X, double Y) O, (double X, double Y) D) Offset(double u)
        {
            var (p, v, w) = (B(u), B1(u), B2(u));
            var len = Math.Sqrt(v.X * v.X + v.Y * v.Y);
            var dot = v.X * w.X + v.Y * w.Y;
            var (tx, ty) = ((w.X * len * len - v.X * dot) / (len * len * len), (w.Y * len * len - v.Y * dot) / (len * len * len));
            return ((p.X + d * v.Y / len, p.Y - d * v.X / len), (v.X + d * ty, v.Y - d * tx));
        }
        double Trim(double u)
        {
            for (int n = 0; n < 100; n++)
            {
                var (o, dd) = Offset(u);
                var step = (o.Y - d) / dd.Y;
                u -= step;
                if (Math.Abs(step) < 1e-15)
                    break;
            }
            return u;
        }
        var (u0, u1) = (Trim(0.05), Trim(0.95));
        var (l, r) = (Offset(u0).O, Offset(u1).O);
        return -0.5 * d * (r.X - l.X) - 0.5 * Integral(u => { var (o, dd) = Offset(u); return o.X * dd.Y - o.Y * dd.X; }, u0, u1);
    }

    // A line meeting an arc of radius 10 whose tangent turns θ from it, the top and left sides lines: moved in by d, the
    // arc's radius is 10 − d, each corner the crossing of the offsets, the area the polygon's and the arc's segment
    private static double LineArcArea(double theta, double d)
    {
        var (cx, cy) = (-10 * Math.Sin(theta), 10 * Math.Cos(theta));
        var top = cy + 10 * Math.Sin(theta);
        var r = 10 - d;
        var (x1, y2) = (cx + Math.Sqrt(r * r - (d - cy) * (d - cy)), top - d);
        var x2 = cx + Math.Sqrt(r * r - (y2 - cy) * (y2 - cy));
        (double X, double Y)[] polygon = [(-10 + d, d), (x1, d), (x2, y2), (-10 + d, y2)];
        double twice = 0;
        for (int k = 0; k < 4; k++)
            twice += polygon[k].X * polygon[(k + 1) % 4].Y - polygon[(k + 1) % 4].X * polygon[k].Y;
        var phi = Math.Atan2(y2 - cy, x2 - cx) - Math.Atan2(d - cy, x1 - cx);
        return twice / 2 + r * r / 2 * (phi - Math.Sin(phi));
    }

    private static Face LineArc(double theta)
    {
        Point3D On(double a) => P(-10 * Math.Sin(theta) + 10 * Math.Sin(a + theta), 10 * Math.Cos(theta) - 10 * Math.Cos(a + theta));
        var top = On(Math.PI / 2);
        return global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value, new ThreePointArc(On(0), On(Math.PI / 4), top).Edge,
                                    global::Kerf.Construction.ShapeFactory.Line(top, P(-10, top.Y)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, top.Y), P(-10, 0)).Value]).Value).Value;
    }

    private static void Volume(double made, double expected, double within = 1e-8) =>
        Assert.True(Math.Abs(made - expected) <= within * Math.Abs(expected), $"{made:R} against {expected:R}");

    // ---- Decision 2932's two exceptions, now built ----

    [Theory]
    [InlineData(0.5)]
    [InlineData(0.05)]
    public void The_Bezier_arch_shells_inwards_with_the_intersection_join(double t)
    {
        // The kernel's 3D offset with sharp joins failed here (decision 2940), as it does on the arch's straight prism
        var arch = TaperProfiles.Arch();
        var part = Tapered(arch, 4, 20);
        var shelled = Shelled(part, Top(part, arch, 4), -t, JoinKind.Intersection);
        Assert.True(shelled.IsSuccess, shelled.Error?.Message);
        Assert.True(shelled.Value.IsValid);
        Volume(shelled.Value.Volume, Hollowed(ArchArea, 4, 20, t));
        // The arch's corners are convex, so the arc join is the same shell
        var rounded = Shelled(part, Top(part, arch, 4), -t, JoinKind.Arc);
        Assert.True(rounded.IsSuccess, rounded.Error?.Message);
        Volume(rounded.Value.Volume, shelled.Value.Volume, 1e-12);
    }

    [Theory]
    [InlineData(5, 0.5, JoinKind.Intersection)]
    [InlineData(5, 0.5, JoinKind.Arc)]
    [InlineData(-5, 0.5, JoinKind.Intersection)]
    [InlineData(-5, 0.5, JoinKind.Arc)]
    [InlineData(5, 0.05, JoinKind.Intersection)]
    [InlineData(-5, 0.05, JoinKind.Intersection)]
    [InlineData(-5, 0.05, JoinKind.Arc)]
    public void A_line_meeting_an_arc_nearly_tangent_shells_with_either_join(double taper, double t, JoinKind kind)
    {
        // The kernel's offset failed kerf.invalid-result at 5° with the arc join and at −5° with both (decision 2932), and with the
        // intersection join at 5° gave 180.59408, 2.5e-3 short (occt-issues.md)
        var face = LineArc(1e-3);
        var part = Tapered(face, 4, taper);
        var shelled = Shelled(part, Top(part, face, 4), -t, kind);
        Assert.True(shelled.IsSuccess, shelled.Error?.Message);
        Assert.True(shelled.Value.IsValid);
        Volume(shelled.Value.Volume, Hollowed(d => LineArcArea(1e-3, d), 4, taper, t));
        // Its other side: two planes and a cone, each the taper's moved, as the walls and floor and rim make eleven faces
        Assert.Equal(11, shelled.Value.Faces().Count);
    }

    [Fact]
    public void A_closed_hollow_has_a_roof_as_thick_as_its_walls()
    {
        var arch = TaperProfiles.Arch();
        var part = Tapered(arch, 4, 20);
        var hollow = Hollow(part, -0.5, new ModelOffsetOptions { Join = JoinKind.Intersection });
        Assert.True(hollow.IsSuccess, hollow.Error?.Message);
        Assert.Single(hollow.Value.Solids());
        Assert.Equal(2, hollow.Value.Shells().Count);
        Volume(hollow.Value.Volume, Hollowed(ArchArea, 4, 20, 0.5, closed: true));
    }

    [Fact]
    public void A_plate_with_a_hole_shells_round_its_hole_too()
    {
        // A 20 × 12 plate with a hole of radius 3, tapered 10° over 5: its outline moved in by d is a 20 − 2d by 12 − 2d
        // rectangle less a hole of radius 3 + d (holes flipped, as by default), its sides moved in by t one moved in by
        // z·tan α + t / cos α
        var plate = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 3)).Value]).Value.Reversed()]).Value;
        var part = Tapered(plate, 5, 10);
        var shelled = Shelled(part, Top(part, plate, 5), -0.5, JoinKind.Intersection);
        Assert.True(shelled.IsSuccess, shelled.Error?.Message);
        Assert.True(shelled.Value.IsValid);
        Volume(shelled.Value.Volume, Hollowed(d => (20 - 2 * d) * (12 - 2 * d) - Math.PI * (3 + d) * (3 + d), 5, 10, 0.5));
    }

    [Fact]
    public void An_outward_shell_is_the_taper_carried_on_and_moved_less_the_taper()
    {
        // Outwards by t the sides are the taper moved the other way, carried on below the profile, down to the floor at −t
        var face = LineArc(1e-3);
        var part = Tapered(face, 4, 5);
        var shelled = Shelled(part, Top(part, face, 4), 0.5, JoinKind.Intersection);
        Assert.True(shelled.IsSuccess, shelled.Error?.Message);
        var a = 5 * Math.PI / 180;
        double Area(double d) => LineArcArea(1e-3, d);
        var expected = Integral(z => Area(z * Math.Tan(a) - 0.5 / Math.Cos(a)), -0.5, 4) - Integral(z => Area(z * Math.Tan(a)), 0, 4);
        Volume(shelled.Value.Volume, expected);
    }

    [Fact]
    public void A_shell_open_at_both_ends_is_a_tube()
    {
        var face = LineArc(1e-3);
        var part = Tapered(face, 4, 5);
        var ends = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(Math.Abs(f.NormalAt().Normalized().Z) - 1) < 1e-12).ToList();
        Assert.Equal(2, ends.Count);
        var tube = Shelled(part, ends, -0.5, JoinKind.Intersection);
        Assert.True(tube.IsSuccess, tube.Error?.Message);
        var a = 5 * Math.PI / 180;
        double Area(double d) => LineArcArea(1e-3, d);
        Volume(tube.Value.Volume, Integral(z => Area(z * Math.Tan(a)) - Area(z * Math.Tan(a) + 0.5 / Math.Cos(a)), 0, 4));
    }

    // ---- The arc join's blends ----

    [Theory]
    [InlineData(5)]
    [InlineData(-5)]
    public void The_arc_join_rounds_a_concave_corner_with_a_cylinder_about_the_corner_edge(double taper)
    {
        // An L whose arms are 8 wide: moved in by d its outline is two rectangles, 20 − 2d by 8 − 2d and 8 − 2d by 12, area
        // (8 − 2d)(32 − 2d). The arc join rounds its concave corner (8, 8) about the taper's corner edge: the room the round
        // takes, across the edge, is the kite of its sides moved in less the disc, τ²·(tan(φ/2) − φ/2), φ the angle between
        // the sides' normals (cos φ = sin² α here), over the edge's length between floor and top
        var l = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([P(0, 0), P(20, 0), P(20, 8), P(8, 8), P(8, 20), P(0, 20)], closed: true).Value).Value;
        var part = Tapered(l, 4, taper);
        var (t, a) = (0.5, taper * Math.PI / 180);
        double Area(double d) => (8 - 2 * d) * (32 - 2 * d);
        var sharp = Shelled(part, Top(part, l, 4), -t, JoinKind.Intersection);
        Assert.True(sharp.IsSuccess, sharp.Error?.Message);
        Volume(sharp.Value.Volume, Hollowed(Area, 4, taper, t));
        var rounded = Shelled(part, Top(part, l, 4), -t, JoinKind.Arc);
        Assert.True(rounded.IsSuccess, rounded.Error?.Message);
        Assert.True(rounded.Value.IsValid);
        var phi = Math.Acos(Math.Sin(a) * Math.Sin(a));
        var room = t * t * (Math.Tan(phi / 2) - phi / 2) * (4 - t) * Math.Sqrt(1 + 2 * Math.Tan(a) * Math.Tan(a));
        Volume(rounded.Value.Volume, Hollowed(Area, 4, taper, t) - room);
        Assert.Contains(rounded.Value.Faces(), f => f.GeometryKind == GeometryKind.Cylinder);
    }

    [Theory]
    [InlineData(10, 4)]
    [InlineData(30, 2)]
    public void A_corner_rounded_by_a_cone_about_the_vertical_takes_the_room_its_true_offset_does(double taper, double height)
    {
        // The shared round as a taper's own rounded corner would use it (decision 2940's note): a square corner at the
        // origin, its sides along +x and +y, widened by d = z·tan α at height z. Its true offset rounds the corner with an
        // arc of radius d about the vertex, so the room between that and the sharp corner is d²·(1 − π/4) at each height,
        // tan² α·H³·(1 − π/4)/3 in all; the round face is a cone
        var tan = Math.Tan(taper * Math.PI / 180);
        // The cone's cut warns that the kernel couldn't orient a shape: in the taper it is the step's, so here too
        // (decision 3031)
        using var step = WarningLog.Open();
        var axis = new CornerRound.Axis(new Point3D(0, 0, 0), new Vector3D(0, 0, 1), 0, tan);
        var room = CornerRound.Room(axis, new Vector3D(0, -1, 0), new Vector3D(-1, 0, 0), 0, height, new Vector3D(0, 0, 1), new Point3D(0, 0, 0), 0, height);
        Volume(room.Volume, tan * tan * height * height * height * (1 - Math.PI / 4) / 3, 1e-9);
        Assert.Contains(room.Faces(), f => f.GeometryKind == GeometryKind.Cone);
        // The same with a constant radius is a cylinder's room: r²·(1 − π/4) a unit of length
        var cylinder = CornerRound.Room(axis with { Radius = 0.5, Slope = 0 }, new Vector3D(0, -1, 0), new Vector3D(-1, 0, 0), -1, height + 1,
                                        new Vector3D(0, 0, 1), new Point3D(0, 0, 0), 0, height);
        Volume(cylinder.Volume, 0.25 * height * (1 - Math.PI / 4), 1e-9);
        Assert.Contains(cylinder.Faces(), f => f.GeometryKind == GeometryKind.Cylinder);
    }

    // ---- Refused as such ----

    [Fact]
    public void A_shell_whose_other_side_changes_shape_is_refused_with_the_thickness_that_keeps_it()
    {
        // A strip 10 by 2 tapered 5° over 2, shelled inwards 0.8 from the top: its other side is its outline moved in by up to
        // 2·tan 5° + 0.8 / cos 5°, past the half of its width where its long sides meet. The most that keeps it is where the
        // floor's outline would just keep its width: (1 − 2·tan 5°)·cos 5° ... less, as the side's top reaches further
        var strip = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        var part = Tapered(strip, 2, 5);
        var refused = Shelled(part, Top(part, strip, 2), -0.9, JoinKind.Intersection);
        Assert.False(refused.IsSuccess);
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, refused.Error!.Code);
        Assert.True(refused.Error.TryGetValue(DiagnosticValue.Limit, out var limit), refused.Error.Message);
        // Just under the limit it builds; just over it, it is refused again
        Assert.True(Shelled(part, Top(part, strip, 2), -0.99 * limit, JoinKind.Intersection).IsSuccess);
        Assert.False(Shelled(part, Top(part, strip, 2), -1.01 * limit, JoinKind.Intersection).IsSuccess);
    }

    [Theory]
    [InlineData("O")]
    [InlineData("a")]
    public void A_letter_whose_hole_meets_its_outline_is_refused_with_the_thickness_that_keeps_it(string letter)
    {
        // The self-attack's two: the O's hole meets its outline near the far end of the taper carried on, which the volume
        // alone missed; the a's meets its outline before a side of its own shrinks away, which was said instead, with a
        // limit that didn't keep it (decision 2920)
        var glyph = TaperProfiles.Letters(letter)[0];
        var part = Tapered(glyph, 1, 1);
        var top = Top(part, glyph, 1);
        var refused = Shelled(part, top, -0.5, JoinKind.Intersection);
        Assert.False(refused.IsSuccess);
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, refused.Error!.Code);
        Assert.Contains("hole that meets the outer outline", refused.Error.Message);
        Assert.True(refused.Error.TryGetValue(DiagnosticValue.Limit, out var limit), refused.Error.Message);
        Assert.True(Shelled(part, top, -0.99 * limit, JoinKind.Intersection).IsSuccess);
        Assert.False(Shelled(part, top, -1.01 * limit, JoinKind.Intersection).IsSuccess);
    }

    [Fact]
    public void A_shell_too_thick_for_a_closed_taper_says_what_fits()
    {
        var part = Tapered(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value, 2, 5);
        var refused = Hollow(part, -1.2, new ModelOffsetOptions { Join = JoinKind.Intersection });
        Assert.False(refused.IsSuccess);
        Assert.Equal(OffsetDiagnostics.TooLarge, refused.Error!.Code);
    }

    // ---- A taper whose hole meets its outline (decision 2937, amended) ----

    [Theory]
    [InlineData(5, 0.25)]
    [InlineData(1, -1)]
    public void A_taper_whose_hole_meets_its_outline_is_built_and_warned(double length, double meetsAt)
    {
        // A 20 × 12 plate with a hole of radius 1.5 at (0, 4), 0.5 from its side, tapered 10°: they meet where each has
        // moved 0.25, 0.25 / tan 10° along, within 5 and not within 1
        var plate = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1.5)).Value]).Value.Moved(Placement.At(new Point3D(0, 4, 0))).Reversed()]).Value;
        var made = Extrude([plate], length, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var warned = made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.TaperChangesShape).ToList();
        if (meetsAt < 0)
        {
            Assert.Empty(warned);
            return;
        }
        var warning = Assert.Single(warned);
        Assert.False(warning.IsError);
        Assert.True(warning.TryGetValue(DiagnosticValue.Bound, out var bound));
        Assert.Equal(meetsAt / Math.Tan(10 * Math.PI / 180), bound, 1e-6);
        Assert.Contains("meets the outer outline", warning.Message);
        // Its shell isn't the taper's to build exactly, as its other side would cross itself: the kernel's, checked
        Assert.Null(TaperHollow.Recognise(made.Value.Solids()[0]));
    }

    [Fact]
    public void Two_holes_meeting_are_warned_where_they_meet()
    {
        var plate = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-30 * 0.5, 30 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value]).Value.Moved(Placement.At(new Point3D(-2.5, 0, 0))).Reversed(),
                                                     global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value]).Value.Moved(Placement.At(new Point3D(2.5, 0, 0))).Reversed()]).Value;
        var made = Extrude([plate], 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.TaperChangesShape);
        Assert.True(warning.TryGetValue(DiagnosticValue.Bound, out var bound));
        Assert.Equal(0.5 / Math.Tan(10 * Math.PI / 180), bound, 1e-6);
    }

    [Fact]
    public void An_off_centre_hole_meets_its_outline_where_the_hand_says_to_a_billionth()
    {
        // The review of e7b02401d: a hole of radius 2 at (6, 2.5) in a 20 × 12 plate, widened 20° over 5, meets the plate's
        // side y = 6 − d where 2.5 + 2 + d = 6 − d: d = 0.75, 0.75 / tan 20° along. Sampled, its section's lowest point read
        // 4.1e-7 late; solved, it is the meeting
        var plate = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value]).Value.Moved(Placement.At(new Point3D(6, 2.5, 0))).Reversed()]).Value;
        var made = Extrude([plate], 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(20) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.TaperChangesShape);
        Assert.True(warning.TryGetValue(DiagnosticValue.Bound, out var bound));
        Assert.Equal(2.0606080646, bound, 1e-9);
    }

    [Fact]
    public void A_meeting_whose_height_cannot_be_solved_says_it_is_sampled()
    {
        // The re-review: where the solve fails, the bound is the section's lowest sampled point, and the warning says so
        var plate = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value]).Value.Moved(Placement.At(new Point3D(6, 2.5, 0))).Reversed()]).Value;
        TaperHollow.Seams.Value = new TaperHollow.TestSeams(Unsolved: true);
        try
        {
            var made = Extrude([plate], 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(20) });
            Assert.True(made.IsSuccess, made.Error?.Message);
            var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.TaperChangesShape);
            Assert.True(warning.TryGetValue("sampled", out var spacing) && spacing > 0);
            Assert.Contains("couldn't solve it exactly", warning.Message);
            Assert.True(warning.TryGetValue(DiagnosticValue.Bound, out var bound));
            Assert.InRange(bound, 2.0606080646, 2.0606080646 + spacing);
        }
        finally
        {
            TaperHollow.Seams.Value = null;
        }
    }

    [Fact]
    public void A_shell_records_its_walls_as_the_tapers_and_its_inside_as_its_own()
    {
        // Rule B (the owner): the walls and caps the shell keeps are the taper's, carried; the inside, its walls and floor,
        // the shell's own; the rim what is left of the opening. A 20 × 20 square tapered 10° over 5, shelled 1 inwards open
        // at the top: 4 walls, the bottom and the rim the taper's, 4 inner walls and the floor new; 12 edges and 8
        // vertices each way. Which way the rim goes is by direction: inwards the opening is the Boolean's argument, trimmed;
        // outwards the rim lies on the inside region's cap, the shell's. (The kernel's shell of the same box straight credits
        // all 11 faces to the box, as its record calls the inside modified from the walls: the derived-history lane
        // reconciles it)
        var part = Tapered(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, 5, 10);
        var top = Top(part, global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, 5);
        foreach (var shelled in new[] { Shelled(part, top, -1, JoinKind.Intersection), Hollow(part, -1, new ModelOffsetOptions { Openings = [.. top], Join = JoinKind.Intersection }) })
        {
            Assert.True(shelled.IsSuccess, shelled.Error?.Message);
            var shell = shelled.Value;
            Assert.Equal(5, shell.Faces(Select.New).Value.Count);
            Assert.Equal(6, shell.FacesMadeBy(part).Value.Count);
            Assert.Equal(5, shell.FacesMadeBy(shell).Value.Count);
            Assert.Equal(12, shell.EdgesMadeBy(part).Value.Count);
            Assert.Equal(12, shell.EdgesMadeBy(shell).Value.Count);
            Assert.Equal(8, shell.VerticesMadeBy(part).Value.Count);
            Assert.Equal(8, shell.VerticesMadeBy(shell).Value.Count);
            // Inwards the rim is the opening's own, trimmed
            Assert.DoesNotContain(shell.FacesMadeBy(shell).Value, f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 5) < 1e-6);
        }
        // Outwards (the owner): the rim, carried out past the opening, is the shell's, with the new walls and floor, 6 in
        // all; the taper's 4 walls and bottom are kept, as the inside
        foreach (var shelled in new[] { Shelled(part, top, 1, JoinKind.Intersection), Hollow(part, 1, new ModelOffsetOptions { Openings = [.. top], Join = JoinKind.Intersection }) })
        {
            Assert.True(shelled.IsSuccess, shelled.Error?.Message);
            var shell = shelled.Value;
            Assert.Equal(6, shell.FacesMadeBy(shell).Value.Count);
            Assert.Equal(5, shell.FacesMadeBy(part).Value.Count);
            Assert.Contains(shell.FacesMadeBy(shell).Value, f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 5) < 1e-6);
        }
    }

    [Fact]
    public void A_slope_too_slight_to_carry_the_taper_on_is_shelled_as_a_prism()
    {
        // The review: at 3e-7° the sides move along the extrusion by 0.5 / sin α, about 1e8, and the open top came out
        // 1.04e-7 off. Past 1e4 times the part's size the kernel shells it, as a near-prism; within its tolerance it is the
        // same shell: a 20 × 20 square 5 tall less an inside of 19 × 19 from 0.5 up, the slope's 1e-7 of a part aside
        var part = Tapered(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, 5, 3e-7);
        var top = Top(part, global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, 5);
        var shelled = Shelled(part, top, -0.5, JoinKind.Intersection);
        Assert.True(shelled.IsSuccess, shelled.Error?.Message);
        Volume(shelled.Value.Volume, 2000 - 19 * 19 * 4.5, 1e-8);
        Assert.Equal(5, shelled.Value.Bounds().Value.Maximum.Z - shelled.Value.Bounds().Value.Minimum.Z, 1e-9);
    }

    // ---- Not a taper: as it always was ----

    [Fact]
    public void A_straight_prism_and_a_slanted_taper_are_shelled_by_the_kernel_as_before()
    {
        var box = Tapered(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value, 2, 0);
        Assert.Null(TaperHollow.Recognise(box.Solids()[0]));
        var slanted = Extrude([global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value], 4, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5), Direction = new Vector3D(1, 0, 4) }).Value;
        Assert.Null(TaperHollow.Recognise(slanted.Solids()[0]));
        // A taper cut by a box is no longer one
        var cut = Tapered(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value, 2, 5).Subtract(global::Kerf.Construction.Primitives.Box(2, 2, 10).Value.Shape);
        Assert.Null(TaperHollow.Recognise(cut.Value.Solids()[0]));
    }

    [Fact]
    public void A_taper_is_recognised_wherever_it_is_moved()
    {
        var arch = TaperProfiles.Arch();
        var part = Tapered(arch, 4, 20);
        var moved = part.Moved(Placement.At(new Point3D(3, -2, 7)) * Placement.Rotation(new Axis3D(Point3D.Origin, (new Vector3D(1, 2, 3)).ToDirection()), Angle.FromDegrees(40)));
        var taper = TaperHollow.Recognise(moved.Solids()[0]);
        Assert.NotNull(taper);
        Assert.Equal(20, taper!.Angle, 9);
        Assert.Equal(4, taper.Height, 9);
        var top = moved.Faces().Single(f => f.IsSame(taper.Far));
        var shelled = Shelled(moved, [top], -0.5, JoinKind.Intersection);
        Assert.True(shelled.IsSuccess, shelled.Error?.Message);
        Volume(shelled.Value.Volume, Hollowed(ArchArea, 4, 20, 0.5));
    }
}
