// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Features;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>
/// Faces moved, and drafted, where the solid's faces, edges or corners change on the way (decisions 88301 and 88302): past a notch or a hole, off a
/// corner another face in its plane shares, a piece of a split face. Each against a volume worked out here.
/// </summary>
public class FacesThroughTests(ITestOutputHelper output)
{
    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Upright(double x, double y, double z0, double z1, double r) => Solid.Cylinder(r, z1 - z0, new Frame3D(new Point3D(x, y, z0), Direction3D.D.Z)).Value.Shape;

    private static Shape Cut(Shape a, params Shape[] tools) => tools.Aggregate(a, static (p, t) => p.Cut(t).Value.Shape.Simplify().Value.Shape).AllSolids().Single();

    private static Shape Fuse(Shape a, params Shape[] tools) => tools.Aggregate(a, static (p, t) => p.Fuse(t).Value.Shape.Simplify().Value.Shape).AllSolids().Single();

    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static Face On(Shape s, Func<Point3D, bool> on) => s.AllFaces().Where(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(v => on(v.Point))).MaxBy(static f => f.IntegrateArea().Value);

    private static bool Is(double a, double b) => Math.Abs(a - b) < 1e-6;

    private static Face Round(Shape s, SurfaceKind kind, double radius = 0) =>
        s.AllFaces().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == kind && (radius == 0 || Is(a.Cylinder().Radius, radius)));

    // The area two discs share, their centres d apart
    private static double Lens(double a, double b, double d)
    {
        if (d >= a + b)
        {
            return 0;
        }
        if (d <= Math.Abs(a - b))
        {
            return Math.PI * Math.Min(a, b) * Math.Min(a, b);
        }
        double x = (d * d + a * a - b * b) / (2 * d), h = Math.Sqrt(a * a - x * x);
        return a * a * Math.Acos(x / a) + b * b * Math.Acos((d - x) / b) - d * h;
    }

    private static double Integral(Func<double, double> f, double from, double to)
    {
        const int steps = 200000;
        double sum = 0, step = (to - from) / steps;
        for (int i = 0; i < steps; i++)
        {
            sum += f(from + (i + 0.5) * step);
        }
        return sum * step;
    }

    private ShapeWithHistory<Shape> Right(Result<ShapeWithHistory<Shape>> made, double volume, int faces, double relative = 1e-9)
    {
        output.WriteLine(made.IsSuccess ? $"{Volume(made.Value.Shape):R} for {volume:R}, {made.Value.Shape.AllFaces().Length} faces" : made.Error!.Message);
        Assert.True(made.IsSuccess, made.Error?.Message);
        // (but that a face went right through the wall it stood on, or cut something not picked level, which is said of a right result:
        // FacesThroughRuleTests has when)
        Assert.Empty(made.Diagnostics.Where(static d => d.Code != OffsetDiagnostics.ThroughWall && d.Code != OffsetDiagnostics.CutLevel));
        Assert.Equal(volume, Volume(made.Value.Shape), relative * volume);
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(faces, made.Value.Shape.AllFaces().Length);
        Assert.All(made.Value.Shape.AllEdges(), static e => Assert.True(e.Tolerance < 1e-5));
        return made.Value;
    }

    // SolidCore's 12: the box's top split at x = 20, and one piece moved up or down. The other piece is left as it was
    [Theory]
    [InlineData(2)]
    [InlineData(-3)]
    public void One_piece_of_a_split_face_moves_alone(double by)
    {
        Shape box = Box(0, 0, 0, 40, 30, 10);
        Face top = On(box, static p => Is(p.Z, 10));
        Shape split = box.SplitFaces([(top, Edge.Line(new Point3D(20, 0, 10), new Point3D(20, 30, 10)).Value)]).Value.Shape.AllSolids().Single();
        Assert.Equal(7, split.AllFaces().Length);
        Face piece = On(split, static p => Is(p.Z, 10) && p.X < 20 + 1e-6), other = On(split, static p => Is(p.Z, 10) && p.X > 20 - 1e-6);
        ShapeWithHistory<Shape> made = Right(split.OffsetFaces([piece], by), 12000 + 600 * by, 8);
        Face stays = made.History.Modified(other) is [var kept] ? made.Shape.AllFaces().Single(f => f.IsSame(kept)) : made.Shape.AllFaces().Single(f => f.IsSame(other));
        Assert.Equal(600, stays.IntegrateArea().Value, 1e-9);
        Assert.All(stays.AllVertices(), static v => Assert.Equal(10, v.Point.Z, 1e-9));
        Shape image = Assert.Single(made.History.Modified(piece));
        Assert.All(image.AllVertices(), v => Assert.Equal(10 + by, v.Point.Z, 1e-9));
        // Both pieces together are the whole top
        Right(split.OffsetFaces([piece, other], by), 12000 + 1200 * by, 7);
    }

    // SolidCore's 26124: a boss under two plates, its back in the plane of a strip of the front plate's back, the two touching at one corner
    [Theory]
    [InlineData(true, -0.2)]
    [InlineData(true, 0.2)]
    [InlineData(false, -0.2)]
    [InlineData(false, 0.2)]
    public void A_face_moves_off_a_corner_it_shares_with_one_in_its_plane(bool boss, double by)
    {
        Shape part = Fuse(Box(0, 0, 2, 10, 5, 4), Box(0, 5, 2, 9, 10, 4), Box(5, 0, 0, 9, 5, 2));
        Face face = On(part, p => Is(p.Y, 5) && (boss ? p.Z < 2 + 1e-6 : p.Z > 2 - 1e-6));
        // (13 before: two that touched at the corner now share an edge, and are one)
        Right(part.OffsetFaces([face], by), 230 + (boss ? 8 : 2) * by, 12);
    }

    // SolidCore's 26328: a boss's corner on a notch's, where the plate's underside passes twice
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_boss_s_wall_moves_off_a_notch_s_corner(bool front)
    {
        Shape part = Fuse(Cut(Box(-10, -10, 0, 10, 10, 2), Box(0, -20, -5, 20, 0, 5)), Box(-5, 0, -2, 0, 5, 0));
        Face wall = On(part, p => p.Z < 1e-6 && Is(front ? p.Y : p.X, 0));
        Right(part.OffsetFaces([wall], -0.2), 648, part.AllFaces().Length);
    }

    // SolidCore's 24992: a block's underside moved out past two pins that just overlap
    [Fact]
    public void A_face_moves_out_past_two_pins_that_touch()
    {
        const double r = 0.07, y = 0.069995;
        Shape part = Fuse(Box(-2, -2, 0, 2, 2, 1), Upright(1.5, -y, -0.14, 0.5, r), Upright(1.5, y, -0.14, 0.5, r));
        Face under = On(part, static p => Is(p.Z, 0));
        Right(part.OffsetFaces([under], r), 16 * 1.07 + 0.07 * (2 * Math.PI * r * r - Lens(r, r, 2 * y)), part.AllFaces().Length, 1e-7);
    }

    // SolidCore's 29696: the top round a boss that hangs over a splined side
    [Theory]
    [InlineData(1.8)]
    [InlineData(-3)]
    public void A_splined_prism_s_top_moves_beside_a_boss_that_overhangs(double by)
    {
        Point3D[] poles = [new(30, 0, 0), new(20, 15, 0), new(0, 20, 0), new(-20, 15, 0), new(-30, 0, 0), new(-20, -15, 0), new(0, -20, 0), new(20, -15, 0)];
        var outline = new BSplineCurve3D(poles, [.. Enumerable.Range(0, 9).Select(static i => (double)i)], [.. Enumerable.Repeat(1, 9)], 3, true);
        Shape prism = Face.FromWire(Wire.FromEdges([Edge.FromCurve(outline).Value]).Value).Value.Extrude(new Vector3D(0, 0, 25)).Value.Shape;
        Shape part = Fuse(prism, Upright(0, -17, 25, 29, 1.9));
        Face top = On(part, static p => Is(p.Z, 25));
        Right(part.OffsetFaces([top], by), Volume(part) + by * top.IntegrateArea(new MassOptions { Tolerance = 1e-10 }).Value, part.AllFaces().Length, 1e-8);
    }

    // SolidCore's 26099: a cylinder's wall in past two notches a plug leaves beside a pocket, which close on the way
    [Theory]
    [InlineData(-0.08)]
    [InlineData(-0.5)]
    public void A_cylinder_s_wall_moves_in_past_notches_that_close(double by)
    {
        const double r = 3.04;
        Shape part = Fuse(Cut(Upright(0, 0, 2.9, 14.1, 20), Upright(0, 20, 0, 11.3, r)), Upright(0, 19.4, 2.9, 11.3, r));
        double now = 20 + by;
        Right(part.OffsetFaces([Round(part, SurfaceKind.Cylinder, 20)], by), 11.2 * Math.PI * now * now + 8.4 * (Math.PI * r * r - Lens(now, r, 19.4)), 5);
    }

    private static Shape Frustum(double bottom, double top, double height) => Solid.Cone(bottom, top, height).Value.Shape;

    // SolidCore's 18301: a cone's top out past a blind hole whose wall is a hair inside the rim, where the hole comes out of the side; and one
    // further in, that stays a hole
    [Theory]
    [InlineData(8.79999, 5, false)]
    [InlineData(8.79999, 5, true)]
    [InlineData(8, 5, false)]
    [InlineData(4, 5, true)]
    public void A_cone_s_top_moves_out_past_a_hole_by_its_rim(double at, int faces, bool turned)
    {
        // (turned: the cone made about the axis downwards, and the hole's seam off the line between the two)
        Shape part = turned
            ? Cut(Face.FromWire(Wire.Polygon([new Point3D(0, 0, 0), new Point3D(25, 0, 0), new Point3D(10, 0, 50), new Point3D(0, 0, 50)], closed: true).Value).Value
                      .Revolve(new Axis3D(Point3D.Origin, -Direction3D.UnitZ)).Value.Shape,
                  Solid.Cylinder(1.2, 20, new Frame3D(new Point3D(at, 0, 40), Direction3D.UnitZ, new Direction3D(Math.Cos(0.6131), Math.Sin(0.6131), 0))).Value.Shape)
            : Cut(Frustum(25, 10, 50), Upright(at, 0, 40, 60, 1.2));
        double volume = Math.PI * 58 / 3 * (625 + 25 * 7.6 + 7.6 * 7.6) - Integral(z => Lens(25 - 0.3 * z, 1.2, at), 40, 58);
        Right(part.OffsetFaces([On(part, static p => Is(p.Z, 50))], 8), volume, faces);
    }

    private static readonly double s_three = Math.Tan(Math.PI / 60);

    private static Result<ShapeWithHistory<Shape>> Drafted(Shape part, Face[] faces, double degrees, double height) =>
        part.Draft(faces, Direction3D.UnitZ, Angle.FromDegrees(degrees), new Plane3D(new Point3D(0, 0, height), Direction3D.UnitZ));

    // SolidCore's 1126: a trapezoid's short wall drafted past where its neighbours meet, so that it ends in a point
    [Theory]
    [InlineData(30)]
    [InlineData(20)]
    public void A_wall_drafted_past_where_its_neighbours_meet_ends_in_a_point(double degrees)
    {
        Shape part = Face.FromWire(Wire.Polygon([new Point3D(-15, 0, 0), new Point3D(15, 0, 0), new Point3D(5, 10, 0), new Point3D(-5, 10, 0)], closed: true).Value).Value
                         .Extrude(new Vector3D(0, 0, 20)).Value.Shape;
        ShapeWithHistory<Shape> made = Right(Drafted(part, [On(part, static p => Is(p.Y, 10))], degrees, 20), 4500 - 125 / (3 * Math.Tan(degrees * Math.PI / 180)), 6);
        Assert.Equal(12, made.Shape.AllEdges().Length);
        Assert.Equal(8, made.Shape.AllVertices().Length);
    }

    // SolidCore's 18252 and 18629: a side drafted in past a notch in its rim, and past a hole near it
    [Theory]
    [InlineData(25, 10, 50, 10, 1.2, 40)]
    [InlineData(1.5, 1.5, 4, 1.25, 0.15, 2.8)]
    [InlineData(25, 25, 50, 21, 2, 30)]
    public void A_round_side_drafted_past_a_hole_by_its_rim(double bottom, double top, double height, double at, double r, double floor)
    {
        Shape blank = bottom == top ? Upright(0, 0, 0, height, bottom) : Frustum(bottom, top, height);
        Shape part = Cut(blank, Upright(at, 0, floor, 2 * height, r));
        // (a draft's angle is the side's own from the pull, not what a slanting side is turned by: SolidCore's 3 more degrees)
        double degrees = Math.Atan((bottom - top) / height) * 180 / Math.PI + 3, slope = Math.Tan(degrees * Math.PI / 180), end = bottom - slope * height;
        double volume = Math.PI * height / 3 * (bottom * bottom + bottom * end + end * end) - Integral(z => Lens(bottom - slope * z, r, at), floor, height);
        ShapeWithHistory<Shape> made = Right(Drafted(part, [Round(part, bottom == top ? SurfaceKind.Cylinder : SurfaceKind.Cone, bottom == top ? bottom : 0)], degrees, 0), volume, 5, 1e-8);
        Assert.Equal(part.AllFaces().Length, made.Shape.AllFaces().Length);
    }

    // SolidCore's 19699: a cylinder's side drafted in under a pad that stands on its rim, whose underside is left bare
    [Fact]
    public void A_side_drafted_in_under_a_pad_on_its_rim()
    {
        const double a = 4.8;
        double corner = 20.00001 - a / Math.Sqrt(2), half = a / Math.Sqrt(2);
        Shape pad = Face.FromWire(Wire.Polygon([new Point3D(corner + half, 0, 60), new Point3D(corner, half, 60), new Point3D(corner - half, 0, 60), new Point3D(corner, -half, 60)], closed: true).Value)
                        .Value.Extrude(new Vector3D(0, 0, a)).Value.Shape;
        Shape part = Fuse(Upright(0, 0, 0, 60, 20), pad);
        double end = 20 - 60 * s_three;
        Right(Drafted(part, [Round(part, SurfaceKind.Cylinder)], 3, 0), Math.PI * 20 * (400 + 20 * end + end * end) + a * a * a, 9, 1e-7);
    }

    // A box's side drafted in through a hole that isn't beside it: OCCT's draft left the hole's wall standing out of the side, and nothing said
    [Theory]
    [InlineData(20)]
    [InlineData(8)]
    public void A_side_drafted_in_through_a_hole_opens_it(double degrees)
    {
        double slope = Math.Tan(degrees * Math.PI / 180);
        Shape part = Cut(Box(-20, -20, 0, 20, 20, 20), Upright(16, 0, 5, 40, 2));
        double Hole(double z) => 4 * Math.PI - (20 - slope * (20 - z) - 16) switch { >= 2 => 0, var d => 4 * Math.Acos(d / 2) - d * Math.Sqrt(4 - d * d) };
        double volume = 40 * (40 * 20 - slope * 200) - Integral(Hole, 5, 20);
        Right(Drafted(part, [On(part, static p => Is(p.X, 20))], -degrees, 20), volume, 8, 1e-8);
    }

    // A boss's side drafted in past the cone's point: OCCT's draft gave it inside out
    [Fact]
    public void A_side_drafted_past_its_point_is_refused()
    {
        Shape part = Cut(Fuse(Upright(0, 0, -10, 10, 17), Upright(0, 0, 10, 25, 5.027)), Upright(0, 0, -20, 40, 2));
        Assert.True(Drafted(part, [Round(part, SurfaceKind.Cylinder, 5.027)], 16.61, -10).IsFailure);
    }

    // A round side moved in until all that is left of a hole is a nick 0.065 deep: the nick was lost, and nothing said
    [Theory]
    [InlineData(0)]
    [InlineData(1.65)]
    [InlineData(4.63)]
    public void A_round_side_moved_in_to_a_nick_of_a_hole_keeps_it(double turned)
    {
        const double r = 5.565;
        Shape part = Cut(Upright(0, 0, 0, 10, 16), Upright(10 * Math.Cos(turned), 10 * Math.Sin(turned), 4, 20, 4.5));
        Right(part.OffsetFaces([Round(part, SurfaceKind.Cylinder, 16)], r - 16), Math.PI * r * r * 10 - 6 * Lens(r, 4.5, 10), 5, 1e-8);
    }

    // Both halves of a wall drafted in past the flat back of the notch between them: the back stayed standing in front of the wall, and nothing said
    // (review 1's fin). The notch open at both ends, or with a floor
    [Theory]
    [InlineData(1, 5, 0)]
    [InlineData(2, 15, 0)]
    [InlineData(2, -15, 0)]
    [InlineData(2, 10, 12)]
    [InlineData(3, 10, 0)]
    [InlineData(5, 15, 12)]
    [InlineData(5, -20, 0)]
    public void A_wall_drafted_in_past_a_notch_s_back_takes_it_along(double deep, double degrees, double floor)
    {
        Shape part = Cut(Box(0, 0, 0, 40, 30, 20), Box(40 - deep, 11, floor == 0 ? -1 : floor, 41, 19, 21));
        Face[] wall = [.. part.AllFaces().Where(static f => f.AllVertices().All(static v => Is(v.Point.X, 40)))];
        double slope = Math.Tan(Math.Abs(degrees) * Math.PI / 180);
        double In(double z) => slope * (degrees > 0 ? z : 20 - z);
        ShapeWithHistory<Shape> made = Drafted(part, wall, degrees, degrees > 0 ? 0 : 20).Value;
        Assert.True(made.Shape.Validate().IsValid);
        Assert.Equal(Integral(z => 30 * (40 - In(z)) - (z > floor ? 8 * Math.Max(0, deep - In(z)) : 0), 0, 20), Volume(made.Shape), 1e-4);
        // The wall now looks one way all over
        Assert.DoesNotContain(made.Shape.AllFaces(), f => f.AllVertices().All(v => Is(v.Point.X, 40 - deep)) && !part.AllFaces().Any(o => o.AllVertices().All(v => Is(v.Point.X, 40 - deep))));
    }

    // A top moved down beside a pocket whose far wall comes up in a chamfer: a rib was left under the chamfer, and nothing said (review 1's rib)
    [Theory]
    [InlineData(18, -3)]
    [InlineData(17, -1.5)]
    [InlineData(17, -4)]
    [InlineData(17, -7)]
    public void A_top_moved_down_beside_a_pocket_leaves_nothing_under_the_chamfer(double far, double by)
    {
        Shape wedge = Face.FromWire(Wire.Polygon([new Point3D(16, -30, 10), new Point3D(30, -30, 10), new Point3D(30, -30, -4)], closed: true).Value).Value.Extrude(new Vector3D(0, 60, 0)).Value.Shape;
        Shape part = Cut(Box(-20, -20, 0, 20, 20, 10), wedge, Box(8, -5, -1, far, 5, 11));
        double height = 10 + by;
        double volume = Integral(z => 40 * (40 - Math.Max(0, z - 6)) - 10 * (Math.Min(far, 20 - Math.Max(0, z - 6)) - 8), 0, height);
        Shape made = part.OffsetFaces([On(part, static p => Is(p.Z, 10))], by).Value.Shape;
        Assert.True(made.Validate().IsValid);
        Assert.Equal(volume, Volume(made), 1e-4);
    }

    // A top moved up between a chamfer that leans over it and a boss it swallows, with a notch at the corner: it was filled past the chamfer as far as
    // the notch's wall (the reviewer's random parts, 483.4)
    [Fact]
    public void A_top_moved_up_ends_at_the_chamfer_beside_it()
    {
        Shape wedge = Face.FromWire(Wire.Polygon([new Point3D(12.4, -30, 4.3), new Point3D(40, -30, -23.3), new Point3D(40, -30, 40), new Point3D(-23.3, -30, 40)], closed: true).Value).Value.Extrude(new Vector3D(0, 60, 0)).Value.Shape;
        Shape part = Cut(Box(-15.3, -18, -4.3, 15.3, 18, 4.3), wedge, Box(10.4, 13.8, -10, 20, 20, 10));
        double by = 2.8, notch = Integral(z => 4.2 * Math.Max(0, Math.Min(15.3, 16.7 - z) - 10.4), 4.3, 4.3 + by);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([On(part, static p => Is(p.Z, 4.3))], by);
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(part) - Integral(z => 36 * (16.7 - z + 15.3), 4.3, 4.3 + by) + notch) < 1e-4);
    }

    // A cone's side drafted in behind a pad, with a pin on its far side whose cylinder, carried on through the part, comes up through the pad's
    // underside: a lens of it was left on the pad (the reviewer's random parts, 192.0)
    [Fact]
    public void A_pin_s_side_isn_t_carried_on_to_the_far_side()
    {
        double Before(double z) => 14.489 - 0.3954 * z;
        double After(double z) => 10.5686 + 0.103708 * z;
        Shape pin = Solid.Cylinder(1.07204, 19.1, new Frame3D(new Point3D(0, 4.69522, -0.913116), Direction3D.UnitX)).Value.Shape;
        Shape part = Fuse(Fuse(Solid.Cone(Before(-7.854), Before(7.854), 15.708, new Frame3D(new Point3D(0, 0, -7.854), Direction3D.UnitZ)).Value.Shape, Box(-15.67, 1.744, 0, -10.346, 7.294, 13.24)), pin);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, [Round(part, SurfaceKind.Cone)], -Math.Atan(0.103708) * 180 / Math.PI, 7.854);
        Assert.True(After(0) < 10.6);
        Shape lens = Box(-10.3, 4.6, 0.02, -10, 4.8, 0.1);
        Assert.True(made.IsFailure || Volume(Cut(lens, made.Value.Shape)) > 0.99 * Volume(lens));
    }

    // A pocket's round side drafted out past the corner of a slot that cuts it: the solid at the corner was left standing in the pocket, 0.3 of
    // volume, as if it stood on the slot's wall (found by the reviewer's random parts, 515.1)
    [Fact]
    public void A_pocket_s_side_drafted_out_past_a_slot_s_corner_leaves_nothing_there()
    {
        const double r = 3.742, x = 1.464, y = -3.733;
        Shape part = Cut(Box(-20, -20, -5, 20, 20, 5), Upright(0, 0, -1.5, 20, r), Box(x, y, -10, 7.5, 3.3, 10));
        Result<ShapeWithHistory<Shape>> made = Drafted(part, [Round(part, SurfaceKind.Cylinder, r)], -4.661, 5);
        Shape probe = Box(x + 0.02, y - 0.1, -1.4, x + 0.1, y - 0.02, -1);
        Assert.True(made.IsFailure || Volume(Cut(probe, made.Value.Shape)) > 0.99 * Volume(probe), made.IsFailure ? "" : "the corner is left");
    }

    // A hole through a cone breaks out of its side, a narrow strip of which lies beyond the hole: the side is still beside the hole all round
    [Fact]
    public void A_hole_that_breaks_out_of_a_cone_s_side_is_drafted()
    {
        const double half = 4.34766, x = -9.25519, y = 8.68333, r = 1.60083;
        double slope = Math.Tan(5.911 * Math.PI / 180);
        Shape Cone(double x, double y, double middle, double slope, double half) =>
            Solid.Cone(middle - slope * half, middle + slope * half, 2 * half, new Frame3D(new Point3D(x, y, -half), Direction3D.UnitZ)).Value.Shape;
        Shape cone = Cut(Cone(0, 0, 13.4287, -0.361805, half), Upright(-13.5658, -7.63633, 2.24693, 34, 2.3498));
        Shape part = Cut(cone, Upright(x, y, -34, 34, r));
        Shape made = Drafted(part, [Round(part, SurfaceKind.Cylinder, r)], 5.911, half).Value.Shape;
        Assert.Equal(Volume(Cut(cone, Cone(x, y, r - slope * half, slope, half + 0.5))), Volume(made), 1e-4);
    }

    // (past a small hole, which OCCT's draft can't be) The two halves of a wall drafted together are each the face made of it, not both of both
    [Fact]
    public void Walls_moved_together_keep_their_own_faces()
    {
        Shape part = Cut(Box(0, 0, 0, 40, 40, 20), Box(36, 17, -1, 41, 23, 21), Upright(38.7, 8, 10, 25, 0.6));
        Face low = On(part, static p => Is(p.X, 40) && p.Y < 20), high = On(part, static p => Is(p.X, 40) && p.Y > 20);
        ShapeWithHistory<Shape> made = Drafted(part, [low, high], 8, 0).Value;
        Assert.All(Assert.Single(made.History.Modified(low)).AllVertices(), static v => Assert.True(v.Point.Y < 20));
        Assert.All(Assert.Single(made.History.Modified(high)).AllVertices(), static v => Assert.True(v.Point.Y > 20));
    }

    // A pin's foot moved down past the underside of a plate it hangs out of: the plate's underside isn't the pin's, and isn't moved with it
    [Fact]
    public void A_foot_beside_a_round_underside_doesn_t_take_it_along()
    {
        Shape part = Fuse(Upright(0, 0, 0, 10, 12), Upright(12, 0, 0.5, 14, 2.3));
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([On(part, static p => Is(p.Z, 0.5))], 1.5);
        Assert.True(made.IsFailure || Volume(made.Value.Shape) < Volume(part) + 1.5 * Math.PI * 2.3 * 2.3 + 1e-6);
    }

    // A compound's draft is checked solid by solid; a shell's isn't, and says so where its faces come together
    [Fact]
    public void A_compound_s_draft_through_itself_is_refused_and_a_shell_s_is_said()
    {
        Shape part = Cut(Box(-20, -20, 0, 20, 20, 20), Upright(16, 0, 5, 40, 2));
        Face side = On(part, static p => Is(p.X, 20));
        Assert.Equal(FeatureDiagnostics.DraftFaceFailed, Drafted(Compound.Create([part, Box(100, 0, 0, 110, 10, 10)]).AsShape(), [side], -20, 20).Error!.Code);
        Assert.Empty(Drafted(Compound.Create([part]).AsShape(), [side], -1, 20).Diagnostics);
        Shape shell = part.AllShells().Single();
        Assert.Contains(Drafted(shell, [side], -20, 20).Diagnostics, static d => d.Code == FeatureDiagnostics.Unverified);
        Assert.Empty(Drafted(shell, [side], -1, 20).Diagnostics);
    }

    // A compound with one solid and nothing else is drafted as the solid is, in a compound; and one refused says what stopped the other way
    [Fact]
    public void A_compound_of_one_solid_is_drafted_as_the_solid_and_a_refusal_says_why()
    {
        Shape part = Cut(Box(-20, -20, 0, 20, 20, 20), Upright(16, 0, 5, 40, 2));
        Face side = On(part, static p => Is(p.X, 20));
        ShapeWithHistory<Shape> alone = Drafted(part, [side], -20, 20).Value, held = Drafted(Compound.Create([part]).AsShape(), [side], -20, 20).Value;
        Assert.Equal(ShapeKind.Compound, held.Shape.Type);
        Assert.Equal(Volume(alone.Shape), Volume(held.Shape), 1e-6);
        Assert.Contains(held.History.Modified(side), f => held.Shape.AllFaces().Any(g => g.IsSame(f)));

        Shape boss = Cut(Fuse(Upright(0, 0, -10, 10, 17), Upright(0, 0, 10, 25, 5.027)), Upright(0, 0, -20, 40, 2));
        Diagnostic refused = Drafted(boss, [Round(boss, SurfaceKind.Cylinder, 5.027)], 16.61, -10).Error!;
        Assert.Contains("couldn't be added or taken away either: ", refused.Message, StringComparison.Ordinal);
    }

    // The work for the new ways, once spent, gives no more; a caller's own cancel goes on
    [Fact]
    public void A_budget_spent_is_a_reason_and_a_cancel_isn_t()
    {
        static string Looks(int times)
        {
            for (int i = 0; i < times; i++)
            {
                Cancellation.ThrowIfRequested();
            }
            return "done";
        }
        var budget = new WorkBudget(100);
        // By the work, all tries together, however long it takes
        Assert.Equal("done", budget.Within(static () => Looks(60), static why => why));
        Assert.Contains("work", budget.Within(static () => Looks(60), static why => why), StringComparison.Ordinal);
        Assert.Contains("work", budget.Within(static () => Looks(1), static why => why), StringComparison.Ordinal);
        using var source = new CancellationTokenSource();
        source.Cancel();
        using (Cancellation.Use(source.Token))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => new WorkBudget(100).Within(static () => Looks(1), static why => why));
        }
    }

    // A boss's top moved down past the plate would leave a pit, and a wall out past its neighbour's end a fin: neither is made
    [Fact]
    public void A_move_past_the_end_of_a_face_beside_it_is_refused()
    {
        Shape boss = Fuse(Box(0, 0, 0, 40, 40, 10), Upright(20, 20, 10, 15, 6));
        Assert.True(boss.OffsetFaces([On(boss, static p => Is(p.Z, 15))], -7).IsFailure);
        Shape step = Fuse(Box(0, 0, 0, 40, 40, 10), Box(0, 0, 10, 20, 40, 14));
        Assert.True(step.OffsetFaces([On(step, static p => Is(p.Z, 14))], -6).IsFailure);
        Assert.True(step.OffsetFaces([On(step, static p => Is(p.Z, 10))], 6).IsFailure);
    }
}
