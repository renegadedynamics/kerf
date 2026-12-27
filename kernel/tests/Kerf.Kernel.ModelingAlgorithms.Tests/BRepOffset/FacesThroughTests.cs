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
        Assert.Empty(made.Diagnostics);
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
