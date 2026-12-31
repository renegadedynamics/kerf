// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Features;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>Fillets past tight corners (decision 195201; docs/fillet-corners.md): what's built, against closed forms worked out here from
/// the outline alone, and what's refused.</summary>
public class FilletTightCornersTests
{
    private static readonly FilletOptions Collapse = new() { TightCorners = TightCorners.Collapse };

    private static double Turn((double X, double Y) p, (double X, double Y) q, (double X, double Y) n) =>
        Math.Atan2((q.X - p.X) * (n.Y - q.Y) - (q.Y - p.Y) * (n.X - q.X), (q.X - p.X) * (n.X - q.X) + (q.Y - p.Y) * (n.Y - q.Y));

    /// <summary>What rounding by R the edges round an outline takes or adds: the outline anticlockwise, each corner rounded by its own
    /// radius (0 for sharp); the sides left out, by the corner each starts at, end their neighbours square.</summary>
    internal static double Rounds((double X, double Y)[] p, double[] r, double big, params int[] without)
    {
        int n = p.Length;
        double sum = 0, kept = 1 - Math.PI / 4;
        var used = new double[n];
        for (int i = 0; i < n; i++)
        {
            if (without.Contains(i) || without.Contains((i + n - 1) % n))
            {
                continue;
            }
            double t = Turn(p[(i + n - 1) % n], p[i], p[(i + 1) % n]), half = Math.Tan(Math.Abs(t) / 2);
            bool tight = t > 0 && r[i] <= big;
            used[i] = (tight ? big : r[i]) * half;
            sum += tight ? big / 3 * (big * big * half - r[i] * r[i] * (half - t / 2))
                : t > 0 ? t * ((r[i] - big) * big * big * kept + big * big * big / 6)
                : -t * ((r[i] + big) * big * big * kept - big * big * big / 6);
        }
        for (int i = 0; i < n; i++)
        {
            if (!without.Contains(i))
            {
                (double X, double Y) a = p[i], b = p[(i + 1) % n];
                sum += kept * big * big * (Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y)) - used[i] - used[(i + 1) % n]);
            }
        }
        return sum;
    }

    private static Shape Prism((double X, double Y)[] p, double[] r, double from, double to)
    {
        Face face = Face.FromWire(Wire.Polygon([.. p.Select(q => new Point3D(q.X, q.Y, from))], closed: true).Value, planarOnly: true).Value;
        for (int i = 0; i < p.Length; i++)
        {
            if (r[i] > 0)
            {
                var at = new Point3D(p[i].X, p[i].Y, from);
                face = face.Fillet2D([face.AllVertices().First(v => v.Point.DistanceTo(at) < 1e-9)], r[i]).Value.Shape;
            }
        }
        return face.Extrude(new Vector3D(0, 0, to - from)).Value.Shape;
    }

    // A block with the outline's pocket, its floor at 5 and its walls 15 high
    private static Shape Pocket((double X, double Y)[] p, double[] r)
    {
        (double X, double Y)[] around = [(-30, -30), (90, -30), (90, 90), (-30, 90)];
        return Prism(around, [0, 0, 0, 0], 0, 20).Cut(Prism(p, r, 5, 40)).Value.Shape;
    }

    private static Edge[] At(Shape shape, double z, Func<Point3D, bool>? keep = null) => [.. shape.AllEdges().Where(e =>
    {
        var curve = new EdgeCurveAdaptor(e);
        Point3D middle = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
        return Math.Abs(middle.Z - z) < 1e-9 && e.AllVertices().All(v => Math.Abs(v.Point.Z - z) < 1e-9) && (keep is null || keep(middle));
    })];

    private static Shape Right(Shape before, Result<ShapeWithHistory<Shape>> made, double change, int? faces = null)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Shape shape = made.Value.Shape;
        Assert.Null(Kerf.Engine.Foundation.Validity.Problem(shape, "It"));
        double was = before.IntegrateVolume().Value;
        Assert.Equal(was + change, shape.IntegrateVolume().Value, 1e-9 * was);
        if (faces is { } count)
        {
            Assert.Equal(count, shape.AllFaces().Length);
        }
        return shape;
    }

    private static (double X, double Y)[] Rectangle(double w, double h) => [(0, 0), (w, 0), (w, h), (0, h)];

    [Fact]
    public void A_boxs_top_is_rounded_past_its_corners()
    {
        // SolidCore's 17346-convex-box-top-round-r5-over-r2-corners, compared
        Shape box = Prism(Rectangle(40, 20), [2, 2, 2, 2], 0, 20);
        Shape made = Right(box, box.Fillet(At(box, 20), 5, Collapse), -Rounds(Rectangle(40, 20), [2, 2, 2, 2], 5), 18);
        Assert.Equal(15341.179788058147, made.IntegrateVolume().Value, 1e-6);
    }

    [Theory]
    [InlineData(4, 14139.952832593157)]
    [InlineData(5, 14204.941040741447)]
    public void An_open_pockets_floor_is_rounded_past_its_corners(double radius, double expected)
    {
        // SolidCore's 17346-pocket-floor-round cases, compared: the chain ends at the front
        Shape block = Prism(Rectangle(40, 20), [0, 0, 0, 0], 0, 20);
        Shape tray = block.Cut(Prism([(10, -10), (30, -10), (30, 10), (10, 10)], [0, 0, 2, 2], 10, 30)).Value.Shape;
        Shape made = tray.Fillet(At(tray, 10, static p => p.Y > 1e-9), radius, Collapse).Value.Shape;
        Assert.Null(Kerf.Engine.Foundation.Validity.Problem(made, "It"));
        Assert.Equal(expected, made.IntegrateVolume().Value, 1e-6);
        Assert.Equal(17, made.AllFaces().Length);
    }

    [Theory]
    [InlineData(30, 2)]
    [InlineData(60, 1)]
    [InlineData(90, 4.9)]
    [InlineData(120, 3)]
    [InlineData(150, 0.2)]
    public void Corners_of_any_angle(double degrees, double r)
    {
        double a = degrees * Math.PI / 180;
        (double X, double Y)[] p = [(0, 0), (50, 0), (50 + 50 * Math.Cos(a), 50 * Math.Sin(a)), (50 * Math.Cos(a), 50 * Math.Sin(a))];
        double[] radii = [r, r, r, r];
        Shape top = Prism(p, radii, 0, 20);
        Right(top, top.Fillet(At(top, 20), 5, Collapse), -Rounds(p, radii, 5), 14 + 4);
    }

    [Fact]
    public void Corners_of_different_radii_some_not_tight_one_sharp_and_a_re_entrant_one()
    {
        (double X, double Y)[] p = [(0, 0), (60, 0), (60, 25), (25, 25), (25, 60), (0, 60)];
        double[] radii = [2, 9, 1, 1, 2, 0];
        Shape top = Prism(p, radii, 0, 20);
        Right(top, top.Fillet(At(top, 20), 5, Collapse), -Rounds(p, radii, 5));
        Shape pocket = Pocket(p, radii);
        Right(pocket, pocket.Fillet(At(pocket, 5), 5, Collapse), Rounds(p, radii, 5));
    }

    [Theory]
    [InlineData(-1e-6)]
    [InlineData(0)]
    [InlineData(1e-8)]
    [InlineData(2e-7)]
    [InlineData(1e-6)]
    [InlineData(1e-3)]
    public void Either_side_of_the_corners_radius_the_volume_runs_on(double past)
    {
        double[] radii = [3, 3, 3, 3];
        Shape box = Prism(Rectangle(40, 20), radii, 0, 20);
        Shape made = Right(box, box.Fillet(At(box, 20), 3 + past, Collapse), -Rounds(Rectangle(40, 20), radii, 3 + past));
        if (past < 1e-7)
        {
            Assert.Equal(box.Fillet(At(box, 20), 3 + past).Value.Shape.IntegrateVolume().Value, made.IntegrateVolume().Value);
        }
    }

    [Theory]
    [InlineData(9.99999, true)]
    [InlineData(10, false)]
    [InlineData(10.00001, false)]
    [InlineData(11, false)]
    public void Up_to_where_a_walls_round_is_used_up(double radius, bool fits)
    {
        double[] radii = [2, 2, 2, 2];
        Shape box = Prism(Rectangle(40, 20), radii, 0, 20);
        Result<ShapeWithHistory<Shape>> made = box.Fillet(At(box, 20), radius, Collapse);
        Assert.Equal(fits, made.IsSuccess);
        if (fits)
        {
            Right(box, made, -Rounds(Rectangle(40, 20), radii, radius), 18);
            return;
        }
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.Contains("too large", made.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Whichever_edges_are_picked_and_in_whatever_order()
    {
        double[] radii = [2, 2, 2, 2];
        Shape box = Prism(Rectangle(40, 20), radii, 0, 20);
        double change = -Rounds(Rectangle(40, 20), radii, 5);
        Edge[] loop = At(box, 20);
        foreach (Edge one in loop)
        {
            Right(box, box.Fillet([one], 5, Collapse), change, 18);
        }
        var order = new Random(4);
        for (int i = 0; i < 4; i++)
        {
            order.Shuffle(loop);
            Right(box, box.Fillet(loop, 5, Collapse), change, 18);
        }
    }

    [Fact]
    public void A_hole_or_a_post_the_rounds_reach_is_kept()
    {
        // The round over a disk of radius 2 whose middle is 4 from the wall holds 5.596025386922148 of what a round of 6 takes
        double[] radii = [2, 2, 2, 2];
        Shape Pin(double x) => Solid.Cylinder(2, 40, new Frame3D(new Point3D(x, 15, 5), Direction3D.UnitZ)).Value.Shape;
        Edge[] Loop(Shape shape, double z, double x) => At(shape, z, p => Math.Abs(Math.Sqrt((p.X - x) * (p.X - x) + (p.Y - 15) * (p.Y - 15)) - 2) > 1e-6);
        double change = Rounds(Rectangle(40, 30), radii, 6);
        foreach ((double x, double shared) in new[] { (4.0, 5.596025386922148), (9.0, 0) })
        {
            Shape drilled = Prism(Rectangle(40, 30), radii, 0, 20).Cut(Pin(x)).Value.Shape;
            Right(drilled, drilled.Fillet(Loop(drilled, 20, x), 6, Collapse), shared - change);
            Shape posted = Pocket(Rectangle(40, 30), radii).Fuse(Pin(x)).Value.Shape;
            Right(posted, posted.Fillet(Loop(posted, 5, x), 6, Collapse), change - shared);
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(77)]
    public void Every_edge_of_a_top_with_a_hole_in_it(double turned)
    {
        // The rim of a hole, a whole circle with its seam anywhere: r + R on the top, R out of the wall
        double[] radii = [2, 2, 2, 2];
        Shape pin = Solid.Cylinder(4, 40, new Frame3D(new Point3D(20, 20, -5), Direction3D.UnitZ, new Direction3D(Math.Cos(turned * Math.PI / 180), Math.Sin(turned * Math.PI / 180), 0))).Value.Shape;
        double rim = 2 * Math.PI * (9 * 25 * (1 - Math.PI / 4) - 125.0 / 6);
        Shape drilled = Prism(Rectangle(40, 40), radii, 0, 20).Cut(pin).Value.Shape;
        Right(drilled, drilled.Fillet(At(drilled, 20), 5, Collapse), -Rounds(Rectangle(40, 40), radii, 5) - rim, 20);
        Shape posted = Pocket(Rectangle(40, 40), radii).Fuse(pin).Value.Shape;
        Right(posted, posted.Fillet(At(posted, 5), 5, Collapse), Rounds(Rectangle(40, 40), radii, 5) + rim);
    }

    [Fact]
    public void A_lip_too_thin_for_the_rounds_of_its_two_rims_is_refused()
    {
        // 8 thick between corners of 2 outside and 1 inside: rounds of 3 and 4 pass each other nowhere, of 5 and 4 they do
        double[] outer = [2, 2, 2, 2], inner = [1, 1, 1, 1];
        (double X, double Y)[] hole = [(8, 8), (52, 8), (52, 42), (8, 42)];
        Shape tray = Prism(Rectangle(60, 50), outer, 0, 20).Cut(Prism(hole, inner, 8, 40)).Value.Shape;
        bool Inside(Edge e) => e.AllVertices().All(static v => v.Point.X > 7 && v.Point.X < 53 && v.Point.Y > 7 && v.Point.Y < 43);
        Edge[] rims = At(tray, 20);
        EdgeFillet[] Asked(double r) => [.. rims.Select(e => new EdgeFillet(e, Inside(e) ? 4 : r))];
        double kept = 1 - Math.PI / 4;
        double rim = 2 * (42 + 32) * 16 * kept + 2 * Math.PI * (5 * 16 * kept - 64.0 / 6);
        Right(tray, tray.Fillet(Asked(3), Collapse), -Rounds(Rectangle(60, 50), outer, 3) - rim);
        Assert.False(tray.Fillet(Asked(5), Collapse).IsSuccess);
        Assert.False(tray.Fillet(Asked(9), Collapse).IsSuccess);
    }

    [Theory]
    [InlineData(4)]
    [InlineData(2)]
    [InlineData(1)]
    public void A_sharp_bosss_top_with_the_plate_under_it(int edges)
    {
        // The boss's edges are lines between planes, each alone: its walls could take them as well as its top
        double[] radii = [2, 2, 2, 2], none = [0, 0, 0, 0];
        (double X, double Y)[] foot = [(21, 12), (39, 12), (39, 28), (21, 28)];
        Shape part = Prism(Rectangle(60, 40), radii, 0, 30).Fuse(Prism(foot, none, 29, 50)).Value.Shape;
        Edge[] top = At(part, 50, p => edges == 4 || p.Y < 12.1 || (edges == 2 && p.X > 38.9));
        Assert.Equal(edges, top.Length);
        double boss = Rounds(foot, none, 3, edges == 4 ? [] : edges == 2 ? [2, 3] : [1, 2, 3]);
        Right(part, part.Fillet([.. At(part, 30, static p => p.X < 0.6 || p.X > 59.4 || p.Y < 0.6 || p.Y > 39.4), .. top], 3, Collapse), -Rounds(Rectangle(60, 40), radii, 3) - boss);
    }

    [Theory]
    [InlineData(4, 4, 5)]
    [InlineData(6, 6, 11.9)]
    public void A_plates_edge_and_a_bosss_foot_nearer_than_their_rounds(double edge, double foot, double gap)
    {
        // The convex round first, and the foot's on it (decision 88712), as the default does just above r = R: the volume goes on across it
        Result<ShapeWithHistory<Shape>> At1(double r, FilletOptions options, bool inTurn, out double was)
        {
            (double X, double Y)[] inner = [(gap, gap), (60 - gap, gap), (60 - gap, 40 - gap), (gap, 40 - gap)];
            Shape part = Prism(Rectangle(60, 40), [r, r, r, r], 0, 30).Fuse(Prism(inner, [1, 1, 1, 1], 29, 50)).Value.Shape;
            was = part.IntegrateVolume().Value;
            double low = gap - 1e-6;
            bool Foot(Point3D p) => p.X > low && p.X < 60 - low && p.Y > low && p.Y < 40 - low;
            Edge[] rim = At(part, 30, p => !Foot(p));
            return inTurn && part.Fillet(rim, edge, options).Value.Shape is var one ? one.Fillet(At(one, 30, Foot), foot, options)
                : part.Fillet([.. rim.Select(e => new EdgeFillet(e, edge)), .. At(part, 30, Foot).Select(e => new EdgeFillet(e, foot))], options);
        }
        double at = At1(edge * 0.9999, Collapse, false, out double was).Value.Shape.IntegrateVolume().Value - was;
        double steps = At1(edge * 0.9999, Collapse, true, out was).Value.Shape.IntegrateVolume().Value - was;
        double plain = At1(edge * 1.0001, new FilletOptions(), false, out was).Value.Shape.IntegrateVolume().Value - was;
        Assert.Equal(steps, at, 1e-7);
        Assert.Equal(plain, at, 0.03);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_chain_that_ends_at_a_step_flush_with_its_wall(bool both)
    {
        // Half of the block at 18, half at 30: the lower half's round grows the riser past its foot. And the same steps as a pocket's floor
        double[] radii = [2, 2, 2, 2];
        (double X, double Y)[] all = Rectangle(60, 40), left = [(0, 0), (30, 0), (30, 40), (0, 40)], right = [(30, 0), (60, 0), (60, 40), (30, 40)];
        double change = Rounds(left, [2, 0, 0, 2], 4, 1) + (both ? Rounds(right, [0, 2, 2, 0], 4, 3) : 0);
        Shape cut = Prism([(-5, -5), (30, -5), (30, 45), (-5, 45)], [0, 0, 0, 0], 18, 35);
        Shape block = Prism(all, radii, 0, 30).Cut(cut).Value.Shape;
        Edge[] Outer(Shape shape, double z, bool low) => At(shape, z, p => (low ? p.X < 29.9 : p.X > 30.1));
        Right(block, block.Fillet([.. Outer(block, 18, true), .. both ? Outer(block, 30, false) : []], 4, Collapse), -change);

        Shape body = Prism([(-10, -10), (70, -10), (70, 50), (-10, 50)], [0, 0, 0, 0], -10, 30);
        Shape pocket = body.Cut(Prism(all, radii, 0, 40).Cut(Prism([(-5, -5), (30, -5), (30, 45), (-5, 45)], [0, 0, 0, 0], -5, 10)).Value.Shape).Value.Shape;
        Right(pocket, pocket.Fillet([.. Outer(pocket, 10, true), .. both ? Outer(pocket, 0, false) : []], 4, Collapse), change);
    }

    [Theory]
    [InlineData(3, 2, true)]
    [InlineData(3.9, 3.5, true)]
    [InlineData(12, 1, true)]
    [InlineData(12, 4, true)]
    [InlineData(3, 1, false)]
    [InlineData(12, 1, false)]
    public void A_foot_that_meets_the_rounds_end_runs_out_over_it_as_by_default(double high, double foot, bool flush)
    {
        // The front and left edges of the lower half, and the riser's foot over them (decisions 88712 and 95102): the same either side of r = R.
        // A riser wider than the plate has uprights beside the foot that nobody asked for, and they stay
        (Result<ShapeWithHistory<Shape>> Made, double Change) At1(double r, FilletOptions options)
        {
            double[] radii = [r, flush ? r : 0, flush ? r : 0, 0];
            Shape block = flush ? Prism(Rectangle(60, 40), radii, 0, 18 + high).Cut(Prism([(-5, -5), (30, -5), (30, 45), (-5, 45)], [0, 0, 0, 0], 18, 35)).Value.Shape
                : Prism([(0, 0), (31, 0), (31, 40), (0, 40)], radii, 0, 18).Fuse(Prism([(30, -6), (70, -6), (70, 46), (30, 46)], [0, 0, 0, 0], 0, 18 + high)).Value.Shape;
            Edge[] rim = At(block, 18, static p => p.X < 29.9 && p.Y < 39.9), riser = At(block, 18, static p => Math.Abs(p.X - 30) < 1e-6 && p.Y > 0 && p.Y < 40);
            Assert.True(rim.Length == 3 && riser.Length >= 1);
            Result<ShapeWithHistory<Shape>> made = block.Fillet([.. rim.Select(static e => new EdgeFillet(e, 4)), .. riser.Select(e => new EdgeFillet(e, foot))], options);
            return (made, made.IsSuccess ? made.Value.Shape.IntegrateVolume().Value - block.Fillet(rim, 4, options).Value.Shape.IntegrateVolume().Value : 0);
        }
        (Result<ShapeWithHistory<Shape>> tight, double change) = At1(2, Collapse);
        Assert.True(tight.IsSuccess || !flush, tight.Error?.Message);
        if (tight.IsSuccess)
        {
            Assert.Equal(At1(4.0004, new FilletOptions()).Change, change, 1e-4);
            Assert.True(flush || tight.Value.Shape.AllEdges().Any(static e => e.AllVertices().All(static v => Math.Abs(v.Point.X - 30) < 1e-6 && Math.Abs(v.Point.Y - 40) < 1e-6)));
        }
    }

    [Fact]
    public void A_void_behind_a_step_that_the_rounds_end_would_open()
    {
        // A ball 30.5 along, 0.7 in from the riser's foot, reaches back under the lower half by 0.3 and stays clear of the round itself
        double[] radii = [2, 2, 2, 2];
        Shape block = Prism(Rectangle(60, 40), radii, 0, 30).Cut(Prism([(-5, -5), (30, -5), (30, 45), (-5, 45)], [0, 0, 0, 0], 18, 35)).Value.Shape;
        Shape ball = Solid.Sphere(0.4, new Frame3D(new Point3D(30.25, 0.5, 17.5), Direction3D.UnitZ)).Value.Shape;
        Shape hollow = block.Cut(ball).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = hollow.Fillet(At(hollow, 18, static p => p.X < 29.9), 4, Collapse);
        if (made.IsSuccess)
        {
            // What it opens is taken with the rest
            Shape plain = block.Fillet(At(block, 18, static p => p.X < 29.9), 4, Collapse).Value.Shape;
            Assert.Equal(plain.Cut(ball).Value.Shape.IntegrateVolume().Value, made.Value.Shape.IntegrateVolume().Value, 1e-6);
        }
    }

    [Theory]
    [InlineData(5, true)]
    [InlineData(10, false)]
    public void Collapsed_or_refused_whatever_CheckResult_says(double radius, bool fits)
    {
        // The default, told not to check, builds past the bend what no ball leaves; past the walls' room the option refuses
        double[] radii = [2, 2, 2, 2];
        Shape box = Prism(Rectangle(40, 20), radii, 0, 20);
        Result<ShapeWithHistory<Shape>> made = box.Fillet(At(box, 20), radius, Collapse with { CheckResult = false });
        Assert.Equal(fits, made.IsSuccess);
        if (fits)
        {
            Right(box, made, -Rounds(Rectangle(40, 20), radii, radius), 18);
        }
        else
        {
            Assert.Contains("TightCorners.Collapse doesn't build it here", made.Error!.Message, StringComparison.Ordinal);
        }
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    public void A_void_that_almost_touches_a_round_is_kept(double gap)
    {
        // A drum of 1.5 along the front round, its skin the gap below the ball's track
        double[] radii = [2, 2, 2, 2];
        double m = 5 - Math.Sqrt(0.5) * (5 - 1.5 - gap);
        Shape drum = Solid.Cylinder(1.5, 10, new Frame3D(new Point3D(25, m, 30 - m), Direction3D.UnitX)).Value.Shape;
        Shape part = Prism(Rectangle(60, 40), radii, 0, 30).Cut(drum).Value.Shape;
        Right(part, part.Fillet(At(part, 30), 5, Collapse), -Rounds(Rectangle(60, 40), radii, 5));
    }

    [Fact]
    public void Halving_two_parts_apart_ends_within_its_steps_and_never_says_so_wrongly()
    {
        // A drum and a ball inside a round of 5, their skins from 1e-1 to 1e-9 short of it, touching it and past it: along it, askew and across
        Face Curved(Shape shape) => shape.AllFaces().First(static f => new FaceSurfaceAdaptor(f).GetType() != SurfaceKind.Plane);
        Shape round = Curved(Solid.Cylinder(5, 50, new Frame3D(Point3D.Origin, Direction3D.UnitX)).Value.Shape);
        int shown = 0, stopped = 0;
        foreach (double gap in new[] { 1, 0.1, 1e-2, 5e-3, 1e-3, 5e-4, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 1e-9, 0, -1e-9, -1e-6, -1e-3 })
        {
            foreach (double at in new[] { 20, 17.3, 25 })
            {
                double y = (5 - 1.5 - gap) * Math.Cos(0.8), z = (5 - 1.5 - gap) * Math.Sin(0.8);
                Shape ball = Curved(Solid.Sphere(1.5, new Frame3D(new Point3D(at, y, z), Direction3D.UnitZ)).Value.Shape);
                Shape drum = Curved(Solid.Cylinder(1.5, 10, new Frame3D(new Point3D(at, y, z), Direction3D.UnitX)).Value.Shape);
                Shape askew = Curved(Solid.Cylinder(1.5, 10, new Frame3D(new Point3D(at, y, z), new Direction3D(1, 1e-3, 0))).Value.Shape);
                foreach (Shape part in new[] { ball, drum, askew })
                {
                    bool apart = FilletLimits.ShownApart(round, part, 1e-7, out int steps);
                    Assert.InRange(steps, 1, FilletLimits.MostSteps);
                    if (apart)
                    {
                        shown++;
                        Assert.True(gap > 1e-7, $"{gap} apart");
                    }
                    else if (steps == FilletLimits.MostSteps)
                    {
                        stopped++;
                    }
                }
            }
        }
        Assert.True(shown >= 9 && stopped > 0, $"{shown} shown apart, {stopped} stopped at the limit");
    }

    [Fact]
    public void A_drum_across_the_risers_plane_beside_the_rounds_end()
    {
        // The riser gains what's between the ball's arc and the corner, not all that's outside the arc's chord: a drum on the chord is clear
        double[] radii = [2, 2, 2, 2];
        Shape block = Prism(Rectangle(60, 40), radii, 0, 30).Cut(Prism([(-5, -5), (30, -5), (30, 45), (-5, 45)], [0, 0, 0, 0], 18, 35)).Value.Shape;
        Shape drum = Solid.Cylinder(0.3, 2, new Frame3D(new Point3D(29.9, 2.2, 15.8), Direction3D.UnitX)).Value.Shape;
        Shape hollow = block.Cut(drum).Value.Shape;
        Edge[] low = At(hollow, 18, static p => p.X < 29.9);
        // Its axis is 1.8 and 1.8 from the ball's, sqrt 2 times 1.8 = 2.55 out of 4: 1.15 clear of the round
        Right(hollow, hollow.Fillet(low, 4, Collapse), -Rounds([(0, 0), (30, 0), (30, 40), (0, 40)], [2, 0, 0, 2], 4, 1));
    }

    [Fact]
    public void A_round_on_the_wall_under_the_tops()
    {
        // A hole of 5 in the front, its rim rounded by 2 up to just under the top's round of 3; past it, refused
        double[] radii = [2, 2, 2, 2];
        double rim = 2 * Math.PI * (7 * 4 * (1 - Math.PI / 4) - 8.0 / 6);
        foreach (double gap in new[] { 1, 0.01, -0.01 })
        {
            double z = 30 - 3 - 2 - 5 - gap;
            Shape pin = Solid.Cylinder(5, 60, new Frame3D(new Point3D(30, -10, z), Direction3D.UnitY)).Value.Shape;
            Shape part = Prism(Rectangle(60, 40), radii, 0, 30).Cut(pin).Value.Shape;
            Edge front = part.AllEdges().Single(e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && Math.Abs(c.Circle().Radius - 5) < 1e-9 && Math.Abs(c.Circle().Origin.Y) < 1e-9);
            Result<ShapeWithHistory<Shape>> made = part.Fillet([.. At(part, 30).Select(static e => new EdgeFillet(e, 3)), new EdgeFillet(front, 2)], Collapse);
            Assert.Equal(gap > 0, made.IsSuccess);
            if (gap > 0)
            {
                Right(part, made, -Rounds(Rectangle(60, 40), radii, 3) - rim);
            }
        }
    }

    [Fact]
    public void Top_and_bottom_at_once_and_each_with_its_own_radius()
    {
        double[] radii = [2, 2, 2, 2];
        Shape box = Prism(Rectangle(40, 30), radii, 0, 20);
        double Of(double r) => Rounds(Rectangle(40, 30), radii, r);
        Right(box, box.Fillet([.. At(box, 20), .. At(box, 0)], 5, Collapse), -2 * Of(5), 26);
        Right(box, box.Fillet([.. At(box, 20).Select(static e => new EdgeFillet(e, 6)), .. At(box, 0).Select(static e => new EdgeFillet(e, 4))], Collapse), -Of(6) - Of(4), 26);
        Assert.False(box.Fillet([.. At(box, 20), .. At(box, 0)], 10, Collapse).IsSuccess);
    }

    [Fact]
    public void Turned_and_far_away()
    {
        double[] radii = [2, 1, 3, 4.5];
        Shape box = Prism(Rectangle(40, 20), radii, 0, 20);
        int[] loop = [.. box.AllEdges().Select(static (e, i) => (e, i)).Where(x => At(box, 20).Any(t => t.IsSame(x.e))).Select(static x => x.i)];
        double change = -Rounds(Rectangle(40, 20), radii, 5);
        foreach (double far in new[] { 10.0, 1e4, 1e6 })
        {
            Shape moved = box.Moved(Placement.Translation(far, -far / 3, far / 7) * Placement.Rotation(Angle.FromDegrees(37), Angle.FromDegrees(-71), Angle.FromDegrees(13)));
            Edge[] edges = [.. moved.AllEdges()];
            Right(moved, moved.Fillet(loop.Select(i => edges[i]), 5, Collapse), change, 18);
        }
    }

    [Fact]
    public void The_corner_is_tangent_to_the_wall_and_to_the_rounds_beside_it()
    {
        double[] radii = [2, 2, 2, 2];
        Shape box = Prism(Rectangle(40, 20), radii, 0, 20);
        Shape made = box.Fillet(At(box, 20), 5, Collapse).Value.Shape;
        Face[] corners = [.. made.AllFaces().Where(static f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.BSplineSurface)];
        Assert.Equal(4, corners.Length);
        foreach (Face corner in corners)
        {
            Edge[] borders = [.. corner.AllEdges().Where(static e => !Kerf.Engine.Topology.Brep.Tool.Degenerated(e))];
            Assert.Equal(3, borders.Length);
            foreach (Edge border in borders)
            {
                Face other = made.AllFaces().First(f => !f.IsSame(corner) && f.AllEdges().Any(e => e.IsSame(border)));
                Kerf.Engine.Topology.Brep.Tool.Range(border, out double first, out double last);
                for (int i = 1; i < 10; i++)
                {
                    double t = first + (last - first) * i / 10;
                    Assert.True(Normal(corner, border, t).AngleRadiansTo(Normal(other, border, t)) < 1e-8);
                }
            }
        }

        static Vector3D Normal(Face face, Edge edge, double t)
        {
            Point2D uv = Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(edge, face, out _, out _)!.Value(t);
            new FaceSurfaceAdaptor(face).D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            return face.Orientation == Orientation.Reversed ? normal.Reversed() : normal;
        }
    }

    [Fact]
    public void The_history_says_what_became_of_each_part()
    {
        Shape box = Prism(Rectangle(40, 20), [2, 2, 2, 2], 0, 20);
        ShapeWithHistory<Shape> made = box.Fillet(At(box, 20), 5, Collapse).Value;
        foreach (Edge edge in At(box, 20))
        {
            Assert.Single(made.History.Generated(edge), static s => s.Type == ShapeKind.Face);
            Assert.True(made.History.IsRemoved(edge));
        }
        Face bottom = box.AllFaces().Single(static f => f.AllVertices().All(static v => Math.Abs(v.Point.Z) < 1e-9));
        Assert.Contains(made.Shape.AllFaces(), f => f.IsSame(bottom));
        Assert.All(box.AllFaces().Where(f => !f.IsSame(bottom)), f => Assert.Single(made.History.Modified(f)));
    }

    [Fact]
    public void By_default_its_refused_saying_that_the_option_builds_it_where_it_does()
    {
        Shape box = Prism(Rectangle(40, 20), [2, 2, 2, 2], 0, 20);
        Result<ShapeWithHistory<Shape>> refused = box.Fillet(At(box, 20), 5);
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Error!.Code);
        Assert.Contains("the most that fits is 2", refused.Error.Message, StringComparison.Ordinal);
        Assert.Contains("TightCorners set to Collapse", refused.Error.Message, StringComparison.Ordinal);

        // Not where it wouldn't
        Result<ShapeWithHistory<Shape>> wide = box.Fillet(At(box, 20), 12);
        Assert.False(wide.IsSuccess);
        Assert.DoesNotContain("Collapse", wide.Error!.Message, StringComparison.Ordinal);

        // And the bound is the default's
        Assert.Equal(2, box.FilletRadiusBound(At(box, 20)).Value!.Value.Value, 1e-9);
    }

    [Fact]
    public void Below_every_corner_the_option_changes_nothing()
    {
        Shape box = Prism(Rectangle(40, 20), [2, 3, 2, 3], 0, 20);
        Shape on = box.Fillet(At(box, 20), 1.9, Collapse).Value.Shape, off = box.Fillet(At(box, 20), 1.9).Value.Shape;
        Assert.Equal(off.IntegrateVolume().Value, on.IntegrateVolume().Value);
        Assert.Equal(off.AllEdges().Length, on.AllEdges().Length);
    }

    [Fact]
    public void A_radius_law_the_default_builds_is_the_same_with_the_option()
    {
        // A law's radius over the corner's arc is what counts there, not its largest: the default builds it
        Shape box = Prism(Rectangle(60, 40), [2, 2, 2, 2], 0, 30);
        foreach (RadiusLaw law in new[] { RadiusLaw.TaperToFit(5), RadiusLaw.Linear(1.9, 1.9) })
        {
            EdgeFillet[] asked = [EdgeFillet.Along(At(box, 30)[0], law)];
            Shape off = box.Fillet(asked).Value.Shape, on = box.Fillet(asked, Collapse).Value.Shape;
            Assert.Equal(off.IntegrateVolume().Value, on.IntegrateVolume().Value);
            Assert.Equal(off.AllFaces().Length, on.AllFaces().Length);
        }
    }

    [Theory]
    [InlineData("upright", "another of the edges asked for")]
    [InlineData("low", "uses up the whole width of a face")]
    [InlineData("hole", "in the way")]
    [InlineData("one", "chain ends at the tight corner")]
    public void What_isnt_built_is_refused_saying_why(string kind, string why)
    {
        double[] radii = [2, 2, 2, kind is "upright" ? 0 : 2];
        Shape box = Prism(kind == "one" ? [(0, 0), (40, 0), (40, 20), (0, 20)] : Rectangle(40, 20), radii, 0, kind == "low" ? 4 : 20);
        double z = kind == "low" ? 4 : 20;
        IEnumerable<EdgeFillet> asked = At(box, z).Select(static e => new EdgeFillet(e, 5));
        switch (kind)
        {
            case "upright":
                asked = asked.Append(new EdgeFillet(box.AllEdges().First(static e => e.AllVertices().All(static v => v.Point.X < 1e-9 && v.Point.Y > 20 - 1e-9)), 5));
                break;
            case "hole":
                // A hollow under the top, within the round, which only touches nothing: a void the round would open
                box = box.Cut(Solid.Sphere(0.6, new Frame3D(new Point3D(20, 1.5, 18.5), Direction3D.UnitZ)).Value.Shape).Value.Shape;
                asked = At(box, z).Select(static e => new EdgeFillet(e, 5));
                break;
            case "one":
                // The front cut off square through the end of a corner's arc
                box = box.Cut(Prism([(-1, -1), (2, -1), (2, 21), (-1, 21)], [0, 0, 0, 0], -1, 21)).Value.Shape;
                box = box.Cut(Prism([(37, 1), (50, 1), (50, 30), (37, 30)], [0, 0, 0, 0], -1, 21)).Value.Shape;
                asked = At(box, z, static p => p.Y < 1).Select(static e => new EdgeFillet(e, 5));
                break;
        }
        Result<ShapeWithHistory<Shape>> made = box.Fillet(asked, Collapse);
        Assert.False(made.IsSuccess);
        Assert.Contains(made.Diagnostics, d => d.Message.Contains(why, StringComparison.Ordinal));
    }

    [Theory]
    [InlineData(3, false, true)]
    [InlineData(3, true, false)]
    [InlineData(0.3, false, false)]
    public void A_collapsed_round_that_runs_on_over_a_sharp_join_says_so(double degrees, bool all, bool said)
    {
        // The far side of a plate asked for: the chain goes round by the tight corners, and on over two bends to the edge between them
        double down = 15 * Math.Tan(degrees * Math.PI / 180);
        (double X, double Y)[] p = [(0, 0), (15, -down), (25, -down), (40, 0), (40, 30), (0, 30)];
        double[] r = [2, 0, 0, 2, 2, 2];
        Shape plate = Prism(p, r, 0, 12);
        Result<ShapeWithHistory<Shape>> made = plate.Fillet(At(plate, 12, all ? null : static q => q.Y > 29.9), 5, Collapse);
        Right(plate, made, -Rounds(p, r, 5));
        Assert.Equal(said ? ["fillet.runs-on"] : [], made.Diagnostics.Select(static d => d.Code.ToString()));
    }
}
