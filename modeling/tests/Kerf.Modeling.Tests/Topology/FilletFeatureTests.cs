using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Fillets and chamfers that reach what stands on a face beside their edges or is sunk in it (GitHub issue 219; kernel decisions 86101
/// to 86110). The issue: every edge round a flat top rounded, with a pin on the top nearer the edge than the radius, gave a valid
/// part without the pin. A pocket or a hole goes with convex edges and a post with concave ones, and each volume here is held to
/// one worked out apart from Kerf: the rim's by the layers of the section, the feature's by columns. Material standing in the way of a convex
/// edge has no such answer, and fails with the size that keeps clear of it.
/// </summary>
public class FilletFeatureTests
{
    private static readonly Part Block = new Box(30, 20, 10);

    private static Part Cylinder(double radius, double bottom, double top, double x, double y) =>
        (Part)(Placement.Translation(x, y, (bottom + top) / 2) * new Cylinder(radius, top - bottom));

    private static Part Cube(double w, double d, double bottom, double top, double x = 0, double y = 0) =>
        (Part)(Placement.Translation(x, y, (bottom + top) / 2) * new Box(w, d, top - bottom));

    // A cylinder along x at height z
    private static Part Along(double radius, double from, double to, double z) =>
        (Part)(Placement.FromFrame(Frame3D.At(new Point3D((from + to) / 2, 0, z), new Direction3D(0, 1, 0), new Direction3D(1, 0, 0))) * new Cylinder(radius, to - from));

    private static Part Turned(double angle, Part part) =>
        (Part)(Placement.FromFrame(Frame3D.At(new Point3D(0, 0, 0), new Direction3D(Math.Cos(angle), Math.Sin(angle), 0), new Direction3D(0, 0, 1))) * part);

    private static Part Fused(Part a, params Part[] others) => others.Aggregate(a, static (p, q) => p.Add(q).Value);

    private static Part Less(Part a, params Part[] others) => others.Aggregate(a, static (p, q) => (Part)(p - q));

    // The straight edges round a w by d rectangle at height z
    private static List<Edge> Rim(Part part, double z = 5, double w = 30, double d = 20) =>
        [.. part.Edges().Where(e => Flat(e, z) && e.PositionAt(0.5) is var m && (Math.Abs(Math.Abs(m.X) - w / 2) < 1e-6 || Math.Abs(Math.Abs(m.Y) - d / 2) < 1e-6))];

    private static List<Edge> Circle(Part part, double z, double radius) =>
        [.. part.Edges().Where(e => Flat(e, z) && Math.Abs(e.Length - 2 * Math.PI * radius) < 1e-6)];

    private static bool Flat(Edge e, double z) => new[] { 0, 0.3, 0.5, 1 }.All(t => Math.Abs(e.PositionAt(t).Z - z) < 1e-6);

    // How far below the face the blend is at a distance u from the wall
    private static double Below(bool round, double size, double u) =>
        u >= size ? 0 : round ? size - Math.Sqrt(size * size - (size - u) * (size - u)) : size - u;

    // What the blend of all four edges takes from under a w by d top (or puts in a floor's corners): layers inset by the section
    private static double Taken(bool round, double size, double w, double d)
    {
        double one = round ? size * size * (1 - Math.PI / 4) : size * size / 2;
        double two = round ? size * size * size * (5.0 / 3 - Math.PI / 2) : size * size * size / 3;
        return 2 * (w + d) * one - 4 * two;
    }

    // The integral over a disc of a height that depends on the distance from the wall, the disc's middle at distance at from it
    private static double OverDisc(double radius, double at, Func<double, double> height)
    {
        const int n = 100_000;
        double sum = 0;
        for (int i = 0; i < n; i++)
        {
            // By angle, so that the chord's ends are as smooth as its middle
            double a = Math.PI * (i + 0.5) / n, s = Math.Sin(a);
            sum += 2 * radius * radius * s * s * height(at - radius * Math.Cos(a));
        }
        return sum * Math.PI / n;
    }

    private static Result<Part> Blend(bool round, Part part, IReadOnlyList<Edge> edges, double size) =>
        round ? Fillet(part, edges, size) : Chamfer(part, edges, size);

    private static void Right(double volume, Result<Part> made)
    {
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(volume, made.Value.Volume, 2e-7 * volume);
    }

    private static Diagnostic Refused<T>(Result<T> made, double? clear = null)
    {
        Assert.False(made.IsSuccess);
        Diagnostic reaches = Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.ReachesFeature);
        Assert.Contains("reaches a feature", made.Error!.Message, StringComparison.Ordinal);
        if (clear is { } fits)
        {
            Assert.True(reaches.TryGetValue(DiagnosticValue.Limit, out double limit));
            Assert.Equal(fits, limit, 1e-9);
        }
        return reaches;
    }

    [Theory]
    [InlineData(true, 3, 0.2)]
    [InlineData(true, 4, 0.2)]
    [InlineData(true, 3, 1)]
    [InlineData(true, 4, 1)]
    [InlineData(false, 3, 0.2)]
    [InlineData(false, 4, 0.2)]
    [InlineData(false, 3, 1)]
    [InlineData(false, 4, 1)]
    [InlineData(true, 2, 0.2)]
    [InlineData(false, 2, 1)]
    public void A_pin_the_whole_rims_blend_reaches_is_refused_with_the_size_that_keeps_clear(bool round, double size, double radius)
    {
        // The issue's part: the pin was gone from a valid result
        Part part = Fused(Block, Cylinder(radius, 5, 7, -13, 1.3));
        double clear = 2 - radius;
        Refused(Blend(round, part, Rim(part), size), clear);
        Right(6000 - Taken(round, clear - 0.01, 30, 20) + 2 * Math.PI * radius * radius, Blend(round, part, Rim(part), clear - 0.01));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_pin_clear_of_the_blend_stands_as_it_did(bool round)
    {
        Part part = Fused(Block, Cylinder(0.5, 5, 7, -11, 0), Cylinder(1, 5, 8, 4, 2));
        Right(6000 - Taken(round, 3, 30, 20) + 0.5 * Math.PI + 3 * Math.PI, Blend(round, part, Rim(part), 3));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Of_several_pins_the_nearest_gives_the_size(bool round)
    {
        Part part = Fused(Block, Cylinder(0.5, 5, 7, -12, 0), Cylinder(0.5, 5, 7, 13, 2), Cylinder(1, 5, 8, 0, 0));
        Refused(Blend(round, part, Rim(part), 4), 1.5);
    }

    [Theory]
    [InlineData(true, 0.5, 1.5)]
    [InlineData(true, 0.5, 2)]
    [InlineData(true, 0.5, 2.5)]
    [InlineData(true, 0.5, 3)]
    [InlineData(true, 0.2, 4)]
    [InlineData(false, 0.5, 1.5)]
    [InlineData(false, 0.5, 2)]
    [InlineData(false, 0.5, 2.5)]
    [InlineData(false, 0.5, 3)]
    [InlineData(false, 0.2, 4)]
    public void A_hole_through_the_part_is_drilled_through_the_blend(bool round, double radius, double size)
    {
        // Touched by the blend's border, half in it, touched from inside, and wholly in it
        Part part = Less(Block, Cylinder(radius, -9, 9, -13, 0));
        Right(6000 - Taken(round, size, 30, 20) - OverDisc(radius, 2, u => 10 - Below(round, size, u)), Blend(round, part, Rim(part), size));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Several_pockets_are_each_cut_as_deep_as_they_were(bool round)
    {
        // Bottoms at 2, 0 and, shallower than the blend there in part, 4.7; and one far from it
        Part part = Less(Block, Cylinder(0.5, 2, 9, -13, 0), Cylinder(0.4, 0, 9, 13.5, 3), Cylinder(0.5, 4.7, 9, 13, -4), Cylinder(1, 1, 9, 0, 0));
        double holes = OverDisc(0.5, 2, u => 3 - Below(round, 3, u)) + OverDisc(0.4, 1.5, u => 5 - Below(round, 3, u))
                       + OverDisc(0.5, 2, u => Math.Max(0, 0.3 - Below(round, 3, u))) + 4 * Math.PI;
        Right(6000 - Taken(round, 3, 30, 20) - holes, Blend(round, part, Rim(part), 3));
    }

    [Fact]
    public void A_pocket_and_a_pin_are_told_apart()
    {
        Part pocketed = Less(Block, Cylinder(0.5, 0, 9, -13, 0));
        Part far = Fused(pocketed, Cylinder(1, 5, 8, 0, 0)), near = Fused(pocketed, Cylinder(0.5, 5, 8, 13, 0));
        double rounded = 6000 - Taken(true, 3, 30, 20) - OverDisc(0.5, 2, static u => 5 - Below(true, 3, u));
        Right(rounded + 3 * Math.PI, Fillet(far, Rim(far), 3));
        Diagnostic reaches = Refused(Fillet(near, Rim(near), 3), 1.5);
        Assert.Contains("standing on it", reaches.Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_tube_over_a_hole_is_neither_cut_nor_dropped(bool round)
    {
        Part part = Less(Fused(Block, Cylinder(1, 5, 8, -13, 0)), Cylinder(0.5, -9, 9, -13, 0));
        Refused(Blend(round, part, Rim(part), 3), 1);
    }

    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    public void A_pocket_whose_wall_the_rounds_contact_touches_is_kept_on_a_disc(double size)
    {
        // A square pocket 0.4 wide and deep, 0.2 of it inside the round's contact circle: the round's own cut left it filled in
        const double r = 12, h = 10;
        Part disc = new Cylinder(r, h), part = Less(disc, Cube(0.4, 0.4, 4.8, 5.2, r - size + 0.2));
        double a = size * size * (1 - Math.PI / 4), b = size * size * size * (5.0 / 3 - Math.PI / 2);
        double turned = Math.PI * r * r * h - Math.PI * (2 * r * a - b);
        const int n = 1500;
        double pocket = 0, cell = 0.4 / n;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double x = r - size + (i + 0.5) * cell, y = -0.2 + (j + 0.5) * cell;
                pocket += Math.Max(0, 0.2 - Below(true, size, r - Math.Sqrt(x * x + y * y))) * cell * cell;
            }
        }
        Right(turned - pocket, Fillet(part, Circle(part, 5, r), size));
    }

    [Theory]
    [InlineData(true, 1.5)]
    [InlineData(true, 2.5)]
    [InlineData(false, 1.5)]
    [InlineData(false, 2.5)]
    public void A_hole_in_a_round_side_is_drilled_through_its_rims_blend(bool round, double size)
    {
        // Across a disc 12 high, 1.5 under its top, away from its seam
        const double r = 12, h = 12, radius = 0.5;
        Part part = Less(new Cylinder(r, h), Turned(0.6, Along(radius, -14, 14, 4.5)));
        double one = round ? size * size * (1 - Math.PI / 4) : size * size / 2;
        double two = round ? size * size * size * (5.0 / 3 - Math.PI / 2) : size * size * size / 3;
        const int n = 1500;
        double hole = 0, cell = 2 * radius / n;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double y = -radius + (i + 0.5) * cell, z = -radius + (j + 0.5) * cell;
                if (y * y + z * z < radius * radius)
                {
                    double at = r - Below(round, size, 6 - 4.5 - z);
                    hole += 2 * Math.Sqrt(at * at - y * y) * cell * cell;
                }
            }
        }
        double volume = Math.PI * r * r * h - 2 * Math.PI * (2 * r * one - two) - hole;
        Result<Part> made = Blend(round, part, [.. Circle(part, 6, r), .. Circle(part, -6, r)], size);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.True(made.Value.IsValid);

        // The sum over squares is good to the squares on the drill's edge
        Assert.Equal(volume, made.Value.Volume, 2e-3);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_pin_on_a_round_side_is_never_dropped(bool round)
    {
        // On the seam, where its foot is no hole in the side, and off it
        foreach (double turn in new[] { 0.0, 0.6 })
        {
            Part part = Fused(new Cylinder(12, 12), Turned(turn, Along(0.5, 11, 14, 4.5)));
            Refused(Blend(round, part, [.. Circle(part, 6, 12), .. Circle(part, -6, 12)], 2.5));
        }
    }

    [Theory]
    [InlineData(true, 1)]
    [InlineData(true, 2)]
    [InlineData(true, 3)]
    [InlineData(false, 1)]
    [InlineData(false, 2)]
    [InlineData(false, 3)]
    public void A_post_on_a_floor_stands_in_the_floors_own_round(bool round, double size)
    {
        // A tray 26 by 16 inside and 8 deep, its floor's edges rounded: the post beside the wall is buried as deep as the round is there
        Part tray = Less(Block, Cube(26, 16, -3, 9)), part = Fused(tray, Cylinder(0.5, -3, 2, -11.8, 0));
        double volume = 6000 - 26 * 16 * 8 + Taken(round, size, 26, 16) + OverDisc(0.5, 1.2, u => 5 - Below(round, size, u));
        Right(volume, Blend(round, part, Rim(part, -3, 26, 16), size));
    }

    [Fact]
    public void A_hole_in_a_floor_that_its_round_would_cover_is_refused()
    {
        Part part = Less(Block, Cube(26, 16, -3, 9), Cylinder(0.5, -9, 0, -11.8, 0));
        Refused(Fillet(part, Rim(part, -3, 26, 16), 2), 0.7);
        Refused(Chamfer(part, Rim(part, -3, 26, 16), 2), 0.7);
    }

    [Fact]
    public void Every_kind_of_blend_in_the_kernel_is_held_to_the_features()
    {
        Part pinned = Fused(Block, Cylinder(0.5, 5, 7, -13, 0)), drilled = Less(Block, Cylinder(0.5, -9, 9, -13, 0));
        Func<Part, Result<ShapeWithHistory<Shape>>>[] kinds =
        [
            static p => p.Shape.Fillet(Rim(p).Select(static e => new EdgeFillet(e, 3) { EndRadius = 3.0000001 })),
            static p => p.Shape.Chamfer(Rim(p).Select(e => EdgeChamfer.Distances(e, 3, 2, Top(p)))),
            static p => p.Shape.Chamfer(Rim(p).Select(static e => EdgeChamfer.Symmetric(e, 2)), new ChamferOptions { Mode = ChamferMode.ConstantThroat }),
            static p => p.Shape.Chamfer(Rim(p).Select(static e => EdgeChamfer.Symmetric(e, 3)), new ChamferOptions { Mode = ChamferMode.RollingBall }),
        ];
        foreach (Func<Part, Result<ShapeWithHistory<Shape>>> blend in kinds)
        {
            if (blend == kinds[0])
            {
                // A radius that varies has no one size to keep under: it says the scale at which it fits (kernel decision 81119)
                Diagnostic large = blend(pinned).Error!;
                Assert.Equal(FilletDiagnostics.TooLarge, large.Code);
                Assert.True(large.TryGetValue("scale", out double scale));
                Assert.InRange(scale, 0.4, 0.6);
            }
            else
            {
                Refused(blend(pinned));
            }

            // The hole's volume is what the same blend without it has over the hole
            Result<ShapeWithHistory<Shape>> made = blend(drilled), plain = blend(Block);
            Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
            Assert.True(made.Value.Shape.IsValid);
            double cut = plain.Value.Shape.Volume - made.Value.Shape.Volume;
            Assert.InRange(cut, Math.PI / 4 * 7, Math.PI / 4 * 10);
        }

        static Face Top(Part p) => p.Faces().Where(static f => Math.Abs(f.Center().Z - 5) < 1e-6).MaxBy(static f => f.Area)!;
    }

    [Fact]
    public void The_history_follows_what_was_put_back()
    {
        Part part = Less(Block, Cylinder(0.5, -9, 9, -13, 0));
        ShapeWithHistory<Shape> made = part.Shape.Fillet(Rim(part).Select(static e => new EdgeFillet(e, 3))).Value;
        Face[] faces = [.. made.Shape.Faces()];
        foreach (Face face in part.Faces())
        {
            // Every face is still there, the hole's wall and the top with its hole gone from it too
            IReadOnlyList<Shape> now = made.History.Modified(face);
            Assert.False(made.History.IsRemoved(face));
            Assert.True(In(face) || now.Any(In), $"{face.GeometryKind} at {face.Center()}");
        }
        foreach (Edge edge in Rim(part))
        {
            Assert.Contains(made.History.Generated(edge), In);
        }

        bool In(Shape shape) => faces.Any(f => f.IsSame(shape));
    }

    // A half-round rib of a radius along y, or a ball whose poles are along y, lying on height z: neither has a vertex off its foot
    private static Part Lying(Part along, double x, double y, double z) =>
        (Part)(Placement.FromFrame(Frame3D.At(new Point3D(x, y, z), new Direction3D(1, 0, 0), new Direction3D(0, 1, 0))) * along);

    [Theory]
    [InlineData(true, 1)]
    [InlineData(true, 1.5)]
    [InlineData(true, 2)]
    [InlineData(true, 3)]
    [InlineData(false, 1)]
    [InlineData(false, 1.5)]
    [InlineData(false, 2)]
    [InlineData(false, 3)]
    public void What_has_no_corner_off_its_foot_is_missed_too(bool round, double size)
    {
        // The issue's box, one corner rounded 5, with a rib 0.4 wide or a dome 0.8 wide in the pin's place, their middles 1 from the edge
        Part box = new Box(20, 15, 10);
        box = Fillet(box, [box.Edges().Where(static e => Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 9).MaxBy(static e => e.Center().X + e.Center().Y)!], 5).Value;
        foreach ((Part on, double half) in new[] { (Lying(new Cylinder(0.2, 3), -9, 0, 5), 0.2), (Lying(new Sphere(0.4), -9, 0, 5), 0.4) })
        {
            Part part = Fused(box, on);
            List<Edge> rim = [.. part.Edges().Where(static e => Flat(e, 5) && e.Length > 4)];
            Refused(Blend(round, part, rim, size), 1 - half);
        }
    }

    [Fact]
    public void The_largest_size_stops_at_a_rib()
    {
        Part part = Fused(Block, Lying(new Cylinder(0.2, 3), -14, 0, 5));
        Assert.InRange(part.FindMaximumFilletRadius(Rim(part)).Value, 0.79, 1);
        Assert.InRange(part.FindMaximumChamferDistance(Rim(part)).Value, 0.79, 1);
    }

    [Theory]
    [InlineData(true, 1)]
    [InlineData(true, 2)]
    [InlineData(true, 3)]
    [InlineData(false, 1)]
    [InlineData(false, 2)]
    [InlineData(false, 3)]
    public void A_ball_shaped_dimple_is_sunk_in_the_blend(bool round, double size)
    {
        // A half ball of radius 0.6 sunk 1.5 from the edge: half in the blend, or nearly all
        Part part = Less(Block, Lying(new Sphere(0.6), -13.5, 0, 5));
        const int n = 1500;
        double hollow = 0, cell = 1.2 / n;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double x = -0.6 + (i + 0.5) * cell, y = -0.6 + (j + 0.5) * cell, deep = 0.36 - x * x - y * y;
                hollow += deep <= 0 ? 0 : Math.Max(0, Math.Sqrt(deep) - Below(round, size, 1.5 + x)) * cell * cell;
            }
        }
        Right(6000 - Taken(round, size, 30, 20) - hollow, Blend(round, part, Rim(part), size));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_pin_with_a_rounded_foot_is_never_dropped_from_a_round_side(bool round)
    {
        // Across the side's seam, where its foot is no hole in the side and runs smoothly off it, and away from the seam
        foreach (double turn in new[] { 0.0, 0.6 })
        {
            Part part = Fused(new Cylinder(12, 12), Turned(turn, Along(0.5, 10, 14, 4)));
            List<Edge> foot = [.. part.Edges().Where(static e => e.GeometryKind != GeometryKind.Line && Math.Abs(e.PositionAt(0.3).Z) < 5.9 && Radius(e.PositionAt(0.3)) < 12.1)];
            part = Fillet(part, foot, 0.2).Value;
            foreach (double size in new[] { 2.5, 2.8, 3 })
            {
                // By this check, or by the algorithm itself, which can't follow some of the chamfers up the foot
                Assert.False(Blend(round, part, Circle(part, 6, 12), size).IsSuccess);
            }
        }

        static double Radius(Point3D p) => Math.Sqrt(p.X * p.X + p.Y * p.Y);
    }

    [Theory]
    [InlineData(1.5)]
    [InlineData(2)]
    public void A_chamfer_doesnt_climb_a_rounded_foot(double size)
    {
        // It ran up the foot's round and left up to 2.47 of its own cut undone, valid. A pin whose own top is chamfered too isn't
        // a feature that can be taken off, and is refused as well
        Part part = Fused(Block, Cylinder(1, 5, 8, -12.6, 0));
        part = Fillet(part, Circle(part, 5, 1), 0.3).Value;
        Refused(Chamfer(part, Rim(part), size), 1.1);
        Refused(part.Shape.Chamfer([.. Rim(part).Select(e => EdgeChamfer.Symmetric(e, size)), .. Circle(part, 8, 1).Select(static e => EdgeChamfer.Symmetric(e, 0.1))]));
        Assert.True(Chamfer(part, Rim(part), 1).IsSuccess);
    }

    [Theory]
    [InlineData(true, 0.499)]
    [InlineData(true, 1)]
    [InlineData(true, 3.2)]
    public void A_round_can_rest_against_a_boss_past_the_clear_size(bool round, double size)
    {
        // A boss of radius 3 whose foot is 0.5 from the edge. A ball that can't pass between it and the wall under the top rolls against its
        // foot: on the line from the edge to the boss's middle the round is the ball's arc through the foot, touching the wall
        Part part = Fused(Block, Cylinder(3, 5, 8, -11.5, 0));
        Result<Part> made = Blend(round, part, Rim(part), size);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.True(made.Value.IsValid);
        double across = Math.Min(0.5, size), low = 5 - Math.Sqrt(size * size - (size - across) * (size - across));
        foreach (double x in new[] { 0.1, 0.3, 0.45 }.Select(f => f * across / 0.5))
        {
            double surface = low + Math.Sqrt(size * size - (size - x) * (size - x));
            Assert.True(made.Value.IsInside(new Point3D(-15 + x, 0, surface - 1e-3)));
            Assert.False(made.Value.IsInside(new Point3D(-15 + x, 0, surface + 1e-3)));
        }

        // The boss is whole above the top and the part under it untouched
        Assert.Equal(8, made.Value.Bounds().Value.Maximum.Z, 1e-6);
        Assert.Equal(27 * Math.PI, ((Part)(made.Value & Cube(8, 8, 5, 9, -11.5))).Volume, 1e-3);
        Diagnostic reaches = Refused(Fillet(part, Rim(part), 4.5), 0.5);
        Assert.Contains("one above that may still build", reaches.Message, StringComparison.Ordinal);
        Refused(Chamfer(part, Rim(part), 3.2), 0.5);
    }

    [Theory]
    [InlineData(true, 1)]
    [InlineData(true, 2)]
    [InlineData(true, 3)]
    [InlineData(false, 1)]
    [InlineData(false, 2)]
    [InlineData(false, 3)]
    public void A_hollow_beside_a_convex_edge_goes_on_when_a_concave_one_is_blended_too(bool round, double size)
    {
        // An L's top edges with the upright one in its notch, and a dimple 0.2 deep, 0.9 to 1.5 from the outer edge: partly in the blend,
        // or gone with it. What it leaves is the depth it has left
        Part el = Less(Block, Cube(12, 8, -9, 9, 10, 7)), part = Less(el, Cylinder(0.3, 4.8, 9, -13.8, 0));
        Result<Part> plain = Blend(round, el, Mixed(el), size), made = Blend(round, part, Mixed(part), size);
        double left = OverDisc(0.3, 1.2, u => Math.Max(0, 0.2 - Below(round, size, u)));
        Right(plain.Value.Volume - left, made);

        static List<Edge> Mixed(Part p) => [.. p.Edges().Where(static e => (Flat(e, 5) && e.GeometryKind == GeometryKind.Line)
            || (Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 9 && Math.Abs(e.Center().X - 4) < 1e-6 && Math.Abs(e.Center().Y - 3) < 1e-6))];
    }

    [Theory]
    [InlineData(true, 1)]
    [InlineData(true, 2)]
    [InlineData(true, 3)]
    [InlineData(false, 1)]
    [InlineData(false, 2)]
    [InlineData(false, 3)]
    public void A_post_in_a_pocket_stands_in_the_fill_of_its_floors_edge(bool round, double size)
    {
        // A pocket 8 across and 6 deep, its floor's edge filled, with a post 1 across and 5 high 0.5 from its wall: the pocket's fill
        // by Pappus, and the post's own height where it stands above that
        Part part = Fused(Less(Block, Cylinder(4, -1, 9, 0, 0)), Cylinder(0.5, -1, 4, 3, 0));
        double fill = Math.PI * (round ? 2 * 4 * size * size * (1 - Math.PI / 4) - size * size * size * (5.0 / 3 - Math.PI / 2) : 4 * size * size - size * size * size / 3);
        const int n = 2000;
        double post = 0, cell = 1.0 / n;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double x = -0.5 + (i + 0.5) * cell, y = -0.5 + (j + 0.5) * cell;
                post += x * x + y * y > 0.25 ? 0 : (5 - Below(round, size, 4 - Math.Sqrt((3 + x) * (3 + x) + y * y))) * cell * cell;
            }
        }
        Result<Part> made = Blend(round, part, Circle(part, -1, 4), size);
        Right(6000 - 96 * Math.PI + fill + post, made);
        Assert.False(made.Value.IsInside(new Point3D(0, 0, 0)));
        Assert.True(made.Value.IsInside(new Point3D(3, 0, 3.9)));
    }

    [Fact]
    public void An_angled_chamfer_names_the_feature_first()
    {
        Part part = Fused(Block, Cylinder(0.5, 5, 7, -13, 0));
        Face top = part.Faces().Where(static f => Math.Abs(f.Center().Z - 5) < 0.01).MaxBy(static f => f.Area)!;
        Refused(Chamfer(part, Rim(part), 3, Angle.FromDegrees(35), top));
        Refused(Chamfer(part, Rim(part), 3, 2, top));
    }

    [Fact]
    public void A_dimple_the_rounds_ball_rested_on_is_cut_from_the_plain_round()
    {
        // At the arc of a rounded corner the ball came to rest on the dimple's corner, 0.0025 of the round left undone
        Part box = Fillet(Block, [Block.Edges().Where(static e => Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 9).MaxBy(static e => e.Center().X + e.Center().Y)!], 6).Value;
        double at = (6 - 4.2) * Math.Sqrt(0.5);
        Part part = Less(box, Cube(0.4, 0.4, 4.8, 5.2, 9 + at, 4 + at));
        static List<Edge> Rim(Part p) => [.. p.Edges().Where(static e => Flat(e, 5) && e.Length > 4)];

        // The dimple's corner is 0.08 inside the round's border, where the round is 0.0008 deep at most
        double left = Fillet(box, Rim(box), 4).Value.Volume - Fillet(part, Rim(part), 4).Value.Volume;
        Assert.InRange(left, 0.032 - 3e-5, 0.032);
    }

    [Fact]
    public void The_largest_size_keeps_the_pin()
    {
        Part part = Fused(Block, Cylinder(0.5, 5, 7, -13, 0));
        double largest = part.FindMaximumFilletRadius(Rim(part)).Value;
        Part made = Fillet(part, Rim(part), largest).Value;
        Assert.InRange(largest, 1.45, 2);
        Assert.Equal(7, made.Bounds().Value.Maximum.Z, 1e-6);
    }

    // What stands across a cylinder's seam has no foot of its own to take it off by, so it's only looked for in the part about to be given.
    // With a hole beside it that part was built again, by a path that gave it without a look (review 2)
    [Theory]
    [InlineData(true, 2, false)]
    [InlineData(true, 2.5, false)]
    [InlineData(false, 2.5, false)]
    [InlineData(true, 2, true)]
    [InlineData(true, 2.5, true)]
    [InlineData(true, 3, true)]
    [InlineData(false, 2, true)]
    [InlineData(false, 2.5, true)]
    [InlineData(false, 3, true)]
    public void A_dome_across_the_seam_is_never_dropped_whichever_way_the_part_was_made(bool round, double size, bool hole)
    {
        Part part = Fused(new Cylinder(12, 10), (Part)(Placement.Translation(12, 0, 3.5) * new Sphere(0.4)));
        if (hole)
        {
            part = Less(part, (Part)(Placement.FromFrame(Frame3D.At(new Point3D(0, 12, 2.8), new Direction3D(0, 1, 0), new Direction3D(0, 0, 1))) * new Cylinder(0.7, 3)));
        }
        Result<Part> made = Blend(round, part, Circle(part, 5, 12), size);
        if (made.IsSuccess)
        {
            Assert.Equal(12.4, made.Value.Bounds().Value.Maximum.X, 1e-3);
        }
        else
        {
            Refused(made);
        }
    }

    // Two pins that run into each other: the ball at rest against one didn't end where it began against the other, and the solid, open there
    // under a vertex 0.3 wide, took points up to 0.66 over the top for its own (review 2)
    [Theory]
    [InlineData(1.2, 2.5)]
    [InlineData(1.8, 2.4)]
    [InlineData(1.95, 2.7)]
    public void A_round_against_two_pins_never_fills_between_them(double apart, double size)
    {
        Part part = Fused(Block, Cylinder(1, 4, 7, -12.2, -apart / 2), Cylinder(1, 4, 7, -12.2, apart / 2));
        Result<Part> made = Fillet(part, [.. part.Edges().Where(static e => Flat(e, 5) && Math.Abs(e.PositionAt(0.5).X + 15) < 1e-6)], size);
        if (!made.IsSuccess)
        {
            Refused(made);
            return;
        }
        for (double x = -14.95; x < -13; x += 0.1)
        {
            for (double y = -2; y <= 2; y += 0.1)
            {
                var above = new Point3D(x, y, 5.01);
                Assert.True(part.IsInside(above) || !made.Value.IsInside(above), $"material at {above}");
            }
        }
    }

    // The same two pins on a cylinder's side, across its seam: no feature that can be taken off, so only the last look sees them (review 3)
    [Theory]
    [InlineData(1.2, 2.8, 2.43)]
    [InlineData(1.6, 2.8, 2.43)]
    [InlineData(1.2, 3, 2.4)]
    [InlineData(1.6, 3, 2.7)]
    public void A_round_against_two_pins_across_the_seam_never_fills_between_them(double apart, double under, double size)
    {
        Part part = new Cylinder(12, 14);
        foreach (double angle in new[] { -apart / 24, apart / 24 })
        {
            var radial = new Direction3D(Math.Cos(angle), Math.Sin(angle), 0);
            part = Fused(part, (Part)(Placement.FromFrame(Frame3D.At(new Point3D(12 * radial.X, 12 * radial.Y, 7 - under), new Direction3D(0, 0, 1), radial)) * new Cylinder(1, 4)));
        }
        Result<Part> made = Fillet(part, Circle(part, 7, 12), size);
        if (!made.IsSuccess)
        {
            Refused(made);
            return;
        }
        for (double angle = -0.15; angle <= 0.15; angle += 0.01)
        {
            for (double z = 4; z < 7; z += 0.05)
            {
                foreach (double r in new[] { 12.01, 12.1, 12.3 })
                {
                    var beside = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), z);
                    Assert.True(part.IsInside(beside) || !made.Value.IsInside(beside), $"material at {beside}");
                }
            }
        }
    }

    // A post the round only just reaches: the ball comes to rest over so little of its foot that the volumes agree, but the faces it left were
    // joined at a corner 0.003 to 0.1 wide, and points over the top there were inside the part (review 3)
    [Theory]
    [InlineData(1.3, 1.002)]
    [InlineData(1.3, 1.005)]
    [InlineData(2, 1.002)]
    [InlineData(3.1, 1.002)]
    [InlineData(3.1, 1.01)]
    [InlineData(2, 0.998)]
    public void A_round_that_only_just_reaches_a_post_is_closed_or_refused(double inside, double times)
    {
        const double y = 0.1;
        double x = 12 - inside - 0.5;
        Part part = Fused(new Cylinder(12, 10), Cube(1, 1, 4, 8, x, y));
        double clear = 12 - Math.Sqrt((x + 0.5) * (x + 0.5) + (y + 0.5) * (y + 0.5));
        Result<Part> made = Fillet(part, Circle(part, 5, 12), clear * times);
        if (times < 1)
        {
            Assert.True(made.IsSuccess);
        }
        else if (!made.IsSuccess)
        {
            Refused(made);
            return;
        }
        Assert.All(made.Value.Shape.AllVertices(), v => Assert.InRange(Kerf.Engine.Topology.Brep.Tool.Tolerance(v), 0, 2e-3 * clear));
    }

    // The outline of an end face with two corners cut in: the edges at their feet end where the blended ones do, so the ball doesn't reach them,
    // and the corners there are as wide as their patches were fitted, 0.013 of the radius (decision 86110)
    [OcctStepFact("trj3_s1-ac-214.stp")]
    public void A_wide_corner_between_blended_edges_isnt_taken_for_a_foot()
    {
        Shape solid = Importers.ImportStep(OcctStep.File("trj3_s1-ac-214.stp")).Value.Shape.AllSolids()[2];
        Edge[] outline = [.. Kerf.Engine.Topology.Tools.BrepTools.OuterWire(solid.AllFaces()[9]).AllEdges()];
        foreach (double radius in new[] { 6.12442, 20.41473 })
        {
            Shape made = solid.Fillet(outline.Select(e => new EdgeFillet(e, radius))).Value.Shape;
            Assert.Equal(19, made.AllFaces().Length);
            Assert.InRange(made.Volume, solid.Volume * 0.99, solid.Volume);
        }
    }

    // The same land and hole on a block of any size: what the ball takes doesn't depend on the block (review 2)
    [Theory]
    [InlineData(20, 0.7)]
    [InlineData(200, 0.7)]
    [InlineData(20, 0.9)]
    [InlineData(200, 0.8)]
    [InlineData(200, 0.9)]
    [InlineData(2000, 0.9)]
    public void A_small_hole_beside_a_lands_edge_is_right_on_a_large_part(double block, double radius)
    {
        double top = block / 2 + 4;
        Part part = Less(Fused(new Box(block, block, block), Cube(8, 8, block / 2 - 1, top)), Cylinder(0.4, top - 3, top + 1, -3, 0.3));
        Part made = Fillet(part, [.. Rim(part, top, 8, 8).Where(static e => e.GeometryKind == GeometryKind.Line)], radius).Value;
        double taken = Taken(true, radius, 8, 8) - OverDisc(0.4, 1, u => Below(true, radius, u));

        // Of the faces on the land alone, about its own middle: the block's volume would drown it
        Assert.Equal(taken, Land(part) - Land(made), 1e-5);

        double Land(Part p) => ((Part)(p & Cube(9, 9, block / 2 + 1, top + 1))).Volume;
    }

    // At the clear size but for a ridge's own rounding, by the tolerance a fillet is built to and not the kernel's default (review 2)
    [Theory]
    [InlineData(true, 0.3, 2.57)]
    [InlineData(true, 0.4787, 2.6034)]
    [InlineData(false, 0.3, 2.57)]
    public void The_largest_size_found_builds(bool round, double radius, double from)
    {
        Part part = Fused(new Cylinder(12, 10), (Part)(Placement.Translation(-12 + from, 0, 0) * Turned(Math.PI / 2, Along(radius, -1.5, 1.5, 5))));
        List<Edge> rim = [.. part.Edges().Where(static e => Flat(e, 5) && e.Length > 70)];
        double largest = (round ? part.FindMaximumFilletRadius(rim) : part.FindMaximumChamferDistance(rim)).Value;
        Assert.True(largest > 0.9 * (from - radius));
        Assert.True(Blend(round, part, rim, largest).IsSuccess);
    }
}
