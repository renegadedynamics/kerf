using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Fillets and chamfers that reach what stands on a face beside their edges or is sunk in it (GitHub issue 219; kernel decisions 86101
/// and 86102). The issue: every edge round a flat top rounded, with a pin on the top nearer the edge than the radius, gave a valid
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
            Refused(blend(pinned));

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

    [Fact]
    public void The_largest_size_keeps_the_pin()
    {
        Part part = Fused(Block, Cylinder(0.5, 5, 7, -13, 0));
        double largest = part.FindMaximumFilletRadius(Rim(part)).Value;
        Part made = Fillet(part, Rim(part), largest).Value;
        Assert.InRange(largest, 1.45, 2);
        Assert.Equal(7, made.Bounds().Value.Maximum.Z, 1e-6);
    }
}
