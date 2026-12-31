// Corners where a convex edge and a concave one end together and another edge is left sharp (kernel decisions 95101 to 95103): built one kind
// after the other, or else a patch with a warning.
namespace Kerf.Modeling.Tests;

using Kerf.Fillets;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class FilletMixedCornerTests
{
    // Two flats 8 thick, 40 long and 30 wide that meet at an angle; the root is the y axis from 0 to 30
    internal static Part Bracket(double degrees)
    {
        double a = degrees * Math.PI / 180, m = 8 / Math.Tan(a / 2), c = Math.Cos(a), s = Math.Sin(a);
        var outline = new Polygon([new(0, 0, 0), new(40, 0, 0), new(40, -8, 0), new(-m, -8, 0), new((40 * c) - (8 * s), (40 * s) + (8 * c), 0), new(40 * c, 40 * s, 0)]);
        return Placement.Rotation(x: Angle.FromDegrees(90)) * Extrude(outline, 30).Value;
    }

    internal static Edge Along(Part part, Func<Point3D, bool> on) => part.Edges().Single(e => new[] { 0.0, 0.3, 1 }.All(t => on(e.PositionAt(t))));

    internal static Edge Root(Part part) => Along(part, p => Math.Abs(p.X) < 1e-6 && Math.Abs(p.Z) < 1e-6);

    internal static Edge Front(Part part) => Along(part, p => Math.Abs(p.Y) < 1e-6 && Math.Abs(p.Z) < 1e-6 && p.X > -1e-6);

    // The front edge of the flat that rises, all but upright
    internal static Edge Riser(Part part, double degrees)
    {
        double a = degrees * Math.PI / 180;
        return Along(part, p => Math.Abs(p.Y) < 1e-6 && Math.Abs((p.X * Math.Sin(a)) - (p.Z * Math.Cos(a))) < 1e-6 && p.Z > -1e-6);
    }

    private static Result<Part> Blend(Part part, bool chamfer, double size, params Edge[] edges) => chamfer ? Chamfer(part, edges, size) : Fillet(part, edges, size);

    internal static Diagnostic[] Warned(Result<Part> made) => [.. made.Diagnostics.Where(d => d.Code == FilletDiagnostics.CornerPatched)];

    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0);

    // A block with a square boss on it: its upright edge at the origin, and the two sides of its foot there
    private static Part Bossed() =>
        Block(-20, -20, -10, 40, 40, 0) + Block(0, 0, 0, 20, 20, 15);

    private static double Change(Part part, Result<Part> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        return made.Value.Volume - part.Volume;
    }

    // The outside edge first, and the inside one on what that left, in two calls
    private static double InTwo(Part part, bool chamfer, double size, double second, Edge outside, Edge inside)
    {
        Part middle = Blend(part, chamfer, size, outside).Value;
        Edge left = middle.Edges().Single(e => new[] { 0.1, 0.5, 0.9 }.All(t => inside.DistanceTo(e.PositionAt(t)) < 1e-6));
        return Change(part, Blend(middle, chamfer, second, left));
    }

    // The ball in the root rolls out over the front edge's round (decision 95102). By hand at 90: the front edge's round -(4 - pi) * 40, the root's
    // up to where it leaves the flat, and what it adds over the round, integrated along the ball's path
    [Theory]
    [InlineData(15, false, 691.9533)]
    [InlineData(45, false, 113.2301)]
    [InlineData(90, false, -8.2075)]
    [InlineData(120, false, -27.3306)]
    [InlineData(150, false, -32.6072)]
    [InlineData(15, true, -70.5715)]
    [InlineData(45, true, -42.4020)]
    [InlineData(90, true, -25.33333)]
    [InlineData(120, true, -31.7328)]
    [InlineData(150, true, -50.0239)]
    public void The_inside_edge_is_blended_over_the_outside_one(double degrees, bool chamfer, double change)
    {
        Part part = Bracket(degrees);
        Edge root = Root(part), front = Front(part);
        Result<Part> made = Blend(part, chamfer, 2, root, front);
        Assert.Equal(change, Change(part, made), 1e-3);
        Assert.Equal(InTwo(part, chamfer, 2, 2, front, root), Change(part, made), 1e-7);
        Assert.Equal(Change(part, made), Change(part, Blend(part, chamfer, 2, front, root)), 1e-7);
        Assert.Empty(Warned(made));
    }

    // A plate 90 x 80 x 11 with a rib 7 thick and 20 high as long as it, the rib's foot and its upright blended. A chamfer of c by hand: half the foot's
    // 90 less the upright's 20, times c squared, and what the upright's chamfer, its plane carried on down to the plate, cuts off the foot's end, 2/3 of c cubed.
    // The rounds are as two calls make them.
    // The short edge the upright's chamfer leaves on the plate wasn't asked for and isn't tangent to the foot, so it stays sharp; the one
    // a round leaves is tangent to the foot, and the ball runs on along it (decision 95102)
    [Theory]
    [InlineData(0, false)]
    [InlineData(1, false)]
    [InlineData(2, false)]
    [InlineData(0, true)]
    [InlineData(1, true)]
    [InlineData(2, true)]
    public void A_chamfer_ends_at_the_outside_ones_plane_and_a_round_runs_on(int drawn, bool away)
    {
        Part plate = Block(-45, -40, 0, 45, 40, 11);
        Part part = drawn switch
        {
            0 => plate + Block(-45, 3.5, 11, 45, 10.5, 31),
            1 => plate + Block(-45, 3.5, 0, 45, 10.5, 31),
            _ => Placement.Rotation(y: Angle.FromDegrees(90)) * Extrude(new Polygon([new(0, -40, 0), new(0, 40, 0), new(-11, 40, 0), new(-11, 10.5, 0), new(-31, 10.5, 0), new(-31, 3.5, 0), new(-11, 3.5, 0), new(-11, -40, 0)]), 90).Value,
        };
        double end = drawn == 2 ? 90 : 45;
        Edge foot = Along(part, p => Math.Abs(p.Y - 10.5) < 1e-6 && Math.Abs(p.Z - 11) < 1e-6);
        Edge upright = Along(part, p => Math.Abs(p.Y - 10.5) < 1e-6 && Math.Abs(p.X - end) < 1e-6 && p.Z > 11 - 1e-6);
        if (away)
        {
            // 150 m out and turned
            Placement to = Placement.Translation(150000, 150000, 150000) * Placement.Rotation(x: Angle.FromDegrees(37), y: Angle.FromDegrees(20), z: Angle.FromDegrees(30));
            Point3D f = to.Transform * foot.PositionAt(0.5), u = to.Transform * upright.PositionAt(0.5);
            part = to * part;
            (foot, upright) = (part.Edges().MinBy(e => e.DistanceTo(f))!, part.Edges().MinBy(e => e.DistanceTo(u))!);
        }
        foreach ((bool chamfer, double size, double change) in new[] { (true, 1, 45 - 10 - (2 / 3.0)), (true, 2, 180 - 40 - (16 / 3.0)), (false, 1, 15.0692), (false, 2, 60.4651) })
        {
            foreach (Edge[] picked in new[] { new[] { foot, upright }, [upright, foot] })
            {
                Result<Part> made = Blend(part, chamfer, size, picked);
                Assert.Equal(change, Change(part, made), chamfer && !away ? 1e-6 : 1e-3);
                Assert.Empty(Warned(made));
            }
        }
    }

    // At exactly 90 the edge over the round is an arc, whose closed-form round ends where the wall does and couldn't be walked on from (decision 95103)
    [Fact]
    public void A_square_corner_is_as_those_beside_it()
    {
        double[] changes = [.. new[] { 89.99, 90, 90.01 }.Select(a => Bracket(a)).Select(b => Change(b, Fillet(b, [Root(b), Front(b)], 2)))];
        Assert.Equal(changes[1], (changes[0] + changes[2]) / 2, 1e-4);
        Assert.InRange(changes[0] - changes[2], 0.015, 0.025);
    }

    [Theory]
    [InlineData(1, 2)]
    [InlineData(2, 1)]
    public void Each_edge_keeps_its_own_radius(double outside, double inside)
    {
        Part part = Bracket(75);
        Edge root = Root(part), front = Front(part);
        Result<Part> made = Fillet(part, [new EdgeFillet((Kerf.Topology.Edge)front, outside), new EdgeFillet((Kerf.Topology.Edge)root, inside)]);
        Assert.Equal(InTwo(part, false, outside, inside, front, root), Change(part, made), 1e-7);
        Assert.Empty(Warned(made));
    }

    // The two ends of the root are alike, so the second adds what the first did; and a whole corner at one end is left as it was
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_corner_at_each_end_of_one_edge(bool chamfer)
    {
        Part part = Bracket(90);
        Edge root = Root(part), front = Front(part), riser = Riser(part, 90);
        Edge back = Along(part, p => Math.Abs(p.Y - 30) < 1e-6 && Math.Abs(p.Z) < 1e-6 && p.X > -1e-6);
        double alone = Change(part, Blend(part, chamfer, 2, root)), one = Change(part, Blend(part, chamfer, 2, root, front)), whole = Change(part, Blend(part, chamfer, 2, root, front, riser));
        Result<Part> both = Blend(part, chamfer, 2, root, front, back), other = Blend(part, chamfer, 2, back, root, front, riser);
        Assert.Equal((2 * one) - alone, Change(part, both), 1e-4);
        Assert.Equal(whole + one - alone, Change(part, other), 1e-4);
        Assert.Empty(Warned(both));
        Assert.Empty(Warned(other));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void The_order_edges_are_picked_in_doesnt_matter(bool chamfer)
    {
        Part part = Bracket(75);
        Edge root = Root(part), front = Front(part), back = Along(part, p => Math.Abs(p.Y - 30) < 1e-6 && Math.Abs(p.Z) < 1e-6 && p.X > -1e-6);
        Edge[][] orders = [[root, front, back], [root, back, front], [front, root, back], [front, back, root], [back, root, front], [back, front, root]];
        double first = Change(part, Blend(part, chamfer, 2, orders[0]));
        foreach (Edge[] order in orders)
        {
            Result<Part> made = Blend(part, chamfer, 2, order);
            Assert.Equal(first, Change(part, made), 1e-6);
            Assert.Empty(Warned(made));
        }
    }

    // The flat is 1.5 wide from 6 beyond the root on, too narrow for the front edge's chamfer of 2: the corner in turn, and one warning of the narrow face, of the edges
    // asked for and not of a step's (decision 95105)
    [Fact]
    public void A_narrow_face_beside_a_chamfered_corner_is_said_once()
    {
        Part part = Bracket(90) - Block(6, 1.5, -3, 41, 31, 1);
        Edge front = Front(part), root = Root(part);
        Diagnostic refused = Chamfer(part, [root, front], 2).Diagnostics.Single(static d => d.Code == FilletDiagnostics.TooLarge); // by default
        Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double most), refused.Message);
        Assert.Equal(1.5, most, 1e-6);
        var past = new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue };
        Result<Part> made = Chamfer(part, [root, front], 2, options: past);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.Equal(Change(part, made), Change(part, Chamfer(part, [front, root], 2, options: past)), 1e-6);
    }

    // A rib as long as its plate, cut by a plane that leans in height, so that the upright stands at an angle to the foot. The angle is the material's at the corner, in the rib's side
    // face, which both edges bound; the faces across the edges are square to that face, and the foot's fill stops at the plane of the rib's end. The figure is
    // corner = (change in volume - (1 - pi/4) r² (foot's length - upright's length)) / r³: each round counted as its section times its edge's full length, with no slant taken off its
    // end. The upright's far end is parallel to the plate, so the slants of its two ends cancel. Integrated in two ways without Kerf, to better than 1e-9; Kerf's came within 6.5e-7
    [Theory]
    [InlineData(50, -0.1930327952)]
    [InlineData(70, -0.0614488557)]
    [InlineData(90, 0.0470716608)]
    [InlineData(110, 0.1529378551)]
    [InlineData(130, 0.2815928471)]
    public void The_corner_at_an_upright_that_leans_is_as_integrated(double degrees, double corner)
    {
        const double radius = 1.7;
        double lean = 1 / Math.Tan((180 - degrees) * Math.PI / 180);
        var side = new Polygon([new(-50, -10, 0), new(-10 * lean, -10, 0), new(25 * lean, 25, 0), new(-50, 25, 0)]);
        Part part = (Block(-60, -30, -8, 40, 30, 0) + Block(-60, -8, -8, 40, 0, 20)) & (Placement.Translation(0, 40, 0) * (Placement.Rotation(x: Angle.FromDegrees(90)) * Extrude(side, 80).Value));
        Edge foot = Along(part, p => Math.Abs(p.Y) < 1e-6 && Math.Abs(p.Z) < 1e-6);
        Edge upright = Along(part, p => Math.Abs(p.Y) < 1e-6 && Math.Abs(p.X - (lean * p.Z)) < 1e-6 && p.Z > -1e-6);
        Result<Part> made = Fillet(part, [foot, upright], radius);
        double apart = (1 - (Math.PI / 4)) * radius * radius * (foot.Length - upright.Length);
        Assert.Equal(corner, (Change(part, made) - apart) / (radius * radius * radius), 2e-6);
        Assert.Empty(Warned(made));
    }

    // A block with a pocket whose floor slopes from 3 deep to 6: that floor, carried on, meets the top exactly at the block's two upright corners at x = 0, 10 from the pocket. A side of
    // the pocket's rim and an upright chamfered together are each its own chamfer, and 22 of these 48 said that one ran on past its end (kernel decision 95108)
    [Theory]
    [InlineData(0.7)]
    [InlineData(1)]
    [InlineData(2)]
    public void Two_outside_edges_far_apart_say_nothing_of_a_floor_that_is_level_with_an_end(double size)
    {
        Part part = Sloped();
        foreach (Edge rim in new[] { At(part, new(10, 15, 20)), At(part, new(20, 15, 20)), At(part, new(15, 10, 20)), At(part, new(15, 20, 20)) })
        {
            foreach (Edge upright in new[] { At(part, new(0, 0, 10)), At(part, new(30, 0, 10)), At(part, new(0, 30, 10)), At(part, new(30, 30, 10)) })
            {
                Result<Part> made = Chamfer(part, [rim, upright], size);
                Assert.Equal(-(rim.Length + upright.Length) * size * size / 2, Change(part, made), 1e-6);
                Assert.DoesNotContain(made.Diagnostics, static d => d.Severity == Severity.Warning);
            }
        }
    }

    private static Part Sloped() => Block(0, 0, 0, 30, 30, 20) - Loft([new Polygon([new(10, 10, 17), new(20, 10, 14), new(20, 20, 14), new(10, 20, 17)]),
        new Polygon([new(10, 10, 20), new(20, 10, 20), new(20, 20, 20), new(10, 20, 20)])]).Value.Part;

    // Blocks whose front and back lean, with a lug over the front's top edge or another such block a little higher on top. ChFi3d's chamfer of the outside edge runs on past its end into what
    // stands there, and the region stops it (kernel decision 189606): in the first step too, and so without a warning (95105). With the run-on they took 0.006 to 4.28 more.
    // At the back the block on top reaches less far down than the chamfer, which stops in the plane of its side, carried on below it, and says so (kernel decision 87808)
    [Theory]
    [InlineData(0.2, 0.2, "top", 1, 1.354957)]
    [InlineData(0.2, 0.2, "top", 2, 2.606627)]
    [InlineData(0.4, 0.1, "lug", 0.7, 0.012364)]
    [InlineData(0.4, 0.1, "lug", 1, -0.175016)]
    [InlineData(0.4, 0.1, "far side", 0.7, 0.012364)]
    [InlineData(0.4, 0.1, "far side", 1, -0.175016)]
    [InlineData(0.4, 0.1, "far side and the next edge", 0.7, -1.733954)]
    [InlineData(0.4, 0.1, "far side and the next edge", 1, -3.659181)]
    [InlineData(0.4, 0.1, "top", 1, 1.828242)]
    [InlineData(0.4, 0.1, "top", 2, 4.576311)]
    [InlineData(-0.3, -0.2, "top, at the back", 1, 0.786130)]
    [InlineData(-0.3, -0.2, "top, at the back", 2, 0.014449)]
    public void An_outside_chamfer_that_would_run_on_past_its_end_stops_there(double turned, double leans, string where, double size, double change)
    {
        Part leaning = Block(0, 0, 0, 10, 10, 10) & Extrude(new Polygon([new(0, 0, 0), new(10, 0, 0), new(10, 9.5 - (5 * turned), 0), new(0, 9.5 + (5 * turned), 0)]), 10,
            new ModelExtrudeOptions { Direction = new Vector3D(0, leans, 1) }).Value;
        bool top = where.StartsWith("top", StringComparison.Ordinal);
        Part part = leaning + (top ? Block(4, 0, 9, 10, 12, 13) & (Placement.Translation(0, 0, 4) * leaning) : Block(3, -2, 6, 7, 1, 10));
        // The level of the block's top, the front there, and the back at x = 2
        double z = 10 / Math.Sqrt(1 + (leans * leans)), y = Math.Max(leans, 0) * z, back = 9.5 + (3 * turned) + (leans * z);
        Edge[] picked = where switch
        {
            "top" => [At(part, new(2, y, z)), At(part, new(4, y + 4, z))],
            "top, at the back" => [At(part, new(2, back, z)), At(part, new(4, 3, z))],
            "lug" => [At(part, new(1.5, y, z)), At(part, new(3, 0.8, 8))],
            "far side" => [At(part, new(8.5, y, z)), At(part, new(7, 0.8, 8))],
            _ => [At(part, new(8.5, y, z)), At(part, new(7, 0.8, 8)), At(part, new(10, 5, z))],
        };
        Result<Part> made = Chamfer(part, picked, size);
        Assert.Equal(change, Change(part, made), 1e-5);
        Assert.Equal(where == "top, at the back" ? ["fillet.past-edge-end"] : [], made.Diagnostics.Where(static d => d.Severity == Severity.Warning).Select(static d => d.Code.ToString()));
        Edge inside = picked[1];
        Part first = Chamfer(part, [.. picked.Where(e => e != inside)], size).Value;
        Edge left = first.Edges().Single(e => new[] { 0.1, 0.5, 0.9 }.All(t => inside.DistanceTo(e.PositionAt(t)) < 1e-6));
        Assert.Equal(Change(part, Chamfer(first, [left], size)), Change(part, made), 1e-6);
    }

    // A box with a notch, every second edge rounded, which was refused: nine outside edges and two inside ones, with two corners of both kinds. By hand from the edges alone: where
    // two of a kind meet at a corner their rounds share r³(5/3 - pi/2), at five outside corners and the notch's own; and each corner of both kinds adds the bracket's
    // (8.584073 - 8.207517) / 8 of r³
    [Theory]
    [InlineData(0.5)]
    [InlineData(1)]
    public void A_notched_boxs_every_second_edge_is_rounded(double radius)
    {
        Part part = Block(-10, -10, -6, 10, 10, 6) - Block(1, 1, -2, 13, 13, 10);
        Edge[] picked = [.. part.Edges().Where((_, i) => i % 2 == 0)];
        double cube = radius * radius * radius, shared = cube * ((5 / 3.0) - (Math.PI / 2));
        Result<Part> made = Fillet(part, picked, radius);
        Assert.Equal(picked.Sum(e => Change(part, Fillet(part, [e], radius))) + (4 * shared) + (2 * cube * (8.584073 - 8.207517) / 8), Change(part, made), 1e-4 * cube);
        Assert.Empty(Warned(made));
    }

    // A block with a lug flush with its front, and the three edges of one corner all chamfered: the usual flat face through the three chamfers' ends. By hand the three
    // chamfers and a third of the length cubed (decision 95106); the lug's side and top edge first, and then the foot, take 4/3 of it more
    [Theory]
    [InlineData(0.7)]
    [InlineData(1)]
    [InlineData(2)]
    public void A_corner_whose_edges_are_all_chamfered_gets_the_flat_face_across_it(double size)
    {
        Part part = Block(0, 0, 0, 20, 10, 10) + Block(5, 0, 10, 12, 10, 14);
        Edge top = Along(part, p => p.X > 12 - 1e-6 && Math.Abs(p.Y) < 1e-6 && Math.Abs(p.Z - 10) < 1e-6);
        Edge side = Along(part, p => Math.Abs(p.X - 12) < 1e-6 && Math.Abs(p.Y) < 1e-6 && p.Z > 10 - 1e-6);
        Edge foot = Along(part, p => Math.Abs(p.X - 12) < 1e-6 && Math.Abs(p.Z - 10) < 1e-6);
        Result<Part> made = Chamfer(part, [top, side, foot], size);
        Assert.Equal(((10 - 8 - 4) * size * size / 2) + (size * size * size / 3), Change(part, made), 1e-5);
        Assert.Empty(Warned(made));
    }

    // The ball would run on round the other side of the foot, which wasn't asked for: that corner stays a patch, and the side stays sharp
    [Fact]
    public void An_inside_edge_not_asked_for_stays_sharp_and_the_corner_is_warned_of()
    {
        Part part = Bossed();
        Edge upright = Along(part, p => Math.Abs(p.X) < 1e-6 && Math.Abs(p.Y) < 1e-6 && p.Z > -1e-6);
        Edge foot = Along(part, p => Math.Abs(p.Y) < 1e-6 && Math.Abs(p.Z) < 1e-6 && p.X > -1e-6 && p.X < 20 + 1e-6);
        Result<Part> made = Fillet(part, [upright, foot], 2);
        Assert.Equal(3.6366, Change(part, made), 1e-3);
        Assert.Contains(made.Value.Edges(), e => e.DistanceTo(new Point3D(0, 10, 0)) < 1e-7 && e.DistanceTo(new Point3D(0, 18, 0)) < 1e-7);
        Diagnostic said = Assert.Single(Warned(made));
        Assert.False(said.IsError);
        Assert.Contains("(0, 0, 0)", said.Message, StringComparison.Ordinal);
        Assert.Contains("isn't the exact shape", said.Message, StringComparison.Ordinal);
        Assert.Equal(3, said.Shapes.Length);

        // A chamfer's edge over the other isn't tangent to the foot, so nothing runs on
        Result<Part> chamfered = Chamfer(part, [upright, foot], 2);
        Assert.Equal(InTwo(part, true, 2, 2, upright, foot), Change(part, chamfered), 1e-7);
        Assert.Contains(chamfered.Value.Edges(), e => e.DistanceTo(new Point3D(0, 10, 0)) < 1e-7 && e.DistanceTo(new Point3D(0, 18, 0)) < 1e-7);
        Assert.Empty(Warned(chamfered));
    }

    // One corner that can't be built so beside others that can: they are, and it alone is warned of
    [Fact]
    public void A_corner_left_a_patch_leaves_the_others()
    {
        Part part = Bracket(90) + Block(20, 10, 0, 30, 20, 6);
        Edge upright = Along(part, p => Math.Abs(p.X - 20) < 1e-6 && Math.Abs(p.Y - 10) < 1e-6 && p.Z > -1e-6);
        Edge foot = Along(part, p => Math.Abs(p.Y - 10) < 1e-6 && Math.Abs(p.Z) < 1e-6 && p.X > 20 - 1e-6 && p.X < 30 + 1e-6);
        Result<Part> made = Fillet(part, [Root(part), Front(part), upright, foot], 2);
        Assert.Equal(Change(part, Fillet(part, [Root(part), Front(part)], 2)) + Change(part, Fillet(part, [upright, foot], 2)), Change(part, made), 1e-5);
        Assert.Contains("(20, 10, 0)", Assert.Single(Warned(made)).Message, StringComparison.Ordinal);
    }

    // A boss turned 20 degrees on a plate, its lowest corner so far from the plate's front edge, and a peg by the back edge: a point of the boss's by its
    // own axes, and the edge nearest a point
    private static Part Turned(double gap) =>
        Block(0, 0, 0, 60, 50, 10) + (Placement.Translation(25, gap, 0) * Placement.Rotation(z: Angle.FromDegrees(20)) * Block(0, 0, 9, 18, 18, 25))
        + (Placement.Translation(50, 45, 14) * new Cylinder(3, 10));

    private static Point3D OnBoss(double gap, double x, double y, double z)
    {
        (double sin, double cos) = Math.SinCos(Math.PI / 9);
        return new(25 + (x * cos) - (y * sin), gap + (x * sin) + (y * cos), z);
    }

    private static Edge At(Part part, Point3D point) => part.Edges().Single(e => e.DistanceTo(point) < 1e-6);

    // Where a convex edge and a concave one crowd each other anywhere in the call, one kind goes after the other: the ball ran on
    // round the foot's other side past the upright, and nothing said so (decision 95271)
    [Fact]
    public void Edges_that_crowd_elsewhere_leave_the_foot_not_asked_for_sharp()
    {
        Part part = Turned(5);
        Edge upright = At(part, OnBoss(5, 0, 0, 18)), foot = At(part, OnBoss(5, 9, 0, 10));
        Edge peg = At(part, new Point3D(50, 42, 10)), back = At(part, new Point3D(5, 50, 10));
        Result<Part> made = Fillet(part, [upright, foot, peg, back], 1.5);
        Assert.Equal(Change(part, Fillet(part, [upright, foot], 1.5)) + Change(part, Fillet(part, [peg, back], 1.5)), Change(part, made), 1e-4);
        Assert.Contains(made.Value.Edges(), e => e.DistanceTo(OnBoss(5, 0, 12, 10)) < 1e-6);
        Assert.Single(Warned(made));
    }

    [Theory]
    [InlineData(5, true)]
    [InlineData(3.5, true)]
    [InlineData(3, false)]
    public void Nor_is_it_rounded_where_the_corners_own_edges_crowd_another(double gap, bool builds)
    {
        Part part = Turned(gap);
        Edge upright = At(part, OnBoss(gap, 0, 0, 18)), foot = At(part, OnBoss(gap, 9, 0, 10)), front = At(part, new Point3D(5, 0, 10));
        Result<Part> made = Fillet(part, [upright, foot, front], 2);
        Assert.Equal(builds, made.IsSuccess);
        if (builds)
        {
            // The patch at the corner is 0.03 more or less by the order its two edges are given in, and the round of the front edge barely meets it
            Assert.Equal(Change(part, Fillet(part, [upright, foot], 2)) + Change(part, Fillet(part, [front], 2)), Change(part, made), 0.05);
            Assert.Contains(made.Value.Edges(), e => e.DistanceTo(OnBoss(gap, 0, 12, 10)) < 1e-6);
            Assert.Single(Warned(made));
        }
    }

    // A law that comes to one radius is that radius
    [Fact]
    public void A_radius_given_as_a_law_that_is_constant_is_built_the_same()
    {
        Part part = Bracket(90);
        Result<Part> made = Fillet(part, [new EdgeFillet((Kerf.Topology.Edge)Front(part), 2, 2), EdgeFillet.Along((Kerf.Topology.Edge)Root(part), RadiusLaw.Linear(2, 2))]);
        Assert.Equal(-8.2075, Change(part, made), 1e-3);
        Assert.Empty(Warned(made));
    }

    [Fact]
    public void A_radius_that_varies_leaves_the_patch_and_its_warning()
    {
        Part part = Bracket(90);
        Result<Part> made = Fillet(part, [new EdgeFillet((Kerf.Topology.Edge)Front(part), 1, 2), new EdgeFillet((Kerf.Topology.Edge)Root(part), 2)]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.NotEmpty(Warned(made));
    }

    // Tags go where the same two calls take them
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Tags_are_carried_as_by_two_calls(bool chamfer)
    {
        Part plain = Bracket(90);
        var tags = plain.Faces().Select((f, i) => ($"f{i}", (IShape)f)).Concat(plain.Edges().Select((e, i) => ($"e{i}", (IShape)e))).ToList();
        Part part = plain.WithTags(tags);
        Edge root = Root(part), front = Front(part);
        Part together = Blend(part, chamfer, 2, root, front).Value, first = Blend(part, chamfer, 2, front).Value;
        Part inTwo = Blend(first, chamfer, 2, Along(first, p => Math.Abs(p.X) < 1e-6 && Math.Abs(p.Z) < 1e-6)).Value;
        Assert.Equal(Said(inTwo), Said(together));

        static string[] Said(Part made) =>
            [.. made.Faces().Select(f => $"{f.Area:F4} {string.Join(",", made.TagsOf(f).Order(StringComparer.Ordinal))}").Order(StringComparer.Ordinal),
             .. made.Edges().Select(e => $"{e.Length:F4} {string.Join(",", made.TagsOf(e).Order(StringComparer.Ordinal))}").Order(StringComparer.Ordinal)];
    }

    // A hole through the flat near the corner, clear of both rounds, takes nothing from either
    [Fact]
    public void A_hole_beside_the_corner()
    {
        Part part = Bracket(90), bored = part - (Placement.Translation(6, 6, -4) * new Cylinder(2, 20));
        Assert.Equal(part.Volume - (32 * Math.PI), bored.Volume, 1e-6);
        Assert.Equal(Change(part, Fillet(part, [Root(part), Front(part)], 2)), Change(bored, Fillet(bored, [Root(bored), Front(bored)], 2)), 1e-5);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_corner_with_every_edge_blended_is_not(bool chamfer)
    {
        Part part = Bracket(90);
        Result<Part> made = Blend(part, chamfer, 2, Root(part), Front(part), Riser(part, 90));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Empty(Warned(made));
    }

    [Fact]
    public void Nor_edges_of_both_kinds_that_dont_meet_nor_one_kind_alone()
    {
        Part part = Bracket(90);
        Edge far = Along(part, p => Math.Abs(p.X - 40) < 1e-6 && Math.Abs(p.Z) < 1e-6);
        Assert.Empty(Warned(Fillet(part, [Root(part), far], 2)));
        Assert.Empty(Warned(Fillet(part, [Root(part)], 2)));
        Assert.Empty(Warned(Fillet(part, [Front(part), Riser(part, 90)], 2)));
    }

    // A corner far from the origin is worked on near it, and named where it is
    [Fact]
    public void The_place_said_is_the_callers()
    {
        Part part = Placement.Translation(1e6, 0, 0) * Bossed();
        Edge upright = Along(part, p => Math.Abs(p.X - 1e6) < 1e-6 && Math.Abs(p.Y) < 1e-6 && p.Z > -1e-6);
        Edge foot = Along(part, p => Math.Abs(p.Y) < 1e-6 && Math.Abs(p.Z) < 1e-6 && p.X > 1e6 - 1e-6 && p.X < 1e6 + 20 + 1e-6);
        Assert.Contains("(1E+06, 0, 0)", Assert.Single(Warned(Fillet(part, [upright, foot], 2))).Message, StringComparison.Ordinal);
    }
}
