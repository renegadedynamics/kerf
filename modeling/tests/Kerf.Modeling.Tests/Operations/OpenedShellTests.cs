namespace Kerf.Modeling.Tests.Operations;

using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Modeling;
using Ops = Kerf.Modeling.Operations;
using static Kerf.Modeling.Operations;

/// <summary>
/// <c>Hollow</c> and an inward or outward <c>Offset</c> of a part opened beside a concave edge, which gave a closed solid with a face
/// of no thickness over the opening, valid and without a word (kernel decision 3740).
/// </summary>
public class OpenedShellTests
{
    // A box 20 x 16 x 10 about the origin with a pad 8 x 6 x 5 on the middle of its top
    private static Part Pad() => new Box(20, 16, 10).Add(Placement.Translation(0, 0, 7) * new Box(8, 6, 6)).Value;

    private static Face Side(Part part) => part.Faces().Single(f => f.Center().DistanceTo(new Point3D(0, -3, 7.5)) < 1e-6);

    [Fact]
    public void Hollow_and_offset_open_a_pads_side()
    {
        Part part = Pad();
        var options = new ModelOffsetOptions { Openings = [Side(part)] };
        foreach (Part made in new[] { Ops.Hollow(part, -0.4, options).Value, Ops.Offset(part, -0.4, options).Value })
        {
            Assert.True(made.IsValid);
            // The part less its void, by hand: the box's, the pad's, and the quarter rounds beside the pad's foot (kernel
            // OpenedLidTests has the sum)
            Assert.Equal(552.82794, made.Volume, 1e-3);
            Assert.True(made.Faces().Min(f => f.DistanceTo(new Point3D(0, -3, 7.5))) > 1);
        }
    }

    // A disc 20 by 10 with a boss of 5 up to 30, their top rims rounded 1 and the boss's foot by foot, the underside open. A wall twice
    // the foot's round came out with the round moved past its centre and turned inside out, on its own surface again (kernel decision
    // 75006, issue 238). The volumes are Pappus's sums
    [Theory]
    [InlineData(1, 6878.3641)]
    [InlineData(1.5, 10875.4795)]
    [InlineData(2, 15252.6267)]
    public void A_wall_twice_a_bosss_foot_round_is_right_or_refused(double foot, double right)
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        Part part = new Cylinder(20, 10, align: up).Add(new Cylinder(5, 30, align: up)).Value;
        foreach (var (z, radius, round) in new[] { (10.0, 20.0, 1.0), (30, 5, 1), (10, 5, foot) })
        {
            part = Fillet(part, part.Edges().Where(e => new[] { 0, 0.37 }.All(t => e.PositionAt(t) is var p && Math.Abs(p.Z - z) < 1e-6 && Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - radius) < 1e-6)).ToList(), round).Value;
        }
        Face under = part.Faces().Single(f => f.Center().DistanceTo(Point3D.Origin) < 1e-6);
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            var options = new ModelOffsetOptions { Openings = [under], Join = join };
            foreach (var made in new[] { Ops.Hollow(part, 2 * foot, options), Ops.Offset(part, 2 * foot, options) })
            {
                Assert.True(made.IsSuccess || join == JoinKind.Intersection);
                if (made.IsSuccess)
                {
                    Assert.Equal(right, made.Value.Volume, 1e-3);
                }
            }
        }
    }

    [Fact]
    public void Offset_outwards_opens_the_inside_of_an_L()
    {
        // An L of 16 along y: 20 x 10 with an arm 6 wide standing 9 above it, opened at the arm's inner side
        Part part = new Box(20, 16, 10).Add(Placement.Translation(-7, 0, 9) * new Box(6, 16, 10)).Value;
        Face inner = part.Faces().Single(f => f.Center().DistanceTo(new Point3D(-4, 0, 9.5)) < 1e-6);
        Part made = Ops.Offset(part, 0.4, new ModelOffsetOptions { Openings = [inner] }).Value;
        Assert.True(made.IsValid);
        // The kept faces (69 of the L's outline by 16, its two ends of 254) by 0.4, a quarter cylinder along each convex edge
        // between two of them (4 of 16, 69 at each end) and an eighth of a ball at each of their 8 corners
        double expected = (69 * 16 + 2 * 254) * 0.4 + (4 * 16 + 2 * 69) * Math.PI * 0.16 / 4 + 8 * Math.PI * 0.064 / 6;
        Assert.Equal(expected, made.Volume, 1e-3);
        Assert.True(made.Faces().Min(f => f.DistanceTo(new Point3D(-4, 0, 9.5))) > 0.5);
    }

    [Fact]
    public void An_opening_that_comes_out_shut_is_an_error()
    {
        // Two pads on a plate, one open at its side, walled outwards: the engine leaves the walls out
        Part part = Placement.Translation(15, 9, 3) * new Box(30, 18, 6) + Placement.Translation(7, 8.5, 8.5) * new Box(8, 7, 7) + Placement.Translation(20.5, 8.5, 8.5) * new Box(9, 7, 7);
        Face side = part.Faces().Single(f => f.Center().DistanceTo(new Point3D(7, 5, 9)) < 1e-6);
        var made = Ops.Offset(part, 0.4, new ModelOffsetOptions { Openings = [side] });
        Assert.False(made.IsSuccess);
        Assert.Contains(made.Diagnostics, d => d.Message.Contains("came out covered whole", StringComparison.Ordinal));
    }

    // Mitred, the engine covers the opening whole, and the wall is made another way (kernel decision 89302)
    [Fact]
    public void A_pads_side_is_opened_with_mitred_joins()
    {
        Part part = Pad();
        Part made = Ops.Hollow(part, -0.4, new ModelOffsetOptions { Openings = [Side(part)], Join = JoinKind.Intersection }).Value;
        Assert.Equal(3440 - 19.2 * 15.2 * 9.2 - 7.2 * 5.6 * 5, made.Volume, 1e-6);
        Assert.True(made.Faces().Min(f => f.DistanceTo(new Point3D(0, -3, 7.5))) > 1);
    }

    // The engine's solid here isn't valid once opened; carried by the failure, it was repaired into one shut again
    [Fact]
    public void An_opened_shell_that_isnt_valid_is_not_repaired_into_a_shut_one()
    {
        static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
            Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0);
        // A slot in a plate's edge, running in under a pad
        Part part = Block(0, 0, 0, 25, 19, 8).Subtract(Block(16, 7, 4, 25, 10, 8)).Value.Add(Block(12, 3, 8, 18, 9, 15)).Value;
        Face side = part.Faces().Single(f => f.Center().DistanceTo(new Point3D(20.5, 10, 6)) < 1e-6);
        var made = Ops.Offset(part, 1, new ModelOffsetOptions { Openings = [side], Join = JoinKind.Intersection });
        Assert.False(made.IsSuccess);
    }

    // GitHub issue 179: the offsets of faces that run on smoothly from the opening never meet it, and it came out shut, in silence
    // where half its width was up to √(t² + 2rt), within reach of the rounds' surfaces run on
    [Theory]
    [InlineData(40, 10, 20, false, 3, 2)]
    [InlineData(60, 36, 30, true, 10, 3)]
    [InlineData(40, 30, 20, false, 3, 2)]
    [InlineData(40, 30, 20, true, 2, 2)]
    [InlineData(40, 30, 20, false, 2, 2)]
    [InlineData(40, 30, 20, true, 1, 2.5)]
    [InlineData(40, 30, 20, false, 1, 2.5)]
    public void A_flat_top_with_rounded_edges_is_opened(double x, double y, double z, bool all, double radius, double wall)
    {
        Part box = new Box(x, y, z);
        Part part = Ops.Fillet(box, box.Edges().Where(e => all || Near(e.PositionAt(0.5).Z, z / 2)), radius).Value;
        double expected = part.Volume - Inside(x, y, z, all, radius, wall);
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            var options = new ModelOffsetOptions { Openings = [Top(part)], Join = join };
            foreach (Part made in new[] { Ops.Hollow(part, -wall, options).Value, Ops.Offset(part, -wall, options).Value })
            {
                Assert.True(made.IsValid);
                Assert.Equal(expected, made.Volume, 1e-5 * expected);
                Assert.True(made.Faces().Min(f => f.DistanceTo(new Point3D(0, 0, z / 2))) > 0.5);
                // A lid holds nothing, but a mesh of it does
                Assert.Equal(expected, MeshVolume(made), 0.01 * expected);
            }
        }
    }

    // What is taken out: the block moved in by the wall, its rounds that much tighter, and over it the flat top's column, as wide
    // as the opening where the round is wider than the wall and as the inside where it isn't
    private static double Inside(double x, double y, double z, bool all, double radius, double wall)
    {
        double r = Math.Max(0, radius - wall), e = Math.Max(radius, wall), a = x - 2 * wall, b = y - 2 * wall, c = z - 2 * wall;
        double cut = (4 - Math.PI) * r * r, edges, corners;
        // Each rounded edge takes away r²(1 - π/4) of its length; two or three of them meeting at a corner share some of it
        if (all)
        {
            (edges, corners) = (cut * (a + b + c - 6 * r), 8 * (1 - Math.PI / 6) * r * r * r);
        }
        else
        {
            // Each side's cut run on into the corner, less what the two there share: ∫(r - √(r² - h²))² dh over the round's height
            (edges, corners) = (cut / 2 * (a + b), -4 * (5.0 / 3 - Math.PI / 2) * r * r * r);
        }
        return a * b * c - edges - corners + (x - 2 * e) * (y - 2 * e) * wall;
    }

    private static bool Near(double a, double b) => Math.Abs(a - b) < 1e-6;

    private static Face Top(Part part) => part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!;

    private static double MeshVolume(Part part)
    {
        string file = Path.Combine(Path.GetTempPath(), $"{Guid.NewGuid():N}.stl");
        try
        {
            Exporters3D.ExportStl(part, file);
            return Importers.ImportStl(file).Value.Volume;
        }
        finally
        {
            File.Delete(file);
        }
    }

    [Theory]
    [InlineData(1.5, JoinKind.Arc)]
    [InlineData(1.5, JoinKind.Intersection)]
    [InlineData(4, JoinKind.Arc)]
    [InlineData(5.5, JoinKind.Intersection)]
    public void A_pot_with_a_rounded_rim_is_opened(double wall, JoinKind join)
    {
        Part cylinder = new Cylinder(25, 30);
        Part pot = Ops.Fillet(cylinder, cylinder.Edges().Where(e => Near(e.PositionAt(0.5).Z, 15) && Near(e.PositionAt(0).Z, 15)), 4).Value;
        Part made = Ops.Hollow(pot, -wall, new ModelOffsetOptions { Openings = [Top(pot)], Join = join }).Value;
        double r = Math.Max(0, 4 - wall), outer = 25 - wall, flat = 25 - Math.Max(4, wall);
        // The round's section of area r²(1 - π/4) turned about the axis: ∫π(R² - (R - r + √(r² - h²))²) dh
        double round = Math.PI * (outer * outer * r - ((outer - r) * (outer - r) * r + 2 * (outer - r) * Math.PI * r * r / 4 + 2 * r * r * r / 3));
        double expected = pot.Volume - (Math.PI * outer * outer * (30 - 2 * wall) - round) - Math.PI * flat * flat * wall;
        Assert.True(made.IsValid);
        Assert.Equal(expected, made.Volume, 1e-5 * expected);
        Assert.Equal(expected, MeshVolume(made), 0.02 * expected);
    }

    // A rounded top with a sharp bottom, and a side whose upper edge alone is rounded
    [Fact]
    public void Rounded_and_sharp_edges_of_openings_go_together()
    {
        Part box = new Box(40, 30, 20);
        Part part = Ops.Fillet(box, box.Edges().Where(e => Near(e.PositionAt(0.5).Z, 10)), 3).Value;
        double inside = Inside(40, 30, 20, false, 3, 2), column = 34 * 24 * 2;
        Face bottom = part.Faces().MinBy(f => f.Center().Z)!, side = part.Faces().MaxBy(f => f.Center().X)!;
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            Part through = Ops.Hollow(part, -2, new ModelOffsetOptions { Openings = [Top(part), bottom], Join = join }).Value;
            Assert.Equal(part.Volume - inside - 36 * 26 * 2, through.Volume, 1e-2);
            Assert.Equal(through.Volume, MeshVolume(through), 0.01 * through.Volume);
            // From the inside's floor at -8 to the round's edge at 7, 26 wide
            Part sideways = Ops.Hollow(part, -2, new ModelOffsetOptions { Openings = [side], Join = join }).Value;
            Assert.Equal(part.Volume - (inside - column) - 26 * 15 * 2, sideways.Volume, 1e-2);
            Assert.Equal(sideways.Volume, MeshVolume(sideways), 0.01 * sideways.Volume);
        }
    }

    // The record as any shell's: the outside its maker's, the inside new, and what is left of the opening the opening's
    [Theory]
    [InlineData(2, false)]
    [InlineData(3, false)]
    [InlineData(4, true)]
    public void A_rounded_tops_record_is_that_of_any_shell(double wall, bool rim)
    {
        Part box = new Box(40, 30, 20);
        Part part = Ops.Fillet(box, box.Edges().Where(e => Near(e.PositionAt(0.5).Z, 10)), 3).Value;
        Part shell = Ops.Offset(part, -wall, new ModelOffsetOptions { Openings = [Top(part)] }).Value;
        Assert.NotNull(shell.History);
        var made = shell.Faces(Select.New).Value;
        // The inside's floor and four sides, and where the wall is thinner than the round its four rounds and the opening's four walls
        Assert.Equal(wall < 3 ? 13 : 5, made.Count);
        Assert.All(made, f => Assert.True(Math.Abs(f.Center().X) < 20 - 1e-6 && Math.Abs(f.Center().Y) < 15 - 1e-6 && f.Center().Z > -10 + 1e-6));
        Assert.Equal((rim ? 10 : 9) + made.Count, shell.Faces().Count);
        Assert.Equal(rim, shell.Faces().Any(f => f.GeometryKind == GeometryKind.Plane && Near(f.Center().Z, 10)));
    }

    // A pad on the opening would come away with its own shell, and a taper's sides wouldn't go on up to the opening
    [Fact]
    public void A_rounded_opening_that_cant_be_shown_right_is_an_error()
    {
        Part box = new Box(40, 30, 20);
        Part rounded = Ops.Fillet(box, box.Edges().Where(e => Near(e.PositionAt(0.5).Z, 10)), 3).Value;
        Part padded = rounded.Add(Placement.Translation(0, 0, 12) * new Box(8, 6, 6)).Value;
        Face round = padded.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && Near(f.Center().Z, 10));
        Assert.False(Ops.Hollow(padded, -2, new ModelOffsetOptions { Openings = [round] }).IsSuccess);

        Part taper = Ops.Extrude(new Rectangle(40, 30), 20, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10) }).Value;
        Part tapered = Ops.Fillet(taper, taper.Edges().Where(e => Near(e.PositionAt(0.5).Z, 20)), 1).Value;
        Assert.False(Ops.Hollow(tapered, -3, new ModelOffsetOptions { Openings = [Top(tapered)] }).IsSuccess);
    }

    private static Part Rounded(Part part, double radius, Func<Point3D, bool> which) =>
        Ops.Fillet(part, part.Edges().Where(e => which(e.PositionAt(0.5)) && which(e.PositionAt(0.2))), radius).Value;

    private static Face Flat(Part part, Func<Point3D, bool> on) => part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && f.Vertices().All(v => on(v.Center())));

    // A box with one or both short top edges rounded, opened at the top and at the sides that share a sharp edge with it: nothing
    // is left along that edge, where the columns over the two openings meet
    [Theory]
    [InlineData(1, 4, 2)]
    [InlineData(2, 4, 2)]
    [InlineData(2, 4, 4)]
    [InlineData(1, 4, 5)]
    [InlineData(2, 10, 3)]
    public void Nothing_is_left_along_an_edge_two_openings_share(int rounds, double radius, double wall)
    {
        Part box = new Box(40, 30, 20);
        Part part = Rounded(box, radius, p => Near(p.Z, 10) && (Near(p.X, 20) || rounds == 2 && Near(p.X, -20)));
        Face top = Flat(part, p => Near(p.Z, 10)), front = Flat(part, p => Near(p.Y, -15)), back = Flat(part, p => Near(p.Y, 15));
        double tight = Math.Max(0, radius - wall), edge = Math.Max(radius, wall);
        double section = (40 - 2 * wall) * (20 - 2 * wall) - rounds * (1 - Math.PI / 4) * tight * tight + (40 - edge - (rounds == 2 ? edge : wall)) * wall;
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            foreach ((Face[] openings, double along) in new[] { (new[] { top, front }, 30 - wall), ([front, top], 30 - wall), ([top, front, back], 30) })
            {
                Part made = Ops.Hollow(part, -wall, new ModelOffsetOptions { Openings = [.. openings], Join = join }).Value;
                Assert.True(made.IsValid);
                double expected = part.Volume - section * along;
                Assert.Equal(expected, made.Volume, 1e-5 * expected);
                AssertClass(part, openings, made, wall);
            }
        }
    }

    // The class of these faults, on parts of every kind that the openings' walls go straight in from: wherever an opening is out of
    // reach of the kept faces' walls it is open straight down for the wall's depth, and beside its edges the wall is all there
    [Theory]
    [InlineData("lip and front")]
    [InlineData("two rounded")]
    [InlineData("round between")]
    [InlineData("three sides")]
    [InlineData("hole through")]
    public void Every_opening_is_open_to_the_hollow_and_every_wall_whole(string kind)
    {
        Part box = new Box(40, 30, 20), hole = new Cylinder(4, 40);
        bool High(Point3D p) => Near(p.Z, 10);
        Part part = kind switch
        {
            "lip and front" => Rounded(box - hole, 3, p => High(p) && Near(Math.Sqrt(p.X * p.X + p.Y * p.Y), 4)),
            "two rounded" => Rounded(Rounded(box, 4, p => High(p) && Near(p.X, 20)), 3, p => Near(p.Y, -15) && Near(p.X, -20)),
            "round between" => Rounded(box, 4, High),
            "three sides" => Rounded(box, 4, p => High(p) && Near(p.X, 20)),
            _ => Rounded(box, 4, High) - hole,
        };
        // Flat faces, whose outer edges may be rounded away from the box's own
        Face top = Flat(part, High), front = Flat(part, p => Near(p.Y, -15));
        Face[] openings = kind == "three sides" ? [top, front, Flat(part, p => Near(p.X, -20))] : [top, front];
        foreach (double wall in new[] { 1.5, 3, 4.5 })
        {
            foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
            {
                Part made = Ops.Hollow(part, -wall, new ModelOffsetOptions { Openings = [.. openings], Join = join }).Value;
                Assert.True(made.IsValid);
                AssertClass(part, openings, made, wall);
            }
        }
    }

    private static void AssertClass(Part part, Face[] openings, Part made, double wall)
    {
        Solid shell = (Solid)made.Shape.AllSolids().Single(), whole = (Solid)part.Shape.AllSolids().Single();
        Face[] kept = [.. part.Faces().Where(f => !openings.Any(o => o.IsSame(f)))];
        // Beside a round the solid is only as thick as the round leaves it
        bool Smooth(Face face, Face opening) => opening.Edges().Select(e => (Shape: (Shape)e, At: e.PositionAt(0.5))).Concat(opening.Vertices().Select(v => (Shape: (Shape)v, At: v.Center())))
            .Any(x => face.Edges().Select(e => (Shape)e).Concat(face.Vertices().Select(v => (Shape)v)).Any(y => y.IsSame(x.Shape)) && face.NormalAt(x.At).Dot(opening.NormalAt()) > 1 - 1e-6);
        Face[] square = [.. kept.Where(f => !openings.Any(o => Smooth(f, o)))];
        int open = 0, walls = 0;
        foreach (Face opening in openings)
        {
            Vector3D up = opening.NormalAt().Normalized();
            var points = new List<Point3D>();
            for (int i = 0; i < 9; i++)
            {
                for (int j = 0; j < 9; j++)
                {
                    points.Add(opening.PositionAt((i + 0.5) / 9, (j + 0.5) / 9));
                }
            }
            foreach (Edge edge in opening.Edges())
            {
                foreach (double at in new[] { 0.05, 0.5, 0.95 })
                {
                    Vector3D across = up.Cross(edge.TangentAt(at)).Normalized();
                    points.AddRange(new[] { 0.05, 0.5, 0.95, 1.05 }.SelectMany(w => new[] { edge.PositionAt(at) + across * (w * wall), edge.PositionAt(at) - across * (w * wall) }));
                }
            }
            foreach (Point3D p in points.Where(p => opening.DistanceTo(p) < 1e-7))
            {
                foreach (double depth in new[] { 0.02, 0.5, 0.98 })
                {
                    Point3D q = p - up * (depth * wall);
                    Containment within = shell.Classify(q).Value;
                    if (kept.Min(f => f.DistanceTo(q)) > 1.02 * wall && kept.Min(f => f.DistanceTo(p)) > 1.02 * wall)
                    {
                        open++;
                        Assert.True(within == Containment.Out, $"shut at {q}");
                    }
                    else if (whole.Classify(q).Value == Containment.In && square.Min(f => f.DistanceTo(q)) < 0.98 * wall && square.Min(f => f.DistanceTo(p)) < 0.98 * wall)
                    {
                        walls++;
                        Assert.True(within == Containment.In, $"no wall at {q}");
                    }
                }
            }
        }
        Assert.True(open > 100 && walls > 30, $"{open} {walls}");
    }

    // A block with a step beside it, the face above the step opened and the edge above that rounded: the step's wall runs on past
    // the opening with mitred joins, so what is carried out came up under it and shut a void in
    [Theory]
    [InlineData(3, 1.5, 3)]
    [InlineData(3, 1, 1.5)]
    [InlineData(5, 2, 1)]
    public void An_opening_over_a_step_is_never_shut_in_silence(double drop, double radius, double wall)
    {
        Part step = new Box(40, 30, 20) + Placement.Translation(29, 0, -drop / 2) * new Box(20, 30, 20 - drop);
        Part part = Rounded(step, radius, p => Near(p.Z, 10) && Near(p.X, 20));
        Face opening = Flat(part, p => Near(p.X, 20));
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            Assert.False(Ops.Hollow(part, -wall, new ModelOffsetOptions { Openings = [opening], Join = join }).IsSuccess);
        }
    }

    // A hole from below that ends so near the top that its wall, carried straight up, would be too thick past the end. A sharp box is
    // made there, so a right shell here would do as well
    [Theory]
    [InlineData(3, 3.9)]
    [InlineData(3, 2)]
    [InlineData(1, 3.9)]
    public void A_hole_that_ends_less_than_twice_the_wall_beneath_the_top_is_an_error(double left, double wall)
    {
        Part part = Rounded(new Box(40, 30, 20), 4, p => Near(p.Z, 10)) - Placement.Translation(-5, -3, -left / 2 - 0.5) * new Cylinder(1, 21 - left);
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            var made = Ops.Hollow(part, -wall, new ModelOffsetOptions { Openings = [Top(part)], Join = join });
            Assert.False(made.IsSuccess);
        }
    }

    // A slot from the top leaves two hollows. The engine kept the smaller alone where the wall is wider than the round, and shut the
    // side: the surface of the round over it, run on, seemed to reach right across the opening
    [Theory]
    [InlineData(1)]
    [InlineData(-1)]
    public void A_side_under_a_rounded_top_is_never_shut_in_silence(int way)
    {
        Part part = Rounded(new Box(40, 30, 20), 4, p => Near(p.Z, 10)) - Placement.Translation(0, -1.75, 6.5) * new Box(42, 2.5, 9);
        Face side = Flat(part, p => Near(p.Y, 15 * way));
        Assert.False(Ops.Hollow(part, -6.5, new ModelOffsetOptions { Openings = [side] }).IsSuccess);
    }

    // The void comes up beneath the dome's edge, where nothing of the wall is to be, so no shell can be opened there. It took seconds to
    // find out, by the whole solid's offset made again and again; now it is told from the edge itself, in a few milliseconds
    [Fact]
    public void A_dome_in_a_rounded_top_is_refused_quickly()
    {
        Part part = Rounded(new Box(36, 24, 18), 2, p => Near(p.X, 18) && Near(p.Z, 9)) + Placement.Translation(0, 0, 9) * new Sphere(4);
        var options = new ModelOffsetOptions { Openings = [part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!], Join = JoinKind.Intersection };
        Assert.False(Ops.Hollow(part, -0.7, options).IsSuccess);
        var clock = System.Diagnostics.Stopwatch.StartNew();
        Assert.False(Ops.Hollow(part, -0.7, options).IsSuccess);
        Assert.True(clock.ElapsedMilliseconds < 2000, $"{clock.ElapsedMilliseconds} ms");
    }

    // The round is one face on both sides of a slanting groove, so it meets the opening, but its wall beyond the groove isn't the
    // opening's and rises past the opening's plane: these were refused as walls that ran on past it (kernel decision 75004). The
    // volumes are the whole offset's, cut off over the opening as far as the groove's line
    [Theory]
    [InlineData(25, 2.5, 25, 5, 2, 8907.0653)]
    [InlineData(23.5, 1.5, 15, 6, 1.2, 5110.5655)]
    [InlineData(22, 2, 25, 6, 1.2, 5244.2773)]
    public void A_wall_beyond_a_slanting_groove_may_rise_past_the_openings_plane(double y, double groove, double degrees, double radius, double wall, double volume)
    {
        Part part = Rounded(new Box(39, 30, 19), radius, p => Near(p.Y, 15) && Near(p.Z, 9.5))
            - Placement.Translation(0, y - 15, 9.5) * Placement.Rotation(z: Angle.FromDegrees(degrees)) * Placement.Rotation(y: Angle.FromDegrees(90)) * new Cylinder(groove, 160);
        Face top = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && Near(f.Center().Z, 9.5)).MinBy(f => f.Center().Y)!;
        Part shell = Ops.Hollow(part, wall, new ModelOffsetOptions { Openings = [top], Join = JoinKind.Arc }).Value;
        Assert.True(shell.IsValid);
        Assert.Equal(volume, shell.Volume, 1e-2);
    }

    // The way round the changelog gives, as printed there
    [Fact]
    public void The_changelogs_way_round_a_rounded_top_is_exact()
    {
        const double wall = 2;
        Part box = new Box(40, 30, 20), cylinder = new Cylinder(20, 20);
        foreach (Part sharp in new[] { box, cylinder })
        {
            Part part = Fillet(sharp, sharp.Edges().Where(e => Math.Abs(e.PositionAt(0).Z - 10) < 1e-6 && Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6), 3).Value;
            Face top = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!;
            Part shell = part - Offset(part, -wall).Value - Extrude(top, -wall).Value;
            Assert.True(shell.IsValid);
            Assert.Equal(part.Volume - Offset(part, -wall).Value.Volume - top.Area * wall, shell.Volume, 1e-6 * part.Volume);
            Assert.True(shell.Faces().Min(f => f.DistanceTo(top.Center())) > 1);
        }
    }
}
