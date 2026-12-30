using Kerf.Booleans;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>A convex edge and a concave one of a face in one call, nearer than their blends reach together (kernel decision 88712).</summary>
public class FilletOverlapTests
{
    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation(x0, y0, z0) * new Box(x1 - x0, y1 - y0, z1 - z0, align: new Alignment(Align.Minimum, Align.Minimum, Align.Minimum));

    private static Part Boss(double x, double y, double z, double r, double h) =>
        Placement.Translation(x, y, z) * new Cylinder(r, h, align: new Alignment(Align.Center, Align.Center, Align.Minimum));

    private static Edge[] At(Part part, double z, Func<Point3D, bool> on) =>
        [.. part.Edges().Where(e => new[] { 0.0, 0.31, 0.5 }.All(t => Math.Abs(e.PositionAt(t).Z - z) < 1e-6 && on(e.PositionAt(t))))];

    private static Result<Part> Chamfered(Part part, params EdgeChamfer[] specs)
    {
        var made = ((Shape)part).Chamfer(specs);
        return made.IsSuccess ? Result<Part>.Success(new Part(made.Value.Shape)) : Result<Part>.Failure(made.Error!);
    }

    // The two in one, their faces left split
    private static Part Joined(Part a, Part b) => new(((Shape)a).Fuse((Shape)b, new BooleanOptions { Simplify = false }).Value.Shape);

    private static double Fits(double r) => (1 - Math.PI / 4) * r * r;

    // The section a wall's foot of b and the flat's end of a, g apart, add by hand: the end rounded, and then a ball at rest on the wall and on the
    // end's round, whose centre is a + b from the round's
    private static double Section(double g, double a, double b)
    {
        double x = g - b;
        if (x >= a)
        {
            return Fits(b) - Fits(a);
        }
        double z = -a + Math.Sqrt((a + b) * (a + b) - (x - a) * (x - a)), from = a + (x - a) * a / (a + b);
        const int n = 200000;
        double sum = 0, width = Math.Sqrt(g - from);
        for (int i = 0; i < n; i++)
        {
            double s = (i + 0.5) / n * width, u = g - s * s; // the ball's side is upright at the wall
            double flat = u >= a ? 0 : -a + Math.Sqrt(a * a - (u - a) * (u - a));
            sum += (z - Math.Sqrt(Math.Max(0, b * b - (u - x) * (u - x))) - flat) * 2 * s * width / n;
        }
        return sum - Fits(a);
    }

    // A wall's foot and the edge of the flat it stands on
    [Theory]
    [InlineData(2.0, 1.0, 2.4)]
    [InlineData(2.0, 1.0, 2.85)]
    [InlineData(1.0, 2.0, 2.4)]
    [InlineData(3.0, 0.5, 3.3)]
    public void A_walls_foot_and_the_edge_beside_it_are_as_worked_out_by_hand(double edge, double foot, double gap)
    {
        Part part = Block(0, 0, 0, gap + 20, 30, 12) + Block(gap, 0, 12, gap + 20, 30, 30);
        Edge end = At(part, 12, p => Math.Abs(p.X) < 1e-6).Single(), root = At(part, 12, p => Math.Abs(p.X - gap) < 1e-6).Single();
        Part made = Fillet(part, [new EdgeFillet(end, edge), new EdgeFillet(root, foot)]).Value;
        Assert.True(made.IsValid);
        Assert.Equal(part.Volume + 30 * Section(gap, edge, foot), made.Volume, 1e-3);
    }

    // Just touching, a hair apart, a hair over and well over: the plate's edge and the foot of a boss on it, against the edge first and then the foot
    [Theory]
    [InlineData(1.5)]
    [InlineData(1.0 + 1e-6)]
    [InlineData(1.0)]
    [InlineData(1.0 - 1e-6)]
    [InlineData(1.0 - 1e-3)]
    [InlineData(0.95)]
    [InlineData(0.6)]
    public void A_boss_and_its_plates_edge_about_where_their_rounds_touch(double share)
    {
        const double r = 3;
        double gap = 2 * r * share;
        Part part = Block(0, -14, 0, gap + 40, 14, 12) + Boss(gap + 8, 0, 12, 8, 15);
        bool Foot(Point3D p) => Math.Abs(p.DistanceTo(new Point3D(gap + 8, 0, 12)) - 8) < 1e-6;
        Edge end = At(part, 12, p => Math.Abs(p.X) < 1e-6).Single();
        double both = Fillet(part, [end, .. At(part, 12, Foot)], r).Value.Volume;
        Part first = Fillet(part, [end], r).Value;
        double apart = first.Volume + Fillet(part, At(part, 12, Foot), r).Value.Volume - part.Volume;
        if (share > 0.99999)
        {
            Assert.Equal(apart, both, 1e-4);
        }
        else
        {
            Assert.Equal(Fillet(first, At(first, 12, Foot), r).Value.Volume, both, 1e-4);
            Assert.True(both < apart, $"{both} for less than {apart}");
        }
    }

    // Chamfers there give another solid in the one order than in the other, so are refused
    [Theory]
    [InlineData(5.7)]
    [InlineData(5.997)]
    public void Chamfers_that_overlap_are_refused_and_a_smaller_length_builds(double gap)
    {
        Part part = Block(0, -14, 0, gap + 40, 14, 12) + Boss(gap + 8, 0, 12, 8, 15);
        bool Foot(Point3D p) => Math.Abs(p.DistanceTo(new Point3D(gap + 8, 0, 12)) - 8) < 1e-6;
        Edge end = At(part, 12, static p => Math.Abs(p.X) < 1e-6).Single();
        Result<Part> made = Chamfer(part, [end, .. At(part, 12, Foot)], 3);
        Assert.True(made.IsFailure);
        Assert.Contains("Try a smaller length", made.Error!.Message, StringComparison.Ordinal);
        Assert.True(Chamfer(part, [end, .. At(part, 12, Foot)], 2.8).IsSuccess);
    }

    // Near through space, but not across the face: the edge is off the end of the other, or faces away from it, or a hole is between. Each adds what
    // the two add alone
    [Theory]
    [InlineData("rib end on", 1.2, 1.0)]
    [InlineData("rib end on", 1.7, 1.5)]
    [InlineData("rib's far foot", 1.7, 1.5)]
    [InlineData("slot's far rim", 2.0, 1.5)]
    public void Edges_that_are_near_only_through_space_are_blended_together(string shape, double gap, double size)
    {
        (Part part, Func<Point3D, bool> rim, Func<Point3D, bool> foot) = shape switch
        {
            "rib end on" => (Block(0, 0, 0, 40, 30, 12) + Block(gap, 10, 12, 30, 20, 25), (Func<Point3D, bool>)(static p => Math.Abs(p.X) < 1e-6),
                             (Func<Point3D, bool>)(static p => p.X is > 0.1 and < 39 && (Math.Abs(p.Y - 10) < 1e-6 || Math.Abs(p.Y - 20) < 1e-6))),
            "rib's far foot" => (Block(0, 0, 0, 40, 30, 12) + Block(gap, 6, 12, gap + 1, 24, 25), static p => Math.Abs(p.X) < 1e-6, p => Math.Abs(p.X - gap - 1) < 1e-6),
            _ => (Block(-20, 0, 0, 40, 40, 12) + Block(-20, 0, 12, 0, 40, 30) - Block(gap - 1, 8, 6, gap, 32, 13), p => Math.Abs(p.X - gap) < 1e-6, static p => Math.Abs(p.X) < 1e-6),
        };
        Edge[] rims = At(part, 12, rim), feet = At(part, 12, foot);
        Assert.NotEmpty(rims);
        Assert.NotEmpty(feet);
        double foots = shape == "slot's far rim" ? 0.8 : size;
        foreach (bool chamfer in new[] { false, true })
        {
            double Added(params (Edge[] Edges, double Size)[] sets)
            {
                var specs = sets.SelectMany(static s => s.Edges.Select(e => (Edge: e, s.Size)));
                return (chamfer ? Chamfered(part, [.. specs.Select(static s => EdgeChamfer.Symmetric(s.Edge, s.Size))]) : Fillet(part, [.. specs.Select(static s => new EdgeFillet(s.Edge, s.Size))])).Value.Volume - part.Volume;
            }
            Assert.Equal(Added((rims, size)) + Added((feet, foots)), Added((rims, size), (feet, foots)), 1e-5);
        }
    }

    // The longer length is on top of the pocket, and the shorter faces its floor's foot, all along the chain and not only on the edge asked for
    [Fact]
    public void A_chamfers_shorter_length_is_carried_along_its_chain()
    {
        const double h = 2.3;
        Part part = Block(-40, -30, 0, 40, 30, 10 + h) - Placement.Translation(0, 0, 10) * (Part)Extrude((Sketch)new RectangleRounded(40, 24, 6), 30).Value;
        Edge[] At12(double z) => At(part, z, static p => Math.Abs(p.Y - 12) < 1e-6);
        Edge rim = At12(10 + h).Single(), foot = At12(10).Single();
        Face top = part.Faces().Single(f => f.Edges().Any(e => e.IsSame(rim)) && Math.Abs(f.NormalAt(rim.PositionAt(0.5)).Z) > 0.5);
        Part made = Chamfered(part, EdgeChamfer.Distances(rim, 3, 1, top), EdgeChamfer.Symmetric(foot, 1)).Value;
        Assert.Equal(-128.171, made.Volume - part.Volume, 1e-2);
        Assert.True(Chamfered(part, EdgeChamfer.Distances(rim, 1, 3, top), EdgeChamfer.Symmetric(foot, 1)).IsFailure);
    }

    // A radius is held to what it is beside the other edge: the foot's comes to 4 only far from the plate's edge
    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    public void A_radius_that_varies_is_held_to_what_it_is_where_the_edges_are_near(double gap)
    {
        Part part = Block(0, 0, 0, 50, 60, 12) + Placement.Translation(0, 0, 12) * (Part)Extrude(new Sketch(FillOutline(new Polyline([new(gap, 0, 0), new(gap + 6, 60, 0), new(30, 60, 0), new(30, 0, 0)], true).Edges()).Value), 15).Value;
        Edge rim = At(part, 12, static p => Math.Abs(p.X) < 1e-6).Single(), foot = At(part, 12, p => Math.Abs(p.X - gap - p.Y / 10) < 1e-6).Single();
        bool forward = foot.PositionAt(0).Y < 1;
        Part made = Fillet(part, [new EdgeFillet(rim, 1), new EdgeFillet(foot, forward ? 0.5 : 4, forward ? 4 : 0.5)]).Value;
        Assert.Equal(65.4525, made.Volume - part.Volume, 1e-2);
    }

    // A flat in strips, as an import can have it, is one flat still
    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(5)]
    public void A_flat_split_in_strips_between_the_edges_is_one_flat(int strips)
    {
        const double gap = 4.5, r = 3;
        Part Made(int count)
        {
            Part part = Block(0.6 * gap, -14, 0, gap + 30, 14, 12) + Boss(gap + 8, 0, 12, 8, 15);
            double[] cuts = [.. Enumerable.Range(0, count).Select(i => i * 0.6 * gap / (count - 1))];
            for (int i = 1; i < count; i++)
            {
                part = Joined(part, Block(cuts[i - 1], -14, 0, cuts[i], 14, 12));
            }
            return part;
        }
        double Added(Part part) => Fillet(part, [.. At(part, 12, static p => Math.Abs(p.X) < 1e-6), .. At(part, 12, static p => Math.Abs(p.DistanceTo(new Point3D(gap + 8, 0, 12)) - 8) < 1e-6)], r).Value.Volume - part.Volume;
        Assert.Equal(48.798, Added(Made(strips)), 1e-2);
    }

    // Two edges that meet, of two radii, on a block whose walls are split at a level. Where the larger uses up the upper part ChFi3d doesn't build
    // it, and the way round took the first radius for both: refused now
    [Theory]
    [InlineData(5.0, true)]
    [InlineData(10.0, false)]
    public void Two_radii_at_a_corner_of_a_block_in_two_parts_are_each_their_own(double split, bool builds)
    {
        Part part = Joined(Block(-20, -20, 0, 20, 20, split), Block(-20, -20, split, 20, 20, 12));
        Edge one = At(part, 12, static p => Math.Abs(p.X + 20) < 1e-6).Single(), two = At(part, 12, static p => Math.Abs(p.Y + 20) < 1e-6).Single();
        Result<Part> made = Fillet(part, [new EdgeFillet(one, 1), new EdgeFillet(two, 2)]);
        Assert.Equal(builds, made.IsSuccess);
        if (made.IsSuccess)
        {
            Assert.Equal(-42.67, made.Value.Volume - part.Volume, 0.05);
        }
    }

    // Terraces and pockets whose chamfers overlap all round their corners: said at once, and not after minutes on what might build instead
    [Fact]
    public void Chamfers_that_overlap_round_a_terrace_are_refused_before_anything_is_built()
    {
        Part Rounded(double w, double d, double r, double h) => (Part)Extrude((Sketch)new RectangleRounded(w, d, r), h).Value;
        Part part = Rounded(60, 40, 8, 10) + Rounded(57.6, 37.6, 6.8, 25);
        Result<Part> made = Chamfer(part, At(part, 10, static _ => true), 1);
        Assert.True(made.IsFailure);
        Assert.Contains("Try a smaller length", made.Error!.Message, StringComparison.Ordinal);
    }

    // The rounds don't reach one another, and both run over a hole between them: each is cut at the hole, so the two add up. Built in one, a patch
    // closed over the hole
    [Theory]
    [InlineData(1.0, 1.0, 1.03, "hole")]
    [InlineData(2.0, 2.0, 1.6, "hole")]
    [InlineData(2.0, 1.0, 1.2, "hole")]
    [InlineData(2.0, 2.0, 1.2, "sunk")]
    public void Two_rounds_that_run_over_one_hole_between_them_leave_it_open(double edge, double foot, double apart, string hole)
    {
        double gap = (edge + foot) * apart, half = (gap - edge - foot) / 2, middle = edge + half, size = half + 0.25 * Math.Min(edge, foot);
        Part part = Block(0, 0, 0, gap + 20, 50, 12) + Block(gap, 0, 12, gap + 20, 50, 24);
        part -= hole switch
        {
            "sunk" => Boss(middle, 25, 9, size, 4),
            _ => Boss(middle, 25, -1, size, 14),
        };
        Edge end = At(part, 12, p => Math.Abs(p.X) < 1e-6).Single(), root = At(part, 12, p => Math.Abs(p.X - gap) < 1e-6).Single();
        double one = Fillet(part, [end], edge).Value.Volume, two = Fillet(part, [root], foot).Value.Volume;
        Part both = Fillet(part, [new EdgeFillet(end, edge), new EdgeFillet(root, foot)]).Value;
        Assert.True(both.IsValid);
        Assert.Equal(one + two - part.Volume, both.Volume, 1e-5);
    }

    // The holes needn't be one, nor beside one another: each round over its own. Nor whole: the flat is split across the hole
    // And where a hole is a dent whose side falls at a few degrees
    [Theory]
    [InlineData(2.0, 1.0, false)]
    [InlineData(1.0, 1.0, false)]
    [InlineData(2.0, 1.5, true)]
    public void Two_rounds_that_each_run_over_a_hole_of_their_own_leave_both_open(double edge, double foot, bool dents)
    {
        Part Dent(double x, double y) => Placement.Translation(x, y, 11.9) * new Cone(0.4, 0.4 + 0.2 / Math.Tan(Math.PI / 18), 0.2, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Part Hole(double x, double y) => dents ? Dent(x, y) : Boss(x, y, -1, 0.28, 14);
        double off = dents ? 0.6 : 0.03;
        Part part = Block(0, 0, 0, 60, 50, 12) + Block(30, 0, 12, 50, 50, 24) - Hole(edge + off, 15) - Hole(30 - foot - off, 35);
        Edge end = At(part, 12, static p => Math.Abs(p.X) < 1e-6).Single(), root = At(part, 12, static p => Math.Abs(p.X - 30) < 1e-6).Single();
        double one = Fillet(part, [end], edge).Value.Volume, two = Fillet(part, [root], foot).Value.Volume;
        Part both = Fillet(part, [new EdgeFillet(end, edge), new EdgeFillet(root, foot)]).Value;
        Assert.True(both.IsValid);
        Assert.Equal(one + two - part.Volume, both.Volume, 1e-5);
    }

    [Fact]
    public void Two_rounds_that_run_over_a_hole_on_a_split_leave_it_open()
    {
        Part whole = Block(0, 0, 0, 40, 50, 12) + Block(2.06, 0, 12, 40, 50, 24) - Boss(1.03, 25, -1, 0.28, 14);
        Part split = new(((Shape)Joined(Joined(Block(0, 0, 0, 1.03, 50, 12), Block(1.03, 0, 0, 40, 50, 12)), Block(2.06, 0, 12, 40, 50, 24))).Cut((Shape)Boss(1.03, 25, -1, 0.28, 14), new BooleanOptions { Simplify = false }).Value.Shape);
        double Added(Part part)
        {
            Result<Part> made = Fillet(part, At(part, 12, static p => (Math.Abs(p.X) < 1e-6 || Math.Abs(p.X - 2.06) < 1e-6) && p.Y is >= 0 and <= 50), 1);
            return made.IsSuccess ? made.Value.Volume - part.Volume : double.NaN;
        }
        double right = Added(whole), made = Added(split);
        Assert.Equal(-0.0079, right, 1e-4);
        Assert.True(double.IsNaN(made) || Math.Abs(made - right) < 1e-5, $"{made} for {right}");
    }

    // The face falls away towards the edge, tangent to the flat: the ball rolls onto the flat and reaches further there than on the face
    // it started on
    // Behind the inside corner of an L or a T, every top edge and the upright rounded: the round follows the upright's arc, so a hole is in the square two
    // sharp walls would mitre in and yet clear of it. Right figures from the layers of the round, less the hole's columns
    [Theory]
    [InlineData(false, "dimple", 2.1, 2.0, 5156.656096)]
    [InlineData(false, "hole", 2.1, 2.0, 5148.858663)]
    [InlineData(false, "pocket", 1.5, 1.0, 5210.691998)]
    [InlineData(true, "dimple", 2.1, 2.0, 4536.141624)]
    [InlineData(true, "hole", 2.1, 2.0, 4528.344191)]
    [InlineData(true, "pocket", 1.5, 1.0, 4582.950698)]
    public void A_hole_behind_an_inside_corner_that_the_rounds_do_not_reach_is_left_alone(bool tee, string hole, double gap, double radius, double volume)
    {
        double x = tee ? 5 : 4, size = hole switch { "dimple" => 0.3, "hole" => 0.5, _ => 0.35 }, off = (gap + size) / Math.Sqrt(2);
        Part tool = hole switch
        {
            "dimple" => Boss(x - off, 3 - off, 9.8, size, 2),
            "hole" => Boss(x - off, 3 - off, -1, size, 12),
            _ => Block(x - off - size, 3 - off - size, 9, x - off + size, 3 - off + size, 12),
        };
        Part Round(Part part) => Fillet(part, Rounded(part), radius).Value;
        Part made = Round(CornerWith(tee, tool));
        Assert.True(made.IsValid);
        Assert.Equal(volume, made.Volume, 1e-5);
    }

    // How far a hole's near side is from each wall's line, for a round of 2: in the mitre's square and clear, within the radius of the corner, or past the
    // square. Then uprights of a radius of their own
    [Theory]
    [InlineData(1.4, 1.4, 2.0)]
    [InlineData(1.5, 1.9, 2.0)]
    [InlineData(0.5, 1.9, 2.0)]
    [InlineData(1.01, 1.01, 2.0)]
    [InlineData(0.4, 0.8, 2.0)]
    [InlineData(1.9, 1.9, 2.0)]
    [InlineData(1.4, 1.4, 1.0)]
    [InlineData(0.4, 0.8, 1.0)]
    [InlineData(1.4, 1.4, 3.0)]
    public void A_hole_near_an_inside_corner_is_cut_as_deep_as_without_the_rounds(double fromOne, double fromOther, double upright)
    {
        Part tool = Boss(4 - fromOne - 0.5, 3 - fromOther - 0.5, -1, 0.5, 12), sharp = CornerWith(false, tool), whole = CornerWith(false, Block(50, 50, 0, 51, 51, 1));
        Part Round(Part part) => Fillet(part, Rounded(part).Select(e => new EdgeFillet(e, Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 1 ? upright : 2))).Value;
        Part made = Round(sharp);
        Assert.True(made.IsValid);
        Assert.Equal((Round(whole) - tool).Volume, made.Volume, 1e-5);
    }

    private static Part CornerWith(bool tee, Part tool)
    {
        Part part = tee ? Block(-15, -10, 0, 15, 10, 10) - Block(5, 3, -5, 17, 11, 15) - Block(-17, 3, -5, -5, 11, 15) : Block(-15, -10, 0, 15, 10, 10) - Block(4, 3, -5, 16, 11, 15);
        return part - tool;
    }

    // The straight edges of the top's outline, and the inside uprights
    private static Edge[] Rounded(Part part)
    {
        Edge[] lines = [.. part.Edges().Where(static e => e.GeometryKind == GeometryKind.Line)];
        bool On(Edge e, Func<Point3D, bool> on) => on(e.PositionAt(0)) && on(e.PositionAt(1));
        bool Is(double a, double b) => Math.Abs(a - b) < 1e-6;
        return [.. lines.Where(e => On(e, p => Is(p.Z, 10)) && (On(e, static p => p.Y > 3 - 1e-6) || On(e, p => Is(Math.Abs(p.X), 15)) || On(e, p => Is(p.Y, -10)))),
                .. lines.Where(e => On(e, p => Is(p.Y, 3) && Math.Abs(p.X) < 6) && !Is(e.PositionAt(0).Z, e.PositionAt(1).Z))];
    }

    [Fact]
    public void A_round_that_rolls_down_onto_a_flat_reaches_as_far_as_it_does_on_the_flat()
    {
        const double fall = Math.PI / 18;
        double radius = 1 / Math.Sin(fall), low = radius * (1 - Math.Cos(fall)), half = radius * (1 - Math.Cos(fall / 2));
        Edge[] section = [.. new Polyline([new(1, 0, 0), new(33, 0, 0), new(33, 0, -12), new(0, 0, -12), new(0, 0, -low)]).Edges(),
                          .. new ThreePointArc(new(0, 0, -low), new(1 - radius * Math.Sin(fall / 2), 0, -half), new(1, 0, 0)).Edges()];
        Part bar = Extrude(FillOutline(section).Value, 30).Value;
        double y = bar.Vertices().Average(static v => v.Position.Y);
        Part part = bar + Boss(11.7, y, -1, 8, 15);
        Edge end = At(part, -low, static p => Math.Abs(p.X) < 1e-6).Single();
        bool Foot(Point3D p) => Math.Abs(p.DistanceTo(new Point3D(11.7, y, 0)) - 8) < 1e-6;
        Result<Part> made = Fillet(part, [end, .. At(part, 0, Foot)], 2);
        Assert.True(made.IsSuccess);
        Assert.Equal(20.6283, made.Value.Volume - part.Volume, 1e-3);
    }

    // On a round bar, whose face has a seam: the hole's rim and the peg's foot are clear of one another
    [Fact]
    public void A_pegs_foot_and_a_holes_rim_beside_it_on_a_round_bar_are_both_rounded()
    {
        Part bar = Placement.Rotation(y: Angle.FromDegrees(90)) * new Cylinder(14, 80);
        Part part = bar + Boss(0, 0, 0, 6, 30) - Boss(13.5, 0, 0, 4, 30);
        Edge[] Ring(double x, double r) => [.. part.Edges().Where(e => new[] { 0.0, 0.31, 0.5 }.All(t => e.PositionAt(t) is { Z: > 5 and < 25 } p && Math.Abs(Math.Sqrt((p.X - x) * (p.X - x) + p.Y * p.Y) - r) < 1e-5))];
        Edge[] rim = Ring(13.5, 4), foot = Ring(0, 6);
        double one = Fillet(part, rim, 1).Value.Volume, two = Fillet(part, foot, 1).Value.Volume;
        Part both = Fillet(part, [.. rim, .. foot], 1).Value;
        Assert.True(both.IsValid);
        Assert.Equal(one + two - part.Volume, both.Volume, 1e-4);
    }

    // A slot that runs into a wall's foot: its long side is clear of the foot on the floor they share, and the wall doesn't go on into the floor. An
    // edge of the wall asked for as well had the two taken for one face, and the refusal named the slot's side. It is
    // the two edges at the post's corner that can't be built here
    [Fact]
    public void A_slots_side_is_not_measured_against_the_wall_the_foot_beside_it_is_on()
    {
        const double x = 47.929, half = 2.35;
        double at = Math.Sqrt(half * half - 1.3775 * 1.3775);
        Part part = Block(0, 0, 0, 60, 30.1, 5.4) + Block(0, 0, 0, 60, 5.4, 24) + Block(0, 24.7, 0, 60, 30.1, 10.1) + Block(16.3755, 0, 0, 20.0755, 30.1, 13.9)
                    - Block(x - half, 6.7775, -1, x + half, 12.8775, 60) - Boss(x, 6.7775, -1, half, 60) - Boss(x, 12.8775, -1, half, 60);
        Edge On(double px, double py, double pz) => part.Edges().Single(e => e.DistanceTo(new Point3D(px, py, pz)) < 1e-6);
        Edge[] edges = [On(x - at, 5.4, 15), On(x + half, 10, 5.4), On(20.0755, 27, 10.1), On(20.0755, 24.7, 8), On(55, 5.4, 5.4)];
        Result<Part> made = Fillet(part, edges, 1.27);
        Assert.DoesNotContain("apart on one face", made.IsSuccess ? "" : made.Error!.Message, StringComparison.Ordinal);
    }

    // A blind bore across a round bar: the bar falls away from the rim at the bore's sides, so the ball there comes to rest on the wall at
    // sqrt((R - r)^2 - (b + r)^2) above the floor, far below where it would by the angle at the rim. Past where the floor's ball rests on it the two
    // overlap; built in one they gave -306.474 for -309.678
    [Theory]
    [InlineData(2.0, true)]
    [InlineData(2.91, false)]
    public void A_bores_rim_and_floor_in_a_round_bar_overlap_where_the_balls_rest_on_its_wall(double radius, bool clear)
    {
        Part bar = Placement.Rotation(y: Angle.FromDegrees(90)) * new Cylinder(13.1, 80);
        Part part = bar - Boss(0, 0, 0, 7.2, 30);
        Edge[] Ring(Func<double, bool> z) => [.. part.Edges().Where(e => new[] { 0.0, 0.31, 0.5 }.All(t => e.PositionAt(t) is var p && z(p.Z) && Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 7.2) < 1e-5))];
        Edge[] rim = Ring(static z => z > 5), floor = Ring(static z => Math.Abs(z) < 1e-6);
        double rests = Math.Sqrt((13.1 - radius) * (13.1 - radius) - (7.2 + radius) * (7.2 + radius));
        Assert.Equal(clear, rests > radius);
        Result<Part> made = Fillet(part, [.. rim, .. floor], radius);
        Assert.Equal(clear, made.IsSuccess);
        if (clear)
        {
            Assert.Equal(Fillet(part, rim, radius).Value.Volume + Fillet(part, floor, radius).Value.Volume - part.Volume, made.Value.Volume, 1e-3);
        }
    }

    // A keyway that stops short of a shoulder: its side's chamfer ends where the keyway does, clear of the shoulder's by more than it bends round the
    // bar, though a quarter more of each would touch. Nearer than the shoulder's own length they overlap at the keyway's end
    [Theory]
    [InlineData(1.056, true)]
    [InlineData(0.7, false)]
    public void Chamfers_on_a_round_bar_are_measured_round_it(double gap, bool clear)
    {
        const double length = 0.81;
        Part part = Boss(0, 0, 0, 9, 20) + Boss(0, 0, 20, 14, 20) - Block(5, -1.5, 4, 20, 1.5, 20 - gap);
        Edge side = part.Edges().Single(e => e.Length > 10 && e.GeometryKind == GeometryKind.Line && new[] { 0.0, 1.0 }.All(t => e.PositionAt(t) is { X: > 8 and < 9 } p && Math.Abs(p.Y - 1.5) < 1e-6));
        Edge foot = At(part, 20, static p => Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 9) < 1e-6).Single();
        Result<Part> made = Chamfer(part, [side, foot], length);
        Assert.Equal(clear, made.IsSuccess);
        if (clear)
        {
            Assert.Equal(Chamfer(part, [side], length).Value.Volume + Chamfer(part, [foot], length).Value.Volume - part.Volume, made.Value.Volume, 1e-5);
        }
    }

    // The flat bends a little between the edge and the boss's foot, and a ball rolls over the bend
    [Theory]
    [InlineData(2.0)]
    [InlineData(3.5)]
    [InlineData(5.0)]
    [InlineData(8.0)]
    public void A_flat_that_bends_a_little_between_the_edges_is_one_to_a_ball(double degrees)
    {
        double down = -0.6 * Math.Tan(degrees * Math.PI / 180);
        Point3D[] section = [new(0, 0, -12), new(0, 0, down), new(0.6, 0, 0), new(33, 0, 0), new(33, 0, -12)];
        Part bar = Extrude(FillOutline(new Polyline(section, true).Edges()).Value, 30).Value;
        double y = bar.Vertices().Average(static v => v.Position.Y);
        Part part = bar + Boss(11, y, -1, 8, 15);
        Edge end = At(part, down, static p => Math.Abs(p.X) < 1e-6).Single();
        bool Foot(Point3D p) => Math.Abs(p.DistanceTo(new Point3D(11, y, 0)) - 8) < 1e-6;
        Result<Part> made = Fillet(part, [end, .. At(part, 0, Foot)], 2);
        Part first = Fillet(part, [end], 2).Value;
        Result<Part> then = Fillet(first, At(first, 0, Foot), 2);
        if (made.IsSuccess)
        {
            Assert.Equal(then.Value.Volume, made.Value.Volume, 1e-4);
        }
        Assert.True(made.IsSuccess || degrees > 5);
    }
}
