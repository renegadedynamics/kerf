using Kerf.Booleans;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// Rounds that need more of the part than there is (kernel decisions 88714 to 88716): past the end of a face beside the edge, at the mouth of
/// a pocket in a rounded block, and at the foot of a boss that touches a wall. Every volume is worked out by hand.
/// </summary>
public class FilletCarriedOnTests
{
    private static readonly Alignment Low = new(Align.Minimum, Align.Minimum, Align.Minimum), Centered = new(Align.Center, Align.Center, Align.Minimum);

    // What a round of radius 1 leaves of the square corner it stands in
    private const double Corner = 1 - Math.PI / 4;

    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation(x0, y0, z0) * (Part)new Box(x1 - x0, y1 - y0, z1 - z0, align: Low);

    private static Part Rod(double x, double y, double z, double r, double h) => Placement.Translation(x, y, z) * (Part)new Cylinder(r, h, align: Centered);

    private static Part Upright(double z, double h, params (double X, double Y)[] outline) =>
        Placement.Translation(0, 0, z) * (Part)Extrude((Sketch)new Polygon(outline.Select(static p => new Point3D(p.X, p.Y, 0))), h).Value;

    private static Edge At(Part part, double x, double y, double z) => part.Edges().OrderBy(e => e.DistanceTo(new Point3D(x, y, z))).First();

    private static bool PastEnd(Result<Part> made) => made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastFaceEnd);

    private static void Right(Result<Part> made, double volume, double within = 1e-7)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Single(made.Value.Solids());
        Assert.Equal(volume, made.Value.Volume, volume * within);
    }

    // The sum of a function over 0 to h, by its middles
    private static double Sum(double h, Func<double, double> of)
    {
        const int steps = 20000;
        return Enumerable.Range(0, steps).Sum(i => of((i + 0.5) * h / steps)) * h / steps;
    }

    // How far a round of radius r has come away from its wall at a depth
    private static double Away(double r, double depth) => depth >= r ? 0 : r - Math.Sqrt(r * r - (r - depth) * (r - depth));

    // A block with every edge rounded by r, a pocket as wide as its flat top from the top down to a depth
    private static Part Pocketed(double x, double y, double z, double r, double depth, out double volume)
    {
        Part block = Block(0, 0, 0, x, y, z);
        block = Fillet(block, block.Edges(), r).Value;
        double a = x - 2 * r, b = y - 2 * r, c = z - 2 * r;
        volume = a * b * c + 2 * r * (a * b + b * c + c * a) + Math.PI * r * r * (a + b + c) + 4 * Math.PI * r * r * r / 3 - a * b * depth;
        return block - Block(r, r, z - depth, x - r, y - r, z + 1);
    }

    [Theory]
    [InlineData(2)]
    [InlineData(0.3)]
    [InlineData(9)]
    public void An_inside_edge_at_the_mouth_of_a_pocket_in_a_rounded_block_is_rounded_flush_with_the_mouth(double r)
    {
        Part block = Pocketed(40, 34, 30, 5, 20, out double volume);
        Result<Part> made = Fillet(block, [At(block, 5, 5, 20)], r);
        Right(made, volume + 20 * r * r * Corner);
        Assert.False(PastEnd(made));

        // A flat end where the pocket opens
        Assert.Contains(made.Value.Faces(), f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.PositionAt(0.5, 0.5).Z - 30) < 1e-9 && Math.Abs(f.Area - r * r * Corner) < 1e-6);
    }

    [Fact]
    public void Two_such_edges_take_a_radius_each()
    {
        Part block = Pocketed(40, 34, 30, 5, 20, out double volume);
        Right(Fillet(block, [new EdgeFillet(At(block, 5, 5, 20), 3), new EdgeFillet(At(block, 35, 5, 20), 6)]), volume + 20 * (9 + 36) * Corner);
    }

    [Fact]
    public void All_the_inside_edges_of_such_a_pocket_are_rounded_together()
    {
        Part block = Pocketed(40, 34, 30, 5, 20, out double volume);
        Edge[] inside = [.. block.Edges().Where(static e => e.PositionAt(0.5) is var p && p.X > 4.9 && p.X < 35.1 && p.Y > 4.9 && p.Y < 29.1 && p.Z > 9.9 && p.Z < 29.9)];
        Assert.Equal(8, inside.Length);

        // Over the floor the corners' rounds share what a ball leaves of a cube's corner: along each of three edges, less it twice
        const double r = 3;
        double corner = r * r * r * (1 - Math.PI / 6), along = r * r * Corner;
        Right(Fillet(block, inside, r), volume + 4 * (20 - r) * along + 2 * (30 - 2 * r + 24 - 2 * r) * along + 4 * corner);
    }

    [Fact]
    public void A_post_clear_of_the_round_is_left_alone_and_one_that_stands_in_it_is_refused()
    {
        // At 45 degrees the round of 4 is 1.17 from each wall
        Part block = Pocketed(40, 34, 30, 5, 20, out double volume), clear = block + Block(6.3, 6.3, 9, 9, 9, 27), stands = block + Block(6, 6, 9, 9, 9, 27);
        Right(Fillet(clear, [At(clear, 5, 5, 20)], 4), volume + 2.7 * 2.7 * 17 + 20 * 16 * Corner);
        Assert.True(Fillet(stands, [At(stands, 5, 5, 20)], 4).IsFailure);
    }

    [Fact]
    public void A_hole_across_the_corner_near_the_mouth_is_refused()
    {
        Part block = Pocketed(40, 34, 30, 5, 20, out _) - Placement.Translation(7, 6, 28) * (Placement.Rotation(x: Angle.FromDegrees(90)) * (Part)new Cylinder(0.25, 9, align: Centered));
        Assert.True(Fillet(block, [At(block, 5, 5, 20)], 4.5).IsFailure);
    }

    // A slab 100 x 60 x 30 with a basin whose front rim is 1 wide and whose front wall leans 19 over 20 (SolidCore's case 1080)
    private static Part Basin()
    {
        // From the top, 20 to 80 by 1 to 50, to the floor 20 down, 30 to 70 by 20 to 40: two prisms' common part
        Part along = Placement.Rotation(x: Angle.FromDegrees(90)) * Upright(-60, 60, (30, 10), (70, 10), (80, 30), (20, 30));
        Part across = Placement.Rotation(y: Angle.FromDegrees(90)) * Upright(0, 100, (-10, 20), (-10, 40), (-30, 50), (-30, 1));
        return Block(0, 0, 0, 100, 60, 30) - (along & across);
    }

    [Fact]
    public void A_round_wider_than_the_rim_of_a_basin_goes_on_past_it_with_a_warning()
    {
        Part slab = Basin();
        Assert.Equal(180000 - 20 * (60 * 49 + 40 * 20 + 4 * 50 * 34.5) / 6, slab.Volume, 1e-6);
        Result<Part> made = Fillet(slab, [At(slab, 50, 1, 30)], 4);

        // The rim's top and the wall meet at 133.5 degrees, so the ball touches the top at y = -0.717 and the wall as far down. Between the end
        // walls carried on, the round is 30 + z long at a height z; only what is over the slab, y > 0, is taken
        double contact = 4 / Math.Tan(Math.Acos(-19 / Math.Sqrt(761)) / 2);
        double taken = Sum(contact * 20 / Math.Sqrt(761), d => (60 - d) * (1 + 0.95 * d - Math.Max(0, 1 - contact + Math.Sqrt(16 - (4 - d) * (4 - d)))));
        Right(made, slab.Volume - taken, 1e-7);
        Assert.True(PastEnd(made));
    }

    [Theory]
    [InlineData(8, true)]
    [InlineData(7.5, true)]
    [InlineData(6.5, false)]
    public void A_blocks_top_outline_goes_on_past_a_wall_that_ends_at_a_notch(double r, bool past)
    {
        Part block = Block(0, 0, 0, 40, 30, 10) - Block(35, -1, -1, 41, 5, 3);
        Result<Part> made = Fillet(block, block.Edges().Where(static e => Math.Abs(e.PositionAt(0).Z - 10) < 1e-9 && Math.Abs(e.PositionAt(1).Z - 10) < 1e-9), r);

        // The whole block's round, mitred at its corners, less the part of it in the notch: there, at each depth d under 7, all of
        // the notch's square but the square left between the two rounds
        double whole = Sum(r, d => 1200 - (40 - 2 * Away(r, d)) * (30 - 2 * Away(r, d)));
        double inNotch = r <= 7 ? 0 : Sum(r - 7, d => 25 - Math.Pow(5 - Away(r, 7 + d), 2));
        Right(made, 12000 - 75 - whole + inNotch, 1e-6);
        Assert.Equal(past, PastEnd(made));
    }

    [Theory]
    [InlineData(9.999, false)]
    [InlineData(10, false)]
    [InlineData(10.01, true)]
    [InlineData(12, true)]
    [InlineData(17, true)]
    public void A_holes_rim_is_rounded_past_the_plates_far_side(double r, bool past)
    {
        Part plate = Block(-30, -30, 0, 30, 30, 10) - Rod(0, 0, -1, 5, 12);
        Result<Part> made = Fillet(plate, [At(plate, 5, 0, 10)], r);
        Right(made, 36000 - Math.PI * Sum(10, d => Math.Pow(5 + Away(r, d), 2)), 1e-6);
        Assert.Equal(past, PastEnd(made));
    }

    [Theory]
    [InlineData(9.999, false)]
    [InlineData(10, false)] // The wall used up exactly: past nothing
    [InlineData(10.01, true)]
    [InlineData(13, true)]
    public void An_arc_over_a_round_wall_is_rounded_by_the_walls_height_and_more(double r, bool past)
    {
        Part corner = Block(0, 0, 0, 40, 40, 10) - Rod(0, 0, -1, 12, 12);
        Result<Part> made = Fillet(corner, [At(corner, 12 * Math.Sqrt(0.5), 12 * Math.Sqrt(0.5), 10)], r);
        Right(made, 16000 - Math.PI / 4 * Sum(10, d => Math.Pow(12 + Away(r, d), 2)), 1e-6);
        Assert.Equal(past, PastEnd(made));
    }

    // A wall 20 high whose top is 2 wide at one end and 6 at the other
    private static Part Taper() => Upright(0, 20, (0, 0), (30, 0), (30, 6), (0, 2));

    [Fact]
    public void A_wall_wide_enough_at_one_end_only_is_rounded_all_along()
    {
        Part wall = Taper();
        Result<Part> made = Fillet(wall, [At(wall, 15, 0, 20)], 4);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(120 * 20 - Taken(4), made.Value.Volume, 1e-3);

        // The fillet's own walk builds it, without the warning. At each distance y from the edge the round is as deep as its circle, over the length where the wall is that thick
        static double Taken(double r) => Sum(r, y => Away(r, y) * (y <= 2 ? 30 : 30 - (y - 2) * 7.5));
    }

    [Fact]
    public void Edges_past_a_faces_end_picked_together_are_as_one_after_the_other()
    {
        Part wall = Taper();
        Edge top = At(wall, 15, 0, 20), bottom = At(wall, 15, 0, 0);
        Result<Part> together = Fillet(wall, [top, bottom], 4);
        Part first = Fillet(wall, [bottom], 4).Value;
        Part second = Fillet(first, [At(first, 15, 0, 20)], 4).Value;
        Right(together, second.Volume, 1e-6);
    }

    [Fact]
    public void What_the_face_carried_on_would_run_into_is_refused()
    {
        // A block in the notch, 0.8 under the end of the wall that a round of 7.5 needs 0.5 more of
        Part block = Block(0, 0, 0, 40, 30, 10) - Block(35, -1, -1, 41, 5, 3) + Block(34, 1, 0, 38, 6, 2.2);
        Edge[] top = [.. block.Edges().Where(static e => Math.Abs(e.PositionAt(0).Z - 10) < 1e-9 && Math.Abs(e.PositionAt(1).Z - 10) < 1e-9)];
        Assert.True(Fillet(block, top, 6.5).IsSuccess);
        Assert.True(Fillet(block, top, 7.5).IsFailure);
    }

    [Fact]
    public void The_largest_radius_is_still_the_one_that_keeps_the_faces()
    {
        Part block = Block(0, 0, 0, 40, 30, 10) - Block(35, -1, -1, 41, 5, 3);
        Edge[] top = [.. block.Edges().Where(static e => Math.Abs(e.PositionAt(0).Z - 10) < 1e-9 && Math.Abs(e.PositionAt(1).Z - 10) < 1e-9)];
        Assert.InRange(block.FindMaximumFilletRadius(top).Value, 6.9, 7.0001);
    }

    // The mean height over a circle, of what a round (or a chamfer) of d adds at the foot of a boss of R, by how much of each circle is over the plate
    private static double Foot(double R, double d, bool chamfer, Func<double, double> share) =>
        Sum(d, w => (chamfer ? d - w : Away(d, w)) * 2 * Math.PI * (R + w) * share(R + w));

    [Theory]
    [InlineData(2, false)]
    [InlineData(0.75, true)]
    [InlineData(0.2, false)]
    public void The_foot_of_a_boss_that_touches_a_wall_at_its_seam_ends_flush_with_the_wall(double d, bool chamfer)
    {
        // SolidCore's case 12060: the foot is one whole circle, its vertex at the wall x = 3
        Part part = Block(-9, -6, -9, 3, 6, 0) + Rod(0, 0, 0, 3, 17);
        Edge[] foot = [.. part.Edges().Where(static e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z) < 1e-9)];
        Edge ring = Assert.Single(foot);
        Result<Part> made = chamfer ? Chamfer(part, [ring], d) : Fillet(part, [ring], d);

        // Of a circle of rho, the part past the wall is the arc within acos(3 / rho) either side of x
        double added = Foot(3, d, chamfer, static rho => 1 - Math.Acos(Math.Min(1, 3 / rho)) / Math.PI);
        Right(made, 1296 + 153 * Math.PI + added, 1e-6);
        Assert.DoesNotContain(made.Diagnostics, static x => x.Severity == Severity.Warning);
    }

    // The rest were found by an attack on the above: each was built wrong, without a word, or more than it should have been

    [Fact]
    public void An_inside_edge_that_ends_on_a_face_beside_a_rounded_opening_goes_all_the_way_to_it()
    {
        // An L-shaped pocket: three of its corners end at the rounding and two on the flat top
        Part block = Block(0, 0, 0, 60, 50, 30);
        block = Fillet(block, block.Edges(), 5).Value - Upright(12, 30, (5, 5), (55, 5), (55, 25), (30, 25), (30, 45), (5, 45));
        Edge[] corners = [At(block, 5, 5, 20), At(block, 55, 5, 20), At(block, 55, 25, 20), At(block, 30, 45, 20), At(block, 5, 45, 20)];
        Result<Part> made = Fillet(block, corners, 4);
        Right(made, block.Volume + 5 * 18 * 16 * Corner);
        Assert.DoesNotContain(made.Diagnostics, static x => x.Severity == Severity.Warning);
    }

    [Fact]
    public void An_edge_that_ends_on_the_wall_another_round_goes_past_isnt_cut_short()
    {
        // An angle bracket 3 thick: the round of 4.5 on the upright's outer edge goes on past the wall, over the start of the foot's front edge
        Part bracket = Block(0, 0, 0, 40, 20, 3) + Block(0, 0, 0, 3, 20, 18);
        Edge upright = At(bracket, 0, 0, 10), foot = At(bracket, 20, 0, 3);
        Result<Part> made = Fillet(bracket, [upright, foot], 4.5);

        // Each takes what it takes alone, and what both take, in the bracket's corner, goes once
        Part one = bracket - Fillet(bracket, [upright], 4.5).Value, other = bracket - Fillet(bracket, [foot], 4.5).Value;
        double both = (one & other).Volume;
        Assert.InRange(both, 0.3, 0.5);
        Right(made, bracket.Volume - one.Volume - other.Volume + both);
        Assert.Equal(232.0184, bracket.Volume - made.Value.Volume, 1e-3);
        Assert.True(PastEnd(made));
    }

    [Fact]
    public void A_bolts_foot_is_no_wider_than_its_heads_flat()
    {
        double side = 6 * Math.Sqrt(3);
        Part bolt = Upright(0, 8, (12, 0), (6, side), (-6, side), (-12, 0), (-6, -side), (6, -side)) + Rod(0, 0, 0, 6, 28);
        Edge[] foot = [bolt.Edges().Single(static e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 8) < 1e-9)];
        Assert.InRange(bolt.FindMaximumFilletRadius(foot).Value, 4.38, side - 6 + 1e-6);
        Assert.True(Fillet(bolt, foot, 15).IsFailure);

        Part shaft = Rod(0, 0, 0, 6.5, 8) + Rod(0, 0, 0, 6, 20);
        Edge[] shoulder = [shaft.Edges().Single(static e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 8) < 1e-9 && Math.Abs(e.Radius!.Value - 6) < 1e-9)];
        Assert.True(Chamfer(shaft, shoulder, 3).IsFailure);
        Assert.True(Fillet(shaft, shoulder, 3).IsFailure);

        // Nor a counterbore's than its floor, round a square hole
        Part bore = Block(-20, -20, 0, 20, 20, 20) - Block(-5, -5, -1, 5, 5, 40) - Rod(0, 0, 12, 7.6, 20);
        Edge[] floor = [bore.Edges().Single(static e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 12) < 1e-9)];
        Assert.True(Fillet(bore, floor, 0.5).IsSuccess);
        Assert.True(Fillet(bore, floor, 1.5).IsFailure);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(300)]
    public void An_opening_that_falls_away_or_has_a_hole_by_it_is_refused_however_large_the_part(double slab)
    {
        // The bar's top is a cylinder, level at the pocket's edge only
        Part crest = Block(6, -6, -40, 90, 6, -6) + Rod(6, 0, -40, 6, 34) + Placement.Translation(6, 0, -6) * (Placement.Rotation(y: Angle.FromDegrees(90)) * (Part)new Cylinder(6, 84, align: Centered))
                     + Placement.Translation(6, 0, -6) * (Part)new Sphere(6) - Block(6, 0, -15, 60, 5, 5);
        Part vented = Pocketed(40, 34, 30, 5, 20, out _) - Placement.Translation(6.4, 5.5, 29.8) * (Placement.Rotation(x: Angle.FromDegrees(90)) * (Part)new Cylinder(0.18, 7, align: Centered));
        if (slab > 0)
        {
            crest += Block(-slab, -slab, -slab - 40, slab, slab, -39);
            vented += Block(-slab, -slab, -slab, slab, slab, 1);
        }
        Assert.True(Fillet(crest, [At(crest, 6, 0, -5)], 4).IsFailure);
        Assert.True(Fillet(vented, [At(vented, 5, 5, 20)], 4).IsFailure);
    }

    [Fact]
    public void Where_a_ribs_upright_edge_goes_past_it_no_faces_are_left_split()
    {
        Part part = Block(0, 0, 0, 40, 30, 3) + Block(18, 0, 0, 20, 30, 20);
        Part made = Fillet(part, [At(part, 20, 0, 12)], 5).Value;
        Assert.Equal(made.Clean().Faces().Count, made.Faces().Count);
    }

    // Two parts as one, the faces where they meet left split
    private static Part Glued(Part a, Part b) => new(((Shape)a).Fuse((Shape)b, new BooleanOptions { Simplify = false }).Value.Shape);

    [Theory]
    [InlineData(2.2, 15)]
    [InlineData(3.4, 14)]
    public void A_foot_split_in_two_tagged_faces_stays_so(double r, int faces)
    {
        // Under the rib's thickness an ordinary round, over it one that goes past the rib and uses its face there up
        Part part = Glued(Block(0, 0, 0, 25, 30, 3) + Block(8, 0, 0, 10.4, 30, 20), Block(25, 0, 0, 90, 30, 3));
        part = part.WithTag("red", part.Faces().OrderBy(static f => f.Center().DistanceTo(new Point3D(17, 15, 3))).First())
                   .WithTag("blue", part.Faces().OrderBy(static f => f.Center().DistanceTo(new Point3D(57, 15, 3))).First())
                   .WithTag("seam", At(part, 25, 15, 3));
        Assert.Equal(14, part.Faces().Count);
        Result<Part> made = Fillet(part, [At(part, 8, 0, 12)], r);
        Right(made, part.Volume - 17 * Sum(Math.Min(r, 2.4), d => Away(r, d)), 1e-6);
        Assert.InRange(made.Value.Faces().Count, faces, 15);
        // Where the round goes through the rib the foot's two sides are one face
        double red = r < 2.4 ? 14.6 * 30 : 22.6 * 30 + Sum(2.4, d => Away(r, d));
        Assert.Equal(red, made.Value.TaggedFace("red").Value.Area, 1e-5);
        Assert.Equal(65 * 30.0, made.Value.TaggedFace("blue").Value.Area, 1e-6);
        Assert.Equal(30, made.Value.TaggedEdge("seam").Value.Length, 1e-6);
    }

    [Fact]
    public void A_peg_in_two_pieces_under_a_rounded_pocket_stays_in_two()
    {
        Part block = Pocketed(40, 34, 30, 5, 20, out double volume);
        Part split = Glued(Glued(block, Block(15, 12, -6, 20, 20, 0)), Block(20, 12, -6, 25, 20, 0));
        Result<Part> made = Fillet(split, [At(split, 5, 5, 20)], 2);
        Right(made, volume + 10 * 8 * 6 + 20 * 4 * Corner);
        Assert.Equal(split.Faces().Count + 2, made.Value.Faces().Count);
    }

    [Theory]
    [InlineData(2)]
    [InlineData(10)]
    public void A_ribs_upright_edge_that_faces_another_rib_is_rounded_as_it_is_without(double apart)
    {
        Part one = Block(0, 0, 0, 60, 20, 3) + Block(20, 0, 0, 23, 20, 20), two = one + Block(23 + apart, 0, 0, 26 + apart, 20, 20);
        double took = 17 * Sum(3, static d => Away(3.6, d));
        foreach (Part part in new[] { one, two })
        {
            foreach (double x in new[] { 20, 23 })
            {
                Result<Part> made = Fillet(part, [At(part, x, 0, 12)], 3.6);
                Right(made, part.Volume - took, 1e-6);
                Assert.True(PastEnd(made));
            }
        }
    }

    [Theory]
    [InlineData(2.9999, false)]
    [InlineData(3, false)]
    [InlineData(3.00000003, false)]
    [InlineData(3.003, true)]
    public void A_radius_the_same_as_a_ribs_thickness_is_built(double r, bool past)
    {
        Part part = Block(0, 0, 0, 40, 25, 3) + Block(15, 0, 0, 18, 25, 24);
        Result<Part> made = Fillet(part, [At(part, 15, 0, 12)], r);
        Right(made, part.Volume - 21 * Sum(Math.Min(r, 3), d => Away(r, d)), 1e-7);
        Assert.Equal(past, PastEnd(made));
    }

    [Fact]
    public void A_radius_a_hair_over_a_ribs_thickness_is_never_silent()
    {
        Part part = Block(0, 0, 0, 40, 25, 3) + Block(15, 0, 0, 18, 25, 24);
        Result<Part> made = Fillet(part, [At(part, 15, 0, 12)], 3.00001);
        Assert.True(made.IsFailure || PastEnd(made));
    }

    [Theory]
    [InlineData(20, true)]
    [InlineData(33.8, true)]
    [InlineData(34, false)] // A sliver 0.06 thick would be left
    [InlineData(35, false)] // Nothing would
    public void Past_both_faces_of_a_cube_it_is_built_while_something_is_left(double r, bool built)
    {
        Part cube = Block(0, 0, 0, 10, 10, 10);
        Result<Part> made = Fillet(cube, [At(cube, 0, 0, 5)], r);
        // A chamfer of a cube's edge past both faces is refused at any length
        Assert.Contains("the most that fits is 10,", Chamfer(cube, [At(cube, 0, 0, 5)], r).Error!.Message, StringComparison.Ordinal);
        if (!built)
        {
            Assert.True(made.IsFailure);
            Assert.Contains("the most that fits is 10,", made.Error!.Message, StringComparison.Ordinal);
            return;
        }
        Right(made, 10 * Sum(10, d => 10 - Math.Min(10, Away(r, d))), 1e-4);
        Assert.Contains("BOTH faces", Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd).Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(2, 2)]
    [InlineData(2, 3.9)]
    [InlineData(10, 11.95)]
    public void The_largest_radius_past_both_faces_is_still_the_one_that_keeps_them(double notch, double slot)
    {
        Part block = Block(0, 0, 0, 40, 4, 10) - Block(notch, 1.5, -1, notch + 2, 4.5, 11) - Block(slot, -1, -1, slot + 2, 5, 8.5);
        Edge edge = At(block, 30, 0, 10);
        Assert.Equal(1.5, block.FindMaximumFilletRadius([edge]).Value, 1e-6);
        Assert.Equal(1.5, block.FindMaximumChamferDistance([edge]).Value, 1e-6);
        Part column = Block(0, 0, 0, 2, 2, 20);
        Assert.Equal(2, column.FindMaximumFilletRadius([At(column, 2, 0, 10)]).Value, 1e-6);
    }

    [Fact]
    public void Four_ribs_upright_edges_are_rounded_together_each_past_its_rib()
    {
        Part part = Block(0, 0, 0, 80, 20, 3);
        for (int i = 0; i < 4; i++)
        {
            part += Block(8 + 18 * i, 0, 0, 11 + 18 * i, 20, 20);
        }
        Result<Part> made = Fillet(part, [.. Enumerable.Range(0, 4).Select(i => At(part, 8 + 18 * i, 0, 12))], 3.6);
        Right(made, part.Volume - 4 * 17 * Sum(3, static d => Away(3.6, d)), 1e-6);
        Assert.True(PastEnd(made));
    }

    [Fact]
    public void Only_the_edge_that_runs_past_is_named_in_the_warning()
    {
        Part part = Block(0, 0, 0, 40, 30, 12) + Block(18, 0, 0, 20.4, 30, 30);
        Edge upright = At(part, 18, 0, 20), corner = At(part, 40, 0, 6);
        Result<Part> made = Fillet(part, [upright, corner], 3);
        Right(made, part.Volume - 18 * Sum(2.4, static d => Away(3, d)) - 12 * 9 * Corner, 1e-6);
        Assert.Single(Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd).Shapes);
    }

    [Fact]
    public void An_edge_given_twice_is_rounded_and_warned_of_as_given_once()
    {
        Part tube = Rod(0, 0, 0, 12, 20) - Rod(0, 0, -1, 10, 30);
        Edge rim = tube.Edges().Where(static e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.Radius!.Value - 12) < 1e-9).OrderBy(static e => -e.PositionAt(0.5).Z).First();
        Result<Part> once = Fillet(tube, [rim], 3), twice = Fillet(tube, [rim, rim], 3);
        Assert.Equal(once.Value.Volume, twice.Value.Volume, 1e-9);
        Assert.True(PastEnd(once));
        Assert.True(PastEnd(twice));
    }

    [Theory]
    [InlineData(1e-6, 90, 25, true)]
    [InlineData(1e-5, 0, 25, true)]
    [InlineData(0.1, 0, 25, true)]
    [InlineData(1, 90, 25, true)]
    [InlineData(1, 0, 5.5, true)]
    [InlineData(2.9999, 0, 25, true)]
    [InlineData(3, 0, 25, false)]
    [InlineData(3.0001, 90, 25, false)]
    [InlineData(1, 0, 4, false)]
    public void The_foot_of_a_boss_is_refused_where_a_wall_stands_nearer_than_its_round(double gap, double seam, double top, bool refused)
    {
        // The ball would rest on the wall's foot and leave less than the round. Where the plate drops away there instead, it can
        Part part = Block(-20, -20, 0, 6 + gap, 20, 5) + Placement.Rotation(z: Angle.FromDegrees(seam)) * Rod(0, 0, 0, 6, 20) + Block(6 + gap, -20, 0, 20, 20, top);
        Edge[] foot = [.. part.Edges().Where(static e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 5) < 1e-9)];
        Result<Part> made = Fillet(part, foot, 3);
        Assert.Equal(refused, made.IsFailure);
        if (refused)
        {
            Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.OffRound);
        }
        else if (gap >= 3)
        {
            Assert.Equal(2 * Math.PI * Sum(3, static h => Away(3, h) * (6 + h)), made.Value.Volume - part.Volume, 1e-3);
        }
    }

    [Fact]
    public void A_boss_between_two_walls_nearer_than_its_round_is_refused()
    {
        Part part = Block(-7, -30, 0, 6.0001, 30, 5) + Placement.Rotation(z: Angle.FromDegrees(20)) * Rod(0, 0, 0, 6, 30) + Block(6.0001, -30, 0, 40, 30, 25) + Block(-40, -30, 0, -7, 30, 25);
        Edge[] foot = [.. part.Edges().Where(static e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.5).Z - 5) < 1e-9)];
        Result<Part> made = Fillet(part, foot, 3);
        Assert.True(made.IsFailure);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.OffRound);
    }

    [Theory]
    [InlineData(1.5, 3)]
    [InlineData(1.5, 3.7)]
    [InlineData(1, 3)]
    public void A_round_wider_than_a_rib_isnt_taken_on_over_a_round_notch(double notch, double r)
    {
        // Past the notch is the other part of the rib's edge, which wasn't asked for
        Part part = Block(0, 0, 0, 40, 30, 10) + Block(5, 0, 10, 7, 30, 14) - Rod(7, 22.3, 10, notch, 10);
        Assert.True(Fillet(part, [At(part, 7, 27, 14)], r).IsFailure);
    }

    [Fact]
    public void A_smooth_run_of_edges_warns_where_one_that_wasnt_asked_for_goes_past()
    {
        // The side wall ends at a notch 7 down; the front, asked for, runs on into the side round the corner
        Part block = Block(0, 0, 0, 40, 30, 10);
        block = Fillet(block, [At(block, 40, 0, 5)], 9).Value - Block(35, 15, -1, 41, 22, 3);
        Edge front = At(block, 10, 0, 10), arc = At(block, 40 - 9 * (1 - Math.Sqrt(0.5)), 9 * (1 - Math.Sqrt(0.5)), 10), side = At(block, 40, 28, 10);
        Result<Part> one = Fillet(block, [front], 7.5), all = Fillet(block, [front, arc, side], 7.5);
        Assert.True(one.IsSuccess, one.Error?.Message);
        Right(all, one.Value.Volume);
        Assert.Single(Assert.Single(one.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd).Shapes);
        Assert.True(PastEnd(all));
        Assert.False(PastEnd(Fillet(block, [front], 6.5)));
    }

    [Fact]
    public void Many_holes_rims_are_rounded_past_the_plate()
    {
        // Each hole's by itself, 36 of them: what one takes is looked for only where it is
        Part plate = Block(0, 0, 0, 90, 90, 4);
        for (int i = 0; i < 36; i++)
        {
            plate -= Rod(7.5 + 15 * (i % 6), 7.5 + 15 * (i / 6), -1, 2, 9);
        }
        Result<Part> made = Fillet(plate, [.. plate.Edges().Where(static e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0).Z - 4) < 1e-9)], 4.5);
        Right(made, 32400 - 36 * Math.PI * Sum(4, static d => Math.Pow(2 + Away(4.5, d), 2)), 1e-6);
        Assert.True(PastEnd(made));
    }
}
