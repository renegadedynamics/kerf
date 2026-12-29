// The review of lane THK: bent sheets whose thickening as one comes out wrong, each against what it should hold, worked out by hand.
// A refusal passes where the right solid can't be built; a wrong solid doesn't, whatever it is warned of.
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class ThickenSheetReviewTests
{
    private static Face Flat(params Point3D[] corners) => ShapeFactory.FromWire(ShapeFactory.Polygon(corners, closed: true).Value).Value;

    private static Sketch Sheet(params Face[] faces) => Sew(faces.Select(f => (IShape)f), new SheetOptions { MergeCoplanar = false }).Value;

    // Flats 30 high along a path of right angles, each of the length given, turning left
    private static Sketch Roll(params double[] lengths)
    {
        var faces = new List<Face>();
        double x = 0, y = 0;
        int[] dx = [1, 0, -1, 0], dy = [0, 1, 0, -1];
        for (int i = 0; i < lengths.Length; i++)
        {
            double x1 = x + lengths[i] * dx[i % 4], y1 = y + lengths[i] * dy[i % 4];
            faces.Add(Flat(new(x, y, 0), new(x1, y1, 0), new(x1, y1, 30), new(x, y, 30)));
            (x, y) = (x1, y1);
        }
        return Sheet([.. faces]);
    }

    // The volume is right, or that of the slabs with their missing wedge said, or it is refused: never anything else
    private static void RightOrSaid(Result<Part> thick, double right, double slabs, double within = 1e-6)
    {
        if (thick.IsFailure)
            return;
        Assert.True(thick.Value.IsValid, "an invalid solid was returned as a success");
        bool said = thick.Diagnostics.Any(d => d.Code == ModelingDiagnostics.ThickenCornerNotJoined);
        double volume = thick.Value.Volume;
        Assert.True(Math.Abs(volume - right) <= within * right || (said && Math.Abs(volume - slabs) <= within * slabs),
                    $"holds {volume}, not {right}; warned of {string.Join(", ", thick.Diagnostics.Where(d => d.Severity == Severity.Warning).Select(d => d.Code))}");
    }

    // A roll whose turns are 2 apart, thickened by 1.1 each way: the first flat's one side runs into the last's other side, 0.2 deep for
    // 18. The sheet's two sides then share more than the sheet, so their volumes' sum (decision 88805) counts that twice: the right fuse
    // was refused for it, and the faces sewn in its place gave a solid through itself, not valid, with nothing said
    [Theory]
    [InlineData(1.1)]
    [InlineData(1.6)]
    [InlineData(1.9)]
    public void A_roll_thickened_both_ways_into_its_next_turn_isnt_a_solid_through_itself(double t)
    {
        // Mitres outside and inside a bend cancel over both ways; the slabs leave a square t x t out at each of the four bends
        double twice = 96 * 2 * t * 30, shared = 18 * (2 * t - 2) * 30;
        // Where the outside corner of the last bend, or the first flat's end, is not both turns' the shared part is just that rectangle
        RightOrSaid(Thicken(Roll(20, 20, 20, 18, 18), t, new() { BothDirections = true }), twice - shared, twice - shared - 4 * t * t * 30);
    }

    // A three-sided roll whose turns come to touch: mitred, it holds the right volume and each face is valid, but the clean at the end merges
    // two that touch into one that isn't, so an invalid solid was given with nothing said. Its slabs are, which is said
    [Fact]
    public void A_roll_whose_turns_touch_isnt_given_as_an_invalid_solid()
    {
        double[] lengths = [18.030154860592518, 18.030154860592518, 16.419775324417174, 15.614585556329502, 15.614585556329502];
        var faces = new List<Face>();
        double x = 0, y = 0;
        for (int i = 0; i < lengths.Length; i++)
        {
            double turned = i * 120 * Math.PI / 180, x1 = x + lengths[i] * Math.Cos(turned), y1 = y + lengths[i] * Math.Sin(turned);
            faces.Add(Flat(new(x, y, 0), new(x1, y1, 0), new(x1, y1, 30), new(x, y, 30)));
            (x, y) = (x1, y1);
        }
        const double t = 0.6765610757847252;
        RightOrSaid(Thicken(Sheet([.. faces]), t), 1794.1711421, 1699.032732);
        RightOrSaid(Thicken(Sheet([.. faces]), t, new() { BothDirections = true }), 3051.2271172, 2975.4190791);
    }

    // A capped cylinder cut askew, all its faces thickened outwards: the kernel gave the cylinder itself inside out (-5898.29), valid,
    // whatever the thickness; mitred with nothing said where the cylinder is turned about its axis, or as the round fallback where it isn't
    [Theory]
    [InlineData(0, 5)]
    [InlineData(0, 30)]
    [InlineData(77, 5)]
    [InlineData(77, 30)]
    public void A_cylinder_cut_askew_thickened_outwards_isnt_inside_out(double turned, double askew)
    {
        var thick = Thicken(CutCylinder(turned, askew).Faces(), 1);
        if (thick.IsSuccess)
        {
            // More than the slabs, 1850.8 at 30°, and less than the thickness over the outer cylinder's sides and ends
            Assert.InRange(thick.Value.Volume, 1800, 2300);
        }
    }

    [Theory]
    [InlineData(0, 30, JoinKind.Arc)]
    [InlineData(77, 30, JoinKind.Intersection)]
    public void The_kernel_doesnt_give_a_thickened_shell_of_negative_volume(double turned, double askew, JoinKind join)
    {
        var shell = Shell.Create([.. CutCylinder(turned, askew).Faces()]);
        var thick = shell.Thicken(1, new OffsetOptions { Tolerance = 1e-6, Join = join, IntersectAllFaces = true, RemoveInternalEdges = true });
        if (thick.TryGetValue(out var solid))
            Assert.InRange(((Shape)solid.Shape).Volume, 1800, 2300);
    }

    private static Part CutCylinder(double turned, double askew) =>
        (Part)(Placement.Rotation(z: Angle.FromDegrees(turned)) * (Part)new Cylinder(10, 20))
        - (Part)(Placement.Translation(0, 0, 10) * Placement.Rotation(x: Angle.FromDegrees(askew)) * Placement.Translation(0, 0, 15) * (Part)new Box(60, 60, 30));

    // A tab 10 wide and 3 high lanced up from a plate 30 x 20 out of a slot 0.6 wide, thickened by 1 outside its bend: the bend's round
    // runs under the plate beyond the slot, and was counted twice, warned of only as round
    [Fact]
    public void A_tab_whose_round_bend_runs_into_the_plate_beyond_its_slot_isnt_a_solid_through_itself()
    {
        var plate = ShapeFactory.FromWires(ShapeFactory.Polygon([new(-15, -10, 0), new(15, -10, 0), new(15, 10, 0), new(-15, 10, 0)], closed: true).Value,
            [ShapeFactory.Polygon([new(-5, 0, 0), new(-5, 0.6, 0), new(5, 0.6, 0), new(5, 0, 0)], closed: true).Value]).Value;
        var tab = Flat(new(-5, 0, 0), new(5, 0, 0), new(5, 0, 3), new(-5, 0, 3));
        double slabs = 600 - 6 + 30, beyond = 10 * (Math.PI / 4 - (0.6 * 0.8 + Math.Asin(0.6)) / 2);
        // Mitred, the wedge is 0.6 of its 1 x 1 clear of the plate; round, a quarter circle less what lies beyond the slot
        var thick = Thicken(Sheet(plate, tab), -1);
        double round = slabs + 10 * Math.PI / 4 - beyond, mitred = slabs + 6;
        RightOrSaid(thick, thick.IsSuccess && Math.Abs(thick.Value.Volume - mitred) < 1e-3 ? mitred : round, slabs);
    }

    // The inside of a bend across a hole: the slabs are kept, tolerance 1.5e-7, and the shell only compared with them; its own loose
    // tolerance, 0.0061, was warned of as the result's
    [Fact]
    public void A_shell_not_kept_warns_of_nothing()
    {
        Part cut = (Part)new Box(20, 30, 10) - (Part)(Placement.Translation(10, 0, 5) * (Part)new Sphere(4));
        var thick = Thicken(cut.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && (f.Center().Z > 4 || f.Center().X > 9)), -1);
        Assert.True(thick.IsSuccess, thick.Error?.Message);
        double largest = thick.Value.Edges().Max(e => e.Tolerance);
        Assert.True(largest > 1e-4 || !thick.Diagnostics.Any(d => d.Code == OffsetDiagnostics.ToleranceGrown), $"warned of a grown tolerance, but the largest is {largest}");
    }

    // Six flat faces of a box with a notch and a pocket, thickened both ways: each side builds, but their fuse fails, and its failure is
    // given instead of the sewing or the slabs decision 88805 falls back to. Before the sheets were joined it built
    [Fact]
    public void Where_the_two_sides_dont_fuse_the_fallbacks_are_still_tried()
    {
        const double x = 13.780065834885495, y = 10.005458884409377, z = 8.767091677881353, t = 0.4359429496507826;
        Part Block(double x0, double x1, double y0, double y1, double z0, double z1) =>
            (Part)(Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * (Part)new Box(x1 - x0, y1 - y0, z1 - z0));
        var part = Block(-x, x, -y, y, -z, z) - Block(-20, -9.73893822391468, -15, -5.786712860123585, -15, -1.0218264963579493)
                   - Block(-20, -2.089181156870529, 7.476320216654019, 20, -7.7842895387598725, 3.4104524261366818);
        bool At(Face f, double fx, double fy, double fz) =>
            f.NormalAt() is var n && (n.X < -0.9 && Math.Abs(f.Center().X - fx) < 1e-6 || n.Y * Math.Sign(fy) > 0.9 && Math.Abs(f.Center().Y - fy) < 1e-6
                                      || n.Z < -0.9 && Math.Abs(f.Center().Z - fz) < 1e-6);
        var faces = part.Faces().Where(f => At(f, -x, -y, -z) || At(f, -9.73893822391468, 7.476320216654019, 3.4104524261366818)).ToList();
        Assert.Equal(6, faces.Count);
        var (one, other) = (Thicken(faces, t), Thicken(faces, -t));
        Assert.True(one.IsSuccess && other.IsSuccess);
        var both = Thicken(faces, t, new() { BothDirections = true });
        Assert.True(both.IsSuccess, both.Error?.Message);
        double sum = one.Value.Volume + other.Value.Volume;
        Assert.True(Math.Abs(both.Value.Volume - sum) < 1e-6 * sum || both.Diagnostics.Any(d => d.Code == ModelingDiagnostics.ThickenCornerNotJoined));
    }

    // A box's top and side and the hollow of a cone cut into it, thickened 1 inwards: edges open by twice the thickness, called a
    // solid. The slabs were tight to 4.3e-6, a wedge missing, and said so
    [Fact]
    public void A_sheet_isnt_closed_by_a_tolerance_wider_than_its_thickness()
    {
        var part = new Box(2 * 13.838896979037159, 2 * 13.507384328873542, 2 * 8.672482063375638)
                   - (Part)(Placement.Translation(-12.47925214584882, -2.9498928640735773, 8.093067708002899) * (Part)new Cone(6.3196, 3.4111, 15.3484));
        var thick = Thicken(part.Faces().Where(f => f.GeometryKind == GeometryKind.Cone || f.NormalAt().Z > 0.9 && f.Center().Z > 8 || f.NormalAt().X > 0.9), -1.011805821401908);
        if (thick.IsSuccess)
            Assert.True(thick.Value.Edges().Max(e => e.Tolerance) < 0.1, $"an edge is open by up to {thick.Value.Edges().Max(e => e.Tolerance)}");
    }

    // A bend between a flat and a twisted ruled face that folds one way at one end and the other at the other
    [Theory]
    [InlineData(1)]
    [InlineData(-1)]
    public void A_bend_that_turns_over_isnt_closed_by_a_tolerance_of_half_its_thickness(double amount)
    {
        static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;
        var fold = Line(new(20, 0, 0), new(20, 20, 0));
        var thick = Thicken(Sheet(Sweeps.Ruled(Line(new(0, 0, 0), new(0, 20, 0)), fold).Value.Shape, Sweeps.Ruled(fold, Line(new(35, 0, 8), new(35, 20, -8))).Value.Shape), amount);
        if (thick.IsSuccess)
            Assert.True(thick.Value.Edges().Max(e => e.Tolerance) < 0.1, $"an edge is open by up to {thick.Value.Edges().Max(e => e.Tolerance)}");
    }

    // A box's faces round a spherical hollow at its edge, 1.07 inwards: the kernel's check met an edge with no curve and threw, through
    // Thicken, which gives a Result. Faces thickened each by itself never reached it
    [Fact]
    public void Thicken_doesnt_throw_from_the_kernels_check()
    {
        var part = new Box(2 * 11.769001026064624, 2 * 12.794138830059273, 2 * 7.167330543122874)
                   + (Part)(Placement.Translation(-6.477437069861888, -1.8979086465658188, -8.389460823214362) * (Part)new Cylinder(6.1868, 13.7928))
                   + (Part)(Placement.Translation(-0.5130574901183405, 3.5606849387105015, -7.067331158587398) * (Part)new Sphere(6.4585))
                   - (Part)(Placement.Translation(10.527549444012134, 4.405072863402346, 5.07634774878451)
                            * Placement.Rotation(y: Angle.FromRadians(Math.Atan2(0.8009093137702915, 0.5987856637528998))) * (Part)new Sphere(6.1410));
        var faces = part.Faces().Where(f => f.GeometryKind == GeometryKind.Sphere && f.Center().X > 3 || f.NormalAt().X < -0.9 && f.GeometryKind == GeometryKind.Plane
                                            || f.NormalAt().Z > 0.9 && f.Center().Z > 7 || f.NormalAt().Y < -0.9 && f.GeometryKind == GeometryKind.Plane).ToList();
        Assert.Equal(4, faces.Count);
        Assert.Null(Record.Exception(() => Thicken(faces, -1.0712233262468238)));
    }

    // Two flats 20 x 30 with a bend between, one face turned over. Both ways a thickness doesn't depend on which way a face looks, so it
    // should be 2400, as it is where the faces agree: the wedge outside the bend was missing with nothing said. So it was before the lane
    [Theory]
    [InlineData(5)]
    [InlineData(90)]
    [InlineData(120)]
    public void Faces_that_look_opposite_ways_thickened_both_ways_have_their_wedge_or_say_not(double bend)
    {
        double a = bend * Math.PI / 180, x = 20 + 20 * Math.Cos(a), y = 20 * Math.Sin(a);
        var first = Flat(new(0, 0, 0), new(20, 0, 0), new(20, 0, 30), new(0, 0, 30));
        var next = Flat(new(20, 0, 0), new(20, 0, 30), new(x, y, 30), new(x, y, 0));
        RightOrSaid(Thicken([first, next], 1, new() { BothDirections = true }), 2400, 2400 - 30 * Math.Tan(a / 2));
    }

    // Four arcs turned about z (the lane's probe, seed 85), whose one side runs into its other by 14.681: decision 88805 took the fuse, 31871.969,
    // for a Boolean that loses volume. By the profile, cut into 6000 strips by hand, the two sides together are 31871.976: the fuse was right,
    // and the sheet given in its place counts the shared part twice, valid and with nothing said
    [Fact]
    public void A_turned_sheet_whose_sides_run_into_each_other_holds_what_they_share_once()
    {
        (double X, double Z)[] ends = [(60, 0), (64.73020394209755, 17.337955934991847), (52.779523881565375, -0.6720914488682714), (57.67571553706573, -5.633021655949369), (57.47592860935258, 7.7535033444318096)];
        (double X, double Z)[] centers = [(50.52237415544242, 11.89995386849654), (66.01320689459916, 3.5166131680547768), (58.557832200022204, 0.13419773104534416), (43.90094981599037, 0.8561504835940976)];
        var faces = new List<Face>();
        for (int i = 0; i < 4; i++)
        {
            var (c, a, b) = (centers[i], ends[i], ends[i + 1]);
            double r = Math.Sqrt((a.X - c.X) * (a.X - c.X) + (a.Z - c.Z) * (a.Z - c.Z));
            double from = Math.Atan2(a.Z - c.Z, a.X - c.X), to = Math.Atan2(b.Z - c.Z, b.X - c.X);
            if (to <= from)
                to += 2 * Math.PI;
            double mid = (from + to) / 2;
            var arc = new ThreePointArc(new Point3D(a.X, 0, a.Z), new Point3D(c.X + r * Math.Cos(mid), 0, c.Z + r * Math.Sin(mid)), new Point3D(b.X, 0, b.Z)).Edges()[0];
            faces.Add(((Shape)arc).Revolve(new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Value.Shape.AllFaces()[0]);
        }
        // Base's slabs, their wedges missing and said: 31606.1243
        RightOrSaid(Thicken(Sheet([.. faces]), 0.660585913742234, new() { BothDirections = true }), 31871.976, 31606.1243, 1e-5);
    }

    // Review 2: the same two flats, drawn one by one, so that they lie edge to edge but share no edge. One looks the other way, so they are
    // thickened to opposite sides of the sheet. Decision 88808 says that of faces that share the edge; of these nothing was said, as before
    // the lane: two solids, or one that joins on the wrong side
    [Theory]
    [InlineData(5, 1)]
    [InlineData(90, 1)]
    [InlineData(90, -1)]
    [InlineData(120, 1)]
    public void Faces_that_only_touch_and_look_opposite_ways_say_so_as_those_that_share_the_edge_do(double bend, double amount)
    {
        double a = bend * Math.PI / 180, x = 20 + 20 * Math.Cos(a), y = 20 * Math.Sin(a);
        var first = Flat(new(0, 0, 0), new(20, 0, 0), new(20, 0, 30), new(0, 0, 30));
        var next = Flat(new(20, 0, 0), new(20, 0, 30), new(x, y, 30), new(x, y, 0));
        Assert.Contains(Thicken([first, next], amount).Diagnostics, d => d.Code == ModelingDiagnostics.ThickenCornerNotJoined);
    }

    // Of three faces at one edge two always disagree, so that isn't said of any two of them
    [Theory]
    [InlineData(1)]
    [InlineData(-1)]
    public void Three_faces_that_touch_along_one_edge_arent_said_to_disagree(double amount)
    {
        Face[] tee = [Flat(new(0, 0, 0), new(20, 0, 0), new(20, 0, 30), new(0, 0, 30)), Flat(new(20, 0, 0), new(40, 0, 0), new(40, 0, 30), new(20, 0, 30)),
                      Flat(new(20, 0, 0), new(20, 20, 0), new(20, 20, 30), new(20, 0, 30))];
        Assert.DoesNotContain(Thicken(tee, amount).Diagnostics, d => d.Message.Contains("opposite sides", StringComparison.Ordinal));
    }

    // A sheet of seven faces, one of them round, holds the same thickened down as the sheet turned over does thickened up: only the way it is
    // given to the kernel differs (decision 88811)
    [Fact]
    public void A_sheet_thickened_down_holds_what_it_does_turned_over_and_thickened_up()
    {
        var block = new Box(20, 30, 10) - new Cylinder(4, 20);
        List<Face> faces = [.. ((Shape)block).AllFaces().Where(f => f.Center().Z < 4)];
        Shape sheet = Shell.Create(faces.ToArray()), over = Shell.Create(faces.Select(f => (Face)f.Reversed()).ToArray());
        double down = Thicken(sheet, -1).Value.Volume;
        Assert.Equal(down, Thicken(over, 1).Value.Volume, 1e-9 * down);
        // The floor and walls inside a 20 x 30 x 10 block, open above, with a wall 1 thick round the hole
        Assert.Equal(6000 - 18 * 28 * 9 - Math.PI * (16 * 10 - 25 * 9), down, 1e-6 * down);
    }

    // A flap hanging from one side of an inner corner of a plate, thickened away from the corner: the join outside its bend ends flat against the
    // plate's own wall beside it, back to back with it. The volume is right and each face is valid, but the two walls are there, touching, where
    // the solid has none. Neither the volume nor the general check of a result sees that (decision 88806)
    [Fact]
    public void A_sheet_whose_bend_ends_against_its_own_wall_isnt_given_with_the_two_walls_back_to_back()
    {
        var plate = Flat(new(-10, -10, 0), new(-10, 10, 0), new(10, 10, 0), new(10, 0, 0), new(0, 0, 0), new(0, -10, 0));
        var flap = Flat(new(0, 0, 0), new(10, 0, 0), new(5, 0, -5));
        Assert.Equal((-1.0, 1.0), (Math.Round(plate.NormalAt().Z, 9), Math.Round(Math.Abs(flap.NormalAt().Y), 9)));
        if (flap.NormalAt().Y < 0)
            flap = (Face)flap.Reversed();
        var sheet = Sheet(plate, flap);
        var kernel = Shell.Create(((Shape)sheet).AllFaces().ToArray()).Thicken(-0.2, new OffsetOptions { Join = JoinKind.Arc, IntersectAllFaces = true, RemoveInternalEdges = true });
        Assert.True(kernel.IsFailure, "the kernel gave the sheet with two walls back to back");
        Assert.Equal(OffsetDiagnostics.FacesMeet, kernel.Error!.Code);
        var thick = Thicken(sheet, -0.2);
        Assert.Contains(thick.Diagnostics, d => d.Code == ModelingDiagnostics.ThickenCornerNotJoined);
    }
}
