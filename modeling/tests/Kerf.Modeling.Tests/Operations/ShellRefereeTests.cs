// The check of a shell the kernel's offset made (decision 2922): one solid in is one solid out, and points across each face
// it made lie at the thickness from the input's surface, by Kerf's proved distances. A failure proves the shell wrong; a pass
// proves nothing beyond the points measured.
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Geometry;
using Kerf.Modeling;

public class ShellRefereeTests
{
    // The review of decision 3728: a cone's shell whose rim is cut square to its wall, not in the opening's plane. Every point
    // of that rim is nearest the opening's edge, and nearer than the thickness, so it is wrong and stays refused; the right
    // shell of the same cone passes
    [Theory]
    [InlineData(10, 6, 10)]
    [InlineData(6, 10, 10)]
    [InlineData(10, 9, 20)]
    public void A_cones_shell_with_its_rim_cut_square_to_the_wall_is_refused(double bottom, double top, double height)
    {
        static Shape Turned(params (double X, double Z)[] profile) =>
            ((IShape)Revolve([global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([.. profile.Select(q => new Point3D(q.X, 0, q.Z))], closed: true).Value).Value], Axis3D.ZAxis).Value).AsShape();
        double slope = (top - bottom) / height, length = Math.Sqrt(1 + slope * slope);
        double nx = -1 / length, nz = slope / length;
        double Inner(double z) => bottom + nx + slope * (z - nz);
        var solid = Turned((0, 0), (bottom, 0), (top, height), (0, height));
        var wrong = Turned((0, 0), (bottom, 0), (top, height), (top + nx, height + nz), (Inner(1), 1), (0, 1));
        var right = Turned((0, 0), (bottom, 0), (top, height), (Inner(height), height), (Inner(1), 1), (0, 1));
        foreach (var join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            Assert.NotNull(ShellReferee.Check(solid, wrong, -1, join, [Top(solid)], 1e-4));
            Assert.Null(ShellReferee.Check(solid, right, -1, join, [Top(solid)], 1e-4));
        }
    }

    // The walls of an opening that go straight in from its rounded edge (kernel decision 75003) aren't measured, being thinner at
    // the edge than the thickness; everything else of the shell is, and so are they past a round tighter than the wall
    [Theory]
    [InlineData(3, 2, 2, 3, true)]
    // The inside a tenth out, the walls right
    [InlineData(3, 1.9, 2, 3, false)]
    // The walls a tenth and a half outside the edge, through the round
    [InlineData(3, 2, 2, 2.9, false)]
    [InlineData(3, 2, 2, 2.5, false)]
    // Right under the edge of a round of 1, where a wall of 3 needs them 2 further in
    [InlineData(1, 3, 3, 1, false)]
    [InlineData(1, 3, 3, 3, true)]
    public void Only_the_walls_straight_in_from_a_wide_enough_round_go_unmeasured(double radius, double inside, double wall, double column, bool right)
    {
        // The box 40 x 30 x 20 with its top edges rounded, less its inside moved in by one distance and a column below the top
        Part box = new Box(40, 30, 20);
        Part solid = Fillet(box, box.Edges().Where(e => Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6), radius).Value;
        Part shell = solid - Offset(solid, -inside).Value - Placement.Translation(0, 0, 10 - (wall + 1) / 2) * new Box(40 - 2 * column, 30 - 2 * column, wall + 1);
        Shape given = solid.Shape, made = shell.Shape;
        foreach (var join in new[] { JoinKind.Arc, JoinKind.Intersection })
            Assert.Equal(right, ShellReferee.Check(given, made, -wall, join, [Top(given)], 1e-4) is null);
    }

    // A bore in the round beside the opening, nearer to the wall that goes straight in from its edge than the thickness: 0.85 of 2
    [Theory]
    [InlineData(0.9, 1.85, 0.05, false)]
    [InlineData(1.8, 1.5, 0.15, false)]
    [InlineData(3, 0.2, 0.3, true)]
    public void A_bore_in_the_round_too_near_an_openings_wall_is_found(double beside, double above, double bore, bool right)
    {
        const double radius = 8, wall = 2;
        Part box = new Box(40, 30, 20);
        Part round = Fillet(box, box.Edges().Where(e => Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6), radius).Value;
        Part solid = round - Placement.Translation(12 + beside, 0, 8 + above) * Placement.Rotation(x: Angle.FromDegrees(90)) * new Cylinder(bore, 60);
        Part shell = solid - Offset(solid, -wall).Value - Placement.Translation(0, 0, 9) * new Box(24, 14, 4);
        Shape given = solid.Shape, made = shell.Shape;
        foreach (var join in new[] { JoinKind.Arc, JoinKind.Intersection })
            Assert.Equal(right, ShellReferee.Check(given, made, -wall, join, [Top(given)], 1e-4) is null);
    }

    private static Face Top(Shape shape) => shape.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z);

    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void A_right_shell_passes(JoinKind join)
    {
        var box = global::Kerf.Construction.Primitives.Box(30, 20, 10).Value.Shape;
        var shelled = new Part(box).Hollow([Top(box)], -1, kind: join == JoinKind.Arc ? JoinKind.Arc : JoinKind.Intersection);
        Assert.Null(ShellReferee.Check(box, shelled, -1, join, [Top(box)], 1e-4));
        var cylinder = global::Kerf.Construction.Primitives.Cylinder(10, 20).Value.Shape;
        var cup = new Part(cylinder).Hollow([Top(cylinder)], -2, kind: JoinKind.Arc);
        Assert.Null(ShellReferee.Check(cylinder, cup, -2, JoinKind.Arc, [Top(cylinder)], 1e-4));
    }

    private static Face Poly(params (double X, double Y)[] points) =>
        global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([.. points.Select(p => new Point3D(p.X, p.Y, 0))], closed: true).Value).Value;

    public static TheoryData<string, double, JoinKind> Prisms()
    {
        var data = new TheoryData<string, double, JoinKind>();
        foreach (var name in new[] { "L", "U", "T" })
            foreach (var t in new[] { -0.5, -1.5, -4.0, 0.5, 1.5 })
                foreach (var kind in new[] { JoinKind.Intersection, JoinKind.Arc })
                    data.Add(name, t, kind);
        return data;
    }

    [Theory]
    [MemberData(nameof(Prisms))]
    public void A_prism_with_concave_corners_is_never_refused_by_the_check(string name, double t, JoinKind kind)
    {
        // The review of e7b02401d: with the intersection join the offsets of a concave edge's faces are carried on past it to
        // meet, further than the thickness from the input, and the first form of the check read them as too near and refused
        // an L shelled 4 inwards. Whatever the kernel makes of these, the check never refuses it
        var face = name switch
        {
            "L" => Poly((0, 0), (30, 0), (30, 10), (10, 10), (10, 20), (0, 20)),
            "U" => Poly((0, 0), (30, 0), (30, 20), (20, 20), (20, 8), (10, 8), (10, 20), (0, 20)),
            _ => Poly((0, 0), (30, 0), (30, 8), (20, 8), (20, 20), (10, 20), (10, 8), (0, 8)),
        };
        var prism = Extrude([face], 10).Value;
        var shelled = Offset(prism, t, new ModelOffsetOptions { Openings = [Top(prism)], Join = kind });
        if (!shelled.IsSuccess)
            Assert.DoesNotContain("Kerf checks a shell", shelled.Error!.Message);
    }

    [Fact]
    public void An_L_shelled_four_inwards_with_sharp_joins_holds_its_hand_worked_volume()
    {
        // The review's case: the L (area 400, 10 tall) with its walls moved in by 4 has an inside of arms 2 wide, 22 × 2 and
        // 2 × 10 (area 64), from the floor at 4 to its open top: 4000 − 64 × 6 = 3616
        var prism = Extrude([Poly((0, 0), (30, 0), (30, 10), (10, 10), (10, 20), (0, 20))], 10).Value;
        var shelled = Offset(prism, -4, new ModelOffsetOptions { Openings = [Top(prism)], Join = JoinKind.Intersection });
        Assert.True(shelled.IsSuccess, shelled.Error?.Message);
        Assert.Equal(3616, shelled.Value.Volume, 1e-6);
    }

    [Fact]
    public void A_shell_whose_walls_are_the_wrong_thickness_is_refused_with_how_far_off()
    {
        // The box shelled 1 thick, judged as though 1.5 were asked: each wall is 0.5 nearer than it should be
        var box = global::Kerf.Construction.Primitives.Box(30, 20, 10).Value.Shape;
        var shelled = new Part(box).Hollow([Top(box)], -1, kind: JoinKind.Arc);
        var wrong = ShellReferee.Check(box, shelled, -1.5, JoinKind.Arc, [Top(box)], 1e-4);
        Assert.NotNull(wrong);
        Assert.Equal(ModelingDiagnostics.OffsetFailed, wrong!.Error.Code);
        Assert.True(wrong.Error.TryGetValue("largest", out var largest));
        Assert.Equal(0.5, largest, 1e-6);
    }

    [Fact]
    public void The_kernels_shell_of_a_letter_in_two_pieces_is_refused()
    {
        // The K3f sweep: Liberation Sans's h tapered 1° over 1, its concave corners curved, so the arc join is the kernel's;
        // shelled 0.1 inwards open at the top, it came back in two solids, silently, and then the referee refused it ("it
        // came out in 2 solids from 1"). Since kernel decision 2969 (upstream 88cc61507b) the kernel refuses it itself: the
        // shell its walls were glued into is open, and the failure says along how many edges and near where
        var h = Kerf.Modeling.Tests.Topology.TaperProfiles.Letters("h")[0];
        var part = Extrude([h], 1, new ModelExtrudeOptions { Taper = Angle.FromDegrees(1) }).Value;
        var up = h.NormalAt().Normalized();
        var origin = h.OuterWire().Value.Edges()[0].PositionAt(0);
        var top = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && Math.Abs((f.Center() - origin).Dot(up) - 1) < 1e-6).ToList();
        // Held to 1e-4, the default before, and by the offset rule's default (decision 3704): refused either way, by
        // the kernel, and on the copy scaled by 2^6 too (decision 3554). At 1e-4 two of its section edges cross and
        // then run together for half their length; the crossing makes its vertex (kernel decision 3553: the rule's
        // first form dropped it with the rest, and the walls closed a solid that wasn't valid), and the offset isn't
        // built, as before the rule (the kernel's SharedStretchHollowTests says what stops it). At the rule's 1e-6 the
        // walls close a solid that isn't valid, and the validity check says so
        var held = Offset(part, -0.1, new ModelOffsetOptions { Openings = [.. top], Join = JoinKind.Arc, Tolerance = 1e-4 });
        Assert.False(held.IsSuccess);
        Assert.Equal(ModelingDiagnostics.OffsetFailed, held.Error!.Code);
        // and says why (kernel decision 3555): one or two of the offset's faces were left without a boundary (one until lane FAR,
        // whose boxes of small shapes are an ulp larger, which is enough to find or miss a crossing at 1e-4)
        // The Mac says that the shell is open, with the same count of those faces; either will do (for 0.15.0)
        var why = Assert.Single(held.Diagnostics, d => (d.Code == OffsetDiagnostics.Failed || d.Code == OffsetDiagnostics.ShellOpen) && d.Severity == Severity.Error);
        Assert.Matches("[12] of the offset's faces came out with no boundary", why.Message);
        Assert.True(why.TryGetValue("faces-without-loops", out double left));
        Assert.InRange(left, 1, 2);
        Assert.Contains(held.Diagnostics, d => d.Code == OffsetDiagnostics.Scaled && d.Severity == Severity.Info);

        var byRule = Offset(part, -0.1, new ModelOffsetOptions { Openings = [.. top], Join = JoinKind.Arc });
        Assert.False(byRule.IsSuccess);
        Assert.Equal(DiagnosticCode.InvalidResult, byRule.Error!.Code);
        Assert.Contains("isn't valid", byRule.Error.Message);
        Assert.Contains(byRule.Diagnostics, d => d.Code == OffsetDiagnostics.Scaled && d.Severity == Severity.Info);
    }

    [Fact]
    public void A_suspect_no_proof_settles_is_refused_though_others_are_proved_right()
    {
        // The re-review of b6afdc2b0: one suspect proved right waved through another no proof settled. The cheap measure
        // biased 0.5, every point of the box's right shell is a suspect; the proofs clear those they settle, and those with
        // x < 15 they can't settle, so the shell is refused as unconfirmed
        var box = global::Kerf.Construction.Primitives.Box(30, 20, 10).Value.Shape;
        var shelled = new Part(box).Hollow([Top(box)], -1, kind: JoinKind.Arc);
        ShellReferee.Seams.Value = new ShellReferee.TestSeams(CheapBias: _ => 0.5);
        try
        {
            Assert.Null(ShellReferee.Check(box, shelled, -1, JoinKind.Arc, [Top(box)], 1e-4));
            ShellReferee.Seams.Value = new ShellReferee.TestSeams(CheapBias: _ => 0.5, Unprovable: p => p.X < 15);
            var refused = ShellReferee.Check(box, shelled, -1, JoinKind.Arc, [Top(box)], 1e-4);
            Assert.NotNull(refused);
            Assert.Contains("couldn't be confirmed", refused!.Error.Message);
        }
        finally
        {
            ShellReferee.Seams.Value = null;
        }
    }

    [Fact]
    public void A_new_face_that_cannot_be_meshed_is_refused_as_unconfirmed()
    {
        // A face the check can't sample isn't passed: the box's inner walls and floor, their meshes forced to fail
        var box = global::Kerf.Construction.Primitives.Box(30, 20, 10).Value.Shape;
        var shelled = new Part(box).Hollow([Top(box)], -1, kind: JoinKind.Arc);
        ShellReferee.Seams.Value = new ShellReferee.TestSeams(MeshFails: f => f.Center().X > 0.5 && f.Center().X < 29.5 && f.Center().Y > 0.5 && f.Center().Y < 19.5 && f.Center().Z < 9.9);
        try
        {
            var refused = ShellReferee.Check(box, shelled, -1, JoinKind.Arc, [Top(box)], 1e-4);
            Assert.NotNull(refused);
            Assert.Contains("couldn't be meshed", refused!.Error.Message);
        }
        finally
        {
            ShellReferee.Seams.Value = null;
        }
    }

    [Fact]
    public void A_shell_in_two_solids_is_refused()
    {
        var box = global::Kerf.Construction.Primitives.Box(30, 20, 10).Value.Shape;
        var pieces = TopoUtil.MakeCompound([global::Kerf.Construction.Primitives.Box(10, 20, 10).Value.Shape, global::Kerf.Construction.Primitives.Box(10, 20, 10).Value.Shape.Moved(Placement.At(new Point3D(20, 0, 0)))]);
        var wrong = ShellReferee.Check(box, pieces, -1, JoinKind.Arc, [Top(box)], 1e-4);
        Assert.NotNull(wrong);
        Assert.Contains("2 solids", wrong!.Error.Message);
    }
}
