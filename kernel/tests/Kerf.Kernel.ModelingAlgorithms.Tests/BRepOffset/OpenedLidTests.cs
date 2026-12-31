// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Healing.Checks;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Shells opened at a face with a concave edge, which came out shut by a face of no thickness, valid and without a word
/// (decision 3740). The volumes are worked out by hand from the definition: the wall is what lies within its thickness of a
/// kept face, ending at the opening's plane. A lid holds nothing, so only the openings' points tell one from an open shell.
/// </summary>
public class OpenedLidTests
{
    // As Kerf.Modeling asks for parts of this size
    private static readonly OffsetOptions Arc = new() { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true };
    private static readonly OffsetOptions Mitred = Arc with { Join = JoinKind.Intersection };

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Solid One(Shape shape) => shape.AllSolids().Single();

    // A box 20 x 16 x 10 about the origin with a pad 8 x 6 x 5 on the middle of its top
    private static Solid Pad() => One(Box(-10, -8, -5, 10, 8, 5).Fuse(Box(-4, -3, 4, 4, 3, 10)).Value.Shape);

    // The face whose bounds have the middle given
    private static Face At(Shape part, double x, double y, double z) =>
        part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true).Center.DistanceTo(new Point3D(x, y, z)) < 1e-3);

    private static double Quarter(double t) => Math.PI * t * t / 4;

    // The void of the padded box: the box's, the pad's above its foot, and beside the foot, at a height h below it, the pad's
    // plan less √(t² - h²) at each kept side, on whose integral over h (s = πt²/4, s² = 2t³/3) the void of each case is built
    private static double PadWall(double t, int openAlongY)
    {
        double y = 2 - openAlongY, foot = 48 * t - (12 + 8 * y) * Quarter(t) + 2 * y * (2 * t * t * t / 3);
        return 3440 - ((20 - 2 * t) * (16 - 2 * t) * (10 - 2 * t) + foot + (8 - 2 * t) * (6 - y * t) * (5 - t));
    }

    private static Shape Checked(Solid part, Face[] openings, double distance, OffsetOptions options)
    {
        Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid(openings, distance, options);
        Assert.True(made.IsSuccess, string.Join(" | ", made.Diagnostics.Select(d => $"{d.Code}: {d.Message}")));
        Shape wall = made.Value.Shape;
        Assert.True(new Analyzer(wall).IsValid());
        Assert.Single(wall.AllSolids());
        return wall;
    }

    // No face of the wall goes through the points
    private static void AssertOpen(Shape wall, params Point3D[] points)
    {
        foreach (Point3D point in points)
        {
            Assert.DoesNotContain(wall.AllFaces(), f => f.IsOnFace(point).Value);
        }
    }

    [Theory]
    [InlineData(0.4)]
    [InlineData(1)]
    public void A_pads_side_is_opened(double t)
    {
        Solid part = Pad();
        foreach (int side in new[] { -1, 1 })
        {
            Shape wall = Checked(part, [At(part, 0, 3 * side, 7.5)], -t, Arc);
            Assert.Equal(PadWall(t, 1), wall.IntegrateVolumeOrThrow(), 1e-3);
            Assert.Single(wall.AllShells());
            AssertOpen(wall, new(0, 3 * side, 7.5), new(3.9 - t, 3 * side, 5.1), new(t - 3.9, 3 * side, 9.9 - t));
            // Under the opening's lower edge the wall ends at the opening's plane, as thick there as anywhere
            Assert.Contains(wall.AllFaces(), f => f.IsOnFace(new Point3D(0, 3 * side, 5 - t / 2)).Value);
        }
    }

    [Fact]
    public void Two_sides_of_a_pad_are_opened_at_once()
    {
        Solid part = Pad();
        Shape wall = Checked(part, [At(part, 0, -3, 7.5), At(part, 0, 3, 7.5)], -0.4, Arc);
        Assert.Equal(PadWall(0.4, 2), wall.IntegrateVolumeOrThrow(), 1e-3);
        AssertOpen(wall, new(0, -3, 7.5), new(0, 3, 7.5));
    }

    // The openings at the pad and at the box's foot, where only the first had a lid: one shell that touched itself
    [Fact]
    public void A_lid_beside_a_good_opening_is_taken_off()
    {
        Solid part = Pad();
        Shape wall = Checked(part, [At(part, 0, -3, 7.5), At(part, 0, 0, -5)], -0.4, Arc);
        Assert.Equal(PadWall(0.4, 1) - 19.2 * 15.2 * 0.4, wall.IntegrateVolumeOrThrow(), 1e-3);
        AssertOpen(wall, new(0, -3, 7.5), new(0, 0, -5), new(9, 7, -5));
    }

    // A step along a box, walled outwards: the wall of the kept faces, a quarter cylinder along each convex edge between two of
    // them and an eighth of a ball at each corner of three
    [Theory]
    [InlineData(4, 3.5, 980, 98 + 80, 8)]
    [InlineData(6, 2, 960, 96 + 80, 8)]
    public void A_steps_faces_are_opened_outwards(double y, double z, double sides, double edges, int corners)
    {
        Solid part = One(Box(-10, -8, -5, 10, 8, 5).Cut(Box(-10, 4, 2, 10, 12, 8)).Value.Shape);
        const double t = 0.4;
        Shape wall = Checked(part, [At(part, 0, y, z)], t, Arc);
        Assert.Equal((sides + 2 * 148) * t + edges * Quarter(t) + corners * Math.PI * t * t * t / 6, wall.IntegrateVolumeOrThrow(), 1e-3);
        AssertOpen(wall, At(part, 0, y, z).BoundsOrThrow(optimal: true).Center);
    }

    // Two boxes overlapping at their corners: the opening's own boundary and the offset's cross, in one face of two loops
    [Theory]
    [InlineData(0.4)]
    [InlineData(1)]
    public void An_opening_whose_loops_cross_in_one_face_is_opened(double t)
    {
        Solid part = One(Box(-10, -8, -5, 10, 8, 5).Fuse(Box(0, -2, -1, 16, 14, 9)).Value.Shape);
        Face top = At(part, 0, 0, 5);
        Shape wall = Checked(part, [top], -t, Arc);
        Assert.Single(wall.AllShells());
        AssertOpen(wall, new(-5, 0, 5), new(5, -5, 5), new(-9.9 + t, 7.9 - t, 5));

        // Points of the part (seed 5) are in the wall where they are within its thickness of a kept face, away from the
        // opening's edges, where the wall ends at the opening's plane
        Face[] kept = [.. part.AllFaces().Where(f => !f.IsSame(top))];
        Edge[] rim = [.. top.AllEdges()];
        double From(Shape to, Point3D p) => to.Distance(ShapeFactory.VertexAt(p)).Value.Value;
        var random = new Random(5);
        int inWall = 0, inVoid = 0;
        for (int i = 0; i < 400; i++)
        {
            var p = new Point3D(-10 + 26 * random.NextDouble(), -8 + 22 * random.NextDouble(), -5 + 14 * random.NextDouble());
            double near = part.Classify(p).Value == Containment.In ? kept.Min(f => From(f, p)) : t;
            if (Math.Abs(near - t) < 0.01 || rim.Min(e => From(e, p)) < 1.5 * t)
            {
                continue;
            }
            Assert.Equal(near < t ? Containment.In : Containment.Out, wall.AllSolids().Single().Classify(p).Value);
            _ = near < t ? inWall++ : inVoid++;
        }
        Assert.True(inWall > 10 && inVoid > 50, $"{inWall} {inVoid}");
    }

    // With mitred corners the engine leaves the pad's cavity out and its opening covered whole, which was refused; the wall is made
    // another way (decision 89302), its volume by hand
    [Fact]
    public void An_opening_the_engine_covers_whole_is_opened()
    {
        Solid part = Pad();
        Shape wall = Checked(part, [At(part, 0, -3, 7.5)], -0.4, Mitred);
        Assert.Equal(3440 - 19.2 * 15.2 * 9.2 - 7.2 * 5.6 * 5, wall.IntegrateVolumeOrThrow(), 1e-6);
        AssertOpen(wall, new(0, -3, 7.5), new(3.5, -3, 5.1), new(-3.5, -3, 9.5));
        // Its top opens as it did
        Checked(part, [At(part, 0, 0, 10)], -0.4, Mitred);
    }

    // Two pads on a plate, the second level with the first, so its face's surface passes within the wall of the opening though the
    // face is far from it. Outwards the engine leaves the walls out
    [Fact]
    public void A_far_face_in_line_with_the_opening_does_not_excuse_a_shut_one()
    {
        Solid part = One(Pads(5, 12, 12));
        Face side = At(part, 7, 5, 9);
        Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([side], 0.4, Arc);
        Assert.False(made.IsSuccess);
        Assert.Equal(OffsetDiagnostics.Failed, made.Error!.Code);
        Assert.Contains("came out covered whole", made.Error!.Message, StringComparison.Ordinal);
        Assert.True(made.Error.Shapes.Single().IsSame(side));
    }

    // Inwards and mitred it leaves the first pad's cavity out, and the wall is made another way (decision 89302)
    [Theory]
    [InlineData(5, 12, 12, 0.4)]
    [InlineData(4, 13, 15, 1)]
    public void A_pad_with_another_in_line_with_its_open_side_is_opened(double y0, double y1, double z1, double t)
    {
        Solid part = One(Pads(y0, y1, z1));
        Shape wall = Checked(part, [At(part, 7, 5, 9)], -t, Mitred);
        Assert.Equal(PadsWall(y0, y1, z1, t), wall.IntegrateVolumeOrThrow(), 1e-6);
        AssertOpen(wall, new Point3D(7, 5, 9));
    }

    // The same pads with a sharp fin (17 degrees) on the plate's far end, whose mitre reaches 18 but has no part in the opening
    [Fact]
    public void A_sharp_edge_elsewhere_does_not_keep_an_opening_shut()
    {
        const double t = 0.4;
        Wire outline = new MakePolygon(new Point3D(29, 8, 1.35), new Point3D(29, 8, 4.65), new Point3D(40, 8, 3), true).Wire();
        Shape fin = new MakeFace(outline, true).Face().Extrude(new Vector3D(0, 2, 0)).Value.Shape;
        Solid part = One(Pads(5, 12, 12).Fuse(fin).Value.Shape);
        Shape wall = Checked(part, [At(part, 7, 5, 9)], -t, Mitred);
        // The fin is 0.3 high for each 1 from its tip, and its void starts at the plate's
        double high = 0.3 * (10 + t) - 2 * t * Math.Sqrt(1 + 0.15 * 0.15);
        Assert.Equal(PadsWall(5, 12, 12, t) + 30 - high * high / 0.6 * (2 - 2 * t), wall.IntegrateVolumeOrThrow(), 1e-6);
        AssertOpen(wall, new Point3D(7, 5, 9));
    }

    private static Shape Pads(double y0, double y1, double z1) =>
        Box(0, 0, 0, 30, 18, 6).Fuse(Box(3, 5, 5, 11, 12, 12)).Value.Shape.Fuse(Box(16, y0, 5, 25, y1, z1)).Value.Shape;

    // The first pad open at its near side: the plate's void, and each pad's from the plate's up
    private static double PadsWall(double y0, double y1, double z1, double t) =>
        30 * 18 * 6 + 8 * 7 * 6 + 9 * (y1 - y0) * (z1 - 6)
        - (30 - 2 * t) * (18 - 2 * t) * (6 - 2 * t) - (8 - 2 * t) * (7 - t) * 6 - (9 - 2 * t) * (y1 - y0 - 2 * t) * (z1 - 6);

    // A plate opened at its top, 1 outwards, where the walls fill a slot 1.5 wide through it: the slot's mouth is closed by a face
    // bounded by the opening's inner loop alone, which isn't the opening
    [Fact]
    public void A_slot_the_walls_fill_does_not_shut_the_opening()
    {
        Solid part = One(Box(0, 0, 0, 24, 18, 8).Cut(Box(6, 8, -1, 18, 9.5, 9)).Value.Shape);
        Shape wall = Checked(part, [At(part, 12, 9, 8)], 1, Arc);
        AssertOpen(wall, new(3, 4, 8), new(20, 14, 8), new(12, 3, 8));
        Assert.Contains(wall.AllFaces(), f => f.IsOnFace(new Point3D(12, 8.75, 8)).Value);
        double around = 2 * (24 + 18), walls = around * 8 + 4 * Quarter(1) * 8, slot = 12 * 1.5 * 8;
        double below = 24 * 18 - 12 * 1.5 + around * Quarter(1) + 4 * Math.PI / 6;
        // Below the slot the wall is √(1 - d²) deep, d from the slot's edge, where a line round the slot is 27 - 8d long
        double deep = 27 * (0.75 * Math.Sqrt(1 - 0.75 * 0.75) + Math.Asin(0.75)) / 2 - 8 * (1 - Math.Pow(1 - 0.75 * 0.75, 1.5)) / 3;
        Assert.Equal(walls + slot + below + deep, wall.IntegrateVolumeOrThrow(), 1e-3);
    }

    // A pad 1 from the plate's edge, opened at the side facing it: the cavity's wall, 1 from that edge, lies in the opening's plane
    // and touches its face, but the engine leaves no trace on it to open. It is made another way (decision 89302)
    [Fact]
    public void A_pad_a_wall_from_the_plates_edge_is_opened()
    {
        Solid part = One(Box(0, 0, 0, 30, 18, 10).Fuse(Box(8, 1, 9, 18, 8, 16)).Value.Shape);
        Face side = At(part, 13, 1, 13);
        Shape wall = Checked(part, [side], -1, Mitred);
        Assert.Equal(5400 + 420 - 28 * 16 * 8 - 8 * 6 * 6, wall.IntegrateVolumeOrThrow(), 1e-6);
        AssertOpen(wall, new Point3D(13, 1, 13));
    }

    // The floor of a turned pocket half under a pad, exactly the wall's thickness above the plate's bottom, whose wall fills all
    // below it: there is nothing to open, and the solid is given as it was made
    [Fact]
    public void A_floor_just_reached_by_the_wall_below_is_kept()
    {
        Shape cutter = Box(-2.5, -1.5, -2, 2.5, 1.5, 2)
            .Moved(new Placement(new Transform3D().WithRotation(new Axis3D(Point3D.Origin, new Direction3D(0, 0, 1)), Angle.FromDegrees(12))))
            .Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(14.5, 13.5, 3))));
        Solid part = One(Box(0, 0, 0, 26, 26, 5).Cut(cutter).Value.Shape.Fuse(Box(9, 12, 5, 19, 19, 11)).Value.Shape);
        Checked(part, [At(part, 14.5, 13.5, 1)], -1, Arc);
    }

    // A pocket's floor exactly the wall's thickness above the plate's bottom, half under a pad, opened together with the plate's
    // side: the floor is filled by the bottom's wall, and the side, far from any wall, is open and says nothing against it
    [Fact]
    public void A_floor_just_reached_is_kept_beside_an_open_side()
    {
        const double t = 0.4, q = Math.PI * t * t / 4;
        Solid part = One(Box(0, 0, 0, 24, 18, 8).Cut(Box(6, 4, t, 18, 13, 9)).Value.Shape.Fuse(Box(4, 10, 8, 20, 16, 12)).Value.Shape);
        Shape wall = Checked(part, [At(part, 12, 18, 4), At(part, 12, 8.5, t)], -t, Arc);
        AssertOpen(wall, new(12, 18, 4), new(1, 18, 1), new(23, 18, 7));
        Assert.Contains(wall.AllFaces(), f => f.IsOnFace(new Point3D(12, 8.5, t)).Value);
        // The hollow of the plate, out to the open side, less the pocket grown by the wall
        double plate = (23.2 * 17.6 - (12 * 9 + 2 * 21 * t + 4 * q)) * 7.2;
        // Between it and the plate's top, under the pad's foot drawn in by √(t² - h²), h below the top, less the pocket grown
        double foot = 16 * 6 * t - 2 * 22 * q + 4 * (2 * t * t * t / 3) - (12.8 * (3 * t - q) + (12 * t + 2 * q) * t);
        // In the pad, less what lies within the wall of the pocket's ceiling
        double pad = 15.2 * 5.2 * 3.6 - (12 * 2.6 * t + (2 * 2.6 + 12) * q + 2 * Math.PI * t * t * t / 6);
        Assert.Equal(24 * 18 * 8 - 12 * 9 * 7.6 + 16 * 6 * 4 - plate - foot - pad, wall.IntegrateVolumeOrThrow(), 1e-3);
    }

    // A box from a file, 10 x 20, its top's plane at 29.955 and the edges round it at 30, their tolerance 0.054: they lie off the
    // top's surface by more than a tenth of the wall, honestly, and say nothing of the offset
    [Theory]
    [InlineData(-0.37)]
    [InlineData(0.37)]
    public void A_top_with_loose_edges_is_opened(double t)
    {
        using var reader = new StreamReader(typeof(OpenedLidTests).Assembly.GetManifestResourceStream("BRepOffset.Issues.box-loose-top.brep")!);
        Kerf.Engine.Topology.Tools.BrepTools.Read(out Shape part, reader);
        Face top = part.AllFaces().MaxBy(f => f.BoundsOrThrow(optimal: true).Minimum.Z);
        Shape wall = part.ThickSolid([top], t, Arc).Value.Shape;
        AssertOpen(wall, new(5, 10, 29.955), new(1, 1, 29.955), new(9, 19, 29.955));
        double w = Math.Abs(t), h = 29.955;
        double expected = t < 0 ? 10 * 20 * h - (10 - 2 * w) * (20 - 2 * w) * (h - w)
            : w * (60 * h + 200) + Quarter(w) * (4 * h + 60) + 4 * Math.PI * w * w * w / 6;
        // The sides run on to the edges, up to 0.045 above the top
        Assert.Equal(expected, wall.IntegrateVolumeOrThrow(), 0.045 * 60 * w * 1.1);
    }

    // The same looseness is no excuse for a shut one: a rounded top's edges, their tolerance grown past the wall, reach the
    // edges of the face that shuts the void in, but aren't those
    [Theory]
    [InlineData(0.054)]
    [InlineData(1.1)]
    public void A_rounded_top_with_loose_edges_is_never_shut(double loose)
    {
        Shape box = Box(-20, -15, 0, 20, 15, 20);
        Shape part = new Copy(box.Fillet(box.AllEdges().Where(static e => e.BoundsOrThrow(optimal: true).Minimum.Z > 19.9), 2).Value.Shape.AllSolids().Single()).InternalShape();
        Face top = At(part, 0, 0, 20);
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        foreach (Edge edge in top.AllEdges())
        {
            builder.UpdateEdge(edge, loose);
            foreach (Vertex end in edge.AllVertices())
            {
                builder.UpdateVertex(end, loose);
            }
        }
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([top], -1, Arc);
        if (made.IsSuccess)
        {
            AssertOpen(made.Value.Shape, new(0, 0, 20), new(17, 12, 20));
        }
        else
        {
            Assert.Contains("never reaches an opening", made.Error!.Message, StringComparison.Ordinal);
        }
    }

    // Three bars crossing, opened outwards at two sides in one plane: each opening's lid is taken off, neither side being a trace
    [Fact]
    public void Two_openings_in_one_plane_are_opened()
    {
        Solid part = One(Box(-12, -4, -4, 12, 4, 4).Fuse(Box(-4, -12, -4, 4, 12, 4)).Value.Shape.Fuse(Box(-4, -4, -12, 4, 4, 12)).Value.Shape);
        Shape wall = Checked(part, [At(part, -4, 0, 8), At(part, -4, 8, 0)], 1, Mitred);
        AssertOpen(wall, new(-4, 0, 9), new(-4, 9, 0));
    }

    // The rounded corner of a block, radius 3, opened: the walls of the two sides beside it, 1 thick, run on to it and meet over
    // it (each covers acos(2/3) = 48 of its 90 degrees), so it is rightly covered, though its
    // middle is 2.3 from either side's face
    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void An_opening_the_walls_beside_it_cover_is_kept(JoinKind join)
    {
        Shape box = Box(0, 0, 0, 24, 18, 10);
        Solid part = One(box.Fillet(box.AllEdges().Where(static e => Math.Abs(e.BoundsOrThrow(optimal: true).Center.Z - 5) < 1e-6), 3).Value.Shape);
        Face corner = At(part, 1.5, 1.5, 5);
        Shape wall = Checked(part, [corner], -1, Arc with { Join = join });
        Assert.Contains(wall.AllFaces(), f => f.IsOnFace(new Point3D(3 - 3 / Math.Sqrt(2), 3 - 3 / Math.Sqrt(2), 5)).Value);
    }

    [Fact]
    public void Every_face_of_the_part_is_accounted_for()
    {
        Solid part = Pad();
        Face side = At(part, 0, -3, 7.5);
        ShapeWithHistory<Shape> made = part.AsShape().ThickSolid([side], -0.4, Arc).Value;
        var result = new HashSet<Shape>(made.Shape.AllFaces().Select(static f => (Shape)f), ShapeComparer.Same);
        foreach (Face face in part.AllFaces())
        {
            Shape[] images = [.. made.History.Modified(face), .. made.History.Generated(face)];
            Assert.True(images.Length > 0 || result.Contains(face) || made.History.IsRemoved(face));
            Assert.All(images.Where(static i => i.Type == ShapeKind.Face), i => Assert.Contains(i, result));
        }
    }

    // The opening of a flat top with rounded edges (decision 75003), recorded as any wall's: the kept faces as themselves, the
    // inside as made from the faces it is the offset of, the opening as its rim, and the walls straight in from its edge as
    // made from it
    [Theory]
    [InlineData(1, false)]
    [InlineData(2, false)]
    [InlineData(2, true)]
    [InlineData(3, false)]
    [InlineData(3, true)]
    public void A_rounded_tops_wall_is_recorded(double t, bool mitred)
    {
        Shape box = Box(-20, -15, 0, 20, 15, 20);
        Shape part = box.Fillet(box.AllEdges().Where(e => e.BoundsOrThrow(optimal: true).Minimum.Z > 19.9), 2).Value.Shape;
        Face top = At(part, 0, 0, 20);
        ShapeWithHistory<Shape> made = part.ThickSolid([top], -t, mitred ? Mitred : Arc).Value;
        Assert.True(new Analyzer(made.Shape).IsValid());
        AssertOpen(made.Shape, new Point3D(0, 0, 20), new Point3D(16.9, 11.9, 20), new Point3D(-16.9, 11.9, 20));

        Face[] faces = [.. made.Shape.AllFaces()], kept = [.. part.AllFaces().Where(f => !f.IsSame(top))];
        bool In(Shape face) => faces.Any(f => f.IsSame(face));
        Assert.All(kept, f => Assert.True(In(f) || made.History.Modified(f).Any(In)));
        // The floor and the four sides, and the rounds where they are wider than the wall
        Face[] inside = [.. kept.SelectMany(f => made.History.Generated(f)).Select(f => (Face)f)];
        Assert.Equal(t < 2 ? 9 : 5, inside.Length);
        Assert.All(inside, f => Assert.True(In(f)));
        Assert.Equal(t > 2 ? 1 : 0, made.History.Modified(top).Count(In));
        Assert.Equal(t <= 2, made.History.IsRemoved(top));
        // At the round's own radius the opening's walls are the inside's, carried on up
        Assert.Equal(t < 2 ? 4 : 0, made.History.Generated(top).Count(x => x.Type == ShapeKind.Face));
        Assert.Equal(faces.Length, kept.Length + inside.Length + (t < 2 ? 4 : 0) + (t > 2 ? 1 : 0));
        // Each made from one thing, however it is told
        Shape[] given = [.. part.AllFaces().Select(static f => (Shape)f), .. part.AllEdges().Select(static e => (Shape)e).Distinct(), .. part.AllVertices().Select(static v => (Shape)v).Distinct()];
        Shape[] told = [.. given.SelectMany(x => made.History.Generated(x).Concat(made.History.Modified(x)))];
        Assert.All(told, x => Assert.Single(told, y => y.IsSame(x)));
    }

    // The offset asked for in a few words is built as carefully as any
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void A_rounded_top_is_opened_by_the_default_options(double t)
    {
        Shape box = Box(-20, -15, 0, 20, 15, 20);
        Shape part = box.Fillet(box.AllEdges().Where(e => e.BoundsOrThrow(optimal: true).Minimum.Z > 19.9), 2).Value.Shape;
        AssertOpen(part.ThickSolid([At(part, 0, 0, 20)], -t).Value.Shape, new Point3D(0, 0, 20), new Point3D(16.9, 11.9, 20));
    }

    // A groove of 90 degrees along a rounded top: the mitred offset leaves out most of the hollow, valid all the same, and the end
    // opened over it would be mostly shut
    [Fact]
    public void An_end_is_never_opened_on_a_hollow_that_came_out_wrong()
    {
        Shape box = Box(0, 0, 0, 40, 30, 20);
        Shape cutter = Box(-1, -2.5, -2.5, 41, 2.5, 2.5)
            .Moved(new Placement(new Transform3D().WithRotation(new Axis3D(Point3D.Origin, new Direction3D(1, 0, 0)), Angle.FromDegrees(45))))
            .Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 14, 20))));
        Shape part = box.Fillet(box.AllEdges().Where(e => e.BoundsOrThrow(optimal: true).Minimum.Z > 19.9), 4).Value.Shape.Cut(cutter).Value.Shape;
        Face end = At(part, 0, 15, 8);
        Assert.False(part.ThickSolid([end], -4, Mitred).IsSuccess);
        AssertOpen(part.ThickSolid([end], -4, Arc).Value.Shape, new Point3D(0, 9, 8), new Point3D(0, 21, 8), new Point3D(0, 14, 8));
    }
}
