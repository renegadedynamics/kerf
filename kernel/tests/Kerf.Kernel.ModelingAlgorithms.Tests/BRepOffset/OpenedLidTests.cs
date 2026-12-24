// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Shells opened at a face with a concave edge, which came out shut by a face of no thickness, valid and without a word
/// (decision 75001). The volumes are worked out by hand from the definition: the wall is what lies within its thickness of a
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

    // With mitred corners the engine leaves the pad's cavity out and its opening covered whole: refused, naming the opening
    [Fact]
    public void An_opening_covered_whole_is_refused()
    {
        Solid part = Pad();
        Face side = At(part, 0, -3, 7.5);
        Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([side], -0.4, Mitred);
        Assert.False(made.IsSuccess);
        Assert.Equal(OffsetDiagnostics.Failed, made.Error!.Code);
        Assert.Contains("came out covered whole", made.Error.Message, StringComparison.Ordinal);
        Assert.True(made.Error.Shapes.Single().IsSame(side));
        // Its top opens as it did
        Checked(part, [At(part, 0, 0, 10)], -0.4, Mitred);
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
}
