// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Topology;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>A wall that ran on over part of its opening came out valid and without a word (decision 75004, issue 232).</summary>
public class OffsetOpeningsTests
{
    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Solid One(Shape shape) => shape.AllSolids().Single();

    private static Face Top(Shape part, double z) => part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && b.Minimum.Z > z - 1e-6 && b.Maximum.Z < z + 1e-6);

    // A box 36 x 24 x 18, its top edge at x = 36 rounded
    private static Solid Rounded(double radius)
    {
        Shape box = Box(0, 0, 0, 36, 24, 18);
        Edge edge = box.AllEdges().First(e => e.BoundsOrThrow(optimal: true) is var b && b.Minimum.X > 35.9 && b.Minimum.Z > 17.9);
        return One(box.Fillet([edge], radius).Value.Shape);
    }

    // Whether anything of the wall is on or across the opening's plane at points of the opening further from its edges than the
    // wall is thick
    private static bool Covers(Shape wall, double toX, double thickness, double z)
    {
        double from = thickness * 1.05;
        for (int i = 0; i <= 200; i++)
        {
            if (wall.ClassifyPoint(new Point3D(from + (toX - 2 * from) * i / 200, 12.3, z), 1e-6).Value != Containment.Out)
            {
                return true;
            }
        }
        return false;
    }

    // The round's wall, a cylinder, meets the top's plane on both sides of the edge between them, and the engine took the wrong
    // one where the wall was thin (decision 75005). The shell is the whole solid's offset beneath that plane, less the solid
    [Theory]
    [InlineData(4, 0.2)]
    [InlineData(4, 0.4)]
    [InlineData(6, 0.2)]
    [InlineData(6, 0.4)]
    [InlineData(4, 0.8)]
    [InlineData(6, 3)]
    public void A_wall_outside_a_rounded_edge_ends_off_the_opening(double radius, double thickness)
    {
        Solid part = Rounded(radius);
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            foreach (bool check in new[] { true, false })
            {
                var options = new OffsetOptions { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = join, CheckResult = check };
                Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([Top(part, 18)], thickness, options);
                Assert.True(made.IsSuccess, $"{join} {check} {made.Error?.Message}");
                Assert.False(Covers(made.Value.Shape, 36 - radius, thickness, 18), $"{join} {check}");
                double right = part.AsShape().Offset(thickness, options).Value.Shape.Cut(Box(-9, -9, 18, 45, 33, 30)).Value.Shape.IntegrateVolumeOrThrow() - part.AsShape().IntegrateVolumeOrThrow();
                Assert.Equal(right, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-5 * right);
            }
        }
    }

    // A slot as deep as the round's radius: the round, the side and the slot's floor and side all meet at one corner. Inwards the
    // corner's walls part by an edge the engine leaves out, and a point beside the slot, open, reads as in the wall by every line
    // taken past there; the walls themselves are right, as is what they hold
    [Theory]
    [InlineData(4, 24, -2, 6175.7389)]
    [InlineData(4, 24, -4.5, 11741.5478)]
    [InlineData(6, 0, -3.5, 9724.5506)]
    public void A_wall_beside_a_slot_is_not_said_to_cover_its_opening(double wide, double at, double thickness, double volume)
    {
        Solid part = One(Rounded(5).AsShape().Cut(Box(-1, 12 - wide / 2, 13, 37, 12 + wide / 2, 19)).Value.Shape);
        Face side = part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && Math.Abs(b.Minimum.Y - at) < 1e-6 && Math.Abs(b.Maximum.Y - at) < 1e-6);
        Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([side], thickness,
            new OffsetOptions { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = JoinKind.Intersection });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // The same corner outwards, both edges rounded: the walls beside the slot went on 0.66 past the opening's plane, found at one end
    // of the part and not at the other
    [Theory]
    [InlineData(0)]
    [InlineData(36)]
    public void A_wall_that_goes_on_past_its_opening_is_refused_or_right(double at)
    {
        Shape box = Box(0, 0, 0, 36, 24, 18);
        Edge[] edges = [.. box.AllEdges().Where(e => e.BoundsOrThrow(optimal: true) is var b && b.Minimum.Z > 17.9 && b.Maximum.X - b.Minimum.X < 0.1)];
        Solid part = One(box.Fillet(edges, 5).Value.Shape.Cut(Box(-1, 10, 13, 37, 14, 19)).Value.Shape);
        Face side = part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && Math.Abs(b.Minimum.X - at) < 1e-6 && Math.Abs(b.Maximum.X - at) < 1e-6);
        Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([side], 0.7,
            new OffsetOptions { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = JoinKind.Intersection });
        if (made.IsSuccess)
        {
            BoundingBox box1 = made.Value.Shape.BoundsOrThrow(optimal: true);
            Assert.True(at == 0 ? box1.Minimum.X > -1e-3 : box1.Maximum.X < 36.001);
            Assert.Equal(2733.3268, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-2);
        }
        else
        {
            Assert.Equal(OffsetDiagnostics.Failed, made.Error!.Code);
        }
    }

    // A groove from beside the opening into a round on its far side: over there its wall rises past the opening's plane, rightly, though
    // the groove's face is the one that meets the opening
    [Theory]
    [InlineData(22.5, 4, 2, 0.3, 1252.2243)]
    [InlineData(23.5, 4, 3, 2, 9085.3718)]
    public void A_wall_away_from_the_opening_may_rise_past_its_plane(double y, double groove, double radius, double thickness, double volume)
    {
        Shape box = Box(0, 0, 0, 39, 28, 19);
        Edge edge = box.AllEdges().Single(e => e.BoundsOrThrow(optimal: true) is var b && b.Minimum.Z > 18.9 && b.Minimum.Y > 27.9);
        Shape cutter = Solid.Cylinder(groove, 41, new Frame3D(new Point3D(-1, y, 19), Direction3D.UnitX)).Value.Shape;
        Solid part = One(box.Fillet([edge], radius).Value.Shape.Cut(cutter).Value.Shape);
        Face top = part.AllFaces().Where(f => f.BoundsOrThrow(optimal: true).Minimum.Z > 19 - 1e-6).MinBy(f => f.BoundsOrThrow(optimal: true).Minimum.Y);
        Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([top], thickness,
            new OffsetOptions { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = JoinKind.Intersection });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
    }

    // The quick ways to a distance that the checks use give what Distance gives
    [Fact]
    public void Distances_worked_out_quickly_are_the_distances()
    {
        Shape box = Box(0, 0, 0, 36, 24, 18);
        Edge[] upright = [.. box.AllEdges().Where(e => e.BoundsOrThrow(optimal: true) is var b && b.Maximum.Z - b.Minimum.Z > 1)];
        Solid part = One(box.Fillet(upright, 4).Value.Shape.Cut(Solid.Cylinder(3, 20, new Frame3D(new Point3D(12, 12, -1), Direction3D.UnitZ)).Value.Shape).Value.Shape);
        var random = new Random(5);
        var all = new FaceDistances(part.AllFaces());
        for (int i = 0; i < 60; i++)
        {
            var p = new Point3D(random.NextDouble() * 50 - 7, random.NextDouble() * 40 - 8, random.NextDouble() * 30 - 6);
            Assert.Equal(part.AllFaces().Min(f => ((Shape)f).Distance(ShapeFactory.VertexAt(p)).Value.Value), all.To(p)!.Value, 1e-7);
        }
        int told = 0;
        for (int i = 0; i < 20; i++)
        {
            double x = random.NextDouble() * 60 - 15, y = random.NextDouble() * 50 - 15;
            Shape other = i % 2 == 0 ? Box(x, y, 2, x + 3 + random.NextDouble() * 5, y + 4, 9)
                : Solid.Cylinder(1 + random.NextDouble() * 3, 7, new Frame3D(new Point3D(x, y, 2), Direction3D.UnitZ)).Value.Shape;
            Face floor = other.AllFaces().MinBy(f => f.BoundsOrThrow(optimal: true).Maximum.Z);
            foreach (Face face in part.AllFaces())
            {
                if (OffsetProfiles.Between(floor, new Vector3D(0, 0, 1), face) is { } apart)
                {
                    told++;
                    Assert.Equal(other.Distance((Shape)face).Value.Value, apart, 1e-6);
                }
            }
        }
        Assert.True(told > 80, $"{told}");
    }

    // The side beneath the round: with mitres the engine ends the end faces' arc edges at one place and the opening's at the other,
    // held together by a corner's tolerance. Refused, unless it comes to be made right
    [Fact]
    public void Edges_that_miss_one_another_at_an_opening_are_refused()
    {
        Solid part = Rounded(4);
        Face side = part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true).Minimum.X > 36 - 1e-6);
        Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([side], 0.4,
            new OffsetOptions { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = JoinKind.Intersection });
        Assert.Equal(OffsetDiagnostics.Failed, made.Error?.Code);
        Assert.Contains("miss one another", made.Error!.Message, StringComparison.Ordinal);
    }

    // Results made by hand, as a repair can leave them: a face moved past its centre is there, on the far side of it, whichever way
    // it faces (decision 75006, issue 238). Without it the same results pass
    [Fact]
    public void A_face_moved_past_its_centre_is_found_without_a_history()
    {
        Shape box = Box(0, 0, 0, 20, 20, 20);
        Edge edge = box.AllEdges().First(e => e.BoundsOrThrow(optimal: true) is var b && b.Maximum.X < 0.1 && b.Maximum.Y < 0.1);
        Shape rounded = One(box.Fillet([edge], 2).Value.Shape).AsShape(), inner = Box(3, 3, 3, 17, 17, 17);
        Shape pin = Solid.Cylinder(1, 14, new Frame3D(new Point3D(2, 2, 3), Direction3D.UnitZ)).Value.Shape;
        Shape both = Builder.MakeCompound(inner, pin);
        Assert.Null(OffsetVolumes.CheckFaces(rounded, -3, JoinKind.Intersection, inner, [], "It"));
        TurnedInsideOut(OffsetVolumes.CheckFaces(rounded, -3, JoinKind.Intersection, both, [], "It"));

        Shape Ball(double radius) => Solid.Sphere(radius).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(10, 10, 20))));
        Shape dimpled = One(box.Cut(Ball(2)).Value.Shape).AsShape(), outer = Box(-3, -3, -3, 23, 23, 23);
        Assert.Null(OffsetVolumes.CheckFaces(dimpled, 3, JoinKind.Intersection, outer, [], "It"));
        TurnedInsideOut(OffsetVolumes.CheckFaces(dimpled, 3, JoinKind.Intersection, outer.Cut(Ball(1)).Value.Shape, [], "It"));

        static void TurnedInsideOut(Diagnostic? found)
        {
            Assert.Equal(OffsetDiagnostics.TooLarge, found?.Code);
            Assert.Contains("turned inside out", found!.Message, StringComparison.Ordinal);
        }
    }

    // Moved by a hair more than twice its radius a hole's wall all but lies on itself, and splitting it to look for a lid took five
    // minutes (decision 75007)
    [Fact]
    public void A_hole_moved_twice_its_radius_is_refused_at_once()
    {
        Shape part = One(Box(0, 0, 0, 30, 24, 20).Cut(Solid.Cylinder(3, 40, new Frame3D(new Point3D(15, 12, -5), Direction3D.UnitZ)).Value.Shape).Value.Shape).AsShape();
        Face under = part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true).Maximum.Z < 1e-3);
        var options = new OffsetOptions { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = JoinKind.Arc };
        using var limit = new CancellationTokenSource(TimeSpan.FromSeconds(60));
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([under], 6.0000003, options, cancellationToken: limit.Token);
        Assert.Equal(OffsetDiagnostics.TooLarge, made.Error?.Code);
    }

    // Shells made by hand, each with a strip over part of the opening: flat on it, sunk across it, and in its middle
    [Theory]
    [InlineData(-1, 5, 7, 18, 18.5)]
    [InlineData(-1, 5, 7, 17.5, 18)]
    [InlineData(-1, 14, 14.5, 17.5, 18.5)]
    [InlineData(-1, 0, 1.3, 17.5, 18)]
    [InlineData(1, 5, 7, 18, 18.5)]
    [InlineData(1, 0, 1.3, 18, 18.5)]
    [InlineData(1, 0, 0.5, 18, 18.5)]
    public void A_strip_over_an_opening_is_found(double distance, double x0, double x1, double z0, double z1)
    {
        Shape part = Box(0, 0, 0, 36, 24, 18);
        Shape shell = distance < 0 ? part.Cut(Box(1, 1, 1, 35, 23, 19)).Value.Shape : Box(-1, -1, -1, 37, 25, 18).Cut(Box(0, 0, 0, 36, 24, 19)).Value.Shape;
        Shape covered = shell.Fuse(Box(x0, distance < 0 ? 0.5 : -0.5, z0, x1, distance < 0 ? 23.5 : 24.5, z1)).Value.Shape;
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            Assert.Null(OffsetOpenings.Covered(shell, part, [Top(part, 18)], distance, join, "The wall"));
            Diagnostic? found = OffsetOpenings.Covered(covered, part, [Top(part, 18)], distance, join, "The wall");
            Assert.Equal(OffsetDiagnostics.Failed, found?.Code);
            Assert.Contains("runs on over an opening", found!.Message, StringComparison.Ordinal);
        }
    }
}
