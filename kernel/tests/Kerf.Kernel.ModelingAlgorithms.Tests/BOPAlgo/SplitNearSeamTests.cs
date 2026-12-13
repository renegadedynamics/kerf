// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A split by a plane through a torus's axis within a few tolerances of its seam (decision 90301, placeholder). The sliver
/// between the seam and the plane is narrower than a tolerance there, and the split came back valid and a success with half
/// the torus lost, or with a half torus whole and the plane's half discs inside it as internal faces. A split's pieces must be
/// the solid divided, or the split fails: each half here is π²Rr² exactly, whatever the angle, as the plane passes through the
/// axis.
/// </summary>
public class SplitNearSeamTests
{
    // A square of the plane through the z axis, its normal phi from +y, far larger than the solid
    private static Shape Plane(double phi, double size)
    {
        double c = Math.Cos(phi), s = Math.Sin(phi);
        return ShapeFactory.FromPlane(new Plane3D(new Point3D(0, 0, 0), new Direction3D(-s, c, 0)),
            ShapeFactory.Polygon([new(-size * c, -size * s, -size), new(size * c, size * s, -size), new(size * c, size * s, size), new(-size * c, -size * s, size)],
                                 closed: true).Value).Value;
    }

    private static double Volume(Shape solid) => MeasureOperations.MassProperties(solid, Dimension.Volume).Mass;

    // The torus of radii 6 and 4 at the scale, whole or its half below z = 0
    private static Shape Torus(double scale, bool half)
    {
        Shape torus = Primitives.Torus(6 * scale, 4 * scale).Value.Shape;
        if (!half)
        {
            return torus;
        }
        Shape xy = ShapeFactory.FromPlane(new Plane3D(new Point3D(0, 0, 0), Direction3D.UnitZ),
            ShapeFactory.Polygon([new(-100 * scale, -100 * scale, 0), new(100 * scale, -100 * scale, 0), new(100 * scale, 100 * scale, 0), new(-100 * scale, 100 * scale, 0)],
                                 closed: true).Value).Value;
        return BooleanOperations.Split([torus], [xy]).Value.Shape.AllSolids()
            .Select(static s => (Shape)s).Single(s => MeasureOperations.MassProperties(s, Dimension.Volume).CenterOfMass.Z < 0);
    }

    // Right, or loud: two pieces of half the torus each (π²Rr² for the whole torus, half that for the half), or a failure
    private static void RightOrLoud(Result<ShapeWithHistory<Shape>> split, double half)
    {
        if (!split.TryGetValue(out ShapeWithHistory<Shape>? made))
        {
            Assert.Equal(DiagnosticCode.InvalidResult, split.Error!.Code);
            return;
        }
        double[] volumes = [.. made.Shape.AllSolids().Select(s => Volume(s))];
        Assert.Equal(2, volumes.Length);
        Assert.All(volumes, v => Assert.Equal(half, v, half * 1e-6));
    }

    [Theory]
    [InlineData(1e-3, false, 8.7266e-5)]
    [InlineData(1, false, 3e-8)]
    [InlineData(1, false, 1e-7)]
    [InlineData(1, true, 3e-7)]
    [InlineData(1, true, -3e-7)]
    [InlineData(1e-3, true, 1e-4)]
    public void A_plane_a_few_tolerances_from_a_tori_seam_splits_it_right_or_fails(double scale, bool half, double phi)
    {
        Shape solid = Torus(scale, half);
        double halfVolume = Math.PI * Math.PI * 6 * scale * 16 * scale * scale * (half ? 0.5 : 1);
        RightOrLoud(BooleanOperations.Split([solid], [Plane(phi, 1000 * scale)]), halfVolume);
    }

    [Theory]
    [InlineData(1e-3, false, 8.7266e-5)]
    [InlineData(1, true, 3e-7)]
    public void Made_unchecked_the_wrong_split_is_what_CheckSplit_refuses(double scale, bool half, double phi)
    {
        // The split as OCCT makes it: a success, with half the torus lost (the first) or the half torus whole (the second)
        Shape solid = Torus(scale, half);
        Shape tool = Plane(phi, 1000 * scale);
        var split = BooleanOperations.Split([solid], [tool], new BooleanOptions { CheckResult = false });
        Assert.True(split.IsSuccess);
        Shape[] pieces = [.. split.Value.Shape.AllSolids().Select(static s => (Shape)s)];
        Assert.Single(pieces);
        Assert.Equal(half ? 1 : 0.49998, Volume(pieces[0]) / Volume(solid), 4);
        Diagnostic? wrong = BooleanOperations.CheckSplit([solid], [tool], split.Value);
        Assert.NotNull(wrong);
        Assert.Equal(DiagnosticCode.InvalidResult, wrong.Code);
        Assert.Contains(half ? "both sides of a plane face" : "aren't all of it", wrong.Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(1, false, 1e-3)]
    [InlineData(1, true, 1e-3)]
    [InlineData(1e-3, false, 1e-2)]
    [InlineData(1e4, true, 1e-9)]
    public void Further_from_the_seam_or_larger_the_split_is_right(double scale, bool half, double phi)
    {
        Shape solid = Torus(scale, half);
        var split = BooleanOperations.Split([solid], [Plane(phi, 1000 * scale)]);
        Assert.True(split.IsSuccess, split.Error?.Message);
        double halfVolume = Math.PI * Math.PI * 6 * scale * 16 * scale * scale * (half ? 0.5 : 1);
        RightOrLoud(split, halfVolume);
    }

    [Fact]
    public void Overlapping_arguments_pieces_are_counted_for_each_they_came_from()
    {
        // Two boxes of 1000 overlapping in a block of 500, split by a plane across both: the overlap's pieces are shared, so
        // the result's solids sum to less than the arguments', and each argument's own pieces to its volume
        Shape a = Solid.Box(10, 10, 10).Value.Shape;
        Shape b = Solid.Box(10, 10, 10, new Frame3D(new Point3D(5, 0, 0), Direction3D.UnitZ)).Value.Shape;
        var split = BooleanOperations.Split([a, b], [Plane(0.3, 100)]);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Equal(1500, split.Value.Shape.AllSolids().Sum(s => Volume(s)), 6);
    }

    [Fact]
    public void A_face_that_doesnt_cover_the_piece_may_leave_it_across_its_plane()
    {
        // A square of 4 across a box of 10, at its middle: it divides nothing, and the box comes back whole with the square
        // inside it, a right split the check of a plane face that covers the piece doesn't judge
        Shape box = Solid.Box(10, 10, 10).Value.Shape;
        Shape square = ShapeFactory.FromPlane(new Plane3D(new Point3D(5, 5, 5), Direction3D.UnitZ),
            ShapeFactory.Polygon([new(3, 3, 5), new(7, 3, 5), new(7, 7, 5), new(3, 7, 5)], closed: true).Value).Value;
        var split = BooleanOperations.Split([box], [square]);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Single(split.Value.Shape.AllSolids());
        Assert.Equal(1000, Volume(split.Value.Shape.AllSolids()[0]), 9);

        // One that covers it divides it
        Shape big = ShapeFactory.FromPlane(new Plane3D(new Point3D(5, 5, 5), Direction3D.UnitZ),
            ShapeFactory.Polygon([new(-3, -3, 5), new(13, -3, 5), new(13, 13, 5), new(-3, 13, 5)], closed: true).Value).Value;
        var halves = BooleanOperations.Split([box], [big]);
        Assert.True(halves.IsSuccess, halves.Error?.Message);
        Assert.Equal([500.0, 500.0], [.. halves.Value.Shape.AllSolids().Select(s => Math.Round(Volume(s), 9))]);
    }

    // A face of the plane through the z axis, its normal phi from +y, of another outline than a convex polygon, size across:
    // a disc; a square with a small hole far off; an L whose notch is far off; and a square made a B-spline surface
    private static Shape Outline(string kind, double phi, double size)
    {
        double c = Math.Cos(phi), s = Math.Sin(phi);
        var plane = new Plane3D(new Point3D(0, 0, 0), new Direction3D(-s, c, 0));
        Point3D At(double a, double z) => new(a * c, a * s, z);
        Wire Square(double a, double z, double h) =>
            ShapeFactory.Polygon([At(a - h, z - h), At(a + h, z - h), At(a + h, z + h), At(a - h, z + h)], closed: true).Value;
        switch (kind)
        {
            case "disc":
                Edge circle = ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(-s, c, 0), new Direction3D(c, s, 0)), size)).Value;
                return ShapeFactory.FromPlane(plane, ShapeFactory.FromEdgesInAnyOrder([circle]).Value).Value;
            case "holed":
                Shape square = ShapeFactory.FromPlane(plane, Square(0, 0, size)).Value;
                Shape hole = ShapeFactory.FromPlane(plane, Square(0.8 * size, 0.8 * size, 0.01 * size)).Value;
                return BooleanOperations.Cut([square], [hole]).Value.Shape;
            case "lshape":
                return ShapeFactory.FromPlane(plane, ShapeFactory.Polygon([At(-size, -size), At(size, -size), At(size, 0.5 * size), At(0.5 * size, 0.5 * size),
                                                                           At(0.5 * size, size), At(-size, size)], closed: true).Value).Value;
            default:
                return ShapeFactory.FromPlane(plane, Square(0, 0, size)).Value
                    .ConvertToBSpline(new BSplineConversionOptions { ConvertPlanes = true }).Value.Shape;
        }
    }

    // The review's round 1, M2: the check of a plane face that covers a piece judged only unbounded planes and convex faces of
    // straight edges, so the half torus split by any other outline of the same plane came back whole, valid and a success, the
    // plane's faces inside it, and the whole torus by a planar B-spline square came back whole, its vertices grown to 8 (decision
    // 90305, placeholder)
    [Theory]
    [InlineData("disc", 1, true, 2e-7)]
    [InlineData("disc", 1, true, -3e-7)]
    [InlineData("holed", 1, true, 2e-7)]
    [InlineData("holed", 1e-3, true, 8.7266e-5)]
    [InlineData("lshape", 1, true, -2e-7)]
    [InlineData("lshape", 1e-3, true, 1e-4)]
    [InlineData("bspline", 1, false, 3e-8)]
    public void A_plane_face_of_any_outline_near_a_tori_seam_splits_it_right_or_fails(string kind, double scale, bool half, double phi)
    {
        Shape solid = Torus(scale, half);
        double halfVolume = Math.PI * Math.PI * 6 * scale * 16 * scale * scale * (half ? 0.5 : 1);
        Shape tool = Outline(kind, phi, 1000 * scale);
        RightOrLoud(BooleanOperations.Split([solid], [tool]), halfVolume);
        var made = BooleanOperations.Split([solid], [tool], new BooleanOptions { CheckResult = false });
        if (made.TryGetValue(out ShapeWithHistory<Shape>? split) && split is not null && split.Shape.AllSolids().Length != 2)
        {
            Assert.NotNull(BooleanOperations.CheckSplit([solid], [tool], split));
        }
    }

    [Fact]
    public void A_disc_through_a_box_fused_with_a_torus_near_its_seam_splits_it_right_or_fails()
    {
        // The torus stands 2 above the box's top, the disc 2e4 across through the torus's axis 2e-7 rad from its seam
        Shape box = Solid.Box(20, 20, 10, new Frame3D(new Point3D(-10, -10, -10), Direction3D.UnitZ)).Value.Shape;
        Shape torus = Primitives.Torus(6, 4, new Frame3D(new Point3D(0, 0, 2), Direction3D.UnitZ)).Value.Shape;
        Shape part = BooleanOperations.Fuse([box], [torus]).Value.Shape;
        double whole = Volume(part);
        var split = BooleanOperations.Split([part], [Outline("disc", 2e-7, 2e4)]);
        if (!split.TryGetValue(out ShapeWithHistory<Shape>? made))
        {
            Assert.Equal(DiagnosticCode.InvalidResult, split.Error!.Code);
            return;
        }
        double[] volumes = [.. made.Shape.AllSolids().Select(s => Volume(s))];
        Assert.Equal(2, volumes.Length);
        Assert.All(volumes, v => Assert.Equal(whole / 2, v, whole * 1e-7));
    }

    [Theory]
    [InlineData("disc")]
    [InlineData("holed")]
    [InlineData("lshape")]
    [InlineData("bspline")]
    public void A_plane_face_of_any_outline_through_a_box_divides_it(string kind)
    {
        // Each covers the box: two pieces of 500, right and judged right
        Shape box = Solid.Box(10, 10, 10, new Frame3D(new Point3D(-5, -5, -5), Direction3D.UnitZ)).Value.Shape;
        var split = BooleanOperations.Split([box], [Outline(kind, 0.3, 100)]);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Equal(1000, split.Value.Shape.AllSolids().Sum(s => Volume(s)), 9);
        Assert.Equal(2, split.Value.Shape.AllSolids().Length);
    }

    [Fact]
    public void A_ring_face_round_a_box_may_leave_it_whole_and_a_small_disc_inside_it_too()
    {
        // Not covers: the box lies in the ring's hole, and a disc of 2 lies inside the box, so neither divides it
        Shape box = Solid.Box(10, 10, 10, new Frame3D(new Point3D(-5, -5, -5), Direction3D.UnitZ)).Value.Shape;
        Shape ring = BooleanOperations.Cut([Outline("disc", 0, 100)], [Outline("disc", 0, 20)]).Value.Shape;
        foreach (Shape tool in new[] { ring, Outline("disc", 0, 2) })
        {
            var split = BooleanOperations.Split([box], [tool]);
            Assert.True(split.IsSuccess, split.Error?.Message);
            Assert.Equal(1000, Volume(Assert.Single(split.Value.Shape.AllSolids())), 9);
        }
    }

    [Fact]
    public void A_reversed_solid_with_a_reversed_shell_splits_right()
    {
        // As an outward offset is made: the solid reversed, its shell reversed in it, so its volume is positive; its pieces lie
        // forward in the result, which the history's images, reversed as the solid, measured inside out (decision 90304, placeholder)
        Shape box = Solid.Box(20, 10, 5).Value.Shape;
        Shape solid = ShapeFactory.FromShells([box.AllShells()[0].Reversed()], checkResult: false).Value.Reversed().AsShape();
        Assert.Equal(Orientation.Reversed, solid.Orientation);
        Assert.Equal(1000, Volume(solid), 9);
        Shape plane = ShapeFactory.FromPlane(new Plane3D(new Point3D(1, 0, 0), new Direction3D(1, 0.2, 0.1))).Value;
        var split = BooleanOperations.Split([solid], [plane]);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Equal(2, split.Value.Shape.AllSolids().Length);
        Assert.Equal(1000, split.Value.Shape.AllSolids().Sum(s => Volume(s)), 9);
    }
}
