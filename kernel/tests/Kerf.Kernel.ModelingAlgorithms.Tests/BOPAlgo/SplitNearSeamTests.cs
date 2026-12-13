// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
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
        // The split as OCCT makes it, its seam left where it is (decision 90321 moves it first): a success, with half the torus
        // lost (the first) or the half torus whole (the second)
        Shape solid = Torus(scale, half);
        Shape tool = Plane(phi, 1000 * scale);
        var split = BooleanOperations.Splitting([solid], [tool], new BooleanOptions { CheckResult = false }, null, default, turnSeams: false);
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

    // Decision 90321 (placeholder): the seams near the tool are moved away first, so the splits the check made loud are right
    // now. Each body split through its axis, phi from its seam, into halves of its analytic volume
    private static (Shape Solid, double Whole) Body(string body, double scale) => body switch
    {
        "torus" => (Torus(scale, false), 2 * Math.PI * Math.PI * 6 * scale * 16 * scale * scale),
        "halftorus" => (Torus(scale, true), Math.PI * Math.PI * 6 * scale * 16 * scale * scale),
        "sphere" => (Primitives.Sphere(10 * scale).Value.Shape, 4.0 / 3 * Math.PI * Math.Pow(10 * scale, 3)),
        "cylinder" => (Primitives.Cylinder(10 * scale, 10 * scale).Value.Shape, Math.PI * 100 * scale * scale * 10 * scale),
        _ => (Primitives.Cone(10 * scale, 4 * scale, 10 * scale).Value.Shape, Math.PI * 10 * scale / 3 * (100 + 40 + 16) * scale * scale),
    };

    // Halves to a part in ten million of the whole, or, a sphere turned, five in a million: its faces' curves on the sphere
    // turned are fitted (to a thousandth of their tolerance, decision 2820), and its volume measures 1.7e-6 under the sphere's
    // in both halves alike
    private static void Halves(Result<ShapeWithHistory<Shape>> split, double whole, double within = 1e-7)
    {
        Assert.True(split.IsSuccess, split.Error?.Message);
        double[] volumes = [.. split.Value.Shape.AllSolids().Select(s => Volume(s))];
        Assert.Equal(2, volumes.Length);
        Assert.All(volumes, v => Assert.Equal(whole / 2, v, whole * within));
    }

    [Theory]
    [InlineData("torus", 1, 3e-8)]
    [InlineData("torus", 1, 1e-7)]
    [InlineData("torus", 1e-3, 8.7266e-5)]
    [InlineData("torus", 1e-3, -1e-4)]
    [InlineData("halftorus", 1, 2e-7)]
    [InlineData("halftorus", 1, -3e-7)]
    [InlineData("halftorus", 1e-3, 1e-4)]
    [InlineData("cone", 1, 1e-7)]
    [InlineData("cone", 1, -3e-7)]
    [InlineData("cone", 1e-3, 1e-4)]
    [InlineData("sphere", 1, 2e-7)]
    [InlineData("sphere", 1e4, 1e-8)]
    [InlineData("cylinder", 1, 1e-7)]
    public void A_plane_a_few_tolerances_from_a_seam_splits_right_its_seam_moved(string body, double scale, double phi)
    {
        (Shape solid, double whole) = Body(body, scale);
        Halves(BooleanOperations.Split([solid], [Plane(phi, 1000 * scale)]), whole);
    }

    [Theory]
    [InlineData("disc", "halftorus", 1, 2e-7)]
    [InlineData("holed", "halftorus", 1e-3, 8.7266e-5)]
    [InlineData("lshape", "cone", 1e-3, 1e-4)]
    [InlineData("bspline", "torus", 1, 3e-8)]
    public void A_plane_face_of_any_outline_a_few_tolerances_from_a_seam_splits_right(string kind, string body, double scale, double phi)
    {
        (Shape solid, double whole) = Body(body, scale);
        Halves(BooleanOperations.Split([solid], [Outline(kind, phi, 1000 * scale)]), whole);
    }

    // The residual of decision 90305: a sphere split through its axis by a B-spline square, its poles on the square and its seam
    // near it, kept a wedge of about 1.14 phi / 2 pi of the sphere, inside tolerances grown to 3e-3, a success. Its sphere is
    // turned first, poles and seam away from the square
    [Theory]
    [InlineData(1, 3e-5)]
    [InlineData(1, -1e-4)]
    [InlineData(1e-3, 3e-4)]
    [InlineData(1e4, -1e-5)]
    [InlineData(1, 1e-7)]
    public void A_sphere_split_through_its_poles_by_a_bspline_square_near_its_seam_is_right(double scale, double phi)
    {
        (Shape solid, double whole) = Body("sphere", scale);
        Halves(BooleanOperations.Split([solid], [Outline("bspline", phi, 1000 * scale)]), whole, 5e-6);
    }

    // The history runs from the solid as given: its curved face's pieces, through the face given its new seam, are its images,
    // the old seam's image is the new seam (review 3's F2: recorded only as removed, the new seam read as made by the
    // operation), and every face of the result is a piece of a face of the solid or of the tool
    [Fact]
    public void The_history_of_a_split_with_its_seam_moved_runs_from_the_faces_given()
    {
        (Shape solid, double whole) = Body("torus", 1);
        Shape tool = Plane(1e-7, 1000);
        var split = BooleanOperations.Split([solid], [tool]);
        Halves(split, whole);
        ShapeHistory history = split.Value.History;
        Face torusFace = solid.AllFaces().Single();
        IReadOnlyList<Shape> images = history.Modified(torusFace);
        // Three: the half the new seam lies in is two faces either side of it, as the half the seam lies in is for a plane
        // far from it (five faces in all, as at 0.3 rad)
        Assert.Equal(3, images.Count);
        double area = images.Sum(static f => MeasureOperations.MassProperties(f, Dimension.Area).Mass);
        Assert.Equal(MeasureOperations.MassProperties(torusFace, Dimension.Area).Mass, area, area * 1e-7);
        var resultFaces = split.Value.Shape.AllFaces().Select(static f => (Shape)f).ToList();
        Assert.All(images, image => Assert.Contains(resultFaces, f => f.IsSame(image)));
        // Both of the torus's edges, its seam along u moved and its circle along v crossed by the new seam, have their images
        // in the result, and neither is removed
        var resultEdges = split.Value.Shape.AllEdges().Select(static e => (Shape)e).ToList();
        foreach (Edge edge in solid.AllEdges())
        {
            Assert.False(history.IsRemoved(edge));
            IReadOnlyList<Shape> edgeImages = history.Modified(edge);
            Assert.NotEmpty(edgeImages);
            Assert.All(edgeImages, image => Assert.Contains(resultEdges, e => e.IsSame(image)));
        }
        Shape toolFace = tool.AllFaces().Single();
        var fromTool = history.Modified(toolFace).Concat(history.Generated(toolFace)).ToList();
        Assert.All(resultFaces, f => Assert.True(images.Any(i => i.IsSame(f)) || fromTool.Any(t => t.IsSame(f))));
    }

    // Where no seam comes near the tool the split is made as given: the seam edge's history is OCCT's, never removed
    [Theory]
    [InlineData("cylinder", 0.3)]
    [InlineData("torus", 0.3)]
    [InlineData("cylinder", 0)]
    [InlineData("torus", 0)]
    public void A_seam_far_from_the_tool_or_on_it_is_left_where_it_is(string body, double phi)
    {
        (Shape solid, double whole) = Body(body, 1);
        Shape tool = Plane(phi, 1000);
        Assert.Null(TurnedSeams.Turn([solid], [tool], 0));
        var split = BooleanOperations.Split([solid], [tool]);
        Halves(split, whole);
        Assert.DoesNotContain(solid.AllEdges(), e => split.Value.History.IsRemoved(e));
    }

    [Fact]
    public void A_seam_near_the_tool_is_moved_away_from_it_the_solid_the_same()
    {
        (Shape solid, double whole) = Body("cone", 1);
        Shape tool = Plane(1e-7, 1000);
        var turned = TurnedSeams.Turn([solid], [tool], 0);
        Assert.NotNull(turned);
        Shape cone = turned.Value.Arguments[0];
        Assert.True(cone.Validate().IsValid);
        Assert.Equal(whole, Volume(cone), whole * 1e-9);
        Assert.Null(TurnedSeams.Turn([cone], [tool], 0));
        Assert.True(tool.IsSame(turned.Value.Tools[0]));
    }
    // Decision 90322 (placeholder): a cut, common or fuse by a box whose face is the plane through the axis, a few tolerances
    // from the seam, lost the sliver between them, cut at the seam: a torus at scale 1e-3, 1e-4 rad off, came out 0.499984 and
    // 0.500016 of it, φ/2π each way, within the check's band, so silently wrong. The seams are moved away first, as a split's are
    private static Shape HalfSpace(double phi, double length)
    {
        double c = Math.Cos(phi), s = Math.Sin(phi);
        var frame = new Frame3D(new Point3D(-length * c, -length * s, -length), Direction3D.UnitZ, new Direction3D(c, s, 0));
        return Primitives.Box(2 * length, length, 2 * length, frame).Value.Shape;
    }

    [Theory]
    [InlineData("torus", 1e-3, 1e-4)]
    [InlineData("torus", 1e-3, -1e-4)]
    [InlineData("halftorus", 1e-3, 1e-4)]
    [InlineData("cone", 1e-3, -1e-4)]
    [InlineData("torus", 1, 1e-7)]
    [InlineData("cone", 1, 2e-7)]
    [InlineData("sphere", 1, 2e-7)]
    public void A_cut_common_or_fuse_by_a_plane_a_few_tolerances_from_a_seam_is_right(string body, double scale, double phi)
    {
        (Shape solid, double whole) = Body(body, scale);
        double length = 30 * scale;
        Shape box = HalfSpace(phi, length);
        foreach ((string what, Result<ShapeWithHistory<Shape>> made, double expected) in new[]
        {
            ("cut", BooleanOperations.Cut([solid], [box]), whole / 2),
            ("common", BooleanOperations.Intersect([solid], [box]), whole / 2),
            ("fuse", BooleanOperations.Fuse([solid], [box]), whole / 2 + 4 * length * length * length),
        })
        {
            Assert.True(made.IsSuccess, $"{what}: {made.Error?.Message}");
            double volume = made.Value.Shape.AllSolids().Sum(s => Volume(s));
            Assert.True(Math.Abs(volume - expected) <= 1e-7 * whole, $"{what}: {volume} against {expected}, off {(volume - expected) / whole:G3} of the whole");
        }
    }

    // The split as made, with piece 0 rebuilt from its faces less those on the plane: an open shell, its history naming it
    private static (Shape Solid, Shape Tool, ShapeWithHistory<Shape> Open) OpenPiece(Shape solid, Point3D origin, Direction3D normal)
    {
        Shape tool = ShapeFactory.FromPlane(new Plane3D(origin, normal)).Value;
        var split = BooleanOperations.Split([solid], [tool], new BooleanOptions { CheckResult = false });
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Null(BooleanOperations.CheckSplit([solid], [tool], split.Value));
        Shape[] pieces = [.. split.Value.Shape.AllSolids().Select(static s => (Shape)s)];
        Assert.Equal(2, pieces.Length);
        var n = new Vector3D(normal);
        Face[] kept = [.. pieces[0].AllFaces().Where(f => f.ToSurface().Value.Kind != SurfaceKind.Plane
                                                         || Math.Abs((((Shape)f).CenterOfArea().Value - origin).Dot(n)) > 1e-9)];
        Assert.True(kept.Length < pieces[0].AllFaces().Length);
        Shape open = Solid.Create([Shell.Create(kept)]);
        Shape whole = solid.AllSolids()[0];
        return (solid, tool, new ShapeWithHistory<Shape>(Compound.Create([open, pieces[1]]),
            ShapeHistory.Create([new ShapeHistoryEntry(whole, ShapeHistoryKind.Modified, [open, pieces[1]])])));
    }

    [Fact]
    public void A_piece_missing_its_face_on_a_plane_through_the_middle_of_the_box_is_refused()
    {
        // The review's round 2, MUST M1: the faces' parts are taken about the middle of the solid's box, where a face whose
        // plane holds that point adds nothing, so a piece missing it measured right; the faces made and divided must close
        // (decision 90306, placeholder)
        Shape box = Solid.Box(20, 10, 5).Value.Shape;
        (Shape solid, Shape tool, ShapeWithHistory<Shape> open) = OpenPiece(box, new Point3D(10, 5, 2.5), new Direction3D(1, 0.2, 0.1));
        Diagnostic? wrong = BooleanOperations.CheckSplit([solid], [tool], open);
        Assert.NotNull(wrong);
        Assert.Equal(DiagnosticCode.InvalidResult, wrong.Code);
        Assert.Contains("aren't closed", wrong.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_tori_piece_missing_its_faces_on_a_plane_through_its_axis_is_refused()
    {
        // The same with the plane through the torus's axis, which holds the middle of its box: piece 0 without its two half discs
        double phi = 0.3;
        (Shape solid, Shape tool, ShapeWithHistory<Shape> open) = OpenPiece(Torus(1, half: false), new Point3D(0, 0, 0),
                                                                           new Direction3D(-Math.Sin(phi), Math.Cos(phi), 0));
        Diagnostic? wrong = BooleanOperations.CheckSplit([solid], [tool], open);
        Assert.NotNull(wrong);
        Assert.Contains("aren't closed", wrong.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_split_holding_a_piece_twice_is_refused()
    {
        // The review's round 2, NIT N2: the result's solids were keyed by IsSame, so a piece twice in it was counted once
        Shape box = Solid.Box(20, 10, 5).Value.Shape;
        Shape tool = ShapeFactory.FromPlane(new Plane3D(new Point3D(10, 5, 2.5), new Direction3D(1, 0.2, 0.1))).Value;
        var split = BooleanOperations.Split([box], [tool], new BooleanOptions { CheckResult = false }).Value;
        Shape[] pieces = [.. split.Shape.AllSolids().Select(static s => (Shape)s)];
        var twice = new ShapeWithHistory<Shape>(Compound.Create([pieces[0], pieces[1], pieces[1]]), split.History);
        Diagnostic? wrong = BooleanOperations.CheckSplit([box], [tool], twice);
        Assert.NotNull(wrong);
        Assert.Contains("holds a solid twice", wrong.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_solid_given_twice_may_have_its_pieces_twice()
    {
        // A compound holding the same box twice: the split holds each piece twice, as the box was given, which is right
        Shape box = Solid.Box(20, 10, 5).Value.Shape;
        Shape tool = ShapeFactory.FromPlane(new Plane3D(new Point3D(10, 5, 2.5), new Direction3D(1, 0.2, 0.1))).Value;
        var split = BooleanOperations.Split([Compound.Create([box, box])], [tool]);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Equal(1000, split.Value.Shape.AllSolids().Sum(s => Volume(s)), 9);
    }

    // The side face of a cylinder of radius 1e5 and height 1000 at the scale, centred on z = 0, whose surface passes through
    // the z axis tangent there to the plane phi from the xz plane: nearly flat across the solid, and curved
    private static Shape LargeCylinder(double scale, double phi)
    {
        double radius = 1e5 * scale;
        var centre = new Point3D(-Math.Sin(phi) * radius, Math.Cos(phi) * radius, -500 * scale);
        Shape cylinder = Primitives.Cylinder(radius, 1000 * scale, new Frame3D(centre, Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        return cylinder.AllFaces().Single(static f => f.ToSurface().Value.Kind == SurfaceKind.Cylinder);
    }

    [Theory]
    [InlineData("torus", 1e-3, 1e-7, true)]
    [InlineData("torus", 1e-3, 0, true)]
    [InlineData("sphere", 1, -1e-7, true)]
    [InlineData("sphere", 1, -3e-8, false)]
    [InlineData("sphere", 1e-3, -1e-6, true)]
    public void A_curved_face_near_a_seam_splits_it_right_or_fails(string body, double scale, double phi, bool right)
    {
        // The review's round 2, SHOULD S1: the solid came back whole, a success, the face inside it (the torus) or lost (the
        // sphere, one at 1.2e-6 of it short, under the rule of volume's 2e-6). Rule 4 made these fail (decision 90306); with
        // the seams moved away from the tool first (decision 90321) they are right (placeholders), but for the sphere at scale 1,
        // 3e-8 rad, which rule 4 still refuses: loud, not right
        Shape solid = body == "torus" ? Torus(scale, half: false) : Primitives.Sphere(10 * scale).Value.Shape;
        double half = 0.5 * Volume(solid);
        Shape tool = LargeCylinder(scale, phi);
        var split = BooleanOperations.Split([solid], [tool]);
        if (!right)
        {
            Assert.False(split.IsSuccess);
            Assert.Equal(DiagnosticCode.InvalidResult, split.Error!.Code);
            return;
        }
        Assert.True(split.IsSuccess, split.Error?.Message);
        // A cylinder of radius 1e5 sags 5e-4 of the scale across a radius of 10, so the halves differ by about 2e-5
        double[] volumes = [.. split.Value.Shape.AllSolids().Select(s => Volume(s))];
        Assert.Equal(2, volumes.Length);
        Assert.All(volumes, v => Assert.Equal(half, v, half * 1e-4));

        // Made unchecked with the seams where they are, as OCCT makes it: where it comes back whole the check refuses it
        var unchecked_ = BooleanOperations.Splitting([solid], [tool], new BooleanOptions { CheckResult = false }, null, default, turnSeams: false).Value;
        if (unchecked_.Shape.AllSolids().Length == 1)
        {
            Assert.NotNull(BooleanOperations.CheckSplit([solid], [tool], unchecked_));
        }
    }

    [Theory]
    [InlineData("torus", 1e-3)]
    [InlineData("sphere", 1)]
    public void Made_unchecked_a_curved_face_near_a_seam_leaving_the_solid_whole_is_refused(string body, double scale)
    {
        // As OCCT makes them, the seams where they are (decision 90321's move turned off): whole, the face inside it (the
        // torus) or lost (the sphere); rule 4 refuses them (decision 90306, placeholder)
        Shape solid = body == "torus" ? Torus(scale, half: false) : Primitives.Sphere(10 * scale).Value.Shape;
        Shape tool = LargeCylinder(scale, body == "torus" ? 1e-7 : -1e-7);
        var split = BooleanOperations.Splitting([solid], [tool], new BooleanOptions { CheckResult = false }, null, default, turnSeams: false);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Single(split.Value.Shape.AllSolids());
        Diagnostic? wrong = BooleanOperations.CheckSplit([solid], [tool], split.Value);
        Assert.NotNull(wrong);
        Assert.Contains("passes through", wrong.Message, StringComparison.Ordinal);

        // With the seams moved, the same split is made right, and the check passes it
        var moved = BooleanOperations.Split([solid], [tool], new BooleanOptions { CheckResult = false });
        Assert.True(moved.IsSuccess, moved.Error?.Message);
        Assert.Equal(2, moved.Value.Shape.AllSolids().Length);
        Assert.Null(BooleanOperations.CheckSplit([solid], [tool], moved.Value));
    }

    [Theory]
    [InlineData("torus", 0.3)]
    [InlineData("sphere", -1)]
    public void A_curved_face_far_from_the_seam_splits_right(string body, double phi)
    {
        Shape solid = body == "torus" ? Torus(1, half: false) : Primitives.Sphere(10).Value.Shape;
        var split = BooleanOperations.Split([solid], [LargeCylinder(1, phi)]);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Equal(2, split.Value.Shape.AllSolids().Length);
        Assert.Equal(Volume(solid), split.Value.Shape.AllSolids().Sum(s => Volume(s)), Volume(solid) * 1e-9);
    }

    [Fact]
    public void A_curved_face_inside_a_box_leaves_it_whole_and_one_through_it_divides_it()
    {
        // A cylinder's side of radius 2 and height 4 inside a box of 10: its edges are inside the box, so it divides nothing,
        // and the box comes back whole with it inside, right; one of height 20 passes through and divides it
        Shape box = Solid.Box(10, 10, 10).Value.Shape;
        Shape Side(double z, double height) => Primitives.Cylinder(2, height, new Frame3D(new Point3D(5, 5, z), Direction3D.UnitZ, Direction3D.UnitX))
            .Value.Shape.AllFaces().Single(static f => f.ToSurface().Value.Kind == SurfaceKind.Cylinder);
        var inside = BooleanOperations.Split([box], [Side(3, 4)]);
        Assert.True(inside.IsSuccess, inside.Error?.Message);
        Assert.Equal(1000, Volume(Assert.Single(inside.Value.Shape.AllSolids())), 9);
        var through = BooleanOperations.Split([box], [Side(-5, 20)]);
        Assert.True(through.IsSuccess, through.Error?.Message);
        Assert.Equal(2, through.Value.Shape.AllSolids().Length);
        Assert.Equal(1000, through.Value.Shape.AllSolids().Sum(s => Volume(s)), 9);
    }

    // Review 3's F1, a known limit (decision 90321): a body of revolution with two curved faces sharing an edge, here a
    // cylinder 5e-3 by 1e-2 with its top circle filleted (a torus and a cylinder sharing a circle), split by a plane through
    // its axis 1e-4 rad from the seams, isn't turned: each face is remade on its own and the shared circle with them, so the
    // shell doesn't close and the turning is dropped. The split is then OCCT's, as before the turning: a success with its
    // pieces 1.1e-5 of the whole off their halves, which the check can't see (they sum to the whole; the crossing is within
    // rule 3's ten tolerances). Silently wrong, as it was before the lane; for a later lane (the 0.13.0 follow-ups)
    private static Shape FilletedCylinder()
    {
        Shape cylinder = Primitives.Cylinder(5e-3, 1e-2).Value.Shape;
        return cylinder.Fillet(cylinder.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 1e-2) < 1e-9)).ToArray(), 1e-3).Value.Shape;
    }

    [Theory]
    [InlineData(1e-4)]
    [InlineData(-1e-4)]
    public void Known_limit_a_filleted_cylinder_split_near_its_seam_is_not_turned_and_its_halves_are_off(double phi)
    {
        Shape solid = FilletedCylinder();
        double whole = Volume(solid);
        Shape tool = Plane(phi, 1);
        Assert.Null(TurnedSeams.Turn([solid], [tool], 0));
        var split = BooleanOperations.Split([solid], [tool]);
        Assert.True(split.IsSuccess, split.Error?.Message);
        double[] volumes = [.. split.Value.Shape.AllSolids().Select(s => Volume(s))];
        Assert.Equal(2, volumes.Length);
        Assert.Equal(whole, volumes.Sum(), whole * 1e-7);
        // Today each half is between 5e-6 and 2e-5 of the whole off; right, this fails, and the test below is to be run
        Assert.All(volumes, v => Assert.InRange(Math.Abs(v - whole / 2) / whole, 5e-6, 2e-5));
    }

    [Theory(Skip = "Known limit (review 3's F1, decision 90321): a body of revolution with two curved faces sharing an edge isn't turned; "
                   + "silently wrong as before the split lane. For the 0.13.0 follow-ups; run it when the known-limit test above fails")]
    [InlineData(1e-4)]
    [InlineData(-1e-4)]
    public void A_filleted_cylinder_split_near_its_seam_is_right_or_fails(double phi)
    {
        Shape solid = FilletedCylinder();
        double whole = Volume(solid);
        var split = BooleanOperations.Split([solid], [Plane(phi, 1)]);
        if (!split.IsSuccess)
        {
            return;
        }
        double[] volumes = [.. split.Value.Shape.AllSolids().Select(s => Volume(s))];
        Assert.Equal(2, volumes.Length);
        Assert.All(volumes, v => Assert.Equal(whole / 2, v, whole * 1e-6));
    }
}
