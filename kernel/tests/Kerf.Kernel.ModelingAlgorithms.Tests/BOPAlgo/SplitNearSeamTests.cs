// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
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

    // Review 4's N3: the known limit is the operation's, not the body's. The remade shapes are checked as a whole, so a
    // filleted pin among the inputs stops the turning of a plain cylinder beside it, which turns alone
    [Fact]
    public void Known_limit_a_filleted_pin_beside_a_cylinder_stops_the_turning_of_both()
    {
        Shape plain = Primitives.Cylinder(5e-3, 1e-2).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, 2e-2))));
        Shape tool = Plane(1e-4, 1);
        Assert.NotNull(TurnedSeams.Turn([plain], [tool], 0));
        Assert.Null(TurnedSeams.Turn([FilletedCylinder(), plain], [tool], 0));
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

    // Decision 90325 (placeholder; review 4's F3): the turning's history pairs each image with its own shape. Round 4 made every
    // old seam vertex the image of every new vertex, so a cylinder's top seam end had the bottom's new vertex for an image
    [Fact]
    public void A_split_near_a_cylinder_seam_maps_each_seam_vertex_to_its_own_end()
    {
        Shape cylinder = Primitives.Cylinder(5, 10).Value.Shape;
        var split = BooleanOperations.Split([cylinder], [Plane(1e-7, 100)]);
        Halves(split, Volume(cylinder));
        OwnEnds(cylinder, split.Value.History);

        // A cone cut by a box 4 by 1 whose face is y = 3e-6, along its seam
        Shape cone = Primitives.Cone(5, 2, 10).Value.Shape;
        Shape box = Primitives.Box(4, 1, 30, new Frame3D(new Point3D(1.5, 3e-6, -10), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Assert.NotNull(TurnedSeams.Turn([cone], [box], 0, alongPlanes: true));
        var cut = BooleanOperations.Cut([cone], [box]);
        Assert.True(cut.IsSuccess, cut.Error?.Message);
        OwnEnds(cone, cut.Value.History);

        static void OwnEnds(Shape input, ShapeHistory history)
        {
            foreach (Vertex v in input.AllVertices())
            {
                IReadOnlyList<Shape> images = history.Modified(v);
                Assert.True(images.Count <= 1, $"{images.Count} images of the vertex at z = {v.Point.Z}");
                Assert.All(images, image => Assert.Equal(v.Point.Z, ShapeCasts.Vertex(image).Point.Z, 1e-6));
            }
        }
    }

    // Decision 90325's invariant, over bodies × split, cut, fuse and common by a plane face through the axis × angles from it ×
    // scales: every image of an input's vertex lies on the curve of an edge of the input that has the vertex at an end, at that
    // end; every image of an input's edge overlaps it in space, or, the edge a seam, overlaps it turned back about the axis
    [Theory]
    [InlineData("cylinder")]
    [InlineData("cone")]
    [InlineData("torus")]
    [InlineData("sphere")]
    [InlineData("notched")]
    [InlineData("ring")]
    [InlineData("twice")]
    [InlineData("two")]
    [InlineData("holed")]
    [InlineData("blind")]
    [InlineData("slots")]
    public void The_seams_moved_give_each_vertex_and_edge_images_of_its_own(string body)
    {
        int turned = 0, made = 0, bothMoved = 0;
        foreach (double scale in (ReadOnlySpan<double>)[1e-3, 1, 100])
        {
            Shape input = SeamBody(body, scale);
            foreach (double phi in (ReadOnlySpan<double>)[1e-7, -2e-7, 1e-4, 0.3])
            {
                foreach (string op in (ReadOnlySpan<string>)["split", "cut", "fuse", "common"])
                {
                    Shape tool = op == "split" ? Plane(phi, 1000 * scale) : HalfSpace(phi, 30 * scale);
                    if (TurnedSeams.Turn([input], [tool], 0, alongPlanes: op != "split") is not null)
                    {
                        turned++;
                    }
                    var result = op switch
                    {
                        "split" => BooleanOperations.Split([input], [tool]),
                        "cut" => BooleanOperations.Cut([input], [tool]),
                        "fuse" => BooleanOperations.Fuse([input], [tool]),
                        _ => BooleanOperations.Intersect([input], [tool]),
                    };
                    if (!result.TryGetValue(out ShapeWithHistory<Shape>? built))
                    {
                        continue; // loud: no history claimed
                    }
                    made++;
                    ImagesPaired(input, built.History, 20 * scale, $"{body} {op} s={scale} phi={phi}");
                }
            }
            // A torus's or a ring's two seams both moved (decision 90325's rule 8): a box's corner, its face y = d along the u
            // seam (the meridian or profile in the plane y = 0), its face z = d along the v seam (the outer equator or start
            // circle at z = 0). 3e-6 is within the band at every scale and past a tolerance; 1e-4 of the scale, past the band
            if (body is "torus" or "ring")
            {
                foreach (double d in (ReadOnlySpan<double>)[3e-6, -3e-6, 1e-4 * scale])
                {
                    Shape corner = Primitives.Box(30 * scale, 15 * scale, 15 * scale, new Frame3D(new Point3D(-15 * scale, d, d), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
                    foreach (string op in (ReadOnlySpan<string>)["split", "cut", "fuse", "common"])
                    {
                        if (TurnedSeams.Turn([input], [corner], 0, alongPlanes: op != "split") is { } both)
                        {
                            turned++;
                            bothMoved += DistinctEdges(input).Count(e => !Tool.Degenerated(e) && (both.History.IsRemoved(e) || both.History.Modified(e).Count > 0)) >= 2 ? 1 : 0;
                        }
                        var result = op switch
                        {
                            "split" => BooleanOperations.Split([input], [corner]),
                            "cut" => BooleanOperations.Cut([input], [corner]),
                            "fuse" => BooleanOperations.Fuse([input], [corner]),
                            _ => BooleanOperations.Intersect([input], [corner]),
                        };
                        if (!result.TryGetValue(out ShapeWithHistory<Shape>? built))
                        {
                            continue;
                        }
                        made++;
                        ImagesPaired(input, built.History, 20 * scale, $"{body} corner {op} s={scale} d={d}");
                    }
                }
            }
        }
        Assert.True(made > 0);
        Assert.True(turned > 0, "no seam was moved: the sweep doesn't bite");
        Assert.True(body is not ("torus" or "ring") || bothMoved > 0, "no torus or ring had both its seams moved: rule 8 isn't swept");
    }

    // The bodies of the sweep, at the scale
    private static Shape SeamBody(string body, double s)
    {
        Shape Cylinder(double z) => Primitives.Cylinder(5 * s, 10 * s).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, z))));
        switch (body)
        {
            case "cylinder": return Primitives.Cylinder(5 * s, 10 * s).Value.Shape;
            case "cone": return Primitives.Cone(5 * s, 2 * s, 10 * s).Value.Shape;
            case "torus": return Primitives.Torus(6 * s, 4 * s).Value.Shape;
            case "sphere": return Primitives.Sphere(5 * s).Value.Shape;
            case "notched":
                // The rim notched across the seam: the seam ends at the notch, the top's edges open
                return BooleanOperations.Cut([Cylinder(0)], [Primitives.Box(2 * s, 2 * s, 2 * s, new Frame3D(new Point3D(4 * s, -s, 9 * s), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape])
                    .Value.Shape;
            case "ring":
            {
                // A periodic B-spline profile revolved: its u seam the profile, its v seam its start circle
                Point3D[] points = [.. Enumerable.Range(0, 8).Select(i =>
                {
                    double t = 2 * Math.PI * i / 8;
                    return new Point3D((5 + 2 * Math.Cos(t) + 0.3 * Math.Cos(2 * t)) * s, 0, 2.5 * Math.Sin(t) * s);
                })];
                BSplineCurve3D curve = BSplineCurve3D.Interpolate(points, new InterpolationOptions { Periodic = true }).Value;
                Face face = Face.FromWire(Wire.FromEdges([Edge.FromCurve(curve).Value]).Value).Value;
                return face.Revolve(new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Value.Shape;
            }
            case "twice":
            {
                // One cylinder twice in a compound, the same TShape at two places
                Shape one = Cylinder(0);
                return Builder.MakeCompound(one, one.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, 20 * s)))));
            }
            // Review 5's S3: seams in several pieces. A hole through both sides along x at mid-height (the seam in two, the far
            // side's face too); the same through the seam's side only; two holes, the seam in three
            case "holed":
                return BooleanOperations.Cut([Cylinder(0)], [CrossHole(5 * s, 30 * s, -15 * s)]).Value.Shape;
            case "blind":
                return BooleanOperations.Cut([Cylinder(0)], [CrossHole(5 * s, 10 * s, 0)]).Value.Shape;
            case "slots":
                return BooleanOperations.Cut([Cylinder(0)], [CrossHole(3 * s, 30 * s, -15 * s), CrossHole(7 * s, 30 * s, -15 * s)]).Value.Shape;
            default:
                return Builder.MakeCompound(Cylinder(0), Cylinder(20 * s));
        }

        Shape CrossHole(double z, double length, double x) =>
            Primitives.Cylinder(1 * s, length, new Frame3D(new Point3D(x, 0, z), Direction3D.UnitX, new Direction3D(0, 1, 0))).Value.Shape;
    }

    // Each edge of the input once, forward
    private static List<Edge> DistinctEdges(Shape input)
    {
        var edges = new List<Edge>();
        for (var all = new Explorer(input, ShapeKind.Edge); all.More(); all.Next())
        {
            Edge edge = ShapeCasts.Edge(all.Current().Oriented(Orientation.Forward));
            if (!edges.Any(e => e.IsSame(edge)))
            {
                edges.Add(edge);
            }
        }
        return edges;
    }

    // Decision 90325's invariant for the history of an operation on the input. A vertex's image lies on the curve of an input
    // edge with the vertex at an end, at that end, or, that edge a meridian seam (along the axis of its surface), on it turned
    // back about the axis onto the seam's half-plane (rule 8: a torus's vertex goes to the new seams' crossing, review 5's S1);
    // and it is a vertex of the image of every edge the vertex ends that isn't removed (the edge itself where it is kept),
    // a moved seam excepted, and of one at least (review 6's S2: on a torus the clause before holds for any point).
    // An edge's image overlaps it in space along a stretch, not at a point; or the edge is a seam and its image is that seam
    // moved: a meridian's image varies along the axis or out from it, as a meridian does, and turned back lies on it along a
    // stretch; a circle seam's image is a circle about the same axis (one height and radius), the old one's or, moved in v, one
    // on the surface (turned back, on a meridian seam of the input), over the same azimuths (review 5's S2)
    private static void ImagesPaired(Shape input, ShapeHistory history, double size, string what)
    {
        List<Edge> edges = DistinctEdges(input);
        double slack = 1e-7 * size;
        foreach (Vertex v in input.AllVertices())
        {
            foreach (Shape image in history.Modified(v))
            {
                Vertex w = ShapeCasts.Vertex(image);
                Point3D p = Tool.Pnt(w);
                bool onOne = false;
                foreach (Edge edge in edges)
                {
                    Exploration.Vertices(edge, out Vertex start, out Vertex end);
                    if (Tool.Degenerated(edge) || !(start.IsSame(v) || end.IsSame(v)))
                    {
                        continue;
                    }
                    // At that end: nearer the vertex than the edge's other end, where the edge isn't closed
                    Vertex other = start.IsSame(v) ? end : start;
                    double near = Tool.Tolerance(w) + Tool.Tolerance(edge) + slack;
                    bool AtThatEnd(Point3D q) => DistanceTo(edge, q) <= near && (other.IsSame(v) || q.DistanceTo(Tool.Pnt(v)) <= q.DistanceTo(Tool.Pnt(other)));
                    if (AtThatEnd(p) || SeamAxis(input, edge) is { } axis && IsMeridian(edge, axis, near) && AtThatEnd(TurnedBack(edge, axis, p)))
                    {
                        onOne = true;
                        break;
                    }
                }
                Assert.True(onOne, $"{what}: the vertex at {Tool.Pnt(v)} has an image at {p}, on none of its edges");
                // And it is a vertex of the image of each edge it ends that isn't removed (the edge itself where it is kept),
                // but a seam moved, which may leave the vertex where the other edges hold it (a seam in pieces, a hole's rim
                // on it); and of one of them at least, where any is left (a sphere's pole, its seam removed, has none): the
                // topological form of "at that end" and of rule 8, as a closed meridian (a torus's, a ring's profile) holds
                // every point of the surface turned back onto it (review 6's S2)
                bool endsOne = false, any = false;
                foreach (Edge edge in edges)
                {
                    Exploration.Vertices(edge, out Vertex start, out Vertex end);
                    if (Tool.Degenerated(edge) || !(start.IsSame(v) || end.IsSame(v)) || history.IsRemoved(edge))
                    {
                        continue;
                    }
                    IReadOnlyList<Shape> pieces = history.Modified(edge);
                    bool ends = (pieces.Count == 0 ? [edge] : pieces).Any(piece => piece.AllVertices().Any(x => x.IsSame(w)));
                    endsOne |= ends;
                    any = true;
                    Assert.True(ends || pieces.Count > 0 && SeamAxis(input, edge) is not null,
                                $"{what}: the vertex at {Tool.Pnt(v)} has an image at {p}, no vertex of the image of its edge through {Samples(edge, 2)[1]}");
                }
                Assert.True(endsOne || !any, $"{what}: the vertex at {Tool.Pnt(v)} has an image at {p}, a vertex of none of its edges' images");
            }
        }
        foreach (Edge edge in edges)
        {
            if (Tool.Degenerated(edge))
            {
                continue;
            }
            foreach (Shape image in history.Modified(edge))
            {
                Edge f = ShapeCasts.Edge(image);
                double near = Tool.Tolerance(f) + Tool.Tolerance(edge) + slack;
                List<Point3D> samples = Samples(f, 16);
                if (RunsAlong(edge, f, near))
                {
                    continue;
                }
                // A seam moved
                Axis3D? seamAxis = SeamAxis(input, edge);
                Assert.True(seamAxis is not null, $"{what}: the edge through {Samples(edge, 2)[1]} has an image through {samples[8]}, apart from it, and isn't a seam");
                Axis3D axis = seamAxis.Value;
                List<Point3D> old = Samples(edge, 16);
                bool overlaps;
                if (IsMeridian(edge, axis, near))
                {
                    // A meridian: its image is one too, and turned onto the old seam's half-plane lies on it along a stretch
                    overlaps = IsMeridian(f, axis, near) && AlongAStretch(edge, [.. samples.Select(q => TurnedBack(edge, axis, q))], near);
                }
                else
                {
                    // A circle about the axis: its image one too, at its height and radius or, moved in v, on the surface (turned
                    // back, on a meridian seam of the input); closed, any azimuth does, else the image's azimuths meet its own
                    (double h0, _, double r0) = Meridian(axis, old[0]);
                    bool circle = samples.All(q => Math.Abs(Meridian(axis, q).H - h0) <= near && Math.Abs(Meridian(axis, q).Radius - r0) <= near)
                                  || samples.All(q => Math.Abs(Meridian(axis, q).H - Meridian(axis, samples[0]).H) <= near
                                                      && Math.Abs(Meridian(axis, q).Radius - Meridian(axis, samples[0]).Radius) <= near)
                                     && edges.Any(m => !Tool.Degenerated(m) && SeamAxis(input, m) is { } mAxis && IsMeridian(m, mAxis, near)
                                                       && DistanceTo(m, TurnedBack(m, mAxis, samples[0])) <= near);
                    Exploration.Vertices(edge, out Vertex s0, out Vertex s1);
                    overlaps = circle && (s0.IsSame(s1) || samples.Any(q => old.Any(r => Meridian(axis, q).R.AngleTo(Meridian(axis, r).R).Radians < Math.PI / 16)));
                }
                Assert.True(overlaps, $"{what}: the seam through {old[8]} has an image through {samples[8]}, over none of its range");
            }
        }
    }

    // Whether points lie on an edge's curve along a stretch of it: all of them, or two further apart than the tolerance
    private static bool AlongAStretch(Edge edge, List<Point3D> points, double near)
    {
        List<Point3D> on = [.. points.Where(q => DistanceTo(edge, q) <= near)];
        return on.Count == points.Count || on.Any(q => on.Any(r => q.DistanceTo(r) > 2 * near));
    }

    // Whether an image runs along an edge, not across it: a point of it on the edge, where the two run the same way. A piece
    // the operation merged with a sliver of the edge (a Boolean's unify) overlaps it only along the sliver, maybe shorter than
    // the tolerance, but runs its way; a torus's equator meets its meridian at their vertex, square to it
    private static bool RunsAlong(Edge edge, Edge image, double near)
    {
        Curve3D curve = Tool.Curve(image, out double first, out double last)!;
        for (int i = 0; i <= 16; i++)
        {
            double t = first + (last - first) * i / 16;
            Point3D q = curve.Value(t);
            if (DistanceTo(edge, q) <= near && Tangent(curve, t, first, last) is { } along && Tangent(edge, q) is { } its
                && along.Cross(its).Magnitude < 1e-2)
            {
                return true;
            }
        }
        return false;
    }

    // A curve's unit tangent at t, by differences inside its range; null where it has none
    private static Vector3D? Tangent(Curve3D curve, double t, double first, double last)
    {
        double h = 1e-6 * (last - first);
        Vector3D d = curve.Value(Math.Min(last, t + h)) - curve.Value(Math.Max(first, t - h));
        return d.Magnitude > 0 ? d / d.Magnitude : null;
    }

    // An edge's unit tangent at its point nearest p
    private static Vector3D? Tangent(Edge edge, Point3D p)
    {
        Curve3D curve = Tool.Curve(edge, out double first, out double last)!;
        int best = 0;
        for (int i = 1; i <= 64; i++)
        {
            best = curve.Value(first + (last - first) * i / 64).DistanceTo(p) < curve.Value(first + (last - first) * best / 64).DistanceTo(p) ? i : best;
        }
        double a = first + (last - first) * Math.Max(0, best - 1) / 64, b = first + (last - first) * Math.Min(64, best + 1) / 64;
        for (int k = 0; k < 60; k++)
        {
            double m1 = a + (b - a) / 3, m2 = b - (b - a) / 3;
            (a, b) = curve.Value(m1).DistanceTo(p) < curve.Value(m2).DistanceTo(p) ? (a, m2) : (m1, b);
        }
        return Tangent(curve, 0.5 * (a + b), first, last);
    }

    // A point's height along the axis, its vector out from it and that vector's length
    private static (double H, Vector3D R, double Radius) Meridian(Axis3D axis, Point3D q)
    {
        Vector3D a = new(axis.Direction.X, axis.Direction.Y, axis.Direction.Z);
        Vector3D d = q - axis.Origin;
        double h = d.Dot(a);
        Vector3D r = d - a * h;
        return (h, r, r.Magnitude);
    }

    // Whether a seam runs along its axis or out from it (a meridian, a u seam), not round it at one height and radius
    private static bool IsMeridian(Edge edge, Axis3D axis, double near)
    {
        List<Point3D> points = Samples(edge, 16);
        (double h0, _, double r0) = Meridian(axis, points[0]);
        return points.Any(q => Math.Abs(Meridian(axis, q).H - h0) > near || Math.Abs(Meridian(axis, q).Radius - r0) > near);
    }

    // A point turned about the axis onto the half-plane of a meridian seam
    private static Point3D TurnedBack(Edge meridian, Axis3D axis, Point3D q)
    {
        List<Point3D> old = Samples(meridian, 16);
        (_, Vector3D r, double radius) = Meridian(axis, old.MaxBy(o => Meridian(axis, o).Radius));
        Vector3D toward = r / radius;
        (double h, _, double out_) = Meridian(axis, q);
        Vector3D a = new(axis.Direction.X, axis.Direction.Y, axis.Direction.Z);
        return axis.Origin + a * h + toward * out_;
    }

    // The axis of the periodic surface on which the edge is a seam (used twice by one face), with the face's place; null if none
    private static Axis3D? SeamAxis(Shape input, Edge edge)
    {
        for (var faces = new Explorer(input, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current());
            int uses = 0;
            for (var es = new Explorer(face, ShapeKind.Edge); es.More(); es.Next())
            {
                uses += es.Current().IsSame(edge) ? 1 : 0;
            }
            if (uses == 2)
            {
                return Tool.Surface(face) switch
                {
                    ElementarySurface elementary => elementary.Axis,
                    RevolutionSurface revolution => revolution.Axis,
                    _ => null,
                };
            }
        }
        return null;
    }

    private static List<Point3D> Samples(Edge edge, int n)
    {
        Curve3D curve = Tool.Curve(edge, out double first, out double last)!;
        return [.. Enumerable.Range(0, n + 1).Select(i => curve.Value(first + (last - first) * i / n))];
    }

    // The distance from a point to an edge's curve over its range: the nearest of 64 samples, then narrowed about it
    private static double DistanceTo(Edge edge, Point3D p)
    {
        Curve3D? curve = Tool.Curve(edge, out double first, out double last);
        if (curve is null)
        {
            return double.PositiveInfinity;
        }
        const int n = 64;
        int best = 0;
        double bestDistance = double.PositiveInfinity;
        for (int i = 0; i <= n; i++)
        {
            double d = curve.Value(first + (last - first) * i / n).DistanceTo(p);
            if (d < bestDistance)
            {
                (best, bestDistance) = (i, d);
            }
        }
        double a = first + (last - first) * Math.Max(0, best - 1) / n, b = first + (last - first) * Math.Min(n, best + 1) / n;
        for (int k = 0; k < 100; k++)
        {
            double m1 = a + (b - a) / 3, m2 = b - (b - a) / 3;
            if (curve.Value(m1).DistanceTo(p) < curve.Value(m2).DistanceTo(p))
            {
                b = m2;
            }
            else
            {
                a = m1;
            }
        }
        return Math.Min(bestDistance, curve.Value(0.5 * (a + b)).DistanceTo(p));
    }

    // Review 4's S1: a bug in the port met while the seams are moved fails the operation with kerf.engine-fault, naming the
    // turning; never the operation made as given, silently, which near a seam can be wrong and for a cut nothing judges. An
    // engine failure there still leaves the operation as given, as before
    [Fact]
    public void A_turning_that_meets_a_bug_fails_the_operation_naming_it()
    {
        Shape cylinder = Primitives.Cylinder(5, 10).Value.Shape;
        TurnedSeams.s_looking = static _ => throw new NullReferenceException("planted by the test");
        try
        {
            foreach (var made in new[] { BooleanOperations.Split([cylinder], [Plane(1e-7, 100)]), BooleanOperations.Cut([cylinder], [HalfSpace(1e-7, 30)]) })
            {
                Assert.True(made.IsFailure);
                Assert.Equal(DiagnosticCode.EngineFault, made.Error!.Code);
                Assert.Contains("moving the seams", made.Error.Message, StringComparison.Ordinal);
                Assert.Contains("planted by the test", made.Error.Message, StringComparison.Ordinal);
            }
            // The bare turning, as the tests call it, lets the bug through
            Assert.Throws<NullReferenceException>(() => TurnedSeams.Turn([cylinder], [Plane(1e-7, 100)], 0));

            TurnedSeams.s_looking = static _ => throw new ConstructionErrorException("planted by the test");
            Assert.Null(TurnedSeams.Turn([cylinder], [Plane(1e-7, 100)], 0, alongPlanes: false, out Diagnostic? fault));
            Assert.Null(fault);
            Assert.True(BooleanOperations.Cut([cylinder], [HalfSpace(1e-7, 30)]).IsSuccess);
        }
        finally
        {
            TurnedSeams.s_looking = null;
        }

        // The spheres' turning (decision 2820) agrees
        Shape sphere = Primitives.Sphere(5).Value.Shape;
        TurnedSpheres.s_looking = static _ => throw new IndexOutOfRangeException("planted by the test");
        try
        {
            Assert.Null(TurnedSpheres.Turn([sphere], [HalfSpace(0, 30)], 0, out Diagnostic? fault));
            Assert.Equal(DiagnosticCode.EngineFault, fault!.Code);
            Assert.Contains("turning the spheres", fault.Message, StringComparison.Ordinal);
        }
        finally
        {
            TurnedSpheres.s_looking = null;
        }
    }

    // Review 5's M1: the public retry with the spheres turned, as Kerf.Modeling calls it, meets a bug in the turning. It gave
    // null ("no retry"), and the caller kept its first, unchecked result: here the whole first sphere for a common short of it
    // by about 31. Now the fault is returned, and the checked common fails with it too
    [Fact]
    public void R5_retry_with_spheres_turned_that_meets_a_bug_is_loud()
    {
        double d = 1e-3;
        Shape a = Primitives.Sphere(100).Value.Shape;
        Shape b = Primitives.Sphere(100, new Frame3D(new Point3D(d / Math.Sqrt(2), d / Math.Sqrt(2), 0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        var first = BooleanOperations.Intersect([a], [b], new BooleanOptions { CheckResult = false });
        Assert.True(first.IsSuccess, first.Error?.Message);
        // The case reaches the retry
        Assert.NotNull(BooleanOperations.RetryWithSpheresTurned(BooleanKind.Intersect, [a], [b], first.Value.Shape));
        TurnedSpheres.s_looking = static _ => throw new NullReferenceException("planted by the test");
        try
        {
            var faulted = BooleanOperations.RetryWithSpheresTurned(BooleanKind.Intersect, [a], [b], first.Value.Shape);
            Assert.True(faulted is not null, "the bug was swallowed: no retry, no error");
            Assert.True(faulted!.Value.IsFailure);
            Assert.Equal(DiagnosticCode.EngineFault, faulted.Value.Error!.Code);
            Assert.Contains("turning the spheres", faulted.Value.Error.Message, StringComparison.Ordinal);
            var common = BooleanOperations.Intersect([a], [b]);
            Assert.True(common.IsFailure);
            Assert.Equal(DiagnosticCode.EngineFault, common.Error!.Code);
        }
        finally
        {
            TurnedSpheres.s_looking = null;
        }
    }

    // Review 5's S1: both of a torus's seams moved (decision 90325's rule 8), the meridian by a face y = d and the outer equator
    // by a face z = d: its vertex goes to the new seams' crossing, on neither old edge, but on the meridian turned about the axis.
    // At d = 1e-7, within a tolerance, nothing is moved (decision 90324), so that row isn't here
    [Fact]
    public void R5_a_torus_with_both_seams_moved_gives_each_vertex_and_edge_images_of_its_own()
    {
        const double d = 3e-6;
        Shape torus = Primitives.Torus(6, 4).Value.Shape;
        Shape box = Primitives.Box(30, 15, 15, new Frame3D(new Point3D(-15, d, d), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        var turned = TurnedSeams.Turn([torus], [box], 0, alongPlanes: true);
        Assert.NotNull(turned);
        Assert.Equal(2, DistinctEdges(torus).Count(e => turned.Value.History.IsRemoved(e) || turned.Value.History.Modified(e).Count > 0));
        Vertex vertex = Assert.Single(torus.AllVertices());
        Point3D moved = Tool.Pnt(ShapeCasts.Vertex(Assert.Single(turned.Value.History.Modified(vertex))));
        Assert.True(moved.DistanceTo(Tool.Pnt(vertex)) > 1, $"the vertex wasn't moved to the new seams' crossing: {moved}");
        foreach (string op in new[] { "split", "cut", "common" })
        {
            var made = op switch
            {
                "split" => BooleanOperations.Split([torus], [box]),
                "cut" => BooleanOperations.Cut([torus], [box]),
                _ => BooleanOperations.Intersect([torus], [box]),
            };
            Assert.True(made.IsSuccess, made.Error?.Message);
            ImagesPaired(torus, made.Value.History, 20, $"torus both seams {op} d={d}");
        }
    }

    // Review 5's S2: the invariant tells a torus's two seams apart: the outer equator crosses the meridian at their vertex, and
    // turned back onto the meridian's half-plane it is one point of it; a meridian given the equator for an image, or the
    // equator the meridian, is refused
    [Fact]
    public void R5_the_invariant_rejects_a_meridian_given_the_equator_for_an_image()
    {
        Shape torus = Primitives.Torus(6, 4).Value.Shape;
        List<Edge> edges = DistinctEdges(torus);
        Assert.Equal(2, edges.Count);
        foreach ((Edge from, Edge to) in new[] { (edges[0], edges[1]), (edges[1], edges[0]) })
        {
            var history = ShapeHistory.Create([new ShapeHistoryEntry(from, ShapeHistoryKind.Modified, [to])]);
            Assert.ThrowsAny<Exception>(() => ImagesPaired(torus, history, 20, "torus seams swapped"));
        }
        // And each given itself passes
        ImagesPaired(torus, ShapeHistory.Create([new ShapeHistoryEntry(edges[0], ShapeHistoryKind.Modified, [edges[0]]),
                                                new ShapeHistoryEntry(edges[1], ShapeHistoryKind.Modified, [edges[1]])]), 20, "torus seams kept");
    }

    // Review 5's N2: seam pieces' ranges across are compared reduced by the period where across is periodic (the v pass, across
    // u): ranges a whole period apart overlap; a gap is measured the short way round
    [Fact]
    public void R5_seam_pieces_overlap_across_reduced_by_the_period()
    {
        double p = 2 * Math.PI;
        Assert.Equal(1, TurnedSeams.Overlap(0, 1, p, p + 1, p), 12);
        Assert.Equal(0.5, TurnedSeams.Overlap(0.5, 1.5, -p, 1 - p, p), 12);
        Assert.True(TurnedSeams.Overlap(0, 1, p, p + 1, 0) < 0);
        Assert.Equal(-0.5, TurnedSeams.Overlap(0, 1, p - 1.5, p - 0.5, p), 12);
    }

    // Review 6: the vertex clause on a closed meridian (a torus's, a ring's profile) held for any point of the surface, as
    // every point turned back onto the meridian's half-plane lies on it: a vertex sent anywhere on the torus passed. Now the
    // image must be a vertex of the image of each edge the vertex ends (S2)
    [Fact]
    public void R6_the_invariant_rejects_a_torus_vertex_sent_off_the_new_seams()
    {
        Shape torus = Primitives.Torus(6, 4).Value.Shape;
        Vertex v = torus.AllVertices().First();
        Shape far = new Kerf.Engine.Construction.Api.MakeVertex(new Point3D(0, 6, 4)).Shape();
        var history = ShapeHistory.Create([new ShapeHistoryEntry(v, ShapeHistoryKind.Modified, [far])]);
        Assert.ThrowsAny<Exception>(() => ImagesPaired(torus, history, 20, "torus vertex sent anywhere"));
    }

    // Review 6's N1, a known limit (decision 90325): the edge clause by direction admits an image that only touches the edge
    // at an end, running its way there: a collinear neighbour of a seam, a line tangent to a rim. Distance can't close it: a
    // piece the unifier merged with a sliver of the old edge, shorter than the tolerance, touches it no more than these do,
    // and runs its way too. The turning never pairs so, choosing only among its own new seams, which the clause tells apart.
    // This asserts today's behaviour, the helper accepting
    [Theory]
    [InlineData("collinear")]
    [InlineData("tangent")]
    public void Known_limit_the_invariant_admits_an_image_that_only_touches_its_edge_at_an_end(string kind)
    {
        Shape cylinder = Primitives.Cylinder(5, 10).Value.Shape;
        List<Edge> edges = DistinctEdges(cylinder);
        Edge edge = kind == "collinear"
            ? edges.First(e => SeamAxis(cylinder, e) is not null)
            : edges.First(e => SeamAxis(cylinder, e) is null && DistanceTo(e, new Point3D(5, 0, 10)) < 1e-6);
        Shape wrong = kind == "collinear"
            ? new Kerf.Engine.Construction.Api.MakeEdge(new Point3D(5, 0, 10), new Point3D(5, 0, 20)).Shape()
            : new Kerf.Engine.Construction.Api.MakeEdge(new Point3D(5, 0, 10), new Point3D(5, 8, 10)).Shape();
        var history = ShapeHistory.Create([new ShapeHistoryEntry(edge, ShapeHistoryKind.Modified, [wrong])]);
        ImagesPaired(cylinder, history, 20, $"{kind} neighbour");
    }

    // Review 6's S1: only a fault the turning raised (kerf.engine-fault carrying turning) fails the routes that otherwise fall
    // back; a bug met in a Boolean itself, also kerf.engine-fault, is read as those routes always read a failure. Here the
    // thickening's split of a cone at its apex: a bug in the split itself leaves the other ways of thickening (null), as at
    // 0e6f155c1; one in the seams' turning before it is the failure given
    [Fact]
    public void A_bug_met_in_the_split_itself_still_falls_back_where_only_a_turnings_fails()
    {
        Shape side = Solid.Cone(10, 0, 20).Value.Shape.AllFaces().First(f => f.TryGetSurface(out Surface? c) && c is ConicalSurface);
        var mitred = new Kerf.Offsets.OffsetOptions { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };
        var plain = Kerf.Offsets.OffsetOperations.SplitAtApexes(side, 2, mitred, default);
        Assert.True(plain is { IsSuccess: true }, plain?.Error?.Message ?? "no split at the apex");

        BooleanOperations.s_building = static () => throw new NullReferenceException("planted by the test");
        try
        {
            // The split meets the bug as a kerf.engine-fault of its own, without turning
            var split = BooleanOperations.Split([side], [new Kerf.Engine.Construction.Api.MakeVertex(new Point3D(0, 0, 0)).Shape()]);
            Assert.Contains(split.Diagnostics, d => d.IsError && d.Code == DiagnosticCode.EngineFault);
            Assert.DoesNotContain(split.Diagnostics, TurnedSeams.IsFault);
            Assert.Null(Kerf.Offsets.OffsetOperations.SplitAtApexes(side, 2, mitred, default));
        }
        finally
        {
            BooleanOperations.s_building = null;
        }

        TurnedSeams.s_looking = static _ => throw new NullReferenceException("planted by the test");
        try
        {
            var faulted = Kerf.Offsets.OffsetOperations.SplitAtApexes(side, 2, mitred, default);
            Assert.True(faulted is { IsFailure: true }, "the turning's bug was read as a split that can't be made");
            Assert.True(TurnedSeams.IsFault(faulted.Value.Error!));
            Assert.True(faulted.Value.Error!.TryGetValue("turning", out double one) && one == 1);
        }
        finally
        {
            TurnedSeams.s_looking = null;
        }
    }
}
