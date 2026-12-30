// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>A chamfer past the tightest bend of its edge in a plane beside it is refused before it's built (decision 1985).</summary>
public class ChamferBendTests
{
    private const double R = 1.7;

    // A 40 by 30 by 30 box with its upright edges rounded to 1.7: its top's outline has four convex arcs of 1.7
    private static readonly Shape Prism = RoundedPrism(R);

    private static Shape RoundedPrism(double r)
    {
        Solid box = Solid.Box(40, 30, 30).Value;
        Edge[] upright = [.. box.AllEdges().Where(e => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) > 1e-9)];
        return box.Fillet(upright, r).Value.Shape;
    }

    private static Face Top(Shape shape, double z) =>
        shape.AllFaces().First(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(v => Math.Abs(v.Point.Z - z) < 1e-9));

    private static Edge[] Loop => [.. Top(Prism, 30).AllEdges()];

    private static Edge Arc => Loop.First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle);

    private static Face Side => Prism.AllFaces().First(f => !f.IsSame(Top(Prism, 30)) && f.AllEdges().Any(e => e.IsSame(Arc)));

    // The volume left by a chamfer of d1 on the top and d2 down the side, all round: a triangle along the straight 126.4, and
    // round each arc by Pappus, its centroid a third of d1 in from the arc
    private static double Expected(double d1, double d2) =>
        36000 - (4 - Math.PI) * R * R * 30 - (126.4 * d1 * d2 / 2 + 2 * Math.PI * (R - d1 / 3) * d1 * d2 / 2);

    private static void AssertRefused(Result<ShapeWithHistory<Shape>> made, string most)
    {
        Assert.True(made.IsFailure);
        Assert.False(made.TryGetInvalid(out _));
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.Contains($"the most that fits is {most}, ", made.Error.Message, StringComparison.Ordinal);
        // And as a number, for a program (Swarf's request 14)
        Assert.True(made.Error.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(double.Parse(most, System.Globalization.CultureInfo.InvariantCulture), limit);
    }

    [Fact]
    public void The_reported_prism_builds_below_the_arcs_radius_and_is_refused_above_it()
    {
        // As build123d gives it, and as the section gives it
        Assert.Equal(35734.871591, Prism.Chamfer(Loop, 1.69).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Equal(Expected(1.69, 1.69), Prism.Chamfer(Loop, 1.69).Value.Shape.IntegrateVolume().Value, 1e-6);

        foreach (double d in new[] { 1.71, 3 })
        {
            Result<ShapeWithHistory<Shape>> refused = Prism.Chamfer(Loop, d);
            AssertRefused(refused, "1.7");
            Assert.Equal($"The chamfer with a length of {d} is too large for these 8 edges: the most that fits is 1.7, the radius of the tightest "
                         + "convex arc in a face beside them, where its edge on that face closes to a point. ChamferOptions.TightCorners = Collapse goes past it, where the whole outline of a flat face is chamfered.", refused.Error!.Message);

            // The edges named are the four arcs, which don't fit
            Assert.Equal(4, refused.Error.Shapes.Length);
            Assert.All(refused.Error.Shapes, s => Assert.Equal(CurveKind.Circle, new EdgeCurveAdaptor(ShapeCasts.Edge(s)).GetType()));
        }
    }

    [Fact]
    public void At_the_arcs_radius_the_edge_closes_to_a_point_and_is_built_so()
    {
        // ChFi3d is still asked, as at a fillet's limit, and fails; within the tolerance either way is the radius (decision 2523).
        // There the arc's inset is a point whatever TightCorners says, so the corner collapsed is built in place of the failure
        // (lane SC2, decision 3596): the cones' apexes on the top face, the volume by Pappus at d = R (SolidCore's 9522 at 5).
        // It was refused, "brings its edge on a face beside these 8 edges to a point ... can't be built yet"
        foreach (double d in new[] { R - 1e-7, R, R + 1e-9 })
        {
            Result<ShapeWithHistory<Shape>> at = Prism.Chamfer(Loop, d);
            Assert.True(at.IsSuccess, at.Error?.Message);
            Shape shape = at.Value.Shape;
            Assert.Null(Kerf.Engine.Foundation.Validity.Problem(shape, "It"));
            Assert.Equal(Expected(R, R), shape.IntegrateVolume().Value, 1e-6);
            Assert.Equal(18, shape.AllFaces().Length);
            Assert.Single(shape.AllSolids());
        }
        Assert.Equal(Expected(R - 1e-6, R - 1e-6), Prism.Chamfer(Loop, R - 1e-6).Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Fact]
    public void At_the_arcs_radius_a_chamfer_of_two_lengths_is_built_so_too()
    {
        // R on the top and 2.5 down the sides: the top's arcs still close to points, and the collapse's construction takes two
        // lengths, so this is built too, held to the same closed form with the lengths apart
        Face top = Top(Prism, 30);
        Result<ShapeWithHistory<Shape>> two = Prism.Chamfer(Loop.Select(e => EdgeChamfer.Distances(e, R, 2.5, top)));
        Assert.True(two.IsSuccess, two.Error?.Message);
        Assert.Equal(Expected(R, 2.5), two.Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Fact]
    public void SolidCores_chamfer_as_wide_as_the_rounds_of_a_cube_is_built()
    {
        // SolidCore's fixture 9522 (lane SC2): a 30 mm cube about the origin, its upright edges rounded 5, its bottom loop chamfered
        // 5. Each arc's chamfer is the cone about its round's axis with its apex on the bottom face, now a 20 x 20 square. By the
        // coarea formula the chamfer takes away int_0^5 (5 - s) (80 + 2 pi (5 - s)) ds = 40 d^2 + pi d^2 (5 - d / 3) at d = 5
        Solid box = Solid.Box(new Point3D(-15, -15, 0), new Point3D(15, 15, 30)).Value;
        Edge[] upright = [.. box.AllEdges().Where(e => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) > 1e-9)];
        Shape rounded = box.Fillet(upright, 5).Value.Shape;
        Edge[] bottom = [.. Top(rounded, 0).AllEdges()];
        Result<ShapeWithHistory<Shape>> made = rounded.Chamfer(bottom, 5);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Null(Kerf.Engine.Foundation.Validity.Problem(made.Value.Shape, "It"));
        double expected = (900 - (4 - Math.PI) * 25) * 30 - 40 * 25 - Math.PI * 25 * (5 - 5.0 / 3);
        Assert.Equal(25094.395102393195, expected, 1e-9);
        Assert.Equal(expected, made.Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Fact]
    public void A_chamfer_on_one_edge_carries_on_round_the_tangent_chain_and_is_judged_there()
    {
        // ChFi3d chamfers the whole loop from one straight edge, so the arcs limit it as much
        Edge line = Loop.First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Line);
        Assert.Equal(Expected(1.69, 1.69), Prism.Chamfer([line], 1.69).Value.Shape.IntegrateVolume().Value, 1e-6);
        AssertRefused(Prism.Chamfer([line], 1.71), "1.7");
        Assert.Contains("for the edge at (", Prism.Chamfer([line], 1.71).Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void An_arc_alone_between_sharp_corners_has_the_same_limit()
    {
        // A 20 mm square's corners cut by a cylinder of 12: four arcs of 12 meeting the sides at an angle
        Shape clipped = Solid.Box(new Point3D(-10, -10, 0), new Point3D(10, 10, 10)).Value.Shape.Intersect(Solid.Cylinder(12, 10).Value.Shape).Value.Shape;
        Edge arc = clipped.AllEdges().First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle && e.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        Assert.True(clipped.Chamfer([arc], 9).IsSuccess);

        // The part is 10 high, and just under 10 builds, though 10 itself doesn't. 12, where the arc closes on the top, was said till 89624, and doesn't build either
        Diagnostic refused = clipped.Chamfer([arc], 12.1).Error!;
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
        Assert.Contains("the round face of radius 12 runs out", refused.Message, StringComparison.Ordinal);
        Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(10, most, 1e-6);
        Assert.True(clipped.Chamfer([arc], 9.999).IsSuccess);
        Assert.True(clipped.Chamfer([arc], 10).IsFailure);
    }

    [Fact]
    public void Two_lengths_are_judged_by_the_one_on_the_plane()
    {
        Face top = Top(Prism, 30);

        // 1.71 on the top doesn't fit, whichever face is the reference
        AssertRefused(Prism.Chamfer(Loop.Select(e => EdgeChamfer.Distances(e, 1.71, 1, top))), "1.7");
        AssertRefused(Prism.Chamfer([EdgeChamfer.Distances(Arc, 1, 1.71, Side)]), "1.7");

        // 3 down the side does: the side is straight along the chamfer
        Assert.Equal(Expected(1, 3), Prism.Chamfer([EdgeChamfer.Distances(Arc, 1, 3, top)]).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Equal(Expected(1, 3), Prism.Chamfer([EdgeChamfer.Distances(Arc, 3, 1, Side)]).Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Fact]
    public void A_length_and_an_angle_are_judged_by_the_length_on_the_plane()
    {
        Face top = Top(Prism, 30);

        // On the top, the length; on the side, square to the top, the top's is the length times the angle's tangent
        Assert.True(Prism.Chamfer([EdgeChamfer.DistanceAngle(Arc, 1.69, Angle.FromRadians(Math.PI / 6), top)]).IsSuccess);
        AssertRefused(Prism.Chamfer([EdgeChamfer.DistanceAngle(Arc, 1.71, Angle.FromRadians(Math.PI / 6), top)]), "1.7");
        Assert.Equal(Expected(1.69, 1), Prism.Chamfer([EdgeChamfer.DistanceAngle(Arc, 1, Angle.FromRadians(Math.Atan(1.69)), Side)]).Value.Shape.IntegrateVolume().Value, 1e-6);
        AssertRefused(Prism.Chamfer([EdgeChamfer.DistanceAngle(Arc, 1, Angle.FromRadians(Math.Atan(1.71)), Side)]), "1.7");
    }

    [Fact]
    public void Past_the_arc_ChFi3d_alone_makes_nothing_right()
    {
        // Without the check, as a caller who leaves it out asks: broken, or for a length and an angle, valid to the check but
        // with faces that meet only within 0.15 of their edges, which can't be right. Its volume no longer shows it (decision
        // 3407): the faces' figure, 35815.38 about the box's middle where the chamfer under the arc leaves
        // 35814.403, moved by 3.7 with the point it was taken about (35813.54 about the box's low corner, 35817.22 about its
        // high one); closed on the edges' curves it is 35812.344 about every point, less than under as a larger chamfer is,
        // and within the edges' 0.15 of anything the arc could hold
        var alone = new ChamferOptions { CheckResult = false };
        Assert.True(Prism.Chamfer(Loop, 1.71, alone).Value.Shape.Validate().IsValid is false);
        Face top = Top(Prism, 30);
        Shape under = Prism.Chamfer([EdgeChamfer.DistanceAngle(Arc, R * 0.999, Angle.FromRadians(Math.PI / 6), top)]).Value.Shape;
        Shape over = Prism.Chamfer([EdgeChamfer.DistanceAngle(Arc, R * 1.01, Angle.FromRadians(Math.PI / 6), top)], alone).Value.Shape;
        Assert.True(under.AllEdges().Max(e => e.Tolerance) <= 1e-7);
        Assert.True(over.AllEdges().Max(e => e.Tolerance) > 0.05);
    }

    [Fact]
    public void A_concave_arc_has_no_such_limit()
    {
        // A hole's rim: stepped away from the centre, its radius grows
        Shape plate = Solid.Box(20, 20, 10).Value.Shape.Cut(Solid.Cylinder(3, 10, new Frame3D(new Point3D(10, 10, 0), Direction3D.D.Z)).Value.Shape).Value.Shape;
        Edge hole = plate.AllEdges().First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle && e.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        Assert.Equal(3556.904536, plate.Chamfer([hole], 3.5).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.True(plate.Chamfer([hole], 4).IsSuccess);
    }

    [Fact]
    public void A_whole_rim_is_refused_past_its_radius_and_built_at_it()
    {
        // At the radius the top closes to the centre and the chamfer is a cone: built, as before
        Shape disc = Solid.Cylinder(5, 10).Value.Shape;
        Edge rim = disc.AllEdges().First(e => e.AllVertices().Length == 1 && !Tool.Degenerated(e) && Math.Abs(e.AllVertices()[0].Point.Z - 10) < 1e-9);
        Assert.Equal(Math.PI * 25 * 5 + Math.PI * 25 * 5 / 3, disc.Chamfer([rim], 5).Value.Shape.IntegrateVolume().Value, 1e-6);
        AssertRefused(disc.Chamfer([rim], 5.1), "5");
    }

    private static Edge Rim(Shape shape, double z) =>
        shape.AllEdges().First(e => e.AllVertices().Length == 1 && !Tool.Degenerated(e) && Math.Abs(e.AllVertices()[0].Point.Z - z) < 1e-9);

    [Fact]
    public void Within_tolerance_of_a_rims_radius_either_way_is_the_radius()
    {
        // 5 + 1e-9 failed in ChFi3d, which builds the cone at 5 exactly; now it's taken as 5, as a fillet's radius is (decision 2523)
        Shape disc = Solid.Cylinder(5, 10).Value.Shape;
        double cone = Math.PI * 25 * 5 + Math.PI * 25 * 5 / 3;
        foreach (double d in new[] { 5 - 5e-8, 5 - 1e-9, 5, 5 + 1e-9, 5 + 5e-8 })
        {
            Assert.Equal(cone, disc.Chamfer([Rim(disc, 10)], d).Value.Shape.IntegrateVolume().Value, 1e-6);
        }
        AssertRefused(disc.Chamfer([Rim(disc, 10)], 5 + 1e-6), "5");

        // A blind hole's floor, a concave rim, closes to its centre in the same way
        Shape plate = Solid.Box(new Point3D(-15, -15, 0), new Point3D(15, 15, 10)).Value.Shape
                           .Cut(Solid.Cylinder(4, 8, new Frame3D(new Point3D(0, 0, 2), Direction3D.UnitZ)).Value.Shape).Value.Shape;
        double floor = plate.Chamfer([Rim(plate, 2)], 4).Value.Shape.IntegrateVolume().Value;
        Assert.Equal(floor, plate.Chamfer([Rim(plate, 2)], 4 + 1e-9).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Equal(floor, plate.Chamfer([Rim(plate, 2)], 4 - 1e-9).Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Fact]
    public void Past_a_rims_radius_and_its_walls_height_the_most_said_to_fit_is_the_less()
    {
        // A disc of 5 by 4: the top rim's limit is the wall's 4, not the top's 5, and with both rims chamfered they share the wall, 2.
        // Before, 20 said 5, and 5 then said 4, or 2 (decision 2524)
        Shape disc = Solid.Cylinder(5, 4).Value.Shape;
        Edge top = Rim(disc, 4), bottom = Rim(disc, 0);
        foreach (double d in new[] { 20.0, 5.1, 5 })
        {
            AssertRefused(disc.Chamfer([top], d), "4");
            AssertRefused(disc.Chamfer([top, bottom], d), "2");
        }

        // At what it says, within tolerance either way, it uses up the wall, and is built by a turned tool as a fillet is (unit 18E);
        // below by more, it builds
        foreach ((Edge[] edges, double most) in new[] { (new[] { top }, 4.0), (new[] { top, bottom }, 2.0) })
        {
            foreach (double d in new[] { most - 1e-9, most, most + 1e-9 })
            {
                Assert.True(disc.Chamfer(edges, d).IsSuccess);
            }
            Assert.True(disc.Chamfer(edges, most - 1e-3).IsSuccess);
        }
    }

    [Fact]
    public void Within_tolerance_short_of_a_faces_width_a_straight_edges_chamfer_is_the_width()
    {
        // 10 - 1e-9 on one edge of a 10 mm cube made something broken, where 10 and 10 + 1e-9 halve it (decision 2523)
        Solid box = Solid.Box(10, 10, 10).Value;
        Edge edge = box.AllEdges()[0];
        foreach (double d in new[] { 10 - 1e-9, 10, 10 + 1e-9 })
        {
            Assert.Equal(500, box.Chamfer([edge], d).Value.Shape.IntegrateVolume().Value, 1e-6);
        }
    }

    [Fact]
    public void An_ellipse_is_judged_by_its_tightest_curvature()
    {
        // A cylinder of 5 slanting through a slab, its axis (1, 0, 2): ellipses of 5 by 5 sqrt(5) / 2, tightest 2 sqrt(5)
        Shape slab = Solid.Box(new Point3D(0, 0, 0), new Point3D(40, 40, 20)).Value.Shape.Intersect(
            Solid.Cylinder(5, 60, new Frame3D(new Point3D(10, 20, -20), new Direction3D(1, 0, 2))).Value.Shape).Value.Shape;
        Edge ellipse = slab.AllEdges().First(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 20) < 1e-9) && !Tool.Degenerated(e));
        Assert.Equal(CurveKind.Ellipse, new EdgeCurveAdaptor(ellipse).GetType());
        Assert.True(slab.Chamfer([ellipse], 4.47).IsSuccess);
        Result<ShapeWithHistory<Shape>> refused = slab.Chamfer([ellipse], 4.48);
        AssertRefused(refused, "4.472135955");
        Assert.Contains("comes to a cusp", refused.Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void An_ellipses_tightest_curvature_is_at_its_major_axis_or_an_end()
    {
        Assert.Equal(4.0 / 3, FilletLimits.Tightest(3, 2, 0, 2 * Math.PI), 1e-15);
        Assert.Equal(4.0 / 3, FilletLimits.Tightest(3, 2, 3, 3.5), 1e-15);

        // A quarter away from the major axis: least at the end nearer it, rising to a²/b at the minor axis
        Assert.Equal(Math.Pow(9 * 0.25 + 4 * 0.75, 1.5) / 6, FilletLimits.Tightest(3, 2, Math.PI / 6, Math.PI / 2), 1e-12);
        Assert.Equal(4.5, FilletLimits.Tightest(3, 2, Math.PI / 2, Math.PI / 2), 1e-12);
    }

    [Fact]
    public void A_broken_result_says_the_chamfer_couldnt_be_built_at_its_length()
    {
        // A square pyramid's corner of three at its limit, its two lengths a hair apart: ChFi3d makes something not closed, which the
        // check catches. (A cube's top at 5 was this, and is built now, by its planes: unit 18C; and the pyramid's corner at one length,
        // by its planes too: unit 19E)
        Shape pyramid = ChamferConvexTests.Pyramid;
        Edge[] corner = ChamferConvexTests.AtCorner(pyramid, new Point3D(5, 5, 0), 3);
        double limit = pyramid.ChamferDistanceBound(corner).Value!.Value.Value;
        Result<ShapeWithHistory<Shape>> made = pyramid.Chamfer(corner.Select(e => EdgeChamfer.Distances(e, limit, limit - 1e-8)));
        Assert.True(made.TryGetInvalid(out _));
        Assert.Equal("kerf.invalid-result", made.Error!.Code.Value);
        Assert.EndsWith($"The chamfer couldn't be built at these lengths, the longest {limit:G6}: try a smaller one.", made.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_chamfer_by_its_throat_or_unchecked_isnt_refused_here()
    {
        // A throat isn't measured along the face; and a caller who leaves the check out has asked for what ChFi3d makes
        Result<ShapeWithHistory<Shape>> throat = Prism.Chamfer(Loop, 3, new ChamferOptions { Mode = ChamferMode.ConstantThroat });
        Assert.False(throat.IsFailure && throat.Error!.Message.Contains("most that fits", StringComparison.Ordinal));
        Assert.True(Prism.Chamfer(Loop, 1.71, new ChamferOptions { CheckResult = false }).IsSuccess);
    }
}
