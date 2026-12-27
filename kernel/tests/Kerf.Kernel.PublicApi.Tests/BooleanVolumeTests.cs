// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Features;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A Boolean's result must have a volume its inputs allow (decisions 1860 to 1868): each rule firing and not firing, what
/// the rules leave out, and the margin. The results are made to order, as a real Boolean that breaks a rule depends on a
/// fault that's meant to be fixed; BooleanVolumeIssueTests has those.
/// </summary>
public class BooleanVolumeTests
{
    private static Shape Box(double x, double y = 10, double z = 10, double at = 0) =>
        Solid.Box(x, y, z).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(at, 0, 0))));

    private static Shape Compound(params Shape[] shapes) => Kerf.Topology.Compound.Create(shapes);

    private static Diagnostic? Check(BooleanKind rule, Shape a, Shape b, Shape result, double fuzzy = 0) =>
        BooleanVolumes.Check(rule, [a], [b], result, fuzzy);

    private static void Fires(Diagnostic? error, params string[] says)
    {
        Assert.NotNull(error);
        Assert.Equal(DiagnosticCode.InvalidResult, error.Code);
        foreach (string text in says)
        {
            Assert.Contains(text, error.Message, StringComparison.Ordinal);
        }
    }

    [Fact]
    public void A_common_larger_than_the_smaller_input_fires_with_the_three_figures() =>
        Fires(Check(BooleanKind.Intersect, Box(10), Box(20), Box(11)),
              "a common can't be larger than the smaller input", "1000", "2000", "1100");

    [Fact]
    public void A_common_no_larger_than_the_smaller_input_passes()
    {
        Assert.Null(Check(BooleanKind.Intersect, Box(10), Box(20), Box(10)));
        Assert.Null(Check(BooleanKind.Intersect, Box(10), Box(1), Box(1)));
    }

    [Fact]
    public void An_empty_common_of_shapes_apart_or_touching_passes()
    {
        Assert.Null(Check(BooleanKind.Intersect, Box(10), Box(10, at: 100), Compound()));
        Assert.Null(Check(BooleanKind.Intersect, Box(10), Box(10, at: 10), Compound()));
    }

    [Fact]
    public void An_empty_common_of_shapes_that_overlap_fires_naming_a_point() =>
        Fires(Check(BooleanKind.Intersect, Box(10), Box(10, at: 5), Compound()), "it's empty", "inside both inputs");

    [Fact]
    public void An_empty_common_of_shapes_that_overlap_by_less_than_their_tolerances_passes() =>
        // Overlapping by less than ten times their tolerances proves nothing
        Assert.Null(Check(BooleanKind.Intersect, Box(10), Box(10, at: 10 - 5e-7), Compound()));

    // Overlapping by 1e-3, a slab of 0.1, past ten times their tolerances though under a thousandth of their size: the points of
    // their faces inside each other prove an empty common wrong, as they prove a cut that removed nothing wrong (decision 3148;
    // the common was passed, the depth of the grid's points a thousandth of the size)
    [Fact]
    public void An_empty_common_of_shapes_that_overlap_past_their_tolerances_fires_as_the_cut_does()
    {
        Fires(Check(BooleanKind.Intersect, Box(10), Box(10, at: 10 - 1e-3), Compound()), "on the object's faces inside the other input");
        Fires(Check(BooleanKind.Cut, Box(10), Box(10, at: 10 - 1e-3), Box(10)));
    }

    // Decision 2952: a result as large as one input, or a cut that left nothing, says that input lies inside the other; a point
    // of it outside the other by more than ten times their tolerances proves it doesn't. Boxes 5e-3 apart are inside each
    // other to the rules of volume and to points a thousandth of their size deep (OCCT #1766 has spheres 1e-3 apart)
    [Fact]
    public void A_common_as_large_as_the_object_fires_where_the_object_reaches_past_the_tool() =>
        Fires(Check(BooleanKind.Intersect, Box(10), Box(10, at: 5e-3), Box(10)), "it's as large as the object",
              "on the object's faces outside the other input", "are on its boundary, not outside it");

    [Fact]
    public void A_common_as_large_as_the_tool_fires_where_the_tool_reaches_past_the_object() =>
        Fires(Check(BooleanKind.Intersect, Box(10, at: 5e-3), Box(10), Box(10)), "it's as large as the tool", "the tool's faces");

    [Fact]
    public void An_empty_cut_fires_where_the_object_reaches_past_the_tool() =>
        Fires(Check(BooleanKind.Cut, Box(10), Box(10, at: 5e-3), Compound()), "it's empty", "aren't on its boundary");

    [Fact]
    public void A_fuse_as_large_as_the_object_fires_where_the_tool_reaches_past_it() =>
        Fires(Check(BooleanKind.Fuse, Box(10), Box(10, at: 5e-3), Box(10)), "it's as large as the object", "the tool's faces", "aren't on its boundary");

    [Fact]
    public void Results_of_an_input_inside_the_other_pass()
    {
        Assert.Null(Check(BooleanKind.Intersect, Box(10), Box(20), Box(10)));
        Assert.Null(Check(BooleanKind.Cut, Box(10), Box(20), Compound()));
        Assert.Null(Check(BooleanKind.Fuse, Box(20), Box(10), Box(20)));
        Shape inner = Solid.Box(4, 4, 4).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(3, 3, 3))));
        Assert.Null(Check(BooleanKind.Intersect, inner, Box(10), inner));
        Assert.Null(Check(BooleanKind.Cut, inner, Box(10), Compound()));
        Assert.Null(Check(BooleanKind.Fuse, Box(10), inner, Box(10)));
    }

    [Fact]
    public void Inputs_apart_by_less_than_ten_times_their_tolerances_pass()
    {
        Assert.Null(Check(BooleanKind.Intersect, Box(10), Box(10, at: 5e-7), Box(10)));
        Assert.Null(Check(BooleanKind.Cut, Box(10), Box(10, at: 5e-7), Compound()));
        Assert.Null(Check(BooleanKind.Fuse, Box(10), Box(10, at: 5e-7), Box(10)));
    }

    [Fact]
    public void A_cut_that_removed_nothing_fires_if_the_tool_overlaps() =>
        Fires(Check(BooleanKind.Cut, Box(10), Box(5), Box(10)), "it removed nothing", "still in the result");

    [Fact]
    public void A_cut_that_removed_nothing_passes_if_the_tool_is_apart_or_touching()
    {
        Assert.Null(Check(BooleanKind.Cut, Box(10), Box(10, at: 100), Box(10)));
        Assert.Null(Check(BooleanKind.Cut, Box(10), Box(10, at: 10), Box(10)));
    }

    [Fact]
    public void A_tiny_cut_within_the_margin_passes_as_the_points_are_gone()
    {
        Shape big = Solid.Box(100, 100, 100).Value.Shape;
        Shape tiny = Solid.Box(0.5, 0.5, 0.5).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(10, 10, 10))));
        Assert.True(big.Cut(tiny).IsSuccess);
    }

    [Fact]
    public void Several_inputs_on_a_side_are_not_held_to_a_point() =>
        Assert.Null(BooleanVolumes.Check(BooleanKind.Intersect, [Box(10)], [Box(10, at: 5), Box(10, at: 100)], Compound()));

    [Fact]
    public void A_cut_larger_than_its_object_fires() =>
        Fires(Check(BooleanKind.Cut, Box(10), Box(5), Box(11)), "a cut can't be larger than its object", "1000", "500", "1100");

    [Fact]
    public void A_cut_removing_more_than_its_tool_fires() =>
        Fires(Check(BooleanKind.Cut, Box(10), Box(5), Box(4)), "a cut can't remove more than its tool", "1000", "500", "400");

    [Fact]
    public void An_empty_cut_of_more_than_its_tool_fires() =>
        Fires(Check(BooleanKind.Cut, Box(10), Box(5), Compound()), "a cut can't remove more than its tool");

    [Fact]
    public void A_cut_between_the_bounds_passes()
    {
        Assert.Null(Check(BooleanKind.Cut, Box(10), Box(5, at: 5), Box(5)));
        Assert.Null(Check(BooleanKind.Cut, Box(10), Box(20), Compound()));
    }

    [Fact]
    public void A_fuse_smaller_than_its_largest_input_fires() =>
        Fires(Check(BooleanKind.Fuse, Box(10), Box(5), Box(9)), "a fuse can't be smaller than its largest input", "1000", "500", "900");

    [Fact]
    public void A_fuse_larger_than_its_inputs_together_fires() =>
        Fires(Check(BooleanKind.Fuse, Box(10), Box(5), Box(16)), "a fuse can't be larger than its inputs together", "1600");

    [Fact]
    public void A_fuse_between_the_bounds_passes()
    {
        Assert.Null(Check(BooleanKind.Fuse, Box(10), Box(5), Box(10)));
        Assert.Null(Check(BooleanKind.Fuse, Box(10), Box(5, at: 9), Box(14)));
    }

    [Fact]
    public void A_solid_inside_out_in_the_result_fires_though_the_sum_is_right() =>
        // OCCT #1629: two solids totalling exactly the block's volume, one of them negative
        Fires(Check(BooleanKind.Cut, Box(10), Box(1), Compound(Box(11), Box(1, at: 20).Reversed())), "inside out", "-100");

    [Fact]
    public void Within_the_margin_passes_and_past_it_fires()
    {
        // The margin is a hundredth of a percent of the larger input
        Assert.Null(Check(BooleanKind.Intersect, Box(10), Box(20), Box(10.001)));
        Fires(Check(BooleanKind.Intersect, Box(10), Box(20), Box(10.01)));
    }

    [Fact]
    public void A_fuzzy_value_widens_the_margin() =>
        // bug25722's kind: a fuse with a fuzzy value bridges a gap, and comes out a little more than its inputs together
        Assert.Null(Check(BooleanKind.Fuse, Box(10), Box(10, at: 10), Box(20.01), fuzzy: 1e-3));

    // A box written and read back with its vertices' tolerances the given one instead of 1e-7
    private static Shape Loosened(double tolerance)
    {
        using var written = new MemoryStream();
        Assert.True(Brep.Write(Box(10), written).IsSuccess);
        string text = System.Text.Encoding.UTF8.GetString(written.ToArray());
        string looser = System.Text.RegularExpressions.Regex.Replace(text, @"(?m)^Ve\s+1e-07", "Ve\n" + tolerance.ToString("R", System.Globalization.CultureInfo.InvariantCulture));
        Assert.NotEqual(text, looser);
        using var reading = new MemoryStream(System.Text.Encoding.UTF8.GetBytes(looser));
        return Brep.Read(reading).Value;
    }

    [Fact]
    public void A_shapes_own_tolerance_widens_the_margin()
    {
        // 5e-4 on a box of 10, not loose beside it (ten times it is half a thousandth of its side): the margin, 0.8, grows by
        // 8000 x 10 x 5e-4 / 20 = 2, and a common 1.5 too large passes, as it fails between tight inputs
        Assert.Null(Check(BooleanKind.Intersect, Loosened(5e-4), Box(20), Box(10.005)));
        Fires(Check(BooleanKind.Intersect, Box(10), Box(20), Box(10.005)));
    }

    // A solid of the result turned inside out is wrong however small, within every margin (decision 3148: a shell less a box
    // whose top was 1e-5 below its rim made a solid of -0.0316): a cut that removed nothing, with a cube of 0.02 inside out
    [Fact]
    public void A_result_with_a_solid_inside_out_fires_however_small()
    {
        Fires(Check(BooleanKind.Cut, Box(10), Box(1, at: 20), Compound(Box(10), Box(0.02, 0.02, 0.02, at: 50).Reversed())), "turned inside out");
        Assert.Null(Check(BooleanKind.Cut, Box(10), Box(1, at: 20), Box(10)));
    }

    [Fact]
    public void A_rule_broken_past_a_loose_inputs_reach_fails()
    {
        // 0.05 on a box of 10 is loose beside it (decision 3147), and its tolerances reach only their vertices' balls, 8 x
        // 4/3 pi 0.05^3 = 0.004 of volume: a common 5 too large, which the margin grown with that tolerance once excused (and
        // review 1's reach, its area times 0.05, 30), now fails, past what the tolerance reaches, and no point proves it either
        // way (decision 3148); between tight inputs it fails too
        Fires(Check(BooleanKind.Intersect, Loosened(0.05), Box(20), Box(10.05)), "Only an input's loose tolerance, 0.05, could excuse it",
              "past even what that tolerance reaches");
        Fires(Check(BooleanKind.Intersect, Box(10), Box(20), Box(10.05)));
    }

    [Fact]
    public void A_results_own_tolerance_cant_excuse_a_fuse_of_a_fraction_of_its_inputs()
    {
        // OCCT #344's fuse with a fuzzy value of 1e-3 (decision 2311): rubbish of volume 0.45 for inputs of 55,931 and
        // 51,101, with vertices of tolerance 7.2, which widened the margin past everything. Here a box of 10 for two of
        // 30 by 30 by 30, its vertices' tolerances 7 in place of 1e-7
        using var written = new MemoryStream();
        Assert.True(Brep.Write(Box(10), written).IsSuccess);
        string text = System.Text.Encoding.UTF8.GetString(written.ToArray());
        string looser = System.Text.RegularExpressions.Regex.Replace(text, @"(?m)^Ve\s+1e-07", "Ve\n7");
        Assert.NotEqual(text, looser);
        using var reading = new MemoryStream(System.Text.Encoding.UTF8.GetBytes(looser));
        Shape rubbish = Brep.Read(reading).Value;
        Fires(Check(BooleanKind.Fuse, Box(30, 30, 30), Box(30, 30, 30, at: 15), rubbish), "a fuse can't be smaller than its largest input");
        // and a tolerance still widens the margin as far as half the larger input
        Assert.Null(Check(BooleanKind.Fuse, Box(30, 30, 30), Box(30, 30, 30, at: 15), Compound(rubbish, Box(30, 16, 30, at: 100))));
    }

    // A result's boundary where its operation can't put it (unit 15AM): a fuse of 3,600 for inputs of 2,000 and 3,000 that share
    // 1,000, inside every rule of volume, its ends inside the inputs, with no tolerance that would have its points asked
    [Fact]
    public void A_fuse_whose_faces_lie_inside_its_inputs_fires_naming_a_point()
    {
        Shape a = Box(20), b = Box(30, at: 10);
        Fires(Check(BooleanKind.Fuse, a, b, Box(36, at: 2)), "on the object's faces outside the other input, aren't on its boundary");
        Assert.Null(Check(BooleanKind.Fuse, a, b, Box(40)));
        Assert.Null(Check(BooleanKind.Fuse, a, b, a.Fuse(b).Value.Shape));
    }

    [Fact]
    public void Inputs_that_are_not_solids_have_no_rule_of_volume()
    {
        Shape face = Box(10).SubShapes<Face>().First();
        Shape shell = Box(10).SubShapes<Shell>().First();
        Assert.Null(Check(BooleanKind.Cut, Box(10), face, Box(11)));
        Assert.Null(Check(BooleanKind.Intersect, Box(10), shell, shell));
        Assert.Null(Check(BooleanKind.Fuse, shell, Box(10), Box(1)));
        Assert.Null(Check(BooleanKind.Cut, Compound(Box(10), face), Box(1), Box(20)));
    }

    [Fact]
    public void A_result_with_more_than_solids_has_no_rule() =>
        Assert.Null(Check(BooleanKind.Cut, Box(10), Box(1), Compound(Box(20), Box(1).SubShapes<Face>().First())));

    [Fact]
    public void An_input_of_no_volume_or_inside_out_has_no_rule()
    {
        Assert.Null(Check(BooleanKind.Cut, Box(10).Reversed(), Box(1), Box(20)));
        Assert.Null(Check(BooleanKind.Intersect, Box(10), Compound(), Box(20)));
        Assert.Null(Check(BooleanKind.Intersect, Compound(), Box(10), Box(20)));
    }

    [Fact]
    public void A_half_space_has_no_rule()
    {
        Face plane = Face.FromPlane(new Plane3D(new Point3D(0, 0, 5), new Direction3D(0, 0, 1))).Value;
        Shape half = Solid.HalfSpace(plane, new Point3D(0, 0, 100)).Value.Shape;
        Assert.Null(Check(BooleanKind.Intersect, Box(10), half, Box(11)));
        Assert.Null(Check(BooleanKind.Cut, Box(10), half, Box(11)));
    }

    [Fact]
    public void A_compound_of_overlapping_solids_is_only_held_to_what_is_sure_of_it()
    {
        Shape overlapping = Compound(Box(10), Box(10, at: 5));
        // Fused, they make 1500, less than their sum, and more than the largest: that's all that can be said
        Assert.Null(Check(BooleanKind.Fuse, overlapping, Box(1), Box(15)));
        Fires(Check(BooleanKind.Fuse, overlapping, Box(1), Box(9)), "can't be smaller");
        Fires(Check(BooleanKind.Fuse, overlapping, Box(1), Box(25)), "can't be larger");
        // Cut, their sum can't be held against the result. A box of 14 stood in for the cut here until decision 87406, when a Boolean of
        // several solids was asked only of its volume: points on their faces now show it isn't the cut
        Assert.Null(Check(BooleanKind.Cut, overlapping, Box(1), Box(14, at: 1)));
        Fires(Check(BooleanKind.Cut, overlapping, Box(1), Box(14)), "lost part of an input");
        Fires(Check(BooleanKind.Cut, overlapping, Box(1), Box(8)), "more than its tool");
    }

    // The tools overlap, so their sum can't be held against the result; the cut as made, the object less x below 15, passes.
    // A box of 5 stood in for a result here until decision 2944, when a cut by several tools was asked only of its volume:
    // its points now show it isn't the cut
    [Fact]
    public void Overlapping_tools_only_loosen_a_cut()
    {
        Shape[] tools = [Box(10), Box(10, at: 5)];
        Shape made = BooleanOperations.Cut([Box(20)], tools, new BooleanOptions { CheckResult = false }).Value.Shape;
        Assert.Null(BooleanVolumes.Check(BooleanKind.Cut, [Box(20)], tools, made));
        Fires(BooleanVolumes.Check(BooleanKind.Cut, [Box(20)], tools, Box(5)), "aren't on its boundary");
        Fires(BooleanVolumes.Check(BooleanKind.Cut, [Box(20)], tools, Box(21)), "larger than its object");
    }

    [Fact]
    public void An_invalid_input_proves_nothing()
    {
        // A box with a face out: valid to read, not to measure
        Shape box = Box(10);
        Shell open = Shell.Create(box.SubShapes<Face>().Skip(1));
        Shape solid = Solid.FromShells([open], checkResult: false).Value;
        Assert.Null(Check(BooleanKind.Intersect, solid, Box(20), Box(19)));
    }

    [Fact]
    public void The_operations_really_made_pass_at_both_ends_of_each_rule()
    {
        Shape a = Box(10), inside = Box(1, 1, 1), apart = Box(10, at: 100), touching = Box(10, at: 10), same = Box(10);
        foreach (Shape b in new[] { inside, apart, touching, same, Box(10, at: 5) })
        {
            Assert.True(a.Intersect(b).IsSuccess);
            Assert.True(a.Cut(b).IsSuccess);
            Assert.True(a.Fuse(b).IsSuccess);
            Assert.True(b.Cut(a).IsSuccess);
        }
    }

    // Both inputs' whole volume, with points inside both: what a notch's fuse gave at 3e-12, and native at 31 of 89 steps
    [Fact]
    public void A_fuse_as_large_as_its_inputs_with_points_in_both_fires() =>
        Fires(Check(BooleanKind.Fuse, Box(10), Box(10, at: 5), Compound(Box(10), Box(10, at: 5))),
              "The fuse's result is wrong", "inside both");

    [Fact]
    public void A_fuse_that_lost_a_small_overlap_passes_inside_the_margin()
    {
        // A pin of 1 by 1 by 0.5 into a block of 1000: its overlap is well under the margin of the block's size
        Shape block = Box(100, 100, 100);
        Shape pin = Solid.Box(1, 1, 10).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(50, 50, 99.5))));
        Assert.True(block.Fuse(pin).IsSuccess);
        // Apart, or touching, nothing overlaps
        Assert.Null(Check(BooleanKind.Fuse, Box(10), Box(10, at: 20), Compound(Box(10), Box(10, at: 20))));
        Assert.Null(Check(BooleanKind.Fuse, Box(10), Box(10, at: 10), Compound(Box(10), Box(10, at: 10))));
    }

    // Axes that nearly cross, in the end plane of a cylinder (decision 1885). Each offset here gave a Cut that removed nothing, a
    // Common that was empty or a Fuse with the volume of both, as a success until the checks came in, then a failure
    [Theory]
    [InlineData(0)]
    [InlineData(1e-13)]
    [InlineData(3e-13)]
    [InlineData(-5e-13)]
    [InlineData(1e-12)]
    [InlineData(-2e-12)]
    [InlineData(5e-12)]
    [InlineData(3e-11)]
    [InlineData(1e-9)]
    [InlineData(-5e-9)]
    [InlineData(1e-8)]
    [InlineData(5e-7)]
    [InlineData(1e-5)]
    public void A_round_notch_of_equal_radius_nearly_crossing_is_right(double offset)
    {
        Shape cylinder = Solid.Cylinder(5, 10).Value.Shape;
        var turn = Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitX), Angle.FromRadians(-Math.PI / 2));
        Shape tool = Solid.Cylinder(5, 20).Value.Shape.Transformed(turn).Value.Shape
            .Transformed(Transform3D.Translation(new Vector3D(offset, -10, 10))).Value.Shape;
        double whole = Math.PI * 25 * 10, length = Math.PI * 25 * 20, half = 16.0 / 3 * 125 / 2;
        Assert.Equal(whole - half, cylinder.Cut(tool).Value.Shape.IntegrateVolume().Value, 0.2);
        Assert.Equal(half, cylinder.Intersect(tool).Value.Shape.IntegrateVolume().Value, 0.2);
        Assert.Equal(whole + length - half, cylinder.Fuse(tool).Value.Shape.IntegrateVolume().Value, 0.2);
    }

    [Fact]
    public void An_operation_with_CheckResult_off_leaves_the_rules_out()
    {
        Result<ShapeWithHistory<Shape>> plain = Box(10).Cut(Box(5), new BooleanOptions { CheckResult = false });
        Assert.True(plain.IsSuccess);
        Assert.Null(Check(BooleanKind.Cut, Box(10), Box(5), plain.Value.Shape));
    }

    // A square in the plane z = 5, with its corners at (x0, 0) and (x1, 10)
    private static Shape Square(double x0, double x1)
    {
        Wire outline = Wire.Polygon([new(x0, 0, 5), new(x1, 0, 5), new(x1, 10, 5), new(x0, 10, 5)], closed: true).Value;
        return Face.FromWire(outline).Value;
    }

    [Fact]
    public void A_face_against_a_solid_must_keep_the_right_side_of_it()
    {
        // OCCT #1039's kind, made to order: the slice runs from 0 to 20 through a box from 0 to 10
        Shape box = Box(10), slice = Square(0, 20), inside = Square(0, 10), outside = Square(10, 20);

        // What's right passes
        Assert.Null(Check(BooleanKind.Intersect, slice, box, inside));
        Assert.Null(Check(BooleanKind.Intersect, box, slice, inside));
        Assert.Null(Check(BooleanKind.Cut, slice, box, outside));

        // Keeping what's outside, or losing what's inside
        Fires(Check(BooleanKind.Intersect, slice, box, slice), "isn't the part of its faces inside the solid");
        Fires(Check(BooleanKind.Intersect, box, slice, outside), "isn't the part of its faces inside the solid");
        Fires(Check(BooleanKind.Intersect, slice, box, Square(0, 5)), "isn't the part of its faces inside the solid");
        // Keeping what's inside, or losing what's outside
        Fires(Check(BooleanKind.Cut, slice, box, slice), "isn't the part of its faces outside the solid");
        Fires(Check(BooleanKind.Cut, slice, box, Square(15, 20)), "isn't the part of its faces outside the solid");

        // A slip of a thousandth of the solid's size is left to tolerance: it can't prove anything
        Assert.Null(Check(BooleanKind.Intersect, slice, box, Square(0, 10.0001)));

        // A real one, each way
        Assert.Equal(100, slice.Intersect(box).Value.Shape.IntegrateArea().Value, 1e-6);
        Assert.Equal(100, slice.Cut(box).Value.Shape.IntegrateArea().Value, 1e-6);
        Assert.Equal(100, box.Intersect(slice).Value.Shape.IntegrateArea().Value, 1e-6);

        // A cut of a solid by a face isn't looked at, and neither is a fuse
        Assert.Null(Check(BooleanKind.Cut, box, slice, box));
        Assert.Null(Check(BooleanKind.Fuse, slice, box, slice));
    }

    [Fact]
    public void Surfaces_a_sliver_apart_that_cross_arent_tangent()
    {
        // OCCT #1039: a sphere of radius 2500 and a slice that crosses it at a slope of about 0.03. The closed curve between them was
        // thrown away as a tangency, leaving 95.5 of the section, and with it a Common of the wrong side
        Shape sphere = Solid.Sphere(2500).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, -2477))));
        Shape slice = Brep.Read(new MemoryStream(Fixtures.Bytes("slice"))).Value;
        Shape section = sphere.Section(slice).Value.Shape;

        // The closed curve runs at 64 to 67.5 from the axis, so its length is between those circles'
        double ring = 0;
        foreach (Edge edge in section.AllEdges())
        {
            BoundingBox box = edge.Bounds(optimal: false).Value;
            if (Math.Max(Math.Abs(box.Minimum.X), Math.Abs(box.Maximum.X)) < 70 && Math.Max(Math.Abs(box.Minimum.Y), Math.Abs(box.Maximum.Y)) < 70)
            {
                ring += edge.IntegrateLength().Value;
            }
        }
        Assert.InRange(ring, 2 * Math.PI * 64, 2 * Math.PI * 67.5);
    }

    [Fact]
    public void A_walk_that_stops_short_still_closes_its_section()
    {
        // OCCT #1659: two curves of the section 1e-3 apart at a near-tangency; one was lost, so the Cut removed nothing and the Common was empty
        Shape junction = Brep.Read(new MemoryStream(Fixtures.Bytes("loft-junction"))).Value;
        Shape cutter = Brep.Read(new MemoryStream(Fixtures.Bytes("cap-cutter"))).Value;
        var precise = new MassOptions { Tolerance = 1e-6 };

        Shape cut = junction.Cut(cutter).Value.Shape, common = junction.Intersect(cutter).Value.Shape;
        Assert.Equal(5, cut.AllFaces().Length);
        // What's cut away and what's left make up the object
        double whole = junction.IntegrateVolume(precise).Value;
        Assert.Equal(whole, cut.IntegrateVolume(precise).Value + common.IntegrateVolume(precise).Value, 0.01);
        Assert.InRange(common.IntegrateVolume(precise).Value, 300, 450);

        // The section is closed: each end of an edge meets another
        Shape section = junction.Section(cutter).Value.Shape;
        foreach (Vertex vertex in section.AllVertices())
        {
            int meeting = section.AllEdges().Sum(edge => (edge.FirstVertex.IsSame(vertex) ? 1 : 0) + (edge.LastVertex.IsSame(vertex) ? 1 : 0));
            Assert.Equal(0, meeting % 2);
        }
    }

    // Two fitted curves meeting at a corner a few millionths across, whose end tangents happened to agree, were merged into one
    // spline by the clean, and the pcurve projected from it missed half the curve: 0.8% out, valid and a success (decision 1922)
    [Theory]
    [InlineData(0.5, -5e-11, 0.0)]
    [InlineData(10, -5e-6, 0.5)]
    public void A_cut_of_equal_radius_nearly_crossing_keeps_its_corner(double radius, double offset, double height)
    {
        (Shape cylinder, Shape tool, double common) = Crossing(radius, offset, height);
        Shape result = cylinder.Cut(tool).Value.Shape;
        Assert.Equal(Math.PI * radius * radius * 2 * radius - common, result.IntegrateVolume().Value, 2e-4 * common);
    }

    // The same at radius 0.1, 2e-7 off: the cut keeps its corner, and its faces' boundaries are open in their parameters, by
    // 0.0020694 about one corner of its box and 0.0020677 about the other (8e-4 of it) as OCCT reads them, which since unit 15AH's
    // second slice was a failure. The gaps are inside a vertex's tolerance, and read closed there the cut is right, so it's a
    // success again and its volume the geometry's (decision 2258). Since unit 15AJ2 it's closed at the source too, with no gap
    // (decision 2290; `The_cut_of_radius_a_tenth_nearly_crossing_is_closed` in the engine's tests)
    [Fact]
    public void A_cut_of_equal_radius_nearly_crossing_is_right_read_through_the_vertex_that_covers_its_gaps()
    {
        (Shape cylinder, Shape tool, double common) = Crossing(0.1, -2e-7, 0.5);
        Result<ShapeWithHistory<Shape>> cut = cylinder.Cut(tool);
        Assert.True(cut.IsSuccess);
        double expected = Math.PI * 0.1 * 0.1 * 0.2 - common;
        Assert.Equal(expected, cut.Value.Shape.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value, 1e-6 * expected);
    }

    // The clean wasn't at fault in these: an edge grazing a face got new vertices either side of the one already touching, once the
    // touch was longer than a fixed 1e-3, and a fuse lost their common or half a cylinder: up to 16.5% out, valid (decision 1923)
    [Theory]
    [InlineData(50, -2e-8, 1.0)]
    [InlineData(500, -2e-7, 1.0)]
    [InlineData(1000, 1e-6, 0.0)]
    public void A_fuse_of_large_equal_cylinders_nearly_crossing_loses_nothing(double radius, double offset, double height)
    {
        (Shape cylinder, Shape tool, double common) = Crossing(radius, offset, height);
        Shape result = cylinder.Fuse(tool).Value.Shape;
        double both = Math.PI * radius * radius * 6 * radius;
        Assert.Equal(both - common, result.IntegrateVolume().Value, 2e-4 * both);
    }

    // Radius 500 at the end plane, 2e-10 to 5e-10 off: the end circle crosses the tool sqrt(2 R d) either side of where it would
    // touch, about 5e-4, and the quartic that finds the crossings lost both to cancellation, so the seam vertex wasn't grown over
    // them and a sliver of the end face 3e-10 wide was left: the cut and the fuse invalid, the common empty, each a failure
    // (decision 2127)
    [Theory]
    [InlineData(-2e-10)]
    [InlineData(-3e-10)]
    [InlineData(-5e-10)]
    public void Large_equal_cylinders_crossing_just_inside_a_touch_cut_common_and_fuse(double offset)
    {
        (Shape cylinder, Shape tool, double common) = Crossing(500, offset, 1.0);
        double one = Math.PI * 500 * 500 * 1000;
        Shape cut = cylinder.Cut(tool).Value.Shape;
        Assert.Equal(one - common, cut.IntegrateVolume().Value, 1e-6 * one);
        Shape both = cylinder.Intersect(tool).Value.Shape;
        Assert.Equal(common, both.IntegrateVolume().Value, 1e-6 * one);
        Shape fused = cylinder.Fuse(tool).Value.Shape;
        Assert.Equal(3 * one - common, fused.IntegrateVolume().Value, 1e-6 * one);
    }

    // Radius 5000 at the end plane, 2e-11 and 1e-10 off: the end circle's two crossings of the tool, 4.5e-4 and 1e-3 either side
    // of the touch, came back one right and one at the touch, from a quartic whose factors' linear terms were noise, or both at
    // the touch where the small constant kept from the factors' product was cleaned to zero; the cut and the fuse were invalid
    // (Bad orientation, Unorientable), each a failure (decision 2197)
    [Theory]
    [InlineData(-2e-11)]
    [InlineData(-1e-10)]
    public void Very_large_equal_cylinders_crossing_just_inside_a_touch_cut_common_and_fuse(double offset)
    {
        (Shape cylinder, Shape tool, double common) = Crossing(5000, offset, 1.0);
        double one = Math.PI * 5000 * 5000 * 10000;
        Shape cut = cylinder.Cut(tool).Value.Shape;
        Assert.Equal(one - common, cut.IntegrateVolume().Value, 1e-6 * one);
        Shape both = cylinder.Intersect(tool).Value.Shape;
        Assert.Equal(common, both.IntegrateVolume().Value, 1e-6 * one);
        Shape fused = cylinder.Fuse(tool).Value.Shape;
        Assert.Equal(3 * one - common, fused.IntegrateVolume().Value, 1e-6 * one);
    }

    // Radius 5000 at the end plane, 3e-3 and 5e-3 off: where the section leaves the end plane the walk's first point was put on the
    // end's bound from a root to 1e-9 in angle, 2e-6 from it at this radius, so the line began with a step back, its p-curve on the
    // cylinder 1.73 off and the edge's tolerance grown to cover it; one half of the cylinder's face then came out 2.7e4 short in
    // area, and the common 1.4e-4 short, valid and a success (decision 2204)
    [Theory]
    [InlineData(3e-3)]
    [InlineData(5e-3)]
    public void Very_large_equal_cylinders_crossing_past_a_touch_have_their_whole_common(double offset)
    {
        (Shape cylinder, Shape tool, double common) = Crossing(5000, offset, 1.0);
        double one = Math.PI * 5000 * 5000 * 10000;
        Shape both = cylinder.Intersect(tool).Value.Shape;
        Assert.Equal(common, both.IntegrateVolume().Value, 1e-6 * one);
        Assert.All(both.AllEdges(), static edge => Assert.True(edge.Tolerance < 0.1, $"an edge's tolerance {edge.Tolerance}"));
        Shape cut = cylinder.Cut(tool).Value.Shape;
        Assert.Equal(one - common, cut.IntegrateVolume().Value, 1e-6 * one);
    }

    // Equal cylinders at the end plane, inside the touch: the end circle crosses the tool at two points sqrt(2 R d) either side
    // of where it would touch, and one vertex covers both, its tolerance grown to reach them (decision 1923). The faces' curves
    // end at the crossings, so each face's boundary in its parameters has a gap there as long as the vertex is wide, which the
    // volume read as part of the face missing: 1e-5 of the cut at radius 500 and 2e-4 at radius 5, valid and a success. The
    // gap is closed where the volume is read, straight in the parameters, as the mesher has it (decision 2257). The tool is
    // turned the other way from Crossing's, so that its face inside the cylinder ends at its seam and the gap there is half a turn
    // from where the face's integrals start; turned Crossing's way the gap is where they start and leaves nothing out
    [Theory]
    [InlineData(500, -3e-7)]
    [InlineData(500, 2e-7)]
    [InlineData(5000, 1e-7)]
    [InlineData(5, -3e-7)]
    [InlineData(5, 1e-7)]
    // Made again with the crossings as vertices of their own, this cut removes nothing, and the first is kept (decision 2276)
    [InlineData(5, -1e-8)]
    [InlineData(0.5, -1e-7)]
    public void Equal_cylinders_inside_a_touch_have_their_volumes_through_the_vertex_that_covers_it(double radius, double offset)
    {
        (Shape cylinder, Shape tool, double common) = CrossingTurned(radius, offset);
        double one = Math.PI * radius * radius * 2 * radius;
        var precise = new MassOptions { Tolerance = 1e-9 };
        Assert.Equal(one - common, cylinder.Cut(tool).Value.Shape.IntegrateVolume(precise).Value, 1e-8 * one);
        Assert.Equal(common, cylinder.Intersect(tool).Value.Shape.IntegrateVolume(precise).Value, 1e-8 * one);
        Assert.Equal(3 * one - common, cylinder.Fuse(tool, new BooleanOptions { FuzzyTolerance = 1e-6 }).Value.Shape.IntegrateVolume(precise).Value, 1e-8 * one);
    }

    // Radius 5000 at the end plane, 1e-11 inside the touch, which is 11 units in the last place of the radius: the end circle and
    // the tool are within a tolerance of each other over 0.03, and where they cross is found 3.2e-4 from the touch by the edge
    // and the face and 4.6e-4 by the section's walk. The seam vertex grown over the first stopped 8e-5 short of the curve's
    // end, which got a vertex of its own, with a stub of the curve and two faces thinner than a tolerance between them:
    // `Unorientable shape`, the cut, the common and the fuse each a failure. A curve that ends within twice the tolerance of the
    // last vertex put on it now ends at that vertex (decision 2260)
    [Fact]
    public void Very_large_equal_cylinders_a_few_units_in_the_last_place_inside_a_touch_cut_common_and_fuse()
    {
        (Shape cylinder, Shape tool, double common) = CrossingTurned(5000, -1e-11);
        double one = Math.PI * 5000 * 5000 * 10000;
        var precise = new MassOptions { Tolerance = 1e-9 };
        Assert.Equal(one - common, cylinder.Cut(tool).Value.Shape.IntegrateVolume(precise).Value, 1e-8 * one);
        Assert.Equal(common, cylinder.Intersect(tool).Value.Shape.IntegrateVolume(precise).Value, 1e-8 * one);
        Assert.Equal(3 * one - common, cylinder.Fuse(tool, new BooleanOptions { FuzzyTolerance = 1e-6 }).Value.Shape.IntegrateVolume(precise).Value, 1e-8 * one);
    }

    // Radius 5000 at the end plane, 3e-10 off: the Boolean fuses the cylinders without their common part, valid, 16.5% out and
    // inside the rules of volume, with or without decision 1923's fix; 0.4.0 called it a success. Its tolerance, 1.7e-3, says
    // surfaces nearly touched, so points through the inputs' box are asked, and two deep in both and outside the result prove it
    // wrong (decision 1924, on by default since unit 13K). The fuse as made is saved too, so the check is held to it if the
    // Boolean is mended (Fixtures/cylinders-lost-common-*.brep). Since decision 2117 the fuse proved wrong was made again with a
    // fuzzy value of a thousand tolerances, 1e-4, and that one was right; since decision 2127 the end circle's crossings of the
    // tool are found, and the fuse is right the first time
    [Fact]
    public void A_fuse_that_lost_the_inputs_common_part_inside_the_rules_is_proved_wrong_and_now_made_right()
    {
        Shape cylinder = Fixtures.Named("cylinders-lost-common-a"), tool = Fixtures.Named("cylinders-lost-common-b");
        Fires(Check(BooleanKind.Fuse, cylinder, tool, Fixtures.Named("cylinders-lost-common-fuse")), "The fuse's result is wrong", "should be in it and aren't");
        Result<ShapeWithHistory<Shape>> fused = cylinder.Fuse(tool);
        Assert.DoesNotContain(fused.Diagnostics, static d => d.Code == BooleanDiagnostics.RetriedWithFuzzyTolerance);
        // The cylinders less their common part, 2.0228612e12, where the exact fuse was 16.5% short
        Assert.Equal(1, fused.Value.Shape.IntegrateVolume().Value / 2.022861157e12, 1e-6);
    }

    // Radius 5000 at the end plane, 3e-3 off, as Kerf.Modeling builds it (centred cylinders): the Boolean's common is 1.4e-4 short,
    // valid and inside the rules, and no point shows it, as every point is within the tolerance of right. One edge's curve on the
    // main cylinder starts 1.73 from its vertex, which its tolerance of 1.732 covers, so the face's boundary in its parameters is
    // open, and the volume integrated from it depends on where it's taken from (unit 15AH). Faces that don't close are a wrong
    // result, which fails where nothing made again closes them (the owner, 14 November 2026); this common, made again with a
    // fuzzy value, came out right and closed, and since decision 2204 the first common is right. The result as made is a fixture
    // (Fixtures/cylinders-open-common-*.brep), so the check is held to it
    // Since decision 2258 the fixture is no longer wrong: the gap is inside the tolerance of the vertex it starts from, 1.732, and
    // closed there, straight in the face's parameters, the common as made is 8e-9 from the geometry's, so the check passes it
    [Fact]
    public void A_common_whose_faces_were_open_inside_a_vertex_is_right_read_through_it_and_now_made_closed()
    {
        Shape cylinder = Fixtures.Named("cylinders-open-common-a"), tool = Fixtures.Named("cylinders-open-common-b");
        Shape made = Fixtures.Named("cylinders-open-common-result");
        Assert.Null(Check(BooleanKind.Intersect, cylinder, tool, made));
        Assert.Equal(1, made.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value / 333333333332.6, 1e-7);
        Shape both = cylinder.Intersect(tool).Value.Shape;
        // The common part from the geometry, 333333333332.6
        Assert.Equal(1, both.IntegrateVolume(new MassOptions { Tolerance = 1e-6 }).Value / 333333333332.6, 1e-6);
    }

    // The corpus's boolean/bopfuse_complex/J6, its fuse's inputs: as OCCT reads the fuse's faces they don't close, 69.1415 about
    // one corner of its box and 69.1626 about the other, and made the other way round and with fuzzy values they still don't
    // (`Unable to orient the shape`), so since unit 15AH's second slice the fuse failed. Its gaps are inside its vertices'
    // tolerances too: read closed there it is 1.8e-7 from its inputs' volumes less their common part, and 1.3e-8 from the two
    // cuts and the common, so it's a success (decision 2258)
    [Fact]
    public void A_fuse_whose_faces_are_open_inside_its_vertices_is_right_read_through_them()
    {
        Shape a = Fixtures.Named("fuse-open-faces-a"), b = Fixtures.Named("fuse-open-faces-b");
        Result<ShapeWithHistory<Shape>> fused = a.Fuse(b);
        Assert.True(fused.IsSuccess);
        Assert.Equal(11, fused.Value.Shape.AllFaces().Length);
        var precise = new MassOptions { Tolerance = 1e-9 };
        double parts = a.Cut(b).Value.Shape.IntegrateVolume(precise).Value + b.Cut(a).Value.Shape.IntegrateVolume(precise).Value + a.Intersect(b).Value.Shape.IntegrateVolume(precise).Value;
        Assert.Equal(1, fused.Value.Shape.IntegrateVolume(precise).Value / parts, 1e-6);
    }

    // The corpus's boolean/gdml_public/A5, its last cut's inputs: a cylinder of radius 2.9 partly inside a solid of revolution
    // (18 of 224 points of a grid inside the tool are inside the object too), and the cut removes nothing, its volume the
    // object's; the tool's face inside the object isn't on the result's boundary. Made again with a fuzzy value of 0.0112 it's the
    // same, which passed the check only as the check was taken at that fuzzy value, ten of it widening the depth; a result made
    // again is now checked at the fuzzy value asked for, so the cut fails, carrying it (unit 15AH)
    [Fact]
    public void A_cut_that_removes_nothing_of_a_tool_partly_inside_fails_carrying_it()
    {
        Shape solid = Fixtures.Named("cone-cut-nothing-a"), tool = Fixtures.Named("cone-cut-nothing-b");
        Result<ShapeWithHistory<Shape>> cut = solid.Cut(tool);
        Assert.False(cut.IsSuccess);
        Assert.Contains(cut.Diagnostics, static d => d.Code == DiagnosticCode.InvalidResult && d.Message.Contains("on the tool's face inside the object, aren't on its boundary", StringComparison.Ordinal));
        Assert.True(cut.TryGetInvalid(out ShapeWithHistory<Shape>? made));
        Assert.Equal(1, made.Shape.IntegrateVolume().Value / solid.IntegrateVolume().Value, 1e-9);
    }

    // A cylinder of the radius, standing on the origin's plane by half its height, and one twice as long across it with its axis at
    // height * radius and offset from the first's, with their common part from the geometry
    private static (Shape Cylinder, Shape Tool, double Common) Crossing(double radius, double offset, double height)
    {
        Shape cylinder = Solid.Cylinder(radius, 2 * radius).Value.Shape.Transformed(Transform3D.Translation(new Vector3D(0, 0, -radius))).Value.Shape;
        var turn = Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitX), Angle.FromRadians(-Math.PI / 2));
        Shape tool = Solid.Cylinder(radius, 4 * radius).Value.Shape.Transformed(turn).Value.Shape
            .Transformed(Transform3D.Translation(new Vector3D(offset, -2 * radius, height * radius))).Value.Shape;
        double z = height * radius, from = Math.Max(-radius, offset - radius), to = Math.Min(radius, offset + radius), middle = (from + to) / 2, half = (to - from) / 2, sum = 0;
        const int steps = 4000;
        for (int i = 0; i < steps; i++)
        {
            double angle = -Math.PI / 2 + Math.PI * (i + 0.5) / steps, x = middle + half * Math.Sin(angle);
            double across = Math.Sqrt(Math.Max(0, radius * radius - x * x)), reach = Math.Sqrt(Math.Max(0, radius * radius - (x - offset) * (x - offset)));
            sum += 2 * across * Math.Max(0, Math.Min(radius, z + reach) - Math.Max(-radius, z - reach)) * half * Math.Cos(angle) * Math.PI / steps;
        }
        return (cylinder, tool, sum);
    }

    // Crossing's cylinders with the tool's axis in the first's end plane and the tool turned the other way about X, as
    // Kerf.Modeling's sweeps of reliability.md turn it: its seam is still at +X, but its face inside the first then ends there
    private static (Shape Cylinder, Shape Tool, double Common) CrossingTurned(double radius, double offset)
    {
        (Shape cylinder, _, double common) = Crossing(radius, offset, 1.0);
        var turn = Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitX), Angle.FromRadians(Math.PI / 2));
        Shape tool = Solid.Cylinder(radius, 4 * radius).Value.Shape.Transformed(turn).Value.Shape
            .Transformed(Transform3D.Translation(new Vector3D(offset, 2 * radius, radius))).Value.Shape;
        return (cylinder, tool, common);
    }
}
