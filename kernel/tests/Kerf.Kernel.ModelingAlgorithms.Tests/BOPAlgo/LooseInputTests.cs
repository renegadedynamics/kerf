// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// What is said of an input or result whose tolerance is loose (decisions 3146 to 3148): an offset whose tolerance grew far past
/// the one asked (<c>offset.tolerance-grown</c>), a Boolean of a solid whose tolerance outweighs its size in the check
/// (<c>boolean.loose-input</c>), and a Boolean's result past a rule that only such an input's tolerance excuses, which fails.
/// A shell offset from a turned Bezier came out 0.83 loose where 1e-4 was asked (decision 3145), and the check passed a common
/// of -71 with its box; the inputs here are loosened by hand, as nothing Kerf makes now is.
/// </summary>
public class LooseInputTests
{
    private static Shape Box(double x, double dx = 10, double dy = 10, double dz = 10) =>
        new MakeBox(new Point3D(x, 0, 0), dx, dy, dz).Shape();

    // A copy of the shape with every edge's and vertex's tolerance raised to the one given
    private static Shape Loosened(Shape shape, double tolerance)
    {
        Shape copy = new Copy(shape).InternalShape();
        var builder = new BrepBuilder();
        foreach (Edge edge in copy.SubShapes<Edge>())
        {
            builder.UpdateEdge(edge, tolerance);
        }
        foreach (Vertex vertex in copy.SubShapes<Vertex>())
        {
            builder.UpdateVertex(vertex, tolerance);
        }
        return copy;
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_Boolean_of_a_loose_input_says_so_checked_or_not(bool checkResult)
    {
        var options = new BooleanOptions { CheckResult = checkResult };
        Result<ShapeWithHistory<Shape>> loose = BooleanOperations.Intersect([Loosened(Box(0), 0.5)], [Box(5)], options);
        Assert.True(loose.IsSuccess, loose.Error?.Message);
        Diagnostic said = Assert.Single(loose.Diagnostics, static d => d.Code == BooleanDiagnostics.LooseInput);
        Assert.False(said.IsError);
        Assert.True(said.TryGetValue("tolerance", out double tolerance));
        Assert.Equal(0.5, tolerance, 12);
        // The cube root of the smallest solid's box, checked or not (one gate for every layer)
        Assert.True(said.TryGetValue("size", out double size));
        Assert.Equal(10, size, 6);

        // Sound inputs, or a tolerance that the check's depth for the size still outweighs, say nothing
        Assert.DoesNotContain(BooleanOperations.Intersect([Box(0)], [Box(5)], options).Diagnostics,
                              static d => d.Code == BooleanDiagnostics.LooseInput);
        Assert.DoesNotContain(BooleanOperations.Intersect([Loosened(Box(0), 5e-4)], [Box(5)], options).Diagnostics,
                              static d => d.Code == BooleanDiagnostics.LooseInput);
    }

    // Tried again with a fuzzy value of 0.02, over a hundredth of the size, which a limit on that value refused for a while (decision 88405)
    [Fact]
    public void A_small_loose_input_is_still_tried_with_ten_times_its_tolerance()
    {
        Shape other = new MakeBox(new Point3D(0, 0.004, 0.5), 0.6, 0.997, 1).Shape();
        Result<ShapeWithHistory<Shape>> common = BooleanOperations.Intersect([Loosened(Box(0, 1, 1, 1), 0.002)], [Loosened(other, 0.002)]);
        Assert.True(common.IsSuccess, common.Error?.Message);
        Assert.Equal(0.6 * 0.5 * 0.998, common.Value.Shape.IntegrateVolume().Value, 0.002);
    }

    // A common larger than its inputs by 40%, past the margin of size (0.1) and past what the loose tolerance reaches (its edges'
    // tubes and vertices' balls, 0.5 loose, 98 of volume): it was passed, and now fails, as only that tolerance could excuse it
    [Fact]
    public void A_rule_broken_past_a_loose_inputs_reach_fails()
    {
        Shape larger = Box(0, 14);
        Diagnostic? loose = BooleanVolumes.Check(BooleanKind.Intersect, [Loosened(Box(0), 0.5)], [Box(0)], larger);
        Assert.NotNull(loose);
        Assert.Equal(DiagnosticCode.InvalidResult, loose.Code);
        Assert.Contains("a common can't be larger than the smaller input", loose.Message, StringComparison.Ordinal);
        Assert.Contains("Only an input's loose tolerance, 0.5, could excuse it", loose.Message, StringComparison.Ordinal);

        // Sound, the same breach failed already, past the margin
        Diagnostic? sound = BooleanVolumes.Check(BooleanKind.Intersect, [Box(0)], [Box(0)], larger);
        Assert.NotNull(sound);
        Assert.Equal(DiagnosticCode.InvalidResult, sound.Code);

        // Within that reach (2% larger, the box 0.2 longer than both inputs) it could be right, and no point of the inputs proves
        // it wrong at a sound input's depth, so it is left to boolean.loose-input
        Assert.Null(BooleanVolumes.Check(BooleanKind.Intersect, [Loosened(Box(0), 0.5)], [Box(0)], Box(0, 10.2)));
        // Within the margin of size, the loose input's result is judged as before: the common of a box with itself
        Assert.Null(BooleanVolumes.Check(BooleanKind.Intersect, [Loosened(Box(0), 0.5)], [Box(0)], Box(0)));
    }

    // A fuzzy value excuses what it was asked to: the same breach within the margin it grows (half the input at most, 500)
    // isn't failed for the loose input
    [Fact]
    public void A_rule_broken_within_the_fuzzy_values_margin_is_not_failed_for_a_loose_input()
    {
        Shape larger = Box(0, 14);
        Assert.Null(BooleanVolumes.Check(BooleanKind.Intersect, [Loosened(Box(0), 0.5)], [Box(0)], larger, fuzzyTolerance: 1));
    }

    // Review 2's block of 100 whose one far corner vertex is loose (as STEP files' often are), with a box of 50 inside it: its
    // tolerance reaches only that vertex's ball, so a common grown on every face past the tool and a fuse missing a cube at the
    // opposite corner, which review 1's reach (the block's area times the tolerance, 3000 at 0.05) excused, said only by
    // boolean.loose-input, fail (decision 3148)
    [Theory]
    [InlineData(0.05, 0.2, 14)]
    [InlineData(0.2, 0.5, 22)]
    public void A_block_with_one_far_vertex_loose_excuses_no_grown_common_or_lost_corner(double tolerance, double grown, double cube)
    {
        Shape block = new MakeBox(new Point3D(-50, -50, -50), 100, 100, 100).Shape();
        Shape loose = new Copy(block).InternalShape();
        var builder = new BrepBuilder();
        Vertex far = loose.AllVertices().Single(v => Kerf.Engine.Topology.Brep.Tool.Pnt(v).DistanceTo(new Point3D(-50, -50, -50)) < 1e-9);
        builder.UpdateVertex(far, tolerance);
        Shape tool = new MakeBox(new Point3D(-25, -25, -25), 50, 50, 50).Shape();

        Shape bigger = new MakeBox(new Point3D(-25 - grown, -25 - grown, -25 - grown), 50 + 2 * grown, 50 + 2 * grown, 50 + 2 * grown).Shape();
        Diagnostic? common = BooleanVolumes.Check(BooleanKind.Intersect, [loose], [tool], bigger);
        Assert.NotNull(common);
        Assert.Equal(DiagnosticCode.InvalidResult, common.Code);

        Shape corner = new MakeBox(new Point3D(50 - cube, 50 - cube, 50 - cube), cube, cube, cube).Shape();
        Shape lost = BooleanOperations.Cut([block], [corner]).Value.Shape;
        Diagnostic? fuse = BooleanVolumes.Check(BooleanKind.Fuse, [loose], [tool], lost);
        Assert.NotNull(fuse);
        Assert.Equal(DiagnosticCode.InvalidResult, fuse.Code);

        // The real Booleans are right, and say the input is loose
        Result<ShapeWithHistory<Shape>> real = BooleanOperations.Intersect([loose], [tool]);
        Assert.True(real.IsSuccess, real.Error?.Message);
        Assert.Contains(real.Diagnostics, static d => d.Code == BooleanDiagnostics.LooseInput);
        Assert.Equal(125000, real.Value.Shape.IntegrateVolume().Value, 1e-3);
    }

    [Fact]
    public void An_offset_whose_tolerance_grew_far_past_the_one_asked_says_so()
    {
        Shape input = Box(0);
        Diagnostic? grown = OffsetOperations.ToleranceGrown(input, Loosened(Box(0, 11, 11, 11), 0.83), 1e-4, "The thick solid");
        Assert.NotNull(grown);
        Assert.Equal(OffsetDiagnostics.ToleranceGrown, grown.Code);
        Assert.False(grown.IsError);
        Assert.True(grown.TryGetValue("largest", out double largest));
        Assert.Equal(0.83, largest, 12);
        Assert.True(grown.TryGetValue("asked", out double asked));
        Assert.Equal(1e-4, asked, 12);
        Assert.StartsWith("The thick solid is made only to a tolerance of 0.83", grown.Message, StringComparison.Ordinal);

        // Up to 100 times the tolerance asked, or an input as loose, it says nothing
        Assert.Null(OffsetOperations.ToleranceGrown(input, Loosened(Box(0, 11, 11, 11), 1e-2), 1e-4, "The thick solid"));
        Assert.Null(OffsetOperations.ToleranceGrown(Loosened(input, 0.01), Loosened(Box(0, 11, 11, 11), 0.83), 1e-4, "The thick solid"));
    }

    // A thick solid as Kerf makes it says nothing: its tolerance is the one asked
    [Fact]
    public void A_thick_solid_made_to_its_tolerance_says_nothing()
    {
        Shape box = Box(0);
        Face top = box.AllFaces().OrderByDescending(static f => f.Measure(Dimension.Area).Value.CenterOfMass.Z).First();
        Result<ShapeWithHistory<Shape>> thick = box.ThickSolid([top], 1, new OffsetOptions { Tolerance = 1e-4 });
        Assert.True(thick.IsSuccess, thick.Error?.Message);
        Assert.DoesNotContain(thick.Diagnostics, static d => d.Code == OffsetDiagnostics.ToleranceGrown);
    }
}
