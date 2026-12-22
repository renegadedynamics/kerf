using Kerf.Booleans;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Tests.Shared;

namespace Kerf.Modeling.Tests;

/// <summary>
/// The modelling layer's Booleans check what comes out of their clean against their inputs' volumes (decision 1860): a wrong
/// result is made again as the kernel's are, the other way round and then with a fuzzy value, and fails, carrying the
/// shape, only if that's wrong too.
/// </summary>
public class BooleanVolumeTests
{
    // OCCT #1629's part less the thread, and what they have in common (decision 2103)
    private const double ThreadCut = 7859.1186, ThreadCommon = 12.5866;

    // With its groove's faces stating OCCT's 1e-7 at up to 1.6e-5 from the true sweep, as a file may carry them: the exact
    // cut is wrong. Stating their fit's error (kernel decision 93202, placeholder) it's right at once (below)
    private static (Shape Part, Shape Tool) Thread() => BooleanIssueShapes.Thread(8.0, 0.7, 1.65, 2.0, 20.0, 15.0, asOcctStatesIt: true);

    // The code, if a warning with it was raised (a DiagnosticCode is a struct: FirstOrDefault gave its default, never null,
    // when none was, so these checks passed whatever was raised)
    private static DiagnosticCode? Raised(WarningLog.Collector warnings, DiagnosticCode code) =>
        warnings.Raised.Any(r => r.Code == code) ? code : null;

    // The check measures against the result's own tolerance, so a clean that raised it could pass a wrong result: a cut of equal
    // cylinders of radius 50000 that removed nothing, wrong by the check, was cleaned into the whole cylinder with a vertex of
    // tolerance 236, which passed, 74% out and a success (kernel decision 2277). Here by hand, as that shape came from a
    // switch nothing now turns on for a first attempt: a "cut" that is the cylinder untouched, with a vertex's tolerance at 1e-4
    // as made, which the check proves wrong, and the same with that tolerance at 5 as cleaned, which it passes
    // The shape with its first vertex's tolerance set, through its text: nothing writes into a made shape
    private static Shape WithVertexTolerance(Shape shape, double tolerance)
    {
        using var written = new MemoryStream();
        Assert.True(Kerf.Exchange.Brep.Write(shape, written).IsSuccess);
        string text = System.Text.Encoding.ASCII.GetString(written.ToArray()).Replace("\r\n", "\n");
        const string vertex = "\nVe\n1e-07\n";
        int at = text.IndexOf(vertex, StringComparison.Ordinal);
        Assert.True(at >= 0);
        text = text[..at] + "\nVe\n" + tolerance.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "\n" + text[(at + vertex.Length)..];
        return Kerf.Exchange.Brep.Read(new MemoryStream(System.Text.Encoding.ASCII.GetBytes(text))).Value;
    }

    private static (Shape Cylinder, Shape Tool) Crossed() =>
        (new Cylinder(5, 10), Placement.At(new Point3D(0, 0, 3)) * (Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(90)) * new Cylinder(2, 20)));

    [Fact]
    public void A_clean_that_raises_a_wrong_results_tolerance_doesnt_make_it_pass()
    {
        (Shape cylinder, Shape tool) = Crossed();
        Shape made = WithVertexTolerance(cylinder, 1e-4), cleaned = WithVertexTolerance(cylinder, 5);

        // What the test stands on. The clean, the cylinder whole with a vertex of 5, passed the check until kernel decision
        // 2944, as its tolerance hid every point; it then couldn't be shown right, and since kernel decision 2822 it is proved
        // wrong, a cut that removed nothing saying the inputs don't overlap, its points inside the tool asked by the inputs'
        // tolerance; the layer's rule of decision 2277 is the second guard
        Assert.NotNull(BooleanVolumes.Check(global::Kerf.Booleans.BooleanKind.Cut, [cylinder], [tool], made, 0));
        Assert.Contains("is wrong", BooleanVolumes.Check(global::Kerf.Booleans.BooleanKind.Cut, [cylinder], [tool], cleaned, 0)?.Message, StringComparison.Ordinal);
        Assert.True(cleaned.Validate().IsValid);

        // The result is wrong whichever is asked, and the Boolean is made again for it
        var history = new ModelHistory([cylinder], [tool]);
        (_, _, Diagnostic? wrong) = ShapeExtensions.Checked(BooleanKind.Cut, [cylinder], [tool], null, cleaned, history, made, history, made: true, proved: false);
        Assert.NotNull(wrong);
        Assert.Equal(DiagnosticCode.InvalidResult, wrong.Code);
    }

    // A result the kernel proved right as made keeps a clean that raises its tolerance only if the volume is the same: here the
    // right cut as made, and for its clean the cylinder untouched with a vertex's tolerance at 5, which the check passed
    [Fact]
    public void A_clean_that_raises_the_tolerance_of_a_result_proved_right_and_changes_its_volume_is_left_out()
    {
        (Shape cylinder, Shape tool) = Crossed();
        Shape made = BooleanOperations.Cut([cylinder], [tool]).Value.Shape, cleaned = WithVertexTolerance(cylinder, 5);
        // Passed by the check until kernel decision 2944, as its tolerance hid every point; either way it's left out
        Assert.NotNull(BooleanVolumes.Check(global::Kerf.Booleans.BooleanKind.Cut, [cylinder], [tool], cleaned, 0));

        var history = new ModelHistory([cylinder], [tool]);
        using var warnings = WarningLog.Open();
        (Shape result, _, Diagnostic? wrong) = ShapeExtensions.Checked(BooleanKind.Cut, [cylinder], [tool], null, cleaned, history, made, history, made: true, proved: true);
        Assert.Null(wrong);
        Assert.True(result.IsSame(made));
        Assert.Single(warnings.Raised);
        // With a code of its own (Swarf's request 14), and still not one for a result's diagnostics
        Assert.Equal(ModelingDiagnostics.NotCleaned, Assert.Single(warnings.Raised).Code);
    }

    [Fact]
    public void A_cut_with_a_solid_inside_out_is_made_again_with_a_fuzzy_value()
    {
        (Shape part, Shape tool) = Thread();
        using var warnings = WarningLog.Open();
        Shape cut = part.Cut(tool);
        Assert.Equal(ThreadCut, Assert.Single(cut.Solids()).Volume, 3);
        Assert.NotNull(Raised(warnings, BooleanDiagnostics.RetriedWithFuzzyTolerance));
    }

    [Fact]
    public void An_empty_common_inside_the_faces_is_made_again_with_a_fuzzy_value()
    {
        (Shape part, Shape tool) = Thread();
        using var warnings = WarningLog.Open();
        Assert.Equal(ThreadCommon, part.Intersect(tool).Sum(s => s.Volume), 3);
        Assert.NotNull(Raised(warnings, BooleanDiagnostics.RetriedWithFuzzyTolerance));
    }

    [Fact]
    public void The_operators_and_the_algebra_make_the_thread_right()
    {
        (Shape part, Shape tool) = Thread();
        var block = new Part(part);
        Assert.Equal(ThreadCut, (block - tool).Volume, 3);
        Assert.Equal(ThreadCommon, (block & tool).Volume, 3);

        // The Results carry the warning in their Diagnostics
        Result<Part> subtracted = block.Subtract(tool), common = block.Intersect(tool);
        Assert.Equal(ThreadCut, subtracted.Value.Volume, 3);
        Assert.Equal(ThreadCommon, common.Value.Volume, 3);
        Assert.Contains(subtracted.Diagnostics, d => d.Code == BooleanDiagnostics.RetriedWithFuzzyTolerance);
        Assert.Contains(common.Diagnostics, d => d.Code == BooleanDiagnostics.RetriedWithFuzzyTolerance);
    }

    [Fact]
    public void An_empty_common_of_shapes_that_overlap_is_made_the_other_way_round()
    {
        // OCCT #1643
        (Shape body, Shape lip) = BooleanIssueShapes.Lofts();
        using var warnings = WarningLog.Open();
        Shape common = ShapeExtensions.BoolOp([body], [lip], BooleanKind.Common);
        Assert.True(common.Volume > 0.5 * Math.Min(body.Volume, lip.Volume));
        Assert.NotNull(Raised(warnings, BooleanDiagnostics.RetriedWithInputsSwapped));
    }

    [Fact]
    public void The_thread_stating_its_fit_error_is_cut_right_at_once()
    {
        // The groove's swept faces state their fit's error, 1.2e-5 to 1.6e-5 (kernel decision 93202, placeholder): the
        // first attempt is right, the volumes those the retry gave with the faces stating 1e-7
        (Shape part, Shape tool) = BooleanIssueShapes.Thread(8.0, 0.7, 1.65, 2.0, 20.0, 15.0);
        var block = new Part(part);
        Result<Part> subtracted = block.Subtract(tool), common = block.Intersect(tool);
        Assert.Equal(ThreadCut, subtracted.Value.Volume, 3);
        Assert.Equal(ThreadCommon, common.Value.Volume, 3);
        Assert.Equal(part.Volume, subtracted.Value.Volume + common.Value.Volume, 3);
        Assert.DoesNotContain(subtracted.Diagnostics, d => d.Code == BooleanDiagnostics.RetriedWithFuzzyTolerance);
        Assert.DoesNotContain(common.Diagnostics, d => d.Code == BooleanDiagnostics.RetriedWithFuzzyTolerance);
    }

    [Fact]
    public void A_good_Boolean_raises_no_warning_of_a_second_attempt()
    {
        (Shape part, Shape tool) = BooleanIssueShapes.Thread(7.5, 0.7, 1.65, 2.0, 20.0, 15.0);
        using var warnings = WarningLog.Open();
        Assert.True(part.Cut(tool).Volume < part.Volume);
        Assert.Empty(warnings.Raised);
    }

    [Fact]
    public void Good_Booleans_pass_at_the_rules_edges()
    {
        var box = global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape;
        var inside = global::Kerf.Construction.Primitives.Box(2, 2, 2).Value.Shape;
        var apart = global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape.Moved(Placement.At(new Point3D(100, 0, 0)));
        Assert.Equal(8, box.Intersect((Shape)inside).Sum(s => s.Volume), 6);
        Assert.Equal(1000, box.Cut(apart).Volume, 6);
        Assert.Equal(2000, box.Fuse(apart).Volume, 6);
    }

    [Fact]
    public void Faces_have_no_rule()
    {
        var a = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var b = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-5 * 0.5, 5 * 0.5), new Interval(-5 * 0.5, 5 * 0.5)), checkResult: true).Value;
        Assert.Equal(75, a.Cut(b).Area, 6);
    }

    // OCCT #1766 (kernel decisions 2952 and 2820): spheres of radius 100, 1e-3, 1e-4 and 1e-5 apart along x, whose crossing
    // passes within 5e-4 of both poles. The subtraction succeeded empty, where 31.416 should be left, and then failed loudly; the
    // common was right only to a tolerance grown 5000 times. Each is now made with the spheres turned, their poles away from the
    // crossing, right to the crescent's closed form, with the inputs' tolerance
    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void Near_coincident_spheres_subtract_and_keep_their_common_right(double d)
    {
        var a = new Part(new Sphere(100));
        var b = new Part(Placement.Translation(d, 0, 0) * new Sphere(100));
        double cut = Math.PI * 1e4 * d - Math.PI * d * d * d / 12, whole = 4.0 / 3 * Math.PI * 1e6;

        Result<Part> subtracted = a.Subtract(b);
        Assert.True(subtracted.IsSuccess, subtracted.Error?.Message);
        Assert.Equal(cut, subtracted.Value.Volume, 1e-5 * cut);
        Assert.Contains(subtracted.Diagnostics, w => w.Code == BooleanDiagnostics.RetriedWithSpheresTurned && !w.IsError);

        Result<Part> common = a.Intersect(b);
        Assert.True(common.IsSuccess, common.Error?.Message);
        Assert.Equal(whole - cut, common.Value.Volume, 1e-5 * cut);
        Result<Part> added = a.Add(b);
        Assert.True(added.IsSuccess, added.Error?.Message);
        Assert.Equal(whole + cut, added.Value.Volume, 1e-5 * cut);
        // Their tolerance no longer grows 5000 times, and nothing says it did (kernel decision 2955)
        foreach (Result<Part> made in new[] { subtracted, common, added })
        {
            Assert.DoesNotContain(made.Diagnostics, w => w.Code == BooleanDiagnostics.ToleranceGrown);
        }
        Assert.DoesNotContain(a.Subtract(new Part(Placement.Translation(50, 0, 0) * new Sphere(10))).Diagnostics, w => w.Code == BooleanDiagnostics.RetriedWithSpheresTurned);
    }

    // Kernel decision 3022 (the owner's perf decision 5): a subtraction whose first result's faces had gaps inside a vertex's
    // tolerance, which the kernel made again with its crossings held apart, says so; equal cylinders of radius 500, the tool's
    // axis 1e-10 past the other's in its end plane (kernel decision 2257's family)
    [Fact]
    public void A_subtraction_made_again_to_close_its_faces_says_so()
    {
        var cylinder = new Part(Kerf.Construction.Primitives.Cylinder(500, 1000).Value.Shape.Moved(new Placement(Transform3D.Translation(new Vector3D(0, 0, -500)))));
        var turn = Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitX), Math.PI / 2);
        var tool = new Part(Kerf.Construction.Primitives.Cylinder(500, 2000).Value.Shape
            .Moved(new Placement(Transform3D.Translation(new Vector3D(1e-10, 1000, 500)) * turn)));
        Result<Part> subtracted = cylinder.Subtract(tool);
        Assert.True(subtracted.IsSuccess, subtracted.Error?.Message);
        Assert.Contains(subtracted.Diagnostics, w => w.Code == BooleanDiagnostics.MadeAgainClosed && !w.IsError);
        Assert.DoesNotContain(new Part(new Box(10, 10, 10)).Subtract(new Part(new Cylinder(2, 20))).Diagnostics, w => w.Code == BooleanDiagnostics.MadeAgainClosed);
    }

    // Kernel decision 3088: the warning says by its value `exact` whether the result was made again and closed, as sure as a
    // Boolean never made again (radius 500, 1e-10 past), or the first result stands with its gaps (radius 5000, 1e-12 past)
    [Theory]
    [InlineData(500, 1e-10, 1)]
    [InlineData(5000, 1e-12, 0)]
    public void A_subtraction_made_again_to_close_its_faces_says_whether_exact(double radius, double offset, double exact)
    {
        var cylinder = new Part(Kerf.Construction.Primitives.Cylinder(radius, 2 * radius).Value.Shape.Moved(new Placement(Transform3D.Translation(new Vector3D(0, 0, -radius)))));
        var turn = Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitX), Math.PI / 2);
        var tool = new Part(Kerf.Construction.Primitives.Cylinder(radius, 4 * radius).Value.Shape
            .Moved(new Placement(Transform3D.Translation(new Vector3D(offset, 2 * radius, radius)) * turn)));
        Result<Part> subtracted = cylinder.Subtract(tool);
        Assert.True(subtracted.IsSuccess, subtracted.Error?.Message);
        Diagnostic said = Assert.Single(subtracted.Diagnostics, w => w.Code == BooleanDiagnostics.MadeAgainClosed);
        Assert.True(said.TryGetValue("exact", out double saidExact));
        Assert.Equal(exact, saidExact);
        // Decisions 3371 and 3373: an info where exact, carried on the part as a warning is; where the first stands, its
        // gaps aren't vouched for (gaps-left-within-tolerance 0), so a warning
        Assert.Equal(exact == 1 ? Severity.Info : Severity.Warning, said.Severity);
        Assert.True(said.TryGetValue("gaps-left-within-tolerance", out double within));
        Assert.Equal(0, within);
        Assert.Contains(said, subtracted.Value.Warnings);
        Assert.True(said.TryGetValue("gaps", out double gaps) && gaps > 0);
        Assert.True(said.TryGetValue("input-gaps", out double inputGaps) && inputGaps == 0);
        Assert.True(said.TryGetValue("gaps-left", out double gapsLeft));
        Assert.Equal(exact == 1 ? 0 : gaps, gapsLeft);
        double expected = Math.PI * radius * radius * 2 * radius - 8.0 / 3 * radius * radius * radius;
        Assert.Equal(expected, subtracted.Value.Volume, 1e-8 * expected);
    }

    private static Part Issue(string name)
    {
        using Stream stream = typeof(BooleanVolumeTests).Assembly.GetManifestResourceStream("Topology.Issues." + name)!;
        return new Part(Importers.ImportBrep(stream).Value);
    }

    // A rowing sensor's smooth jacket (a loft through 28 periodic splines, 4 faces) less its core (a 4-face "pebble"), both read
    // from BREP as the model wrote them: the performance repros' finding 6 (7 December 2026). At 20cff4121 the cut took 42 s and
    // failed, its result check finding "the point (121, -9.4747623, 28.802053) and others, on the tool's face inside the
    // object, aren't on its boundary". Bisection puts the fix at a7e1a7f66, kernel decision 2941: the classifier proves its
    // ray's crossings with B-spline faces, where its intersector had missed one. The result is two solids, the jacket and a
    // sliver of 9.1; its volume is the jacket's less their common part, and agrees with its own mesh at a deflection of 0.001
    // (2.18 million triangles, 162176.659) within that deflection times its area (22975.3)
    [Fact]
    public void A_lofted_jacket_less_its_core_read_from_brep_is_right()
    {
        Part jacket = Issue("front-loft.brep"), core = Issue("pebble.brep");
        Result<Part> cut = jacket.Subtract(core);
        Assert.True(cut.IsSuccess, cut.Error?.Message);
        Assert.DoesNotContain(cut.Diagnostics, static d => d.IsError);
        Part result = cut.Value;
        Assert.True(result.IsValid);
        Assert.Equal(10, result.Faces().Count);
        double[] solids = [.. result.Solids().Select(static s => s.Volume).Order()];
        Assert.Equal(2, solids.Length);
        Assert.Equal(9.118, solids[0], 0.01);
        Assert.Equal(162169.857, solids[1], 0.01);

        const double meshVolume = 162176.659, area = 22975.3, deflection = 0.001;
        Assert.InRange(result.Volume, meshVolume - (area * deflection), meshVolume + (area * deflection));
        Result<Part> common = jacket.Intersect(core);
        Assert.True(common.IsSuccess, common.Error?.Message);
        Assert.Equal(jacket.Volume - common.Value.Volume, result.Volume, 1e-6 * result.Volume);
    }
}
