namespace Kerf.Modeling.Tests.Operations;

using Kerf.Construction;
using Kerf.Modeling;
using Xunit.Abstractions;

/// <summary>
/// The tolerance policy (decisions 97801 to 97809): the size rule and which term wins, the ambient scope and its precedence
/// below a tolerance given, the stating of what was applied, and the defaults per operation type, both sides of each.
/// </summary>
public class TolerancePolicyTests(ITestOutputHelper output)
{
    private static readonly ToleranceRule Fit = new(1e-5, 1e-7, 1e-6);

    // ---- The rule ----

    [Fact]
    public void The_rule_takes_the_smaller_of_the_part_and_feature_terms_never_below_the_floors()
    {
        // A 100 mm part: the part term, 1e-5, whatever the feature over 1 mm
        Assert.Equal(ToleranceTerm.Part, Fit.Apply(2, 100).Term);
        Assert.Equal(1e-5, Fit.Apply(2, 100).Value, 1e-18);
        Assert.Equal(ToleranceTerm.Part, Fit.Apply(50, 100).Term);
        // A feature under a hundredth of the part tightens it
        Assert.Equal(ToleranceTerm.Feature, Fit.Apply(0.5, 100).Term);
        Assert.Equal(5e-6, Fit.Apply(0.5, 100).Value, 1e-20);
        // No part: the feature alone
        Assert.Equal(ToleranceTerm.Feature, Fit.Apply(20).Term);
        Assert.Equal(2e-4, Fit.Apply(20).Value, 1e-18);
        // Small: the floor
        Assert.Equal(new AppliedTolerance(1e-6, ToleranceTerm.Floor), Fit.Apply(0.01, 1));
        // Far from the origin: 50 ε of the largest coordinate, past the part term
        var far = Fit.Apply(1, 10, 1e10);
        Assert.Equal(ToleranceTerm.NumericFloor, far.Term);
        Assert.Equal(ToleranceRule.NumericFactor * 1e10, far.Value, 1e-20);
        // A size that isn't one leaves its term out; with none, the floor
        Assert.Equal(new AppliedTolerance(1e-6, ToleranceTerm.Floor), Fit.Apply(double.NaN, double.PositiveInfinity));
        Assert.Equal(new AppliedTolerance(1e-6, ToleranceTerm.Floor), Fit.Apply(0, -1));
        // No ceiling: a 10 m part's
        Assert.Equal(1e-3, Fit.Apply(1e4, 1e4).Value, 1e-18);
    }

    [Fact]
    public void A_rule_is_refused_a_factor_or_floor_that_isnt_positive_and_finite()
    {
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ToleranceRule(0, 1e-7, 1e-6));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ToleranceRule(1e-5, double.NaN, 1e-6));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Fit with { Floor = double.PositiveInfinity });
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => ModelingTolerances.Default with { WarningThreshold = 0 });
        Assert.ThrowsAny<ArgumentNullException>(() => ModelingTolerances.Default with { Fillet = null! });
    }

    [Fact]
    public void An_applied_tolerance_reads_back_from_its_diagnostic()
    {
        var info = Diagnostic.Info(ModelingDiagnostics.ToleranceApplied, "x").WithValue("tolerance", 2e-6).WithValue("term", (int)ToleranceTerm.Part);
        Assert.Equal(new AppliedTolerance(2e-6, ToleranceTerm.Part), AppliedTolerance.From(info));
        Assert.Null(AppliedTolerance.From(Diagnostic.Info(ModelingDiagnostics.ToleranceApplied, "x")));
        Assert.Null(AppliedTolerance.From(info.WithValue("term", 99)));
        Assert.Equal("1E-05 mm (the part term)", new AppliedTolerance(1e-5, ToleranceTerm.Part).ToString());
    }

    // ---- The scope ----

    [Fact]
    public async Task The_scope_is_in_force_until_disposed_nests_and_flows_into_tasks_but_not_to_other_callers()
    {
        Assert.Same(ModelingTolerances.Default, ModelingTolerances.Current);
        var loose = ModelingTolerances.Default with { Patch = new ToleranceRule(1e-4, 1e-6, 1e-5) };
        var looser = loose with { WarningThreshold = 1 };
        using var started = new ManualResetEventSlim();
        using var checkedOther = new ManualResetEventSlim();
        ModelingTolerances? seenOther = null;
        var other = Task.Run(() =>
        {
            started.Wait();
            seenOther = ModelingTolerances.Current;
            checkedOther.Set();
        });
        using (ModelingTolerances.Use(loose))
        {
            Assert.Same(loose, ModelingTolerances.Current);
            started.Set();
            checkedOther.Wait();
            Assert.Same(ModelingTolerances.Default, seenOther);
            Assert.Same(loose, await Task.Run(() => ModelingTolerances.Current));
            using (ModelingTolerances.Use(looser))
                Assert.Same(looser, ModelingTolerances.Current);
            Assert.Same(loose, ModelingTolerances.Current);
        }
        await other;
        Assert.Same(ModelingTolerances.Default, ModelingTolerances.Current);
    }

    // ---- Patch, network, curves (decision 97804) ----

    private static Edge Line(double x0, double y0, double x1, double y1) => ShapeFactory.Line(new Point3D(x0, y0, 0), new Point3D(x1, y1, 0)).Value;

    private static IShape[] Square(double s) => [Line(0, 0, s, 0), Line(s, 0, s, s), Line(s, s, 0, s), Line(0, s, 0, 0)];

    [Fact]
    public void A_patch_by_default_is_held_to_1e5_of_its_loop_with_no_ceiling_a_given_tolerance_wins_and_the_scope_over_the_default()
    {
        var plain = Patch.Make(Square(20)).Value;
        // 1e-5 of the diagonal (20√2), where before 0.13 it was capped at 1e-4
        Assert.Equal(ToleranceTerm.Feature, plain.Report.AppliedTolerance.Term);
        Assert.Equal(1e-5 * 20 * Math.Sqrt(2), plain.Report.AppliedTolerance.Value, 1e-12);
        // A tiny loop: the floor, where before it asked 1e-7 and less
        var tiny = Patch.Make(Square(0.01)).Value;
        Assert.Equal(new AppliedTolerance(1e-6, ToleranceTerm.Floor), tiny.Report.AppliedTolerance);
        using (ModelingTolerances.Use(ModelingTolerances.Default with { Patch = new ToleranceRule(1e-6, 1e-8, 1e-7) }))
        {
            var scoped = Patch.Make(Square(20)).Value;
            Assert.Equal(1e-6 * 20 * Math.Sqrt(2), scoped.Report.AppliedTolerance.Value, 1e-13);
            var given = Patch.Make(Square(20), new PatchOptions { Tolerance = 3e-4 }).Value;
            Assert.Equal(new AppliedTolerance(3e-4, ToleranceTerm.Given), given.Report.AppliedTolerance);
        }
    }

    [Theory]
    [InlineData(200.0)]
    [InlineData(2000.0)]
    public void A_large_default_the_result_didnt_need_is_not_warned_of_and_a_large_given_one_never(double side)
    {
        // 200 mm across: 2.8e-3 mm applied, over the 1e-3 threshold; but a plane, its deviation measured tiny: nothing to
        // say (the owner's ruling of 21 Dec, decision 99101; before, every patch over about 100 mm was warned of)
        var large = Patch.Make(Square(side));
        Assert.True(large.IsSuccess);
        var report = large.Value.Report;
        output.WriteLine($"{side} mm: applied {report.AppliedTolerance}, deviation {report.Deviation}");
        Assert.Equal(ToleranceTerm.Feature, report.AppliedTolerance.Term);
        Assert.True(report.AppliedTolerance.Value > 1e-3);
        Assert.True(report.Deviation.Basis <= FigureBasis.Measured && report.Deviation.Value < 1e-6);
        Assert.DoesNotContain(large.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceLarge);
        // A tolerance given is the caller's, never warned of
        var given = Patch.Make(Square(side), new PatchOptions { Tolerance = 0.05 });
        Assert.DoesNotContain(given.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceLarge);
    }

    [Fact]
    public void A_large_default_is_judged_by_how_sure_the_figure_reached_is()
    {
        // Decision 99101: a figure measured densely or surer shows the result held within the threshold; one found by a
        // coarser search (at least), an estimate, none, or an unmeasured one can't, so the default is warned of as before
        var large = new AppliedTolerance(2e-3, ToleranceTerm.Feature);
        Assert.False(ToleranceSizes.Large(large, new Figure(1e-6, FigureBasis.Measured), 1e-3));
        Assert.False(ToleranceSizes.Large(large, new Figure(1e-6, FigureBasis.Exact), 1e-3));
        Assert.False(ToleranceSizes.Large(large, new Figure(1e-3, FigureBasis.Measured), 1e-3));
        Assert.True(ToleranceSizes.Large(large, new Figure(1.5e-3, FigureBasis.Measured), 1e-3));
        Assert.True(ToleranceSizes.Large(large, new Figure(1e-6, FigureBasis.AtLeast), 1e-3));
        Assert.True(ToleranceSizes.Large(large, new Figure(1e-6, FigureBasis.Estimate), 1e-3));
        Assert.True(ToleranceSizes.Large(large, new Figure(double.PositiveInfinity, FigureBasis.Measured), 1e-3));
        Assert.True(ToleranceSizes.Large(large, default(Figure), 1e-3));
        Assert.True(ToleranceSizes.Large(large, null, 1e-3));
        // Never a given one, nor one within the threshold, whatever the figure
        Assert.False(ToleranceSizes.Large(AppliedTolerance.Given(2e-3), new Figure(1, FigureBasis.Measured), 1e-3));
        Assert.False(ToleranceSizes.Large(new AppliedTolerance(1e-3, ToleranceTerm.Feature), null, 1e-3));
        // The threshold is a setting
        using (ModelingTolerances.Use(ModelingTolerances.Default with { WarningThreshold = 0.1 }))
            Assert.DoesNotContain(SectionCurve.Make(new Sphere(100).Faces()[0], (Placement.Translation(30, 0, 0) * new Cylinder(40, 300)).Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder).Single(),
                                                     new SectionCurveOptions { Near = new Point3D(70, 0, 70) }).Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceLarge);
    }

    [Fact]
    public void A_section_asked_tighter_than_it_reaches_is_given_with_a_warning_within_the_default_and_refused_past_it()
    {
        var sphere = new Sphere(10).Faces()[0];
        var cylinder = (Placement.Translation(3, 0, 0) * new Cylinder(4, 30)).Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder).Single();
        var options = new SectionCurveOptions { Near = new Point3D(7, 0, 7), Tolerance = 1e-12 };
        var made = SectionCurve.Make(sphere, cylinder, options);
        Assert.True(made.IsSuccess, string.Join(", ", made.Diagnostics.Select(d => d.Code)));
        output.WriteLine($"deviation {made.Value.Report.Deviation.Value:G3}, exact {made.Value.Report.Exact}");
        Assert.True(made.Value.Report.Deviation.Value > 1e-12, "the case doesn't reach past 1e-12; pick another");
        var unmet = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.CurveToleranceUnmet);
        Assert.True(unmet.TryGetValue("default", out double byDefault) && made.Value.Report.Deviation.Value <= byDefault);
        // Asked within what it reaches: no warning
        Assert.DoesNotContain(SectionCurve.Make(sphere, cylinder, options with { Tolerance = null }).Diagnostics, d => d.Code == ModelingDiagnostics.CurveToleranceUnmet);
        // A default tighter than it reaches too: refused, as before
        using (ModelingTolerances.Use(ModelingTolerances.Default with { Curve = new ToleranceRule(1e-15, 1e-15, 1e-14) }))
        {
            var refused = SectionCurve.Make(sphere, cylinder, options);
            Assert.False(refused.IsSuccess);
            Assert.Equal(ModelingDiagnostics.CurveInexact, refused.Error!.Code);
        }
    }

    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-2)]
    public void A_section_given_a_tolerance_on_faces_over_100_mm_raises_no_tolerance_large(double given)
    {
        // The review of TOL, F1: the section compared the tolerance given with the rule's default, and computing that
        // default stated it, raising "was given no tolerance" where one was given (decision 97803: a given one isn't warned of)
        var sphere = new Sphere(100).Faces()[0];
        var cylinder = (Placement.Translation(30, 0, 0) * new Cylinder(40, 300)).Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder).Single();
        var made = SectionCurve.Make(sphere, cylinder, new SectionCurveOptions { Near = new Point3D(70, 0, 70), Tolerance = given });
        Assert.True(made.IsSuccess, string.Join(", ", made.Diagnostics.Select(d => d.Code)));
        Assert.Equal(AppliedTolerance.Given(given), made.Value.Report.AppliedTolerance);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceLarge || d.Code == ModelingDiagnostics.ToleranceApplied);
        // ...and by default it is warned of: the faces' box is over 100 mm, the default past 1e-3, and a section's deviation
        // is at least what it found (128 points a piece, the largest eight refined), which can't show it held closer
        // (decision 99101)
        var byDefault = SectionCurve.Make(sphere, cylinder, new SectionCurveOptions { Near = new Point3D(70, 0, 70) });
        Assert.Equal(FigureBasis.AtLeast, byDefault.Value.Report.Deviation.Basis);
        var warning = Assert.Single(byDefault.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceLarge);
        output.WriteLine(warning.Message);
        Assert.Equal(byDefault.Value.Report.AppliedTolerance, AppliedTolerance.From(warning));
        Assert.True(warning.TryGetValue("threshold", out double threshold) && threshold == 1e-3);
        Assert.True(warning.TryGetValue("deviation", out double said) && said == byDefault.Value.Report.Deviation.Value);
        Assert.Contains("at least", warning.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_sweep_of_nothing_states_a_real_tolerance()
    {
        Assert.Equal(new AppliedTolerance(1e-6, ToleranceTerm.Floor), SweepChecks.Nothing(ModelSweepOptions.Default).AppliedTolerance);
        Assert.Equal(AppliedTolerance.Given(1e-3), SweepChecks.Nothing(new ModelSweepOptions { Tolerance = 1e-3 }).AppliedTolerance);
    }

    // ---- Fillet, offsets (decision 97805) ----

    [Fact]
    public void A_fillets_default_is_stated_by_an_info_a_given_one_is_not()
    {
        var box = new Box(10, 10, 10);
        var edge = box.Edges().GroupBy(Axis3D.ZAxis).Last();
        var made = Kerf.Modeling.Operations.Fillet(box, edge, 1);
        Assert.True(made.IsSuccess);
        var info = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceApplied);
        Assert.Equal(Severity.Info, info.Severity);
        // A 10 mm box: its diagonal 17.3, the part term 1.7e-6 under the radius's 1e-5
        var applied = AppliedTolerance.From(info)!.Value;
        Assert.Equal(ToleranceTerm.Part, applied.Term);
        Assert.Equal(1e-7 * 10 * Math.Sqrt(3), applied.Value, 1e-12);
        var given = Kerf.Modeling.Operations.Fillet(box, edge, 1, new ModelFilletOptions { Tolerance = 1e-5 });
        Assert.DoesNotContain(given.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceApplied);
    }

    [Fact]
    public void A_chamfers_guide_is_held_to_the_chamfer_rule_stated_and_a_given_one_isnt()
    {
        // Decision 97810: the edges' box under 100 mm keeps the floor, 1e-7; past it 1e-9 of the edges' size
        var box = new Box(10, 10, 10);
        var made = Kerf.Modeling.Operations.Chamfer(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 1);
        Assert.True(made.IsSuccess);
        Assert.Equal(new AppliedTolerance(1e-7, ToleranceTerm.Floor),
                     AppliedTolerance.From(Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceApplied)));
        var large = new Box(1000, 1000, 1000);
        var top = large.Edges().GroupBy(Axis3D.ZAxis).Last();
        var big = Kerf.Modeling.Operations.Chamfer(large, top, 10);
        var applied = AppliedTolerance.From(Assert.Single(big.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceApplied))!.Value;
        Assert.Equal(ToleranceTerm.Feature, applied.Term);
        Assert.Equal(1e-9 * 1000 * Math.Sqrt(2), applied.Value, 1e-12);
        var given = Kerf.Modeling.Operations.Chamfer(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 1, new Kerf.Fillets.ChamferOptions { Tolerance = 1e-6 });
        Assert.DoesNotContain(given.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceApplied);
        Assert.Equal(made.Value.Volume, given.Value.Volume);
    }

    [Fact]
    public void A_hollow_by_default_takes_the_offset_rule_and_a_given_tolerance_reaches_its_edges()
    {
        var box = new Box(20, 20, 20);
        var top = box.Faces().GroupBy(Axis3D.ZAxis).Last();
        var made = Kerf.Modeling.Operations.Hollow(box, -1, new ModelOffsetOptions { Openings = [.. top] });
        Assert.True(made.IsSuccess, string.Join(", ", made.Diagnostics.Select(d => d.Code)));
        var applied = AppliedTolerance.From(Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceApplied))!.Value;
        // Thickness 1: the feature term 1e-5; the part 34.6: 3.5e-6, smaller
        Assert.Equal(ToleranceTerm.Part, applied.Term);
        Assert.Equal(1e-7 * 20 * Math.Sqrt(3), applied.Value, 1e-12);
        Assert.Equal(400 * 20 - 18 * 18 * 19, made.Value.Volume, 1e-6);
        var given = Kerf.Modeling.Operations.Hollow(box, -1, new ModelOffsetOptions { Openings = [.. top], Tolerance = 1e-4 });
        Assert.True(given.IsSuccess);
        Assert.DoesNotContain(given.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceApplied);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ModelOffsetOptions { Tolerance = 0 });
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ModelThickenOptions { Tolerance = double.NaN });
    }

    // ---- Queries (decision 97807) ----

    [Fact]
    public void Queries_by_default_reach_1e6_under_a_metre_and_1e9_of_the_size_beyond()
    {
        var small = new Box(10, 10, 10);
        // 100 mm² faces: matched within 1e-6, missed at 2e-6
        Assert.Equal(6, small.Faces().WithValue(ShapeKey.Area, 100 + 9e-7).Count);
        Assert.Empty(small.Faces().WithValue(ShapeKey.Area, 100 + 2e-6));
        // 1e8 mm² faces (10 m square): within 1e-9 of the area, 0.1
        var large = new Box(1e4, 1e4, 1e4);
        Assert.Equal(6, large.Faces().WithValue(ShapeKey.Area, 1e8 + 0.09).Count);
        Assert.Empty(large.Faces().WithValue(ShapeKey.Area, 1e8 + 0.2));
        // A given tolerance is used as given
        Assert.Empty(large.Faces().WithValue(ShapeKey.Area, 1e8 + 0.09, 1e-6));
        // Boxes: touching within the rule's reach of their size
        var a = new BoundingBox(new Point3D(0, 0, 0), new Point3D(1e4, 1e4, 1e4));
        var b = new BoundingBox(new Point3D(1e4 + 5e-6, 0, 0), new Point3D(2e4, 1e4, 1e4));
        Assert.True(a.Touches(b));
        Assert.False(a.Touches(b, 1e-6));
    }

    [Fact]
    public void The_remaining_queries_by_default_follow_the_query_rule_and_a_given_tolerance_wins()
    {
        // Decision 97807 as lane TOL2 extended it (the review's F7). IsNear: 1e-5 within 10 m of the origin, 1e-9 of the
        // largest coordinate beyond
        Assert.True(new Point3D(1, 2, 3).IsNear(new Point3D(1 + 9e-6, 2, 3)));
        Assert.False(new Point3D(1, 2, 3).IsNear(new Point3D(1 + 2e-5, 2, 3)));
        var far = new Point3D(1e8, 0, 0);
        Assert.True(far.IsNear(new Point3D(1e8 + 0.09, 0, 0)));
        Assert.False(far.IsNear(new Point3D(1e8 + 0.2, 0, 0)));
        var axis = new Axis3D(far, Direction3D.UnitZ);
        Assert.True(axis.IsNear(new Axis3D(new Point3D(1e8 + 0.09, 0, 0), Direction3D.UnitZ)));
        Assert.False(axis.IsNear(new Axis3D(new Point3D(1e8 + 0.09, 0, 0), Direction3D.UnitZ), 1e-5));
        // Frame3D.Contains: 1e-6 under 1 m, 1e-9 of the distance beyond
        var frame = Frame3D.XY;
        Assert.True(frame.Contains(new Point3D(10, 0, 9e-7)));
        Assert.False(frame.Contains(new Point3D(10, 0, 2e-6)));
        Assert.True(frame.Contains(new Point3D(1e7, 0, 9e-3)));
        Assert.False(frame.Contains(new Point3D(1e7, 0, 9e-3), 1e-6));
        // IsGeometricallyEqual: two lines 1e4 long whose ends are 5e-6 apart are equal by the rule (1.4e-5), not at 1e-6
        Edge Line(double dy) => (Edge)new Line(new Point3D(0, dy, 0), new Point3D(1e4, dy, 0)).Edges()[0];
        Assert.True(Line(0).IsGeometricallyEqual(Line(5e-6)));
        Assert.False(Line(0).IsGeometricallyEqual(Line(5e-6), 1e-6));
        Assert.False(Line(0).IsGeometricallyEqual(Line(1e-4)));
    }

    [Fact]
    public void Connect_edges_by_default_joins_ends_within_the_query_rule()
    {
        Edge[] apart(double gap) => [Line(0, 0, 10, 0), Line(10 + gap, 0, 10 + gap, 10)];
        Assert.Single(Kerf.Modeling.Operations.ConnectEdges(apart(5e-7)).Value);
        Assert.Equal(2, Kerf.Modeling.Operations.ConnectEdges(apart(5e-6)).Value.Count);
        Assert.Equal(2, Kerf.Modeling.Operations.ConnectEdges(apart(5e-7), 1e-9).Value.Count);
    }

    // ---- Export, search (decision 97808) ----

    [Fact]
    public void Export_deflection_is_0_01_up_to_a_metre_and_1e5_of_the_diagonal_beyond()
    {
        Assert.Equal(0.01, ExportTolerances.Deflection(new Box(100, 100, 100)));
        // The kernel's box, not optimal, a hair larger than the box itself
        Assert.Equal(1e-5 * 1e4 * Math.Sqrt(3), ExportTolerances.Deflection(new Box(1e4, 1e4, 1e4)), 1e-9);
    }

    [Theory]
    [InlineData(3.14159)]
    [InlineData(0.0314159)]
    [InlineData(314.159)]
    public void Find_maximum_searches_to_a_share_of_the_size_found(double limit)
    {
        // The search itself, with no bound: what works is up to the limit; the window as for a part 100 times the limit
        var found = Shape3DExtensions.Largest(null, x => x <= limit, 200 * limit, null, null, ModelingDiagnostics.FilletFailed, "radius");
        Assert.True(found.IsSuccess);
        output.WriteLine($"limit {limit}: found {found.Value:R}");
        Assert.True(found.Value <= limit && limit - found.Value <= 1e-3 * limit, $"{found.Value}");
        // A precision given is used as before
        var coarse = Shape3DExtensions.Largest(null, x => x <= limit, 200 * limit, 0.1 * limit, 10, ModelingDiagnostics.FilletFailed, "radius");
        Assert.True(coarse.Value <= limit && limit - coarse.Value <= 0.1 * limit);
    }
}
