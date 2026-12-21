// Shape assurance (decision 98601): the class each family reads as made, weakest wins, the tolerances and checks stated,
// the assurance a call requires (refused below it, both sides), and Verify (upgrades it settles, a planted understatement
// found loudly, cached, cancellable).
using Kerf.Construction;
using Kerf.Measurement;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

public class ShapeAssuranceTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;

    private static IShape[] Shapes(IEnumerable<Edge> edges) => [.. edges.Select(e => (IShape)e)];

    private void Say(string what, ShapeAssurance a) =>
        output.WriteLine($"{what}: {a} step {a.StepClass}; faces {string.Join(", ", a.Faces)}; tolerances {string.Join(", ", a.Tolerances)}; "
                         + $"checks {string.Join(", ", a.Checks.Select(c => $"{c.Code} {c.Basis}"))}; edges {a.Edges.Length}");

    // A box less a cylinder through it: a Boolean whose section edges are circles on the box's faces and lines on the cylinder
    private static Part Drilled() => new Box(20, 20, 10).Subtract(new Cylinder(4, 30)).Value;

    // Two cylinders crossing at right angles, of different radii: fitted section curves
    private static Part Crossed()
    {
        var a = new Cylinder(5, 40);
        var b = new Cylinder(3, 40).Rotated(Axis3D.XAxis, Angle.FromDegrees(90));
        return a.Add(b).Value;
    }

    // A four-sided loop of two lines and two arcs, not planar: a Coons or variational patch
    private static Patch Saddle()
    {
        // Given as objects, so their class (Exact) is the patch's inputs'; kernel edges would carry none
        IShape[] loop =
        [
            new Line(P(0, 0, 0), P(10, 0, 0)),
            new ThreePointArc(P(10, 0, 0), P(10, 5, 2), P(10, 10, 0)),
            new Line(P(10, 10, 0), P(0, 10, 0)),
            new ThreePointArc(P(0, 10, 0), P(0, 5, -2), P(0, 0, 0)),
        ];
        return Patch.Make(loop).Value;
    }

    private static NetworkSurface Network()
    {
        IShape[] sections = [.. Enumerable.Range(0, 3).Select(i => 5.0 * i).Select(y => new Line(P(0, y, 0), P(10, y, y)))];
        IShape[] rails = [.. Enumerable.Range(0, 3).Select(j => 5.0 * j).Select(x => new Line(P(x, 0, 0), P(x, 10, x)))];
        return NetworkSurface.Make(sections, rails).Value;
    }

    // ---- Classes as made ----

    [Fact]
    public void Primitives_extrusions_revolutions_and_moves_read_exact()
    {
        var box = new Box(10, 20, 30);
        Assert.Equal(AssuranceClass.Exact, box.Assurance.Class);
        Assert.Equal(AssuranceClass.Exact, new Cylinder(2, 5).Assurance.Class);
        Assert.Equal(AssuranceClass.Exact, new Circle(3).Assurance.Class);
        Assert.Equal(AssuranceClass.Exact, Extrude(new Rectangle(4, 6), 3).Value.Assurance.Class);
        var profile = new Rectangle(2, 4).Moved(Placement.Translation(new Vector3D(5, 0, 0)));
        Assert.Equal(AssuranceClass.Exact, Revolve(profile, Axis3D.YAxis).Value.Assurance.Class);
        // Rigid moves, turns and a uniform scale keep it
        Assert.Equal(AssuranceClass.Exact, box.Moved(Placement.Translation(new Vector3D(1, 2, 3))).Assurance.Class);
        Assert.Equal(AssuranceClass.Exact, box.Rotated(Axis3D.ZAxis, Angle.FromDegrees(30)).Assurance.Class);
        Assert.Equal(AssuranceClass.Exact, box.Scaled(2).Assurance.Class);
    }

    [Fact]
    public void A_Boolean_reads_measured_above_its_exact_inputs_and_is_settled_by_its_edges()
    {
        var drilled = Drilled();
        var a = drilled.Assurance;
        Say("drilled", a);
        Assert.Equal(AssuranceClass.Measured, a.Class);
        Assert.Equal(AssuranceClass.Measured, a.StepClass);
        Assert.Contains("Boolean", a.Reason);
        Assert.Contains(a.Checks, c => c.Basis == CheckBasis.Refutation);
        Assert.All(a.Inputs, i => Assert.Equal(AssuranceClass.Exact, i.Class));
        Assert.True(a.Edges.IsEmpty);   // no extra work as made
    }

    [Fact]
    public void A_patch_states_its_boundary_figure_tolerance_and_checks_and_reads_measured()
    {
        var patch = Saddle();
        var a = patch.Assurance;
        Say("patch", a);
        Assert.Equal(AssuranceClass.Measured, a.Class);
        var face = Assert.Single(a.Faces);
        Assert.Equal(FigureReference.Boundary, face.Against);
        Assert.Equal(patch.Report.Deviation, face.Deviation);
        Assert.Equal(FigureBasis.Measured, face.Deviation.Basis);
        Assert.Contains(patch.Report.AppliedTolerance, a.Tolerances);
        Assert.Contains(a.Checks, c => c.Code == ModelingDiagnostics.PatchInexact.Value && c.Basis == CheckBasis.Measured);
        // A move keeps the class
        Assert.Equal(AssuranceClass.Measured, patch.Moved(Placement.Translation(new Vector3D(0, 0, 5))).Assurance.Class);
    }

    [Fact]
    public void A_Gordon_network_measured_on_every_span_reads_measured()
    {
        // Its figure measured on every span of the curves and the surface, every peak refined (decision 98702): Measured
        // as made, not Unverified as when it was stated at least
        var network = Network();
        var a = network.Assurance;
        Say("network", a);
        var face = Assert.Single(a.Faces);
        Assert.Equal(FigureReference.Curves, face.Against);
        Assert.Equal(FigureBasis.Measured, face.Deviation.Basis);
        Assert.Equal(AssuranceClass.Measured, a.Class);
    }

    [Fact]
    public void An_operation_stating_no_figures_reads_unverified_above_its_exact_input()
    {
        var box = new Box(10, 10, 10);
        var filleted = Fillet(box, box.Edges().Take(1), 1).Value;
        var a = filleted.Assurance;
        Say("filleted", a);
        Assert.Equal(AssuranceClass.Unverified, a.Class);
        Assert.Equal("states no figures", a.Reason);
        // The tolerance it applied, from its info, is stated all the same
        Assert.NotEmpty(a.Tolerances);
        Assert.Contains(a.Inputs, i => i.Class == AssuranceClass.Exact);
    }

    [Fact]
    public void An_object_around_a_kernel_shape_and_an_import_read_unverified_and_weakest_wins()
    {
        var box = new Box(10, 10, 10);
        Assert.Same(ShapeAssurance.Unstated, new Part(box.Shape).Assurance);
        var imported = Imported(box);
        Assert.Equal(AssuranceClass.Unverified, imported.Assurance.Class);
        Assert.Contains("imported", imported.Assurance.Reason);
        // A Boolean of the import: the import's class wins
        var cut = ((Part)imported).Subtract(new Cylinder(2, 30)).Value;
        Assert.Equal(AssuranceClass.Measured, cut.Assurance.StepClass);
        Assert.Equal(AssuranceClass.Unverified, cut.Assurance.Class);
    }

    private static ModelShape Imported(ModelShape shape)
    {
        using var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportBrep(shape, stream).IsSuccess);
        stream.Position = 0;
        return Importers.ImportBrep(stream).Value;
    }

    // ---- Require ----

    [Fact]
    public void A_result_weaker_than_required_is_refused_and_one_as_sure_is_not()
    {
        var box = new Box(10, 10, 10);
        using (AssuranceOptions.Use(new AssuranceOptions { Require = AssuranceClass.Measured }))
        {
            // As sure: a Boolean (Measured) and an extrusion (Exact) pass
            Assert.True(box.Subtract(new Cylinder(2, 30)).IsSuccess);
            Assert.True(Extrude(new Rectangle(4, 6), 3).IsSuccess);
            // A patch builds its objects inside: only the outermost result is judged
            Assert.True(Patch.Make([new Line(P(0, 0, 0), P(4, 0, 0)), new Line(P(4, 0, 0), P(0, 3, 1)), new Line(P(0, 3, 1), P(0, 0, 0))]).IsSuccess);
            // Weaker: a fillet (states no figures) is refused with the code, its class and the one required
            var refused = Fillet(box, box.Edges().Take(1), 1);
            Assert.False(refused.IsSuccess);
            var error = Assert.Single(refused.Diagnostics, d => d.IsError);
            Assert.Equal(ModelingDiagnostics.AssuranceBelowRequired, error.Code);
            Assert.True(error.TryGetValue("class", out double c) && c == (int)AssuranceClass.Unverified);
            Assert.True(error.TryGetValue("required", out double r) && r == (int)AssuranceClass.Measured);
            // A shorthand throws it
            var thrown = Assert.Throws<ModelingException>(() => box - new Part(new Cylinder(2, 30).Shape) - new Part(new Cylinder(1, 30).Shape));
            Assert.Contains(thrown.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceBelowRequired);
        }
        using (AssuranceOptions.Use(new AssuranceOptions { Require = AssuranceClass.Proved }))
            Assert.Equal(ModelingDiagnostics.AssuranceBelowRequired, box.Subtract(new Cylinder(2, 30)).Diagnostics.Single(d => d.IsError).Code);
        // Out of the scope nothing is required
        Assert.True(Fillet(box, box.Edges().Take(1), 1).IsSuccess);
        Assert.Null(AssuranceOptions.Current.Require);
    }

    [Fact]
    public void A_requirement_must_be_a_class()
    {
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new AssuranceOptions { Require = (AssuranceClass)9 });
        Assert.ThrowsAny<ArgumentNullException>(() => AssuranceOptions.Use(null!));
    }

    // ---- Verify ----

    [Fact]
    public void Verify_proves_a_Booleans_edges_and_upgrades_it_to_proved_once()
    {
        foreach (var (name, part) in new[] { ("drilled", Drilled()), ("crossed", Crossed()) })
        {
            var verified = part.Verify();
            Assert.True(verified.IsSuccess, string.Join("; ", verified.Diagnostics));
            Assert.DoesNotContain(verified.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
            var a = verified.Value;
            Say(name, a);
            Assert.True(a.IsVerified);
            Assert.Equal(AssuranceClass.Proved, a.Class);
            Assert.Equal(part.Edges().Count(e => !e.IsDegenerate), a.Edges.Length);
            Assert.All(a.Edges, e => Assert.True(e.Distance.Basis == FigureBasis.Proved && e.Distance.Value <= e.Tolerance, $"{e.Distance} {e.Tolerance}"));
            // Cached: the same result
            Assert.Same(a, part.Verify().Value);
            // What the step stated is unchanged
            Assert.Equal(AssuranceClass.Measured, part.Assurance.Class);
        }
    }

    [Fact]
    public void Verify_settles_an_import_and_measures_a_coarse_network_figure_densely()
    {
        var imported = Imported(Drilled());
        var a = imported.Verify().Value;
        Say("imported", a);
        Assert.Equal(AssuranceClass.Proved, a.Class);

        var network = Network();
        var n = network.Verify();
        Say("network", n.Value);
        Assert.DoesNotContain(n.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
        var face = Assert.Single(n.Value.Faces);
        Assert.Equal(FigureBasis.Measured, face.Deviation.Basis);
        Assert.Equal(AssuranceClass.Measured, n.Value.Class);
    }

    [Fact]
    public void Verify_keeps_a_patch_measured_and_leaves_an_operation_stating_nothing_unverified()
    {
        var patch = Saddle().Verify();
        Assert.DoesNotContain(patch.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
        Assert.Equal(AssuranceClass.Measured, patch.Value.Class);
        var box = new Box(10, 10, 10);
        Assert.Equal(AssuranceClass.Exact, box.Verify().Value.Class);
        var filleted = Fillet(box, box.Edges().Take(1), 1).Value.Verify();
        Assert.Equal(AssuranceClass.Unverified, filleted.Value.Class);
    }

    [Fact]
    public void A_figure_verify_measures_again_takes_the_allowance_of_the_shapes_extent_far_from_the_origin()
    {
        // A patch 1e6 from the origin, its face figure planted coarser (AtLeast): Verify measures it again and states it
        // Measured through the shared allowance, of the shape's largest coordinate (1e6), not its size (about 14): the
        // allowance there is 7e-9, a hundred thousand times the size's (MSR review of round 2)
        const double o = 1e6;
        IShape[] loop =
        [
            new Line(P(o, o, 0), P(o + 10, o, 0)),
            new ThreePointArc(P(o + 10, o, 0), P(o + 10, o + 5, 2), P(o + 10, o + 10, 0)),
            new Line(P(o + 10, o + 10, 0), P(o, o + 10, 0)),
            new ThreePointArc(P(o, o + 10, 0), P(o, o + 5, -2), P(o, o, 0)),
        ];
        var patch = Patch.Make(loop).Value;
        var stated = patch.Assurance;
        var coarse = stated.Faces[0] with { Deviation = new Figure(1e-12, FigureBasis.AtLeast) };
        var planted = new ShapeAssurance(stated.StepClass, stated.Floor, stated.Reason, stated.Tolerances, [coarse], [], stated.Checks,
                                         stated.Inputs, false, false);
        var verified = patch.WithAssurance(planted).Verify();
        var face = Assert.Single(verified.Value.Faces);
        output.WriteLine($"verified: {face.Deviation}; the allowance at 1e6: {Figure.RoundingAllowance(0, o):G3}");
        Assert.Equal(FigureBasis.Measured, face.Deviation.Basis);
        Assert.True(face.Deviation.Value >= Figure.RoundingAllowance(0, o), $"{face.Deviation}");
    }

    [Fact]
    public void Verify_finds_a_planted_face_understatement_loudly()
    {
        var patch = Saddle();
        var stated = patch.Assurance;
        var face = stated.Faces[0];
        // A producer that understated: its stated figure (as the patch's) against a loop that is in truth 1e-3 off the face's
        // edges, the edges given moved by that much
        var off = new Vector3D(0, 0, 1e-3);
        var planted = face with { Pairs = [.. face.Pairs.Select(p => (p.Given.Moved(Placement.Translation(off)), p.Own))] };
        var lying = new ShapeAssurance(stated.StepClass, stated.Floor, stated.Reason, stated.Tolerances, [planted], [], stated.Checks,
                                       stated.Inputs, false, false);
        Assert.True(face.Deviation.Value < 1e-4);
        var checkedOne = patch.WithAssurance(lying).Verify();
        output.WriteLine(string.Join("; ", checkedOne.Diagnostics));
        var warning = Assert.Single(checkedOne.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.Equal(AssuranceClass.Unverified, checkedOne.Value.Class);
        // The figure as stated passes (no false refusal)
        Assert.DoesNotContain(patch.Verify().Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
    }

    // ---- Round 2: nothing reads surer than its weakest input ----

    [Fact]
    public void A_kernel_shape_given_carries_no_class_so_the_result_reads_unverified()
    {
        var box = new Box(10, 10, 10);
        var imported = Imported(box);
        // An imported face, extruded: Unverified, not Exact (the extrusion is exact, its input's class unknown)
        Face importedFace = imported.Faces()[0];
        Assert.Equal(AssuranceClass.Unverified, Extrude(importedFace, 5).Value.Assurance.Class);
        // A face selected from an exact box is a kernel shape too: never surer than its parent, here Unverified
        Assert.Equal(AssuranceClass.Unverified, Extrude(box.Faces()[0], 5).Value.Assurance.Class);
        Assert.Equal(AssuranceClass.Unverified, Revolve(new Rectangle(1, 2).Moved(Placement.Translation(new Vector3D(5, 0, 0))).Faces()[0], Axis3D.YAxis).Value.Assurance.Class);
        // The object itself carries its class: Exact
        Assert.Equal(AssuranceClass.Exact, Extrude(new Rectangle(4, 6), 3).Value.Assurance.Class);
        // A Boolean with a kernel shape operand, and an operator form
        Assert.Equal(AssuranceClass.Unverified, box.Subtract(new Cylinder(2, 30).Shape).Value.Assurance.Class);
        Assert.Equal(AssuranceClass.Unverified, (box - new Cylinder(2, 30).Shape).Assurance.Class);
        Assert.Equal(AssuranceClass.Measured, (box - new Cylinder(2, 30)).Assurance.Class);
        // A patch and a network of kernel edges, and a patch asked tangent to a (kernel) face
        var loop = Saddle().Edges().Select(e => (IShape)e).ToList();
        Assert.Equal(AssuranceClass.Unverified, Patch.Make(loop).Value.Assurance.Class);
        Assert.Equal(AssuranceClass.Measured, Saddle().Assurance.Class);
        var sections = Enumerable.Range(0, 3).Select(i => 5.0 * i).Select(y => (IShape)Line(P(0, y, 0), P(10, y, y))).ToList();
        var rails = Enumerable.Range(0, 3).Select(j => 5.0 * j).Select(x => (IShape)Line(P(x, 0, 0), P(x, 10, x))).ToList();
        var kernelNetwork = NetworkSurface.Make(sections, rails).Value;
        Assert.Equal(AssuranceClass.Unverified, kernelNetwork.Verify().Value.Class);
        Assert.Equal(AssuranceClass.Measured, Network().Verify().Value.Class);
    }

    [Fact]
    public void Copies_moves_labels_and_wrappers_never_read_surer_than_the_original()
    {
        var imported = Imported(new Box(10, 10, 10));
        Assert.Equal(AssuranceClass.Proved, imported.Verify().Value.Class);
        // The assurance as made isn't raised by Verify, nor on a copy, a move, a turn, a scale, a label or a colour
        foreach (var copy in new ModelShape[]
                 {
                     imported, imported.Moved(Placement.Translation(new Vector3D(1, 2, 3))),
                     ((Part)imported).Rotated(Axis3D.ZAxis, Angle.FromDegrees(20)), ((Part)imported).Scaled(3),
                     imported.WithLabel("x"), imported.WithColor(new Color(1, 0, 0)),
                 })
            Assert.Equal(AssuranceClass.Unverified, copy.Assurance.Class);
        // A copy whose geometry is changed by a matrix drops the verified result: its audit is its own
        var stretched = ((Part)imported).Scaled(new Vector3D(1, 2, 1));
        Assert.Equal(AssuranceClass.Unverified, stretched.Assurance.Class);
        Assert.NotSame(imported.Verify().Value, stretched.Verify().Value);
        // A Boolean of the import keeps it Unverified through the wrapper (Subtract round the operator)
        Assert.Equal(AssuranceClass.Unverified, ((Part)imported).Subtract(new Cylinder(2, 30)).Value.Assurance.Class);
    }

    // ---- Round 2 attacks: far, huge, near-tangent ----

    [Theory]
    [InlineData(1e6, 1)]
    [InlineData(0, 1e4)]
    public void Verify_far_from_the_origin_and_at_a_huge_size_never_understates_and_says_what_it_couldnt_prove(double far, double scale)
    {
        var part = Drilled().Scaled(scale).Moved(Placement.Translation(new Vector3D(far, far, far)));
        var clock = System.Diagnostics.Stopwatch.StartNew();
        var verified = part.Verify();
        output.WriteLine($"far {far:G3} scale {scale:G3}: {verified.Value} in {clock.ElapsedMilliseconds} ms; {string.Join("; ", verified.Diagnostics)}");
        Assert.DoesNotContain(verified.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
        int unproved = verified.Value.Edges.Count(e => e.Distance.Basis != FigureBasis.Proved);
        if (unproved > 0)
        {
            Assert.NotEqual(AssuranceClass.Proved, verified.Value.Class);
            Assert.Contains(verified.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceDowngraded);
        }
        else
            Assert.Equal(AssuranceClass.Proved, verified.Value.Class);
    }

    // Two cylinders tangent within 1e-6: one of radius 5 about z, one of radius 3 about y reaching 1e-6 past x = 5
    private static Part NearTangent()
    {
        var a = new Cylinder(5, 40);
        var b = new Cylinder(3, 40).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Moved(Placement.Translation(new Vector3D(2 + 1e-6, 0, 0)));
        return a.Add(b).Value;
    }

    [Fact]
    public void A_near_tangent_Boolean_states_its_section_edges_honestly_and_is_proved()
    {
        // Round 2 found the fuse stating two section edges at 1.07305e-6 where the proof shows 1.07616e-6 reached (a dense
        // check finds 1.0948e-6): OCCT's statement of the healing's SameParameter, by 23 even points. Since kernel decision
        // 98101 the healing states them by their measure on every knot span, 1.14956e-6, which covers both the dense check
        // and the proof's bound (1.1374e-6): every edge proved within its tolerance, nothing understated
        var verified = NearTangent().Verify();
        output.WriteLine($"{verified.Value}; {string.Join("; ", verified.Diagnostics)}");
        foreach (var e in verified.Value.Edges.Where(e => e.Tolerance > 1e-7 * (1 + 1e-6)))
            output.WriteLine($"  {e.Distance} tolerance {e.Tolerance:R}");
        Assert.Equal(AssuranceClass.Proved, verified.Value.Class);
        Assert.All(verified.Value.Edges, e => Assert.Equal(FigureBasis.Proved, e.Distance.Basis));
        Assert.All(verified.Value.Edges, e => Assert.True(e.Distance.Value <= e.Tolerance, $"proved {e.Distance} past {e.Tolerance:R}"));
        Assert.DoesNotContain(verified.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
        // The section edges are the fitted ones, stated above the default
        Assert.Equal(2, verified.Value.Edges.Count(e => e.Tolerance > 1e-6));
    }

    [Fact]
    public void An_understated_edge_is_never_proved_and_what_was_found_is_loud()
    {
        // The near-tangent fuse's two section edges (about 1.09e-6 off their faces) read back from BRep text stating 90%
        // of what the proof bounds them by: Verify proves them past it, never Proved, Unverified, and says so
        var fused = NearTangent();
        var sections = fused.Verify().Value.Edges.Where(e => e.Tolerance > 1e-6).ToList();
        Assert.Equal(2, sections.Count);
        string text;
        using (var stream = new MemoryStream())
        {
            Assert.True(Exporters3D.ExportBrep(fused, stream).IsSuccess);
            text = System.Text.Encoding.ASCII.GetString(stream.ToArray()).Replace("\r\n", "\n");
        }
        var lowered = new List<double>();
        foreach (var section in sections)
        {
            double to = 0.9 * section.Distance.Value;
            text = ReplaceEdgeTolerance(text, section.Tolerance, to, out int hits);
            Assert.Equal(1, hits);
            lowered.Add(to);
        }
        var read = Importers.ImportBrep(new MemoryStream(System.Text.Encoding.ASCII.GetBytes(text))).Value;
        var verified = read.Verify();
        var unproved = verified.Value.Edges.Where(e => e.Distance.Basis != FigureBasis.Proved).ToList();
        output.WriteLine($"{verified.Value}; {unproved.Count} of {verified.Value.Edges.Length} unproved; {string.Join("; ", verified.Diagnostics)}");
        foreach (var e in unproved)
            output.WriteLine($"  {e.Distance} tolerance {e.Tolerance:R} {e.Reason}");
        Assert.NotEmpty(unproved);
        Assert.NotEqual(AssuranceClass.Proved, verified.Value.Class);
        Assert.NotEqual(AssuranceClass.Exact, verified.Value.Class);
        Assert.Equal(AssuranceClass.Unverified, verified.Value.Class);
        var warning = Assert.Single(verified.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
        Assert.True(warning.TryGetValue("proved", out double p) && p == 1);
        Assert.True(warning.TryGetValue("count", out double count));
        // Only the edges past the margin are counted: a measured one past by rounding isn't (round 3)
        Assert.Equal(verified.Value.Edges.Count(e => e.Distance.Value > e.Tolerance * (1 + 1e-6) + ToleranceRule.NumericFactor * 20), (int)count);
        Assert.Equal(2, (int)count);
        Assert.All(unproved.Where(e => e.IsUnderstated), e => Assert.Equal(FigureBasis.AtLeast, e.Distance.Basis));
        Assert.All(lowered, to => Assert.Contains(unproved, e => Math.Abs(e.Tolerance - to) <= 1e-12 * to && e.IsUnderstated));
    }

    private static string ReplaceEdgeTolerance(string text, double tolerance, double with, out int hits)
    {
        var lines = text.Split('\n');
        hits = 0;
        for (int i = 0; i + 1 < lines.Length; i++)
        {
            if (lines[i] != "Ed")
                continue;
            var parts = lines[i + 1].Split(' ', StringSplitOptions.RemoveEmptyEntries);
            double t = double.Parse(parts[0], System.Globalization.CultureInfo.InvariantCulture);
            if (Math.Abs(t - tolerance) <= 1e-9 * tolerance)
            {
                parts[0] = with.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
                lines[i + 1] = " " + string.Join(" ", parts);
                hits++;
            }
        }
        return string.Join("\n", lines);
    }

    [Fact]
    public void A_revolved_import_reads_proved()
    {
        // A Bézier bow closed by a line, revolved: surfaces of revolution, which the proof models since lane BPE2 (kernel
        // decision 98901): every edge proved, nothing downgraded
        var outline = FillOutline([new Bezier(P(5, 0, 0), P(8, 0, 2), P(5, 0, 4)), new Line(P(5, 0, 4), P(5, 0, 0))]).Value;
        var revolved = Imported(Revolve(outline, Axis3D.ZAxis).Value);
        var verified = revolved.Verify();
        output.WriteLine($"{verified.Value}; {string.Join("; ", verified.Diagnostics)}");
        Assert.DoesNotContain(verified.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
        Assert.DoesNotContain(verified.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceDowngraded);
        Assert.Equal(AssuranceClass.Proved, verified.Value.Class);
    }

    [Fact]
    public void Edges_the_proof_doesnt_model_are_measured_and_said_so_the_import_reads_measured_not_proved()
    {
        // An offset of an extrusion of an offset curve, which the proof doesn't model (it would need the curve's second
        // derivative: kernel decision 98903), as an imported face
        var profile = new Kerf.Geometry.OffsetCurve3D(new Kerf.Geometry.BezierCurve3D([P(0, 0, 0), P(2, 1, 0), P(4, -1, 0), P(6, 0, 0)]), 0.3, Direction3D.UnitZ);
        var surface = new Kerf.Geometry.OffsetSurface(new Kerf.Geometry.ExtrusionSurface(profile, Direction3D.UnitZ), 0.2);
        Kerf.Topology.Face face = Kerf.Topology.Face.FromSurface(surface, (new Kerf.Geometry.Interval(0.1, 0.9), new Kerf.Geometry.Interval(0, 3))).Value;
        var imported = Imported(new Part(face));
        var verified = imported.Verify();
        output.WriteLine($"{verified.Value}; {string.Join("; ", verified.Diagnostics)}");
        Assert.DoesNotContain(verified.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
        var downgraded = Assert.Single(verified.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceDowngraded);
        Assert.True(downgraded.TryGetValue("edges", out double n) && n >= 1);
        Assert.Equal(AssuranceClass.Measured, verified.Value.Class);
    }

    // ---- Round 3 ----

    [Fact]
    public void An_edge_past_its_tolerance_by_rounding_is_accepted_and_one_past_the_margin_is_not()
    {
        var edge = Line(P(0, 0, 0), P(10, 0, 0));
        const double tolerance = 1.07305e-6;
        // The margin (round 4): a millionth of the tolerance and the numeric floor, 50 ε of the largest coordinate (20 mm)
        double floor = ToleranceRule.NumericFactor * 20;
        // The near-tangent fuse's measured edge: 4e-16 over, 2e-11 relative: rounding, accepted (no false warning)
        Assert.False(AssuranceAudit.Beyond(new EdgeFigure(edge, new Figure(tolerance + 4e-16, FigureBasis.Measured), tolerance), floor));
        // A refutation by less than a millionth likewise
        Assert.False(AssuranceAudit.Beyond(new EdgeFigure(edge, new Figure(tolerance * (1 + 5e-7), FigureBasis.AtLeast), tolerance), floor));
        // Past it: the fuse's proved 0.3% excess (3.1e-9 mm), a 1% excess, proved or measured
        Assert.True(AssuranceAudit.Beyond(new EdgeFigure(edge, new Figure(1.07616e-6, FigureBasis.AtLeast), tolerance), floor));
        Assert.True(AssuranceAudit.Beyond(new EdgeFigure(edge, new Figure(1.01e-3, FigureBasis.AtLeast), 1e-3), floor));
        Assert.True(AssuranceAudit.Beyond(new EdgeFigure(edge, new Figure(1.01e-3, FigureBasis.Measured), 1e-3), floor));
        // A kilometre out the floor is 1.1e-8 (50 ε of 1e6), the doubles' resolution there: 2e-8 past is understated, 5e-9 not
        Assert.True(AssuranceAudit.Beyond(new EdgeFigure(edge, new Figure(1e-6 + 2e-8, FigureBasis.AtLeast), 1e-6), ToleranceRule.NumericFactor * 1e6));
        Assert.False(AssuranceAudit.Beyond(new EdgeFigure(edge, new Figure(1e-6 + 5e-9, FigureBasis.AtLeast), 1e-6), ToleranceRule.NumericFactor * 1e6));
        // A proved figure is never understated
        Assert.False(AssuranceAudit.Beyond(new EdgeFigure(edge, new Figure(tolerance, FigureBasis.Proved), tolerance), floor));
    }

    [Fact]
    public void Verify_reads_no_class_stronger_than_its_audit_supports()
    {
        // A wire, imported: no edge on a face to audit, so the import keeps Unverified, saying why
        var wire = Imported(new Bezier(P(0, 0, 0), P(3, 5, 1), P(7, -2, 2), P(10, 0, 0)));
        var w = wire.Verify().Value;
        Assert.Equal(AssuranceClass.Unverified, w.Class);
        Assert.Contains("no edge on a face", w.Reason);
        // A curve Boolean keeps its Measured
        var cut = new Line(P(-10, 0.3, 0.2), P(10, 0.3, 0.2)).Subtract(new Sphere(3)).Value;
        Assert.Equal(AssuranceClass.Measured, cut.Verify().Value.Class);
        // A sphere's Boolean: its pole's degenerated edge is audited at its vertex, so the Boolean can still be proved
        var sphere = new Sphere(5).Subtract(new Box(2, 2, 2).Moved(Placement.Translation(new Vector3D(5, 0, 0)))).Value;
        var s = sphere.Verify();
        output.WriteLine($"{s.Value}; {string.Join("; ", s.Diagnostics)}");
        Assert.DoesNotContain(s.Diagnostics, d => d.Code == ModelingDiagnostics.AssuranceUnderstated);
        Assert.NotEqual(AssuranceClass.Unverified, s.Value.Class);
    }

    [Fact]
    public void Verify_hears_the_cancellation_and_caches_nothing_cancelled()
    {
        var part = Crossed();
        using var source = new CancellationTokenSource();
        source.Cancel();
        using (Cancellation.Use(source.Token))
            Assert.ThrowsAny<OperationCanceledException>(() => part.Verify());
        Assert.True(part.Verify().IsSuccess);
    }
}
