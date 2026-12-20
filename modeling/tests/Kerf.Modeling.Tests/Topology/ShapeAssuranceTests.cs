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
        var loop = new[]
        {
            Line(P(0, 0, 0), P(10, 0, 0)),
            new ThreePointArc(P(10, 0, 0), P(10, 5, 2), P(10, 10, 0)).Edges()[0],
            Line(P(10, 10, 0), P(0, 10, 0)),
            new ThreePointArc(P(0, 10, 0), P(0, 5, -2), P(0, 0, 0)).Edges()[0],
        };
        return Patch.Make(Shapes(loop)).Value;
    }

    private static NetworkSurface Network()
    {
        var sections = Enumerable.Range(0, 3).Select(i => 5.0 * i).Select(y => Line(P(0, y, 0), P(10, y, y))).ToList();
        var rails = Enumerable.Range(0, 3).Select(j => 5.0 * j).Select(x => Line(P(x, 0, 0), P(x, 10, x))).ToList();
        return NetworkSurface.Make(Shapes(sections), Shapes(rails)).Value;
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
    public void A_Gordon_network_stated_at_least_reads_unverified_honestly()
    {
        var network = Network();
        var a = network.Assurance;
        Say("network", a);
        var face = Assert.Single(a.Faces);
        Assert.Equal(FigureReference.Curves, face.Against);
        Assert.Equal(FigureBasis.AtLeast, face.Deviation.Basis);
        Assert.Equal(AssuranceClass.Unverified, a.Class);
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
            Assert.True(Patch.Make(Saddle().Edges().Select(e => (IShape)e)).IsSuccess);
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
