namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// Warnings as diagnostics, with their codes and shapes (Swarf's request 14, part 1), carried by what a step makes since
/// unit ERR: its result and its object, which agree (decision 60002).
/// </summary>
public class WarningDiagnosticsTests
{
    [Fact]
    public void A_warning_comes_with_its_code_and_its_words_on_the_result_and_the_object()
    {
        // Two squares offset inwards by 1.5: the small one closes up and is left out, said with its code
        var squares = new Rectangle(10, 10) + Placement.Translation(20, 0, 0) * new Rectangle(2, 2);
        var offset = Operations.Offset(squares, -1.5);
        Assert.True(offset.IsSuccess);
        var warning = Assert.Single(offset.Diagnostics);
        Assert.Equal(ModelingDiagnostics.OffsetFailed, warning.Code);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.StartsWith("1 of the 2 faces close up", warning.Message, StringComparison.Ordinal);
        // The object carries the same, as its own step's: the result's warnings and its object's agree
        Assert.Equal<Diagnostic>(offset.Diagnostics, offset.Value.WarningHistory.Own);
        Assert.Equal<Diagnostic>(offset.Diagnostics, offset.Value.Warnings);
    }

    [Fact]
    public void A_kernels_warning_keeps_its_shapes()
    {
        // A cylinder's top edge filleted at 0.3, meshed at a relative deflection of 0.005: the fillet's torus is further from its
        // surface than that (MeshDeflectionWarningTests), and the warning names it
        var cylinder = new Cylinder(10, 40);
        var part = Operations.Fillet(cylinder, cylinder.Edges().Where(GeometryKind.Circle).GroupBy(Axis3D.ZAxis).Last(), 0.3).Value;
        var mesh = part.Tessellate(0.005, Angle.FromRadians(0.5));
        var warning = Assert.Single(mesh.Diagnostics);
        Assert.Equal("mesh.deflection-exceeded", warning.Code.Value);
        Assert.NotEmpty(warning.Shapes);
        Assert.All(warning.Shapes, s => Assert.Equal(ShapeKind.Face, s.Type));
    }

    [Fact]
    public async Task Nested_steps_and_tasks_keep_the_shapes()
    {
        var code = new DiagnosticCode("test.warning");
        using var outer = WarningLog.Open();
        using (var inner = WarningLog.Open())
        {
            WarningLog.Raise(Diagnostic.Warning(code, "inside").WithShapes(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3))));
            Assert.Equal(code, Assert.Single(inner.Raised).Code);
        }
        await Task.Run(() => WarningLog.Raise(code, "from a task"));
        Assert.Equal(["inside", "from a task"], outer.Raised.Select(d => d.Message));
        Assert.Single(outer.Raised[0].Shapes);
        // What a step hands out is a copy: a later warning doesn't change it
        var before = outer.Raised;
        WarningLog.Raise(code, "later");
        Assert.Equal(2, before.Count);
        Assert.Equal(3, outer.Raised.Count);
    }

    [Fact]
    public void A_results_warnings_are_its_steps_and_the_step_round_it_has_them_too()
    {
        // A step that returns a result puts what it raised in it; a step round it, which makes its own object from it, has
        // them as its own too, so they are on what that one makes
        var code = new DiagnosticCode("test.for-result");
        using var warnings = WarningLog.Open();
        var made = Failures.Try(() =>
        {
            WarningLog.Raise(Diagnostic.Warning(code, "went ahead").WithShapes(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3))));
            return 1;
        });
        var carried = Assert.Single(made.Diagnostics);
        Assert.Equal(code, carried.Code);
        Assert.Single(carried.Shapes);
        Assert.Same(carried, Assert.Single(warnings.Raised));
    }

    [Fact]
    public void A_failure_carries_the_warnings_raised_before_it()
    {
        // Before unit ERR they went to the scope round it alone; now the failure, which is what the caller gets, has them
        var code = new DiagnosticCode("test.before-failing");
        var failed = Failures.Try<int>(() =>
        {
            WarningLog.Raise(Diagnostic.Warning(code, "before failing"));
            throw Failures.Expected(ModelingDiagnostics.OffsetFailed, "failed");
        });
        Assert.True(failed.IsFailure);
        Assert.Equal([code, ModelingDiagnostics.OffsetFailed], failed.Diagnostics.Select(d => d.Code));
        // And a constructor's failure, thrown, has them as well
        var thrown = Assert.Throws<ModelingException>(() => Failures.Step<int>(() =>
        {
            WarningLog.Raise(Diagnostic.Warning(code, "before failing"));
            throw Failures.Expected(ModelingDiagnostics.OffsetFailed, "failed");
        }));
        Assert.Equal([code, ModelingDiagnostics.OffsetFailed], thrown.Diagnostics.Select(d => d.Code));
    }

    [Fact]
    public void An_operation_inside_another_hands_its_warnings_to_the_outer_result_once()
    {
        // An operation that uses another's value and drops its result (a hole's cut uses a Boolean's) still carries what
        // the inner one warned: on its own result, once
        var code = new DiagnosticCode("test.inner");
        var outer = Failures.Try(() =>
        {
            var inner = Failures.Try(() =>
            {
                WarningLog.Raise(Diagnostic.Warning(code, "inner"));
                return 2;
            });
            return inner.Value + 1;
        });
        Assert.Equal(3, outer.Value);
        Assert.Equal(code, Assert.Single(outer.Diagnostics).Code);
    }

    [Fact]
    public void A_real_operations_warning_is_on_its_result_and_its_object_once()
    {
        // A sketch of a square and a small disc offset inwards by 2: the disc closes up and is left out, with a warning
        var sketch = new Rectangle(20, 20) + Placement.Translation(30, 0) * new Circle(1);
        var offset = Operations.Offset(sketch, -2);
        Assert.True(offset.IsSuccess);
        Assert.Equal(ModelingDiagnostics.OffsetFailed, Assert.Single(offset.Diagnostics).Code);
        Assert.Equal(ModelingDiagnostics.OffsetFailed, Assert.Single(offset.Value.Warnings).Code);
    }

    [Fact]
    public void An_error_raised_as_a_warning_is_a_warning()
    {
        using var warnings = WarningLog.Open();
        WarningLog.Raise(Diagnostic.Error(new DiagnosticCode("test.error"), "went ahead"));
        Assert.Equal(Severity.Warning, Assert.Single(warnings.Raised).Severity);
    }

    [Fact]
    public void A_warning_a_step_meets_again_is_given_once_counted_naming_every_shape()
    {
        // The owner's ruling on review 1's finding 8: alike warnings (severity, code, words, ids, values) a step raised are one,
        // with a count and the sub-shapes any named, in the order first named; another warning stays apart
        var code = new DiagnosticCode("test.again");
        var (a, b) = (global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 0, 0)), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(2, 0, 0)));
        var made = Failures.Try(() =>
        {
            WarningLog.Raise(Diagnostic.Warning(code, "said").WithShapes(a));
            WarningLog.Raise(code, "other");
            WarningLog.Raise(Diagnostic.Warning(code, "said").WithShapes(b, a));
            using (WarningLog.Open())
                WarningLog.Raise(Diagnostic.Warning(code, "said").WithShapes(b));
            return new Box(1, 1, 1);
        });
        Assert.Equal(["said", "other"], made.Diagnostics.Select(d => d.Message));
        var said = made.Diagnostics[0];
        Assert.Equal(3, said.Count);
        Assert.Equal(2, said.Shapes.Length);
        Assert.True(said.Shapes[0].IsSame(a) && said.Shapes[1].IsSame(b));
        Assert.Equal(1, made.Diagnostics[1].Count);
        Assert.Equal("warning test.again: said (3 times)", said.ToString());
        // The object's own are the result's, and the step inside handed its warning on to be merged, not kept apart
        Assert.Equal<Diagnostic>(made.Diagnostics, made.Value.WarningHistory.Own);
        Assert.Equal<Diagnostic>(made.Diagnostics, made.Value.Warnings);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => said with { Count = 0 });

        // Review 2's N3: a step inside that met a warning twice hands it on counted twice, so the outer step that met it once
        // already gives it as met three times
        var nested = Failures.Try(() =>
        {
            WarningLog.Raise(code, "again and again");
            using (WarningLog.Open())
            {
                WarningLog.Raise(code, "again and again");
                WarningLog.Raise(code, "again and again");
            }
            return new Box(1, 1, 1);
        });
        Assert.Equal(3, Assert.Single(nested.Diagnostics).Count);
        Assert.Equal(3, Assert.Single(nested.Value.Warnings).Count);
    }
}
