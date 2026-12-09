namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// A capture scope's warnings as diagnostics, with their codes and shapes (Swarf's request 14, part 1): a caller outside
/// Kerf had only <see cref="WarningScope.Messages"/>, the words, as the codes were in an internal list.
/// </summary>
public class WarningDiagnosticsTests
{
    [Fact]
    public void A_warning_comes_with_its_code_and_its_words()
    {
        // Two squares offset inwards by 1.5: the small one closes up and is left out, said with its code
        var squares = new Rectangle(10, 10) + Placement.Translation(20, 0, 0) * new Rectangle(2, 2);
        using var warnings = Warnings.Capture();
        var offset = Operations.Offset(squares, -1.5);
        Assert.True(offset.IsSuccess);
        // The result carries it, once: the scope doesn't (decision 2829)
        var warning = Assert.Single(offset.Diagnostics);
        Assert.Empty(warnings.Diagnostics);
        Assert.Equal(ModelingDiagnostics.OffsetFailed, warning.Code);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.StartsWith("1 of the 2 faces close up", warning.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_kernels_warning_keeps_its_shapes()
    {
        // A cylinder's top edge filleted at 0.3, meshed at a relative deflection of 0.005: the fillet's torus is further from its
        // surface than that (MeshDeflectionWarningTests), and the warning names it
        var cylinder = new Cylinder(10, 40);
        var part = Operations.Fillet(cylinder, cylinder.Edges().Where(GeometryKind.Circle).GroupBy(Axis3D.ZAxis).Last(), 0.3).Value;
        using var warnings = Warnings.Capture();
        part.Tessellate(0.005, Angle.FromRadians(0.5));
        var warning = Assert.Single(warnings.Diagnostics);
        Assert.Equal("mesh.deflection-exceeded", warning.Code.Value);
        Assert.NotEmpty(warning.Shapes);
        Assert.All(warning.Shapes, s => Assert.Equal(ShapeKind.Face, s.Type));
    }

    [Fact]
    public async Task Nested_scopes_and_tasks_see_the_same_diagnostics()
    {
        var code = new DiagnosticCode("test.warning");
        using var outer = Warnings.Capture();
        using (var inner = Warnings.Capture())
        {
            Warnings.Note(Diagnostic.Warning(code, "inside").WithShapes(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3))));
            Assert.Equal(code, Assert.Single(inner.Diagnostics).Code);
        }
        await Task.Run(() => Warnings.Note(code, "from a task"));
        Assert.Equal(["inside", "from a task"], outer.Diagnostics.Select(d => d.Message));
        Assert.Single(outer.Diagnostics[0].Shapes);
        // What a scope hands out is a copy: a later warning doesn't change it
        var before = outer.Diagnostics;
        Warnings.Note(code, "later");
        Assert.Equal(2, before.Count);
        Assert.Equal(3, outer.Diagnostics.Count);
    }

    [Fact]
    public void A_warning_a_result_carries_doesnt_reach_the_scope()
    {
        // Row 3(a) of the API review: an operation that returns a result puts its warnings in it, and they are its caller's
        // only copy; the scopes round it collect what no result carries. It reached both before, so a caller saw it twice
        var code = new DiagnosticCode("test.for-result");
        using var warnings = Warnings.Capture();
        var made = Failures.TryWarned(null, () =>
        {
            Warnings.Warn(Diagnostic.Warning(code, "went ahead").WithShapes(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3))));
            return 1;
        });
        var carried = Assert.Single(made.Diagnostics);
        Assert.Equal(code, carried.Code);
        Assert.Single(carried.Shapes);
        Assert.Empty(warnings.Diagnostics);
        // A sweep's are given under its own code in the result, and not in the scope
        var swept = Failures.TryWarned(ModelingDiagnostics.SweepFrameChanged, () =>
        {
            Warnings.Warn(Diagnostic.Warning(code, "swept"));
            return 1;
        });
        Assert.Equal(ModelingDiagnostics.SweepFrameChanged, Assert.Single(swept.Diagnostics).Code);
        Assert.Empty(warnings.Diagnostics);
    }

    [Fact]
    public void What_no_result_carries_reaches_the_scope_once()
    {
        var code = new DiagnosticCode("test.not-for-result");
        using var outer = Warnings.Capture();
        using var warnings = Warnings.Capture();
        // A note (a shorthand's warning) isn't put on the result, so the scope has it, and so does the scope round that
        var noted = Failures.TryWarned(null, () =>
        {
            Warnings.Note(code, "noted");
            return 1;
        });
        Assert.Empty(noted.Diagnostics);
        Assert.Equal(code, Assert.Single(warnings.Diagnostics).Code);
        Assert.Single(outer.Diagnostics);
        // An operation that fails carries no warnings, so those it raised before failing go to the scope
        var failed = Failures.TryWarned<int>(null, () =>
        {
            Warnings.Warn(Diagnostic.Warning(code, "before failing"));
            throw Failures.Expected(ModelingDiagnostics.OffsetFailed, "failed");
        });
        Assert.True(failed.IsFailure);
        Assert.DoesNotContain(failed.Diagnostics, d => d.Code == code);
        Assert.Equal(["noted", "before failing"], warnings.Diagnostics.Select(d => d.Message));
        Assert.Equal(2, outer.Diagnostics.Count);
    }

    [Fact]
    public void An_operation_inside_another_hands_its_warnings_to_the_outer_result()
    {
        // An operation that uses another's value and drops its result (a hole's cut uses a Boolean's) still carries what
        // the inner one warned: on its own result, once, and not in the scope
        var code = new DiagnosticCode("test.inner");
        using var warnings = Warnings.Capture();
        var outer = Failures.TryWarned(null, () =>
        {
            var inner = Failures.TryWarned(null, () =>
            {
                Warnings.Warn(Diagnostic.Warning(code, "inner"));
                return 2;
            });
            return inner.Value + 1;
        });
        Assert.Equal(3, outer.Value);
        Assert.Equal(code, Assert.Single(outer.Diagnostics).Code);
        Assert.Empty(warnings.Diagnostics);
    }

    [Fact]
    public void A_real_operations_warning_is_on_its_result_alone()
    {
        // A sketch of a square and a small disc offset inwards by 2: the disc closes up and is left out, with a warning
        var sketch = new Rectangle(20, 20) + Placement.Translation(30, 0) * new Circle(1);
        using var warnings = Warnings.Capture();
        var offset = Operations.Offset(sketch, -2);
        Assert.True(offset.IsSuccess);
        Assert.Equal(ModelingDiagnostics.OffsetFailed, Assert.Single(offset.Diagnostics).Code);
        Assert.Empty(warnings.Diagnostics);
    }

    [Fact]
    public void An_error_raised_as_a_warning_is_a_warning()
    {
        using var warnings = Warnings.Capture();
        Warnings.Note(Diagnostic.Error(new DiagnosticCode("test.error"), "went ahead"));
        Assert.Equal(Severity.Warning, Assert.Single(warnings.Diagnostics).Severity);
    }
}
