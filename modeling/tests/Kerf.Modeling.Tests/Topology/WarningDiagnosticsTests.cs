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
        var part = new Part(new Box(10, 10, 10).SingleSolid());
        using var warnings = Warnings.Capture();
        Assert.Empty(part.Faces(Select.New));
        // Before: the words alone, "Select.New selected nothing: this Part has no record …"
        var warning = Assert.Single(warnings.Diagnostics);
        Assert.Equal(ModelingDiagnostics.NoHistory, warning.Code);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.Equal(warnings.Messages[0], warning.Message);
        Assert.StartsWith("Select.New selected nothing", warning.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_kernels_warning_keeps_its_shapes()
    {
        // A cylinder's top edge filleted at 0.3, meshed at a relative deflection of 0.005: the fillet's torus is further from its
        // surface than that (MeshDeflectionWarningTests), and the warning names it
        var cylinder = new Cylinder(10, 40);
        var part = Operations.Fillet(cylinder.Edges().Where(GeomType.Circle).GroupBy(Axis.Z).Last(), 0.3).Value;
        using var warnings = Warnings.Capture();
        part.Tessellate(0.005, 0.5);
        var warning = Assert.Single(warnings.Diagnostics);
        Assert.Equal("meshing.deflection-exceeded", warning.Code.Value);
        Assert.NotEmpty(warning.Shapes);
        Assert.All(warning.Shapes, s => Assert.Equal(ShapeType.Face, s.Type));
    }

    [Fact]
    public async Task Nested_scopes_and_tasks_see_the_same_diagnostics()
    {
        var code = new DiagnosticCode("test.warning");
        using var outer = Warnings.Capture();
        using (var inner = Warnings.Capture())
        {
            Warnings.Note(Diagnostic.Warning(code, "inside").WithShapes(Vertex.Make(new Point3D(1, 2, 3))));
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
    public void An_error_raised_as_a_warning_is_a_warning()
    {
        using var warnings = Warnings.Capture();
        Warnings.Note(Diagnostic.Error(new DiagnosticCode("test.error"), "went ahead"));
        Assert.Equal(Severity.Warning, Assert.Single(warnings.Diagnostics).Severity);
    }
}
