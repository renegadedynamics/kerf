// Curvature-continuous fillets (lane FSH) on Kerf.Modeling's objects: the option handed on, its assurance, its refusals and what follows it. The shapes and
// volumes themselves are held to closed forms in the kernel's CurvatureFilletTests

using Kerf.Fillets;
using Kerf.Meshing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

public class CurvatureFilletTests
{
    private static readonly ModelFilletOptions Curved = new() { Section = FilletSection.Curvature };

    // 40 by 30 by 20, its top front edge along x at y = -15, z = 10
    private static Box Block() => new(40, 30, 20);

    private static Edge Front(Part part) => part.Edges().Single(e => e.Center().IsNear(new Point3D(0, -15, 10), 1e-6));

    [Fact]
    public void It_takes_off_what_a_circular_round_does_and_says_how_close_it_is()
    {
        var block = Block();
        var made = Fillet(block, [Front(block)], 3, Curved).Value;
        Assert.Equal(23922.743338823, made.Volume, 1e-5);
        Assert.True(made.IsValid);
        Assert.Equal(AssuranceClass.Measured, made.Assurance.Class);
        var figure = Assert.Single(made.Assurance.Faces);
        Assert.Equal(FigureReference.Section, figure.Against);
        Assert.InRange(figure.Deviation.Value, 0, 1e-9);
        Assert.True(made.Verify().Value.Class <= AssuranceClass.Measured);
        // Edge by edge the same
        var each = Fillet(block, [new EdgeFillet(Front(block), 3)], Curved).Value;
        Assert.Equal(made.Volume, each.Volume, 1e-9);
        Assert.Equal(FigureReference.Section, Assert.Single(each.Assurance.Faces).Against);
        Assert.Equal(FilletSection.Circular, ModelFilletOptions.Default.Section);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ModelFilletOptions { Section = (FilletSection)5 });
    }

    [Fact]
    public void A_refusal_says_why_first()
    {
        var block = Block();
        var side = block.Edges().Single(e => e.Center().IsNear(new Point3D(20, 0, 10), 1e-6));
        var failed = Fillet(block, [Front(block), side], 3, Curved);
        Assert.True(failed.IsFailure);
        Assert.Equal(ModelingDiagnostics.FilletFailed, failed.Error!.Code);
        Assert.Contains("curvature-continuous", failed.Error.Message, StringComparison.Ordinal);
        Assert.Contains("the corner their rounds would leave isn't built", failed.Error.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("smaller radius", failed.Error.Message, StringComparison.Ordinal);
        Assert.Contains(failed.Diagnostics, d => d.Code == FilletDiagnostics.SectionNotBuilt);
    }

    [Fact]
    public void Other_steps_take_it()
    {
        var block = Block();
        var made = Fillet(block, [Front(block)], 3, Curved).Value;
        using var file = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(made, file).IsSuccess);
        file.Position = 0;
        var back = Importers.ImportStep(file).Value;
        Assert.True(back.IsValid);
        Assert.Equal(made.Volume, back.Volume, 1e-6);

        Assert.True(Offset(made, 0.5).Value.IsValid);
        Assert.True(Hollow(made, 0.5).Value.IsValid);
        // Its own end edge rounded again
        var end = made.Edges().Single(e => e.Center().X > 19.9 && e.ToCurve().Kind == CurveKind.BSplineCurve);
        var again = Fillet(made, [end], 0.3).Value;
        Assert.True(again.IsValid);
        Assert.InRange(again.Volume, made.Volume - 1.5, made.Volume - 0.5);

        // A mesh of it to a distance: no further from the solid than that times its curved faces' area
        const double far = 0.005;
        var mesh = made.Shape.Mesh(new MeshOptions { LinearDeflection = far, AngularDeflection = Angle.FromDegrees(20) }).Value;
        double volume = 0;
        foreach (var face in mesh.Faces)
        {
            var nodes = face.ToNodeArray();
            volume += face.ToTriangleArray().Sum(t => (nodes[t.A] - Point3D.Origin).Dot((nodes[t.B] - Point3D.Origin).Cross(nodes[t.C] - Point3D.Origin)) / 6);
        }
        double curved = made.Faces().Where(f => f.ToSurface().Value.Kind != SurfaceKind.Plane).Sum(f => f.Area);
        Assert.Equal(made.Volume, volume, 1.01 * far * curved);
    }
}
