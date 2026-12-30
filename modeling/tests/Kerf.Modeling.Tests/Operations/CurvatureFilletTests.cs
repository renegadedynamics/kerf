// Curvature-continuous fillets (lane FSH) on Kerf.Modeling's objects: the option handed on, its assurance, its refusals and what follows it. The shapes and
// volumes themselves are held to closed forms in the kernel's CurvatureFilletTests

using Kerf.Fillets;
using Kerf.Measurement;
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

    /// <summary>
    /// Both options reach the kernel by every way of asking: near the origin, placed and drawn far off, by edges, by each edge's own radius, and by the part's own methods. A part whose corners
    /// are tighter than the radius is refused with a message that takes both; without <see cref="TightCorners"/> it would say another thing, and without the section it would be built.
    /// </summary>
    [Theory]
    [InlineData("by the origin")]
    [InlineData("placed far off")]
    [InlineData("drawn far off")]
    public void Both_options_arrive_by_every_way(string where)
    {
        var both = Curved with { TightCorners = TightCorners.Collapse };
        Part block = Block();
        Part body = Fillet(block, block.Edges().ParallelTo(Axis3D.ZAxis), 1.7).Value;
        var far = Placement.Translation(1e6, -2e6, 0);
        body = where switch
        {
            "placed far off" => far * body,
            "drawn far off" => new Part(Kerf.Construction.ShapeTransforms.Transformed(body.Shape, far.Transform, copyGeometry: true).Value.Shape),
            _ => body,
        };
        Edge[] end = [.. body.Edges().GroupBy(Axis3D.ZAxis).Last()];
        Result<Part>[] asked =
        [
            Fillet(body, end, 3, both),
            Fillet(body, end.Select(static e => new EdgeFillet(e, 3)), both),
            Failures.Try(() => body.Fillet(end, 3, both)),
            Failures.Try(() => body.Fillet(end.Select(static e => new EdgeFillet(e, 3)), both)),
        ];
        foreach (var made in asked)
        {
            Assert.True(made.IsFailure);
            Assert.Contains("isn't made together with FilletSection.Curvature", made.Error!.Message, StringComparison.Ordinal);
            Assert.Contains("TightCorners.Collapse", made.Error.Message, StringComparison.Ordinal);
        }
        // A law is refused with this section before any corner is looked at
        Assert.Contains("varies", Fillet(body, end, RadiusLaw.Linear(1, 3), both).Error!.Message, StringComparison.Ordinal);
        Assert.True(Fillet(body, end, 3, both with { Section = FilletSection.Circular }).IsSuccess);
        // Each option stays when the other or the fit is set
        Assert.Equal((FilletSection.Curvature, TightCorners.Collapse), (both with { Tolerance = 1e-4 }) is var o ? (o.Section, o.TightCorners) : default);
        var kernel = both.KernelFor(body.Shape, 3);
        Assert.Equal((FilletSection.Curvature, TightCorners.Collapse), (kernel.Section, kernel.TightCorners));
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
        Assert.Contains("edges that meet at a corner aren't made with FilletSection.Curvature yet", failed.Error.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("smaller radius", failed.Error.Message, StringComparison.Ordinal);
        Assert.Contains(failed.Diagnostics, d => d.Code == FilletDiagnostics.SectionNotBuilt);
    }

    /// <summary>An inside edge of a closed hollow box, its walls added outside: the skin's rounded corners are parts of balls centred on the edge's own ends, and lie
    /// the wall's thickness off, past those ends.</summary>
    [Theory]
    [InlineData(2.684, 0.423)]
    [InlineData(1.15, 0.6)]
    public void An_inside_edge_of_a_closed_hollow_box_is_built(double wall, double radius)
    {
        var hollow = Hollow(new Box(28.526, 24.526, 13.432), wall).Value;
        Assert.Equal(8, hollow.Faces().Count(f => f.ToSurface().Value.Kind == SurfaceKind.Sphere));
        var edge = hollow.Edges().Single(e => e.Center().IsNear(new Point3D(-14.263, 0, 6.716), 1e-6));
        var made = Fillet(hollow, [edge], radius, Curved).Value;
        Assert.True(made.IsValid);
        // Shape.Volume is integrated to a millionth of each face's part, 1.6e-5 mm3 out here: so by the kernel's finer measure, against the box's own closed form
        const double a = 28.526, b = 24.526, c = 13.432;
        double skin = 2 * (a * b + b * c + c * a) * wall + Math.PI * wall * wall * (a + b + c) + 4 * Math.PI / 3 * wall * wall * wall;
        double measured = made.Shape.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;
        Assert.Equal(skin + (1 - Math.PI / 4) * radius * radius * b, measured, 1e-6);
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
