using ShapeFactory = Kerf.Construction.ShapeFactory;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;

public class StepNestedPointTests
{
    // GitHub issue 129's six cases: the point is in the file once and read back, wherever it is nested and whatever is beside it
    [Fact]
    public void ExportStep_keeps_a_point_nested_with_a_face_or_a_curve()
    {
        var at = new Point3D(30, 3, 0);
        Shape box = ((Part)new Box(10, 10, 10)).Shape;
        Shape disc = ((Sketch)new Circle(5)).Faces()[0];
        Shape line = ((ModelShape)new Line(new Point3D(0, 20, 0), new Point3D(10, 20, 0))).Shape;
        Shape point = ShapeFactory.VertexAt(at);
        (string Name, ModelShape Shape)[] cases =
        [
            ("disc and point", new Sketch([disc, point])),
            ("disc and point, nested", new Sketch([new Sketch([disc, point]).Shape])),
            ("line and point, nested", new Sketch([new Sketch([line, point]).Shape])),
            ("point alone, nested beside a box", new Part([box, new Sketch([point]).Shape])),
            ("box, disc and point", new Part([box, disc, point])),
            ("box, and disc and point together", new Part([box, new Sketch([disc, point]).Shape])),
        ];
        foreach (var (name, shape) in cases)
        {
            var stream = new MemoryStream();
            var written = Exporters3D.ExportStep(shape, stream);
            Assert.True(written.IsSuccess, name);
            Assert.Empty(written.Diagnostics);
            int times = System.Text.Encoding.ASCII.GetString(stream.ToArray()).Split("(30.,3.,0.)").Length - 1;
            Assert.True(times == 1, $"{name}: the point is in the file {times} times");
            stream.Position = 0;
            var read = Importers.ImportStep(stream);
            Assert.True(read.IsSuccess, name);
            Assert.True(shape.Vertices().Count == read.Value.Vertices().Count, $"{name}: {read.Value.Vertices().Count} vertices read back of {shape.Vertices().Count}");
            Assert.Single(read.Value.Vertices(), v => v.Point.DistanceTo(at) < 1e-9);
        }
    }
}
