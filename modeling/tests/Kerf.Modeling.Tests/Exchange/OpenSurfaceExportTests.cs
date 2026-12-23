// An open surface written to STL, 3MF and glTF (issue 120): nothing said that it has no inside to print, and glTF's viewers
// draw it from one side only. STL and 3MF warn, naming the part, and glTF gives such faces a material drawn from both sides
// (decision 83305); closed solids are written and said as before.
using System.Text;
using System.Text.Json;
using Kerf.Construction;
using Kerf.Exchange;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;

public class OpenSurfaceExportTests
{
    private static Shape Sheet => (Shape)(Sketch)new Rectangle(20, 10);

    private static Shape Box => (Shape)(Part)new Box(20, 10, 5);

    private static List<Diagnostic> Said(Result written)
    {
        Assert.True(written.IsSuccess, written.Error?.Message);
        return [.. written.Diagnostics.Where(d => d.Code == ExchangeDiagnostics.SurfaceNotClosed)];
    }

    private static List<Diagnostic> Stl(Shape shape) => Said(Exporters3D.ExportStl(shape, new MemoryStream()));

    private static List<Diagnostic> ThreeMf(Shape shape) => Said(Exporters3D.ExportThreeMf(shape, new MemoryStream()));

    private static JsonElement[] Materials(Shape shape)
    {
        var glb = new MemoryStream();
        Assert.Empty(Said(Exporters3D.ExportGltf(shape, glb)));
        var data = glb.ToArray();
        var json = JsonDocument.Parse(Encoding.UTF8.GetString(data, 20, BitConverter.ToInt32(data, 12))).RootElement;
        return json.TryGetProperty("materials", out var materials) ? [.. materials.EnumerateArray()] : [];
    }

    private static Shape Compound(params Shape[] shapes) => (Shape)TopoUtil.MakeCompound([.. shapes]);

    [Fact]
    public void A_sheet_is_said_to_enclose_nothing_and_drawn_from_both_sides()
    {
        foreach (var said in new[] { Stl(Sheet), ThreeMf(Sheet) })
        {
            var warning = Assert.Single(said);
            Assert.False(warning.IsError);
            Assert.Equal(1, warning.Values.Single(v => v.Name == "count").Value);
            Assert.Single(warning.Shapes);
        }
        Assert.True(Assert.Single(Materials(Sheet)).GetProperty("doubleSided").GetBoolean());
    }

    [Fact]
    public void A_box_with_a_side_missing_names_the_faces_left()
    {
        var shell = Compound([.. Box.Faces().Skip(1).Select(f => (Shape)f)]);
        Assert.Equal(5, Assert.Single(Stl(shell)).Values.Single(v => v.Name == "count").Value);
        Assert.Equal(5, Assert.Single(ThreeMf(shell)).Values.Single(v => v.Name == "count").Value);
    }

    [Fact]
    public void A_sheet_beside_a_solid_is_the_only_one_named()
    {
        var both = Compound(Box, Sheet.Located(Placement.Translation(new Vector3D(0, 0, 40))));
        Assert.Equal(1, Assert.Single(Stl(both)).Values.Single(v => v.Name == "count").Value);
        Assert.Single(Materials(both));
    }

    public static TheoryData<string> Closed => [.. new[] { "box", "sphere", "torus", "cone", "holed", "faces of a box, not sewn", "two boxes", "mirrored" }];

    [Theory]
    [MemberData(nameof(Closed))]
    public void Closed_shapes_say_nothing_and_need_no_material(string name)
    {
        Shape shape = name switch
        {
            "box" => Box,
            "sphere" => (Shape)(Part)new Sphere(7),
            "torus" => (Shape)(Part)new Torus(10, 3),
            "cone" => (Shape)(Part)new Cone(5, 0, 10),
            "holed" => (Shape)(new Box(20, 20, 10) - new Cylinder(3, 10)),
            "faces of a box, not sewn" => Compound([.. Box.Faces().Select(f => (Shape)f)]),
            "two boxes" => Compound(Box, Box.Located(Placement.Translation(new Vector3D(50, 0, 0)))),
            "mirrored" => (Shape)Operations.Mirror(Box, Frame3D.YZ).Value,
            _ => throw new ArgumentException(name),
        };
        Assert.Empty(Stl(shape));
        Assert.Empty(ThreeMf(shape));
        Assert.Empty(Materials(shape));
    }
}
