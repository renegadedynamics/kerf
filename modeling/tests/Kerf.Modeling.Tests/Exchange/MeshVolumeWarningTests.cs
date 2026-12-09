using Kerf.Exchange;
using Kerf.Modeling.Tests.Examples.Build123d;
using Ops = Kerf.Modeling.Operations;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;

/// <summary>
/// The kernel's <c>mesh.volume-short</c> (its decisions 54001 and 54002), passed on where the layer meshes: a closed solid's
/// mesh short of the solid by more than 5% of its volume warns, from <c>Triangulate</c> and <c>Tessellate</c> to
/// <see cref="Warnings"/>, and from the exporters in their results. The gallery's models and ordinary parts at the layer's
/// defaults don't.
/// </summary>
public class MeshVolumeWarningTests(ITestOutputHelper output)
{
    private const string Code = "mesh.volume-short";

    // The kernel review's ruled loft (lane RING): ellipses 5 x 0.5 at 0, 90 and 180 degrees of a ring of radius 100, each
    // square to the ring, its long axis the ring's
    private static Part ThinLoft()
    {
        var sections = new[] { 0.0, 90, 180 }.Select(degrees =>
        {
            double t = degrees * Math.PI / 180;
            var frame = new Frame3D(new Point3D(100 * Math.Cos(t), 100 * Math.Sin(t), 0), new Direction3D(-Math.Sin(t), Math.Cos(t), 0), new Direction3D(0, 0, 1));
            return (Shape)global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(Ellipse3D.FromRadii(frame, 5, 0.5))).Value]).Value;
        }).ToList();
        return new Part([(Solid)global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = true }).Value.Shape]);
    }

    [Fact]
    public void The_thin_loft_triangulated_at_the_defaults_warns()
    {
        // At the layer's default, a thousandth of the diagonal (0.22 here), the mesh is 12.8% short
        using var warnings = Warnings.Capture();
        ThinLoft().Triangulate();
        var raised = Assert.Single(warnings.Diagnostics, w => w.Code.Value == Code);
        Assert.Contains("% less volume than the solid", raised.Message);
        Assert.Contains("Mesh it with a finer deflection", raised.Message);
    }

    [Fact]
    public void The_thin_loft_tessellated_coarsely_warns()
    {
        using var warnings = Warnings.Capture();
        ThinLoft().Tessellate(0.15, Angle.FromRadians(0.5));
        Assert.Single(warnings.Diagnostics, w => w.Code.Value == Code);
    }

    public static TheoryData<string> Exporters => ["stl", "glb", "3mf"];

    [Theory]
    [MemberData(nameof(Exporters))]
    public void An_exporter_carries_the_warning(string format)
    {
        var part = ThinLoft();
        var stream = new MemoryStream();
        Result written = format switch
        {
            "stl" => Exporters3D.ExportStl(part, stream, new StlWriteOptions { LinearDeflection = 0.15, AngularDeflection = Angle.FromRadians(0.5) }),
            "glb" => Exporters3D.ExportGltf(part, stream, new GltfWriteOptions { LinearDeflection = 0.15, AngularDeflection = Angle.FromRadians(0.5) }),
            _ => Exporters3D.ExportThreeMf(part, stream, new ThreeMfWriteOptions { LinearDeflection = 0.15, AngularDeflection = Angle.FromRadians(0.5) }),
        };
        Assert.True(written.IsSuccess);
        Assert.Single(written.Diagnostics, d => d.Code.Value == Code);
    }

    // The gallery's models (build123d's examples) and ordinary parts: none warns at the layer's defaults, for
    // Triangulate (0.1% of the diagonal, 0.2 radians) or the exporters (0.01 mm, 0.1 radians)
    private static IEnumerable<(string Name, Part Part)> Ordinary()
    {
        yield return ("box", new Box(10, 10, 10));
        yield return ("cylinder", new Cylinder(5, 10));
        yield return ("thin rod", new Cylinder(0.2, 100));
        yield return ("sphere", new Sphere(5));
        yield return ("cone", new Cone(5, 0, 10));
        yield return ("torus", new Torus(10, 2));
        yield return ("o-ring", new Torus(20, 0.5));
        var box = new Box(10, 10, 10);
        yield return ("filleted box", (Part)Ops.Fillet(box, box.Edges(), 2).Value);
        yield return ("chamfered box", (Part)Ops.Chamfer(box, box.Edges(), 1).Value);
        yield return ("boxes on faces", GalleryTests.BoxesOnFaces());
        yield return ("multiple workplanes", GalleryTests.MultipleWorkplanes());
        yield return ("lego", GalleryTests.Lego());
        yield return ("pillow block", GalleryTests.PillowBlock());
        yield return ("circuit board", GalleryTests.CircuitBoard());
        yield return ("din rail", GalleryTests.DinRail());
        yield return ("intersecting pipes", GalleryTests.IntersectingPipes());
        yield return ("pegboard hook", GalleryTests.PegboardHook());
        yield return ("spring", GalleryTests.Spring());
        int i = 0;
        foreach (var solid in GalleryTests.PlatonicSolids())
            yield return ($"platonic {i++}", solid);
        yield return ("heat exchanger", GalleryTests.HeatExchanger().Exchanger);
        yield return ("vase", GalleryTests.Vase());
        yield return ("key cap", GalleryTests.KeyCap());
        yield return ("handle", GalleryTests.Handle());
        yield return ("cast bearing unit", GalleryTests.CastBearingUnit());
        yield return ("tea cup", GalleryTests.TeaCup());
        var (body, cab) = GalleryTests.ToyTruck();
        yield return ("toy truck body", body);
        yield return ("toy truck cab", cab);
    }

    // The mesh's shortfall as a percentage of the part's volume, by the triangles as the kernel gives them
    private static double Shortfall(Part part, Kerf.Meshing.MeshOptions options)
    {
        var mesh = Kerf.Meshing.Mesher.Mesh(part.Shape, options).Value;
        double volume = 0;
        foreach (var face in mesh.Faces)
        {
            var nodes = face.ToNodeArray();
            foreach (var t in face.ToTriangleArray())
            {
                var (a, b, c) = (nodes[t.A], nodes[t.B], nodes[t.C]);
                volume += (a.X * (b.Y * c.Z - b.Z * c.Y) - a.Y * (b.X * c.Z - b.Z * c.X) + a.Z * (b.X * c.Y - b.Y * c.X)) / 6;
            }
        }
        return (part.Volume - Math.Abs(volume)) / part.Volume * 100;
    }

    [Fact]
    public void Ordinary_parts_and_the_gallery_dont_warn_at_the_defaults()
    {
        var warned = new List<string>();
        foreach (var (name, part) in Ordinary())
        {
            using (var warnings = Warnings.Capture())
            {
                part.Triangulate();
                if (warnings.Diagnostics.Where(w => w.Code.Value == Code).Select(w => w.Message).FirstOrDefault() is { } message)
                    warned.Add($"{name} (Triangulate): {message}");
            }

            Result written = Exporters3D.ExportStl(part, new MemoryStream());
            if (written.Diagnostics.Where(d => d.Code.Value == Code).Select(d => d.Message).FirstOrDefault() is { } said)
                warned.Add($"{name} (ExportStl): {said}");
            output.WriteLine(FormattableString.Invariant($"{name}: {Shortfall(part, Kerf.Meshing.MeshOptions.For(part)):F3}% at the defaults, {Shortfall(part, new Kerf.Meshing.MeshOptions { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.1) }):F3}% at the exporters'"));
        }

        Assert.True(warned.Count == 0, string.Join("\n", warned));
    }
}
