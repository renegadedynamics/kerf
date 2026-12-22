using Kerf.Exchange;
using Kerf.Meshing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Exchange;

using MeshOptions = Kerf.Meshing.MeshOptions;
using ShapeMesh = Kerf.Meshing.ShapeMesh;
using Triangle = Kerf.Meshing.MeshTriangle;

using Kerf.Modeling;

/// <summary>
/// Swarf's request 47 (the kernel's decision 2704): a mesh is closed whenever its solid is, whatever placements its faces
/// or the solid carry, through <see cref="Mesher"/> and every writer; and a solid placed rigidly meshes as its as-drawn
/// mesh, moved. The faces either side of an edge gave its points through their own placements, each composed with the
/// solid's, and rounded them apart by about 1e-15: open along those edges once a Join of moved parts was turned.
/// </summary>
public class PlacedMeshTests
{
    private static readonly MeshOptions Options = new() { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(15 * Math.PI / 180) };

    // Request 47's part: a Join of two boxes each moved before the Boolean, so its faces carry placements of their own
    private static Shape Part47() =>
        (new Part(global::Kerf.Construction.Primitives.Box(40, 20, 10).Value.Shape.Moved(Placement.Translation(new Vector3D(-20, -10, 0)))) +
         (Shape)global::Kerf.Construction.Primitives.Box(5, 5, 5).Value.Shape.Moved(Placement.Translation(new Vector3D(12.5, 2.5, 10)))).Shape;

    private static readonly Vector3D Up = new(0, 0, 10);

    // The placements the request measured, by name: those that opened its part, and those that didn't
    public static TheoryData<string> Placements =>
    [
        "quarter turn then move", "half turn then move", "one location", "one datum", "mirror after", "turn, move, turn",
        "move", "turn", "move then turn", "two quarter turns", "30 about Z then move", "33 about a tilted axis then move",
        "mirror before", "scale before",
    ];

    private static Shape Placed(Shape part, string placement) => placement switch
    {
        "quarter turn then move" => part.Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Translated(Up),
        "half turn then move" => part.Rotated(Axis3D.XAxis, Angle.FromDegrees(180)).Translated(Up),
        "one location" => part.Moved(Placement.Translation(new Vector3D(0, 0, 10)) * Placement.At(new Point3D(0, 0, 0)) * Placement.Rotation(new Axis3D(Point3D.Origin, (new Vector3D(1, 0, 0)).ToDirection()), Angle.FromDegrees(90))),
        "one datum" => part.Located(Placement.FromTransform(part.Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Translated(Up).Placement.Transform)),
        "mirror after" => part.Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Translated(Up).Mirrored(Frame3D.YZ),
        "turn, move, turn" => part.Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Translated(Up).Rotated(Axis3D.ZAxis, Angle.FromDegrees(90)),
        "move" => part.Translated(Up),
        "turn" => part.Rotated(Axis3D.XAxis, Angle.FromDegrees(90)),
        "move then turn" => part.Translated(Up).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)),
        "two quarter turns" => part.Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Rotated(Axis3D.YAxis, Angle.FromDegrees(90)),
        "30 about Z then move" => part.Rotated(Axis3D.ZAxis, Angle.FromDegrees(30)).Translated(Up),
        "33 about a tilted axis then move" => part.Rotated(Axis3D.Through(new Point3D(3, -2, 1), new Vector3D(1, 1, 2)), Angle.FromDegrees(33)).Translated(Up),
        "mirror before" => part.Mirrored(Frame3D.YZ).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Translated(Up),
        _ => part.Scaled(2).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Translated(Up),
    };

    // The mesh's open edges, read by its points' indices and by their values, as a slicer reads an STL
    private static void AssertClosed(ShapeMesh mesh, string what)
    {
        var byIndex = new MeshFileReading.Mesh([.. Enumerable.Range(0, mesh.PointCount).Select(i => (mesh.PointPositions.Span[3 * i], mesh.PointPositions.Span[3 * i + 1], mesh.PointPositions.Span[3 * i + 2]))],
                                               [.. mesh.ToPointTriangleArray().Select(t => new[] { t.A, t.B, t.C })]);
        Assert.True(byIndex.OpenEdges() == 0, $"{what}: {byIndex.OpenEdges()} open edges by the points' indices");
        Assert.True(byIndex.Joined().OpenEdges() == 0, $"{what}: {byIndex.Joined().OpenEdges()} open edges by the points' values");
        // A face's nodes at a pole or apex are one point, so their triangles there have no area, as before: left out
        var nodes = MeshFileReading.Nodes(mesh).Joined().WithoutSlivers();
        Assert.True(nodes.OpenEdges() == 0, $"{what}: {nodes.OpenEdges()} open edges by the face nodes' values");
        Assert.True(byIndex.Volume() > 0, $"{what}: faces in");
    }

    [Theory]
    [MemberData(nameof(Placements))]
    public void Request_47s_part_placed_is_closed(string placement)
    {
        AssertClosed(Mesher.Mesh(Placed(Part47(), placement), Options).Value, placement);
    }

    [Theory]
    [MemberData(nameof(Placements))]
    public void A_join_or_a_cut_of_the_part_placed_is_closed(string placement)
    {
        // The turned placements are carried inside the result, on its faces: the solid's own placement can't mend it
        Shape placed = Placed(Part47(), placement);
        Shape box = global::Kerf.Construction.Primitives.Box(5, 5, 5).Value.Shape.Moved(Placement.Translation(new Vector3D(-2.5, -2.5, -2.5)));
        AssertClosed(Mesher.Mesh((new Part(placed) + new Part(box)).Shape, Options).Value, placement + ", joined");
        AssertClosed(Mesher.Mesh((new Part(placed) - new Part(box)).Shape, Options).Value, placement + ", cut");
    }

    // Solids to place: a primitive of each kind of face, request 47's part, a hole, a fillet of a join, an ellipse
    public static TheoryData<string> Solids => ["box", "cylinder", "sphere", "cone", "torus", "part 47", "hole", "fillet of a join", "ellipse"];

    private static Shape Solid_(string name) => name switch
    {
        "box" => new Box(10, 20, 30).Shape,
        "cylinder" => new Cylinder(5, 12).Shape,
        "sphere" => new Sphere(6).Shape,
        "cone" => new Cone(5, 0, 12).Shape,
        "torus" => new Torus(10, 3).Shape,
        "part 47" => Part47(),
        "hole" => (new Box(30, 30, 10) - Placement.Translation(4, 3, 0) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(20)) * new Cylinder(3, 12)).Shape,
        "fillet of a join" => new Part(Part47()) is var joined ? Fillet(joined, joined.Edges().GroupBy(Axis3D.ZAxis).Last(), 1).Value.Shape : default,
        _ => Extrude((Sketch)(Placement.Translation(12, 0, 0) * new Ellipse(8, 3)), 6).Value.Shape,
    };

    // Swarf's guard: each solid turned then moved, moved then turned, turned about an axis beside the origin, and turned,
    // moved and joined to itself moved 1 mm
    public static TheoryData<string, string> Guard
    {
        get
        {
            var data = new TheoryData<string, string>();
            foreach (string solid in Solids)
            {
                foreach (string how in new[] { "turn then move", "move then turn", "turn beside", "joined to itself" })
                {
                    data.Add(solid, how);
                }
            }

            return data;
        }
    }

    private static Shape Guarded(Shape solid, string how) => how switch
    {
        "turn then move" => solid.Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Translated(Up),
        "move then turn" => solid.Translated(Up).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)),
        "turn beside" => solid.Rotated(Axis3D.Through(new Point3D(25, 0, 0), new Vector3D(0, 1, 0)), Angle.FromDegrees(90)),
        _ => (new Part(solid.Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Translated(Up)) + new Part(solid.Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Translated(Up).Translated(new Vector3D(1, 0, 0)))).Shape,
    };

    [Theory]
    [MemberData(nameof(Guard))]
    public void Every_solid_placed_is_closed(string solid, string how)
    {
        Shape drawn = Solid_(solid);
        Assert.True(drawn.IsValid);
        AssertClosed(Mesher.Mesh(drawn, Options).Value, solid);
        AssertClosed(Mesher.Mesh(Guarded(drawn, how), Options).Value, $"{solid}, {how}");
    }

    [Theory]
    [MemberData(nameof(Solids))]
    public void A_solid_placed_rigidly_meshes_as_drawn_moved(string solid)
    {
        Shape drawn = Solid_(solid);
        foreach (string placement in new[] { "quarter turn then move", "turn, move, turn", "33 about a tilted axis then move", "move then turn", "mirror after" })
        {
            Shape placed = Placed(drawn, placement);
            Placement own = placed.Placement;
            ShapeMesh asDrawn = Mesher.Mesh(placed.Located(new Placement()), Options).Value;
            ShapeMesh mesh = Mesher.Mesh(placed, Options).Value;

            // The same triangles on the same points, each point the as-drawn one moved once in double precision
            Assert.Equal(asDrawn.ToPointTriangleArray(), mesh.ToPointTriangleArray().Select(t => own.Transform.IsNegative ? new Triangle(t.A, t.C, t.B) : t));
            Point3D[] moved = [.. asDrawn.ToPointArray().Select(p => p.Transformed(own.Transform))];
            Assert.Equal(moved, mesh.ToPointArray());
            Assert.Equal(moved.SelectMany(p => new[] { (float)p.X, (float)p.Y, (float)p.Z }), mesh.PointPositions.ToArray());
        }
    }

    // ---- the writers ----

    public static TheoryData<string> Writers => ["stl", "stl text", "3mf", "obj", "glb", "stl of a shape", "3mf of a shape", "obj of a shape", "glb of a shape"];

    private static MeshFileReading.Mesh Written(string writer, Shape shape, ShapeMesh mesh)
    {
        var stream = new MemoryStream();
        ModelNode node = writer.EndsWith("of a shape", StringComparison.Ordinal) ? ModelNode.Part(shape, "part") : ModelNode.Part(mesh.ToTriangleMesh()!, "part");
        Result written = writer.Split(' ')[0] switch
        {
            "stl" when writer == "stl text" => Stl.Write(mesh.ToTriangleMesh()!, stream, new StlWriteOptions { Ascii = true }),
            "stl" => Stl.Write(node, stream, new StlWriteOptions { LinearDeflection = 0.01, AngularDeflection = Options.AngularDeflection }),
            "3mf" => ThreeMf.Write(node, stream, new ThreeMfWriteOptions { LinearDeflection = 0.01, AngularDeflection = Options.AngularDeflection }),
            "obj" => Obj.Write(node, stream, options: new ObjWriteOptions { LinearDeflection = 0.01, AngularDeflection = Options.AngularDeflection!.Value }),
            _ => Gltf.Write(node, stream, new GltfWriteOptions { LinearDeflection = 0.01, AngularDeflection = Options.AngularDeflection }),
        };
        Assert.True(written.IsSuccess, string.Join("; ", written.Diagnostics));
        byte[] data = stream.ToArray();
        return writer switch
        {
            "stl text" => MeshFileReading.TextStl(data),
            _ when writer.StartsWith("stl", StringComparison.Ordinal) => MeshFileReading.BinaryStl(data),
            _ when writer.StartsWith("3mf", StringComparison.Ordinal) => Assert.Single(MeshFileReading.ThreeMf(data).Objects),
            _ when writer.StartsWith("obj", StringComparison.Ordinal) => MeshFileReading.Obj(data),
            _ => MeshFileReading.Glb(data),
        };
    }

    [Theory]
    [MemberData(nameof(Writers))]
    public void Every_writer_writes_request_47s_part_placed_closed(string writer)
    {
        foreach (string placement in new[] { "quarter turn then move", "half turn then move", "mirror after", "turn, move, turn" })
        {
            Shape placed = Placed(Part47(), placement);
            ShapeMesh mesh = Mesher.Mesh(placed, Options).Value;
            MeshFileReading.Mesh file = Written(writer, placed, mesh);
            // 3MF and OBJ are closed by their indices; STL and glTF, which keep no shared vertices, by their points' values
            if (writer.StartsWith("3mf", StringComparison.Ordinal) || writer.StartsWith("obj", StringComparison.Ordinal))
            {
                Assert.Equal(0, file.OpenEdges());
            }

            Assert.Equal(0, file.Joined().OpenEdges());
            Assert.Equal(mesh.ToPointTriangleArray().Length, file.Triangles.Count);
        }
    }

    [Fact]
    public void A_3mf_of_meshes_names_each_body_an_item_at_no_transform_marked()
    {
        ShapeMesh a = Mesher.Mesh(Placed(Part47(), "quarter turn then move"), Options).Value;
        ShapeMesh b = Mesher.Mesh(new Cylinder(5, 12).Shape.Translated(new Vector3D(60, 0, 0)), Options).Value;
        var stream = new MemoryStream();
        Assert.True(ThreeMf.Write([ModelNode.Part(a.ToTriangleMesh()!, "bracket"), ModelNode.Part(b.ToTriangleMesh()!, "peg")], stream, new ThreeMfWriteOptions { Producer = "Written by a test" }).IsSuccess);
        var (objects, model) = MeshFileReading.ThreeMf(stream.ToArray());

        Assert.Equal(2, objects.Count);
        Assert.All(objects, o => Assert.Equal(0, o.OpenEdges()));
        var named = model.Descendants().Where(e => e.Name.LocalName == "object").Select(e => (string?)e.Attribute("name")).ToList();
        Assert.Equal(new string?[] { "bracket", "peg" }, named);
        var items = model.Descendants().Where(e => e.Name.LocalName == "item").ToList();
        Assert.Equal(2, items.Count);
        Assert.All(items, i => Assert.Null(i.Attribute("transform")));
        Assert.Equal("Written by a test", model.Descendants().Single(e => e.Name.LocalName == "metadata" && (string?)e.Attribute("name") == "Application").Value);
        Assert.Equal("millimeter", (string?)model.Root!.Attribute("unit"));
        // The points where the meshes have them, as single precision, never with an exponent
        Assert.DoesNotContain(model.Descendants().Where(e => e.Name.LocalName == "vertex").SelectMany(v => v.Attributes()), x => x.Value.Contains('E', StringComparison.Ordinal));
        Assert.Equal(a.PointPositions.ToArray(), objects[0].Points.SelectMany(p => new[] { p.X, p.Y, p.Z }));
    }

    [Fact]
    public void An_stl_carries_its_mark_or_none()
    {
        ShapeMesh mesh = Mesher.Mesh(new Box(10, 10, 10).Shape, Options).Value;
        var marked = new MemoryStream();
        Assert.True(Stl.Write(mesh.ToTriangleMesh()!, marked, new StlWriteOptions { Producer = "Binary STL in millimetres. Written by a test" }).IsSuccess);
        Assert.Equal("Binary STL in millimetres. Written by a test", System.Text.Encoding.ASCII.GetString(marked.ToArray(), 0, 80).TrimEnd('\0'));
        var unmarked = new MemoryStream();
        Assert.True(Stl.Write(mesh.ToTriangleMesh()!, unmarked, new StlWriteOptions { Producer = "" }).IsSuccess);
        Assert.All(unmarked.ToArray().Take(80), b => Assert.Equal(0, b));
        Assert.ThrowsAny<ArgumentException>(() => new StlWriteOptions { Producer = "solid by name" });
        Assert.ThrowsAny<ArgumentException>(() => new StlWriteOptions { Producer = new string('x', 81) });
        Assert.ThrowsAny<ArgumentException>(() => new StlWriteOptions { LinearDeflection = 0 });
        // The layer's options refuse the same as they are set
        Assert.ThrowsAny<ArgumentException>(() => new StlWriteOptions { Producer = "solid by name" });
        Assert.ThrowsAny<ArgumentException>(() => new ThreeMfWriteOptions { Producer = "Écrit" });
        Assert.ThrowsAny<ArgumentException>(() => new GltfWriteOptions { Producer = new string('x', 81) });
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void An_stl_reads_back_as_the_same_triangles(bool ascii)
    {
        ShapeMesh mesh = Mesher.Mesh(Placed(Part47(), "quarter turn then move"), Options).Value;
        var stream = new MemoryStream();
        Assert.True(Stl.Write(mesh.ToTriangleMesh()!, stream, new StlWriteOptions { Ascii = ascii }).IsSuccess);
        MeshFileReading.Mesh written = ascii ? MeshFileReading.TextStl(stream.ToArray()) : MeshFileReading.BinaryStl(stream.ToArray());
        stream.Position = 0;
        TriangleMesh read = Stl.Read(stream).Value;
        Assert.Equal(written.Corners(), MeshFileReading.Nodes(read).Corners());
        Assert.Equal(0, MeshFileReading.Nodes(read).OpenEdges());
    }

    [Fact]
    public void A_glb_reads_back_as_the_same_triangles()
    {
        ShapeMesh mesh = Mesher.Mesh(Placed(Part47(), "quarter turn then move"), Options).Value;
        var stream = new MemoryStream();
        Assert.True(Gltf.Write(ModelNode.Part(mesh.ToTriangleMesh()!, "part"), stream).IsSuccess);
        MeshFileReading.Mesh written = MeshFileReading.Glb(stream.ToArray());
        stream.Position = 0;
        ModelNode read = Gltf.Read(stream).Value;
        // glTF is in metres, Y up: the reader turns it back to millimetres, Z up, so compare by the points' values joined
        TriangleMesh back = (read.Mesh ?? read.Children[0].Mesh)!;
        Assert.Equal(written.Triangles.Count, back.TriangleCount);
        Assert.Equal(0, MeshFileReading.Nodes(back).Joined().OpenEdges());
    }
}
