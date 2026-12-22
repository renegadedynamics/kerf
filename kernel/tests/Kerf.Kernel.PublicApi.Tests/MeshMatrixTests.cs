// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Decisions 2808 and 2809: wherever a shape holds a mesh (alone, beside a block, a compound down, split over two faces,
/// open), every public measure, Boolean, query and writer of the kernel's goes through one resolver and is right, or fails
/// with the mesh's own code. Every mesh here has a triangle wound against the rest and an inside-out piece, so a route
/// that read the triangles as they come, not through the mesh's checks, would be wrong and seen.
/// </summary>
public class MeshMatrixTests(Xunit.Abstractions.ITestOutputHelper output)
{
    // A 10 × 20 × 30 box with its third triangle wound the wrong way, and in the same mesh a 2 × 2 × 2 box at x = 20 wound
    // inside out: closed, 6008 enclosed once turned round, both warnings said
    internal static (double[] Points, int[] Corners) Wound()
    {
        var box = MeshSolidTests.Box(10, 20, 30);
        var small = MeshSolidTests.Box(2, 2, 2, 20);
        int[] c = (int[])box.Corners.Clone();
        (c[7], c[8]) = (c[8], c[7]);
        int[] s = (int[])small.Corners.Clone();
        for (int t = 0; t < s.Length; t += 3)
        {
            (s[t + 1], s[t + 2]) = (s[t + 2], s[t + 1]);
        }

        return MeshSolidTests.Join((box.Points, c), (small.Points, s));
    }

    private static Solid Block() => Solid.Box(5, 5, 5, new Frame3D(new Point3D(50, 0, 0), Direction3D.UnitZ)).Value;

    private static Face MeshFace() => new TriangleMesh(Wound().Points, Wound().Corners).ToFace();

    // The mesh's triangles over two faces, neither closed alone
    private static Shape Split()
    {
        var (p, c) = Wound();
        return Compound.Create([new TriangleMesh(p, c[..18]).ToFace(), new TriangleMesh(p, c[18..]).ToFace()]);
    }

    private static Face Open()
    {
        var (p, c) = Wound();
        return new TriangleMesh(p, c[3..]).ToFace();
    }

    public static TheoryData<string> Shapes => ["alone", "beside", "nested", "split", "split beside", "open beside"];

    private static (Shape Shape, bool Block, bool Open) Make(string name) => name switch
    {
        "alone" => (MeshFace(), false, false),
        "beside" => (Compound.Create([Block(), MeshFace()]), true, false),
        "nested" => (Compound.Create([Block(), Compound.Create([MeshFace()])]), true, false),
        "split" => (Split(), false, false),
        "split beside" => (Compound.Create([Block(), Split()]), true, false),
        "open beside" => (Compound.Create([Block(), Open()]), true, true),
        _ => throw new ArgumentException(name),
    };

    private static void Warned(IEnumerable<Diagnostic> diagnostics)
    {
        var codes = diagnostics.Select(d => d.Code).ToList();
        Assert.Contains(MeshDiagnostics.Flipped, codes);
        Assert.Contains(MeshDiagnostics.InsideOut, codes);
    }

    [Theory]
    [MemberData(nameof(Shapes))]
    public void Every_measure_counts_the_mesh_or_fails_with_its_code(string name)
    {
        var (shape, block, open) = Make(name);
        double volume = 6008 + (block ? 125 : 0), area = (open ? 2100 : 2200) + 24 + (block ? 150 : 0);
        Point3D centre = new((6000 * 5 + 8 * 21 + (block ? 125 * 52.5 : 0)) / volume, (6000 * 10 + 8 + (block ? 125 * 2.5 : 0)) / volume,
                             (6000 * 15 + 8 + (block ? 125 * 2.5 : 0)) / volume);
        double maxX = block ? 55 : 22;

        // Area and boxes are the triangles' whatever else is true
        Assert.Equal(area, shape.IntegrateArea().Value, 6);
        Assert.Equal(area, shape.Measure(Dimension.Area).Value.Mass, 6);
        _ = shape.CenterOfArea().Value;
        foreach (bool optimal in new[] { false, true })
        {
            BoundingBox box = shape.Bounds(optimal).Value;
            Assert.InRange(box.Minimum.X, -1e-5, 1e-9);
            Assert.InRange(box.Maximum.X, maxX - 1e-9, maxX + 1e-5);
            Assert.InRange(box.Maximum.Z, 30 - 1e-9, 30 + 1e-5);
            Assert.InRange(shape.CheckedBounds(optimal).Box.Maximum.X, maxX - 1e-9, maxX + 1e-5);
        }

        if (open)
        {
            Assert.Equal(MeshDiagnostics.Open, shape.IntegrateVolume().Error!.Code);
            Assert.Equal(MeshDiagnostics.Open, shape.Measure(Dimension.Volume).Error!.Code);
            Assert.Equal(MeshDiagnostics.Open, shape.ClassifyPoint(new Point3D(5, 5, 5)).Error!.Code);
            Assert.Equal(MeshDiagnostics.Open, shape.Distance(Block()).Error!.Code);
            return;
        }

        Assert.Equal(volume, shape.IntegrateVolume().Value, 6);
        MassProperties mass = shape.Measure(Dimension.Volume).Value;
        Assert.Equal(volume, mass.Mass, 6);
        Assert.True(mass.CenterOfMass.DistanceTo(centre) < 1e-6, $"{name}: centre {mass.CenterOfMass}, expected {centre}");
        Result<MassProperties> measured = shape.Measure(Dimension.Volume);
        Assert.Equal(volume, measured.Value.Mass, 6);
        Warned(measured.Diagnostics);

        // The queries take the mesh as its solid
        Assert.Equal(Containment.In, shape.ClassifyPoint(new Point3D(5, 5, 5)).Value);
        Assert.Equal(Containment.Out, shape.ClassifyPoint(new Point3D(15, 5, 5)).Value);
        Assert.Equal(2, shape.Intersect(new Line3D(new Point3D(-5, 5, 5), Direction3D.UnitX)).Value.Count(h => h.Point.X < 15));
        Solid probe = Solid.Box(1, 1, 1, new Frame3D(new Point3D(13, 5, 5), Direction3D.UnitZ)).Value;
        Assert.Equal(3, shape.Distance(probe).Value.Value, 6);
        Assert.True(shape.IsOnFace(new Point3D(10, 5, 5)).Value);
    }

    [Theory]
    [MemberData(nameof(Shapes))]
    public void Every_Boolean_takes_the_mesh_as_its_solid_or_fails_with_its_code(string name)
    {
        var (shape, block, open) = Make(name);
        Solid pin = Solid.Cylinder(2, 100, new Frame3D(new Point3D(5, 10, -35), Direction3D.UnitZ)).Value;
        Solid lid = Solid.Box(10, 20, 5, new Frame3D(new Point3D(0, 0, 30), Direction3D.UnitZ)).Value;
        double rest = 8 + (block ? 125 : 0);
        var cut = BooleanOperations.Cut([shape], [pin]);
        var fuse = BooleanOperations.Fuse([shape], [lid]);
        var common = BooleanOperations.Intersect([shape], [lid.AsShape().Moved(new Placement(Transform3D.Translation(new Vector3D(0, 0, -10))))]);
        var section = BooleanOperations.Section([shape], [pin]);
        var asTool = BooleanOperations.Cut([Solid.Box(100, 100, 100, new Frame3D(new Point3D(-20, -20, -20), Direction3D.UnitZ)).Value.Shape], [shape]);
        if (open)
        {
            foreach (var r in new[] { cut, fuse, common, section, asTool })
            {
                Assert.False(r.IsSuccess);
                Assert.Equal(MeshDiagnostics.Open, r.Error!.Code);
            }

            return;
        }

        output.WriteLine(string.Join("; ", cut.Diagnostics.Select(d => d.Code + ": " + d.Message)));
        Assert.Equal(6000 - Math.PI * 4 * 30 + rest, cut.Value.Shape.IntegrateVolume().Value, 4);
        Assert.Equal(7000 + rest, fuse.Value.Shape.IntegrateVolume().Value, 4);
        Assert.Equal(1000, common.Value.Shape.IntegrateVolume().Value, 4);
        Assert.NotEmpty(section.Value.Shape.AllEdges());
        Assert.Equal(1e6 - 6000 - rest, asTool.Value.Shape.IntegrateVolume().Value, 3);
        foreach (var r in new[] { cut, fuse, common, section, asTool })
        {
            Warned(r.Diagnostics);
        }
    }

    [Theory]
    [MemberData(nameof(Shapes))]
    public void Every_writer_carries_the_mesh_or_refuses_it(string name)
    {
        var (shape, block, open) = Make(name);
        var step = new MemoryStream();
        Result stepWritten = Step.Write(shape, step);
        if (open)
        {
            Assert.Equal(MeshDiagnostics.Open, stepWritten.Error!.Code);
            Assert.Contains("MeshToSolid", stepWritten.Error.Message);
        }
        else
        {
            Warned(stepWritten.Diagnostics);
            step.Position = 0;
            Shape back = Step.Read(step).Value.ToShape().Value;
            Assert.Equal(6008 + (block ? 125 : 0), back.IntegrateVolume().Value, 4);
        }

        // BREP keeps the triangles on the faces, so the shape comes back as it was, a mesh measured by them
        var brep = new MemoryStream();
        Assert.True(Brep.Write(shape, brep).IsSuccess);
        brep.Position = 0;
        Assert.Equal(shape.IntegrateArea().Value, Brep.Read(brep).Value.IntegrateArea().Value, 6);
        Assert.False(Brep.Write(shape, new MemoryStream(), new BrepWriteOptions { WithTriangles = false }).IsSuccess);

        // The mesh formats write the triangles themselves
        var stl = new MemoryStream();
        Assert.True(Kerf.Exchange.Stl.Write(ModelNode.Part(shape), stl).IsSuccess);
        stl.Position = 0;
        Assert.Equal(shape.IntegrateArea().Value, Kerf.Exchange.Stl.Read(stl).Value.Area, 3);
        var threeMf = new MemoryStream();
        Assert.True(ThreeMf.Write(ModelNode.Part(shape), threeMf).IsSuccess);
        var gltf = new MemoryStream();
        Assert.True(Gltf.Write(ModelNode.Part(shape), gltf).IsSuccess);
        gltf.Position = 0;
        Assert.Equal(shape.IntegrateArea().Value, Gltf.Read(gltf).Value.ToShape().Value.IntegrateArea().Value, 3);
        var obj = new MemoryStream();
        Assert.True(Obj.Write(ModelNode.Part(shape), obj).IsSuccess);
        Assert.True(obj.Length > 0 && threeMf.Length > 0);
    }

    // ---- several meshes in one shape, each closed alone: as solids in a compound are ----

    private static Face Cube(double x, double y = 0, double z = 0)
    {
        var b = MeshSolidTests.Box(10, 10, 10, x, y, z);
        return new TriangleMesh(b.Points, b.Corners).ToFace();
    }

    private static Solid BrepCube(double x, double y = 0, double z = 0) =>
        Solid.Box(10, 10, 10, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ)).Value;

    [Theory]
    [InlineData("face to face", 10, 0, 0)]
    [InlineData("corner to corner", 10, 10, 10)]
    [InlineData("overlapping", 5, 5, 5)]
    [InlineData("apart", 30, 0, 0)]
    public void Two_closed_meshes_in_a_compound_measure_and_fuse_as_two_solids_do(string how, double x, double y, double z)
    {
        Shape meshes = Compound.Create([Cube(0), Cube(x, y, z)]);
        Shape solids = Compound.Create([BrepCube(0), BrepCube(x, y, z)]);
        // A compound's volume sums its solids', overlapping or not, as Kerf's does for solids
        Assert.Equal(solids.IntegrateVolume().Value, meshes.IntegrateVolume().Value, 6);
        Assert.Equal(2000, meshes.IntegrateVolume().Value, 6);
        // What overlaps is a Boolean's to decide: a fuse of each, the same
        double fusedMeshes = BooleanOperations.FuseAll([Cube(0), Cube(x, y, z)]).Value.Shape.IntegrateVolume().Value;
        double fusedSolids = BooleanOperations.FuseAll([BrepCube(0), BrepCube(x, y, z)]).Value.Shape.IntegrateVolume().Value;
        output.WriteLine($"{how}: fused {fusedMeshes} (meshes), {fusedSolids} (solids)");
        Assert.Equal(fusedSolids, fusedMeshes, 4);
    }

    private static Face BoxFace(double l, double x, double y, double z, bool inward = false)
    {
        var b = MeshSolidTests.Box(l, l, l, x, y, z);
        int[] c = (int[])b.Corners.Clone();
        if (inward)
        {
            for (int t = 0; t < c.Length; t += 3)
            {
                (c[t + 1], c[t + 2]) = (c[t + 2], c[t + 1]);
            }
        }

        return new TriangleMesh(b.Points, c).ToFace();
    }

    [Fact]
    public void A_cavity_written_as_a_face_of_its_own_is_the_cavity_of_the_mesh_around_it()
    {
        // A 10 mm box facing out, and a 4 mm box at (3, 3, 3) facing in, wound as a cavity, each a face of its own
        Shape hollow = Compound.Create([BoxFace(10, 0, 0, 0), BoxFace(4, 3, 3, 3, inward: true)]);
        Result<MassProperties> volume = hollow.Measure(Dimension.Volume);
        Assert.Equal(1000 - 64, volume.Value.Mass, 9);
        Assert.Empty(volume.Diagnostics);
        Assert.Equal(1000 - 64, hollow.IntegrateVolume().Value, 9);
        Assert.Single(MeshParts.Of(hollow).Meshes);
        Assert.Equal(Containment.Out, hollow.ClassifyPoint(new Point3D(5, 5, 5)).Value);
        Assert.Equal(Containment.In, hollow.ClassifyPoint(new Point3D(1, 1, 1)).Value);
        Solid pin = Solid.Cylinder(1, 100, new Frame3D(new Point3D(5, 5, -35), Direction3D.UnitZ)).Value;
        Assert.Equal(936 - Math.PI * 6, BooleanOperations.Cut([hollow], [pin]).Value.Shape.IntegrateVolume().Value, 4);

        // The same written to glTF as two primitives of one part, and read back
        var gltf = new MemoryStream();
        Assert.True(Gltf.Write(ModelNode.Part(hollow), gltf).IsSuccess);
        gltf.Position = 0;
        Assert.Equal(936, Gltf.Read(gltf).Value.ToShape().Value.IntegrateVolume().Value, 3);   // glTF holds single precision, turned Y up and back
        // OBJ, which Kerf writes but doesn't read, writes it
        Assert.True(Obj.Write(ModelNode.Part(hollow), new MemoryStream()).IsSuccess);
    }

    [Fact]
    public void Separate_outward_meshes_are_separate_solids_and_inward_ones_are_cavities_of_what_they_meet()
    {
        // Outward inside outward, as faces of their own: two solids, summed, as two B-rep solids in a compound are
        Shape nested = Compound.Create([BoxFace(10, 0, 0, 0), BoxFace(4, 3, 3, 3)]);
        Assert.Equal(1064, nested.IntegrateVolume().Value, 9);
        Assert.Equal(Compound.Create([BrepCube(0), Solid.Box(4, 4, 4, new Frame3D(new Point3D(3, 3, 3), Direction3D.UnitZ)).Value.Shape]).IntegrateVolume().Value, nested.IntegrateVolume().Value, 9);
        // An inward box poking out through the wall: gathered, and the crossing found, as in one face
        Shape poking = Compound.Create([BoxFace(10, 0, 0, 0), BoxFace(4, 8, 3, 3, inward: true)]);
        Assert.Equal(MeshDiagnostics.SelfIntersecting, poking.Measure(Dimension.Volume).Error!.Code);
        // An inward box touching the outer one only at the corner (10, 10, 10): checked against it, and the touch found
        Shape cornered = Compound.Create([BoxFace(10, 0, 0, 0), BoxFace(4, 6, 6, 6, inward: true)]);
        Assert.Equal(MeshDiagnostics.SelfIntersecting, cornered.Measure(Dimension.Volume).Error!.Code);
        // An inward box outside it, their boxes touching only at that corner: still checked, so the touch is found
        Shape outside = Compound.Create([BoxFace(10, 0, 0, 0), BoxFace(4, 10, 10, 10, inward: true)]);
        Assert.Equal(MeshDiagnostics.SelfIntersecting, outside.Measure(Dimension.Volume).Error!.Code);
        // An inward box with nothing round it, beside a block: turned round, with its warning
        Shape lone = Compound.Create([Block(), BoxFace(4, 20, 0, 0, inward: true)]);
        Result<MassProperties> volume = lone.Measure(Dimension.Volume);
        Assert.Equal(125 + 64, volume.Value.Mass, 9);
        Assert.Contains(volume.Diagnostics, d => d.Code == MeshDiagnostics.InsideOut);
        // An open mesh beside a closed one: two meshes, the open one failing the volume
        var box = MeshSolidTests.Box(10, 10, 10, 30);
        Shape withOpen = Compound.Create([Cube(0), new TriangleMesh(box.Points, box.Corners[3..]).ToFace()]);
        Assert.Equal(MeshDiagnostics.Open, withOpen.Measure(Dimension.Volume).Error!.Code);
    }

    [Fact]
    public void A_shapes_solid_is_kept_so_a_second_query_reuses_it()
    {
        Shape beside = Compound.Create([Block(), MeshFace()]);
        Shape first = MeshParts.SolidOf(beside).Value, second = MeshParts.SolidOf(beside).Value;
        Assert.True(first.IsSame(second));
        // Placed elsewhere, another solid
        Shape moved = beside.Moved(new Placement(Transform3D.Translation(new Vector3D(1, 0, 0))));
        Assert.False(MeshParts.SolidOf(moved).Value.IsSame(first));
    }

    [Fact]
    public void An_stls_precision_floor_is_its_files_wherever_it_is_placed_and_each_mesh_keeps_its_own()
    {
        static Face Read(double x)
        {
            var box = MeshSolidTests.Box(10, 20, 30, x);
            var stream = new MemoryStream();
            Assert.True(Kerf.Exchange.Stl.Write(new TriangleMesh(box.Points, box.Corners), stream).IsSuccess);
            stream.Position = 0;
            return Kerf.Exchange.Stl.Read(stream).Value.ToFace();
        }

        Shape Placed(Face face, double dx) => face.Moved(new Placement(Transform3D.Translation(new Vector3D(dx, 0, 0))));
        Assert.Equal(Math.ScaleB(30, -22), TriangleMesh.Of(Placed(Read(0), 1e5))!.PlanarTolerance, 15);
        Assert.Equal(Math.ScaleB(1e5 + 10, -22), TriangleMesh.Of(Placed(Read(1e5), -1e5))!.PlanarTolerance, 12);
        // Two STLs in one compound: one mesh of two shells, each merging at its own file's floor (MeshSolidChecksTests
        // reads the shells' tolerances); the mesh's own is the larger
        var parts = MeshParts.Of(Compound.Create([Read(0), Placed(Read(1e5), -1e5 + 50)]));
        Assert.Equal(Math.ScaleB(1e5 + 10, -22), parts.Meshes.Single().PlanarTolerance, 12);
    }

    [Fact]
    public void A_shell_holding_a_mesh_face_beside_faces_with_surfaces_has_an_area_but_no_volume()
    {
        Solid cube = Solid.Box(10, 10, 10, new Frame3D(new Point3D(-20, 0, 0), Direction3D.UnitZ)).Value;
        Shell shell = cube.AllShells()[0];
        Shape mixed = shell.WithChildren([.. shell.AllFaces().Select(f => (Shape)f), MeshFace()]);
        Assert.Equal(600 + 2224, mixed.IntegrateArea().Value, 6);
        Diagnostic refused = mixed.Measure(Dimension.Volume).Error!;
        Assert.Equal(MeshDiagnostics.MixedWithFaces, refused.Code);
        Assert.DoesNotContain("ToSolid", refused.Message);
    }

    [Fact]
    public void A_flipped_mesh_beside_a_block_is_measured_and_cut_with_its_warnings()
    {
        Shape beside = Compound.Create([Block(), MeshFace()]);
        Result<MassProperties> volume = beside.Measure(Dimension.Volume);
        Assert.Equal(6133, volume.Value.Mass, 6);
        Warned(volume.Diagnostics);
        Solid pin = Solid.Cylinder(2, 100, new Frame3D(new Point3D(5, 10, -35), Direction3D.UnitZ)).Value;
        Warned(BooleanOperations.Cut([beside], [pin]).Diagnostics);
    }

    [Fact]
    public void A_line_is_projected_onto_a_mesh_as_onto_its_solid()
    {
        Edge line = Edge.Line(new Point3D(2, 5, 40), new Point3D(8, 5, 40)).Value;
        var projected = ShapeProjections.Project(line, MeshFace(), new Direction3D(0, 0, -1));
        Assert.True(projected.IsSuccess);
        Assert.Contains(projected.Value, w => w.AllVertices().All(v => Math.Abs(v.Point.Z - 30) < 1e-6));
    }

    // ---- shells, however the pieces arrive (decision 2811) ----

    private static (double[] Points, int[] Corners) Rev((double[] Points, int[] Corners) m)
    {
        int[] c = (int[])m.Corners.Clone();
        for (int t = 0; t < c.Length; t += 3)
        {
            (c[t + 1], c[t + 2]) = (c[t + 2], c[t + 1]);
        }

        return (m.Points, c);
    }

    private static Face FaceOf((double[] Points, int[] Corners) m) => new TriangleMesh(m.Points, m.Corners).ToFace();

    // An L-shaped prism, z 0..10: (0,0) (20,0) (20,10) (10,10) (10,20) (0,20), facing out; 3000
    private static (double[] Points, int[] Corners) LPrism()
    {
        (double X, double Y)[] l = [(0, 0), (20, 0), (20, 10), (10, 10), (10, 20), (0, 20)];
        var p = new List<double>();
        foreach (double z in new[] { 0.0, 10.0 })
        {
            foreach (var (x, y) in l)
            {
                p.AddRange([x, y, z]);
            }
        }

        var c = new List<int>();
        int[][] fan = [[3, 4, 5], [3, 5, 0], [3, 0, 1], [3, 1, 2]];
        foreach (int[] f in fan)
        {
            c.AddRange([6 + f[0], 6 + f[1], 6 + f[2]]);
            c.AddRange([f[0], f[2], f[1]]);
        }

        for (int i = 0; i < 6; i++)
        {
            int j = (i + 1) % 6;
            c.AddRange([i, j, 6 + j, i, 6 + j, 6 + i]);
        }

        return ([.. p], [.. c]);
    }

    // A tetrahedron across the L's corner, 35.625, wound as the review's "B": facing in
    private static (double[] Points, int[] Corners) Tetrahedron() => Rev(([10.5, 1, 4, 1, 10.5, 4, 2, 2, 4, 4, 4, 7], [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3]));

    [Fact]
    public void A_cavity_inside_a_container_split_over_open_faces_is_its_cavity()
    {
        var outer = MeshSolidTests.Box(10, 10, 10);
        Shape split = Compound.Create([FaceOf((outer.Points, outer.Corners[..18])), FaceOf((outer.Points, outer.Corners[18..])),
                                       FaceOf(Rev(MeshSolidTests.Box(4, 4, 4, 3, 3, 3)))]);
        Result<MassProperties> volume = split.Measure(Dimension.Volume);
        Assert.Equal(936, volume.Value.Mass, 9);
        Assert.Empty(volume.Diagnostics);
    }

    [Fact]
    public void An_L_with_a_cavity_and_a_box_in_its_notch_is_their_volumes()
    {
        Shape l = FaceOf(LPrism());
        Assert.Equal(3000, l.IntegrateVolume().Value, 9);
        Shape box = FaceOf(MeshSolidTests.Box(8, 8, 10, 10, 10, 0));
        Assert.Equal(3640, Compound.Create([l, box]).IntegrateVolume().Value, 9);
        Assert.Equal(3640 - 35.625, Compound.Create([l, FaceOf(Tetrahedron()), box]).IntegrateVolume().Value, 9);
    }

    // Each case as one face of all its pieces (one object), each piece a face of its own, and the first piece split over two
    // open faces with the rest faces of their own; what each way should give: a volume, or the code of the refusal. Within
    // one object, nesting is judged as one object's: a region inside twice is malformed (decision 2811)
    public static TheoryData<string, string, string, string> Arrivals => new()
    {
        { "hollow", "936", "936", "936" },
        { "hollow inside out", "936", "936", "936" },
        { "three cavities", "976", "976", "976" },
        { "two outward overlapping", "mesh.self-intersecting", "2000", "2000" },
        { "outward inside outward", "mesh.nested", "1064", "1064" },
        { "cavity in a cavity", "mesh.nested", "792", "792" },
        { "L with cavity", "2964.375", "2964.375", "2964.375" },
        { "L with cavity and box in notch", "mesh.non-manifold", "3604.375", "3604.375" },
        { "wound", "6008", "6008", "6008" },
        { "cavity poking out", "mesh.self-intersecting", "mesh.self-intersecting", "mesh.self-intersecting" },
        { "cavity touching inside", "mesh.self-intersecting", "mesh.self-intersecting", "mesh.self-intersecting" },
    };

    private static (double[] Points, int[] Corners)[] Pieces(string name) => name switch
    {
        "hollow" => [MeshSolidTests.Box(10, 10, 10), Rev(MeshSolidTests.Box(4, 4, 4, 3, 3, 3))],
        "hollow inside out" => [Rev(MeshSolidTests.Box(10, 10, 10)), MeshSolidTests.Box(4, 4, 4, 3, 3, 3)],
        "three cavities" => [MeshSolidTests.Box(10, 10, 10), Rev(MeshSolidTests.Box(2, 2, 2, 1, 1, 1)), Rev(MeshSolidTests.Box(2, 2, 2, 6, 6, 6)), Rev(MeshSolidTests.Box(2, 2, 2, 1, 6, 1))],
        "two outward overlapping" => [MeshSolidTests.Box(10, 10, 10), MeshSolidTests.Box(10, 10, 10, 5, 5, 5)],
        "outward inside outward" => [MeshSolidTests.Box(10, 10, 10), MeshSolidTests.Box(4, 4, 4, 3, 3, 3)],
        "cavity in a cavity" => [MeshSolidTests.Box(10, 10, 10), Rev(MeshSolidTests.Box(6, 6, 6, 2, 2, 2)), Rev(MeshSolidTests.Box(2, 2, 2, 4, 4, 4))],
        "L with cavity" => [LPrism(), Tetrahedron()],
        "L with cavity and box in notch" => [LPrism(), Tetrahedron(), MeshSolidTests.Box(8, 8, 10, 10, 10, 0)],
        "wound" => [Wound()],
        "cavity poking out" => [MeshSolidTests.Box(10, 10, 10), Rev(MeshSolidTests.Box(4, 4, 4, 8, 3, 3))],
        "cavity touching inside" => [MeshSolidTests.Box(10, 10, 10), Rev(MeshSolidTests.Box(4, 4, 4, 6, 3, 3))],
        _ => throw new ArgumentException(name),
    };

    [Theory]
    [MemberData(nameof(Arrivals))]
    public void Shells_nest_as_one_objects_within_a_face_and_alike_across_faces_and_primitives(string name, string oneFace, string eachFace, string split)
    {
        var pieces = Pieces(name);
        Shape joined = FaceOf(pieces.Aggregate(MeshSolidTests.Join));
        Shape each = Compound.Create(pieces.Select(p => (Shape)FaceOf(p)));
        int half = 3 * (pieces[0].Corners.Length / 6);
        Shape halves = Compound.Create([FaceOf((pieces[0].Points, pieces[0].Corners[..half])), FaceOf((pieces[0].Points, pieces[0].Corners[half..])),
                                        .. pieces.Skip(1).Select(p => (Shape)FaceOf(p))]);
        foreach (var (shape, expected, way) in new[] { (joined, oneFace, "one face"), (each, eachFace, "a face each"), (halves, split, "split") })
        {
            Result<MassProperties> r = shape.Measure(Dimension.Volume);
            output.WriteLine($"{name}, {way}: {(r.IsSuccess ? r.Value.Mass.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + " " + string.Join(",", r.Diagnostics.Select(d => d.Code.Value)) : r.Error!.Code.Value)}");
            if (double.TryParse(expected, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double volume))
            {
                Assert.True(r.IsSuccess, $"{name}, {way}: {(r.IsSuccess ? "" : r.Error!.Message)}");
                Assert.Equal(volume, r.Value.Mass, 6);
            }
            else
            {
                Assert.False(r.IsSuccess, $"{name}, {way}: expected {expected}");
                Assert.Equal(expected, r.Error!.Code.Value);
            }
        }
    }

    [Fact]
    public void A_cavity_in_a_cavity_of_another_object_is_turned_round_and_said()
    {
        Shape scene = Compound.Create([BoxFace(10, 0, 0, 0), BoxFace(6, 2, 2, 2, inward: true), BoxFace(2, 4, 4, 4, inward: true)]);
        Result<MassProperties> r = scene.Measure(Dimension.Volume);
        Assert.Equal(792, r.Value.Mass, 9);
        Assert.Contains(r.Diagnostics, d => d.Code == MeshDiagnostics.InsideOut);
    }

    [Fact]
    public void A_cavity_belongs_to_the_smallest_outward_shell_holding_it()
    {
        // A 20 mm box, a 10 mm box inside it (a second solid), and a 2 mm cavity inside that: the cavity is the 10 mm box's
        Shape scene = Compound.Create([BoxFace(20, 0, 0, 0), BoxFace(10, 5, 5, 5), BoxFace(2, 9, 9, 9, inward: true)]);
        Shape solid = MeshParts.SolidOf(scene).Value;
        Solid hollow = Assert.Single(solid.AllSolids(), s => s.AllShells().Length == 2);
        Assert.Equal(1000 - 8, hollow.IntegrateVolume().Value, 9);
        Assert.Equal(8000 + 1000 - 8, scene.IntegrateVolume().Value, 9);
    }

    [Fact]
    public void A_cavity_inside_two_overlapping_objects_is_the_smallests_and_said()
    {
        // Boxes of 10 at x 0 and x 5, separate objects overlapping, and a 2 mm cavity at (6, 4, 4) inside both
        Shape scene = Compound.Create([BoxFace(10, 0, 0, 0), BoxFace(10, 5, 0, 0), BoxFace(2, 6, 4, 4, inward: true)]);
        Result<MassProperties> r = scene.Measure(Dimension.Volume);
        Assert.Equal(1992, r.Value.Mass, 9);
        Diagnostic said = Assert.Single(r.Diagnostics, d => d.Code == MeshDiagnostics.CavityAmbiguous);
        Assert.False(said.IsError);
        output.WriteLine(said.Message);
        // Inside one only, nothing said
        Shape clear = Compound.Create([BoxFace(10, 0, 0, 0), BoxFace(10, 5, 0, 0), BoxFace(2, 1, 4, 4, inward: true)]);
        Assert.Empty(clear.Measure(Dimension.Volume).Diagnostics);
    }
}

