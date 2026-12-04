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
/// Decision 3806: wherever a shape holds a mesh (alone, beside a block, a compound down, split over two faces, open),
/// every public measure and Boolean of the kernel's goes through one resolver and is right, or fails with the mesh's own
/// code.
/// </summary>
public class MeshMatrixTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static readonly (double[] Points, int[] Corners) BoxMesh = MeshSolidTests.Box(10, 20, 30);

    private static Solid Block() => Solid.Box(5, 5, 5, new Frame3D(new Point3D(50, 0, 0), Direction3D.UnitZ)).Value;

    private static Face Stl() => new TriangleMesh(BoxMesh.Points, BoxMesh.Corners).ToFace();

    // The box's triangles split over two faces: the first six triangles and the last six
    private static Shape Split() => Compound.Create([
        new TriangleMesh(BoxMesh.Points, BoxMesh.Corners[..18]).ToFace(),
        new TriangleMesh(BoxMesh.Points, BoxMesh.Corners[18..]).ToFace()]);

    private static Face Open() => new TriangleMesh(BoxMesh.Points, BoxMesh.Corners[3..]).ToFace();

    public static TheoryData<string> Shapes => ["alone", "beside", "nested", "split", "split beside", "open beside"];

    private static (Shape Shape, bool Block, bool Open) Make(string name) => name switch
    {
        "alone" => (Stl(), false, false),
        "beside" => (Compound.Create([Block(), Stl()]), true, false),
        "nested" => (Compound.Create([Block(), Compound.Create([Stl()])]), true, false),
        "split" => (Split(), false, false),
        "split beside" => (Compound.Create([Block(), Split()]), true, false),
        "open beside" => (Compound.Create([Block(), Open()]), true, true),
        _ => throw new ArgumentException(name),
    };

    [Theory]
    [MemberData(nameof(Shapes))]
    public void Every_measure_counts_the_mesh_or_fails_with_its_code(string name)
    {
        var (shape, block, open) = Make(name);
        double volume = 6000 + (block ? 125 : 0), area = (open ? 2100 : 2200) + (block ? 150 : 0);
        Point3D centre = block ? new Point3D((6000 * 5 + 125 * 52.5) / 6125, (6000 * 10 + 125 * 2.5) / 6125, (6000 * 15 + 125 * 2.5) / 6125) : new Point3D(5, 10, 15);
        Point3D max = block ? new Point3D(55, 20, 30) : new Point3D(10, 20, 30);

        // Area and boxes are the triangles' whatever else is true
        Assert.Equal(area, shape.IntegrateArea(), 6);
        Assert.Equal(area, shape.MassProperties(Dimension.Area).Mass, 6);
        _ = shape.CentreOfArea();
        foreach (bool optimal in new[] { false, true })
        {
            BoundingBox box = shape.BoundingBox(optimal);
            Assert.InRange(box.Min.X, -1e-5, 1e-9);
            Assert.InRange(box.Max.X, max.X - 1e-9, max.X + 1e-5);
            Assert.InRange(box.Max.Z, max.Z - 1e-9, max.Z + 1e-5);
            Assert.InRange(shape.CheckedBoundingBox(optimal).Value.Max.X, max.X - 1e-9, max.X + 1e-5);
        }

        if (open)
        {
            Assert.ThrowsAny<ArithmeticException>(() => shape.IntegrateVolume());
            Assert.ThrowsAny<ArithmeticException>(() => shape.MassProperties(Dimension.Volume));
            Assert.Equal(MeshDiagnostics.Open, Assert.Single(shape.Measure(Dimension.Volume).Diagnostics).Code);
            return;
        }

        Assert.Equal(volume, shape.IntegrateVolume(), 6);
        MassProperties mass = shape.MassProperties(Dimension.Volume);
        Assert.Equal(volume, mass.Mass, 6);
        Assert.True(mass.CentreOfMass.DistanceTo(centre) < 1e-6, $"{name}: centre {mass.CentreOfMass}, expected {centre}");
        Result<MassProperties> measured = shape.Measure(Dimension.Volume);
        Assert.Equal(volume, measured.Value.Mass, 6);
    }

    [Theory]
    [MemberData(nameof(Shapes))]
    public void Every_Boolean_takes_the_mesh_as_its_solid_or_fails_with_its_code(string name)
    {
        var (shape, block, open) = Make(name);
        Solid pin = Solid.Cylinder(2, 100, new Frame3D(new Point3D(5, 10, -35), Direction3D.UnitZ)).Value;
        Solid lid = Solid.Box(10, 20, 5, new Frame3D(new Point3D(0, 0, 30), Direction3D.UnitZ)).Value;
        double rest = block ? 125 : 0;
        var cut = BooleanOperations.Cut([shape], [pin]);
        var fuse = BooleanOperations.Fuse([shape], [lid]);
        var common = BooleanOperations.Common([shape], [lid.AsShape().Moved(new Placement(Transform3D.Translation(new Vector3D(0, 0, -10))))]);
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
        Assert.Equal(6000 - Math.PI * 4 * 30 + rest, cut.Value.Shape.IntegrateVolume(), 4);
        Assert.Equal(7000 + rest, fuse.Value.Shape.IntegrateVolume(), 4);
        Assert.Equal(1000, common.Value.Shape.IntegrateVolume(), 4);
        Assert.NotEmpty(section.Value.Shape.AllEdges());
        Assert.Equal(1e6 - 6000 - rest, asTool.Value.Shape.IntegrateVolume(), 3);
    }

    [Fact]
    public void An_stls_precision_floor_is_its_files_wherever_it_is_placed()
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
        // Read at the origin and placed at 1e5: its floor stays the file's, four single-precision units at 30
        Assert.Equal(Math.ScaleB(30, -22), TriangleMesh.Of(Placed(Read(0), 1e5))!.PlanarTolerance, 15);
        // Read at 1e5 and placed home: its floor is still the file's, at 1e5 + 10
        Assert.Equal(Math.ScaleB(1e5 + 10, -22), TriangleMesh.Of(Placed(Read(1e5), -1e5))!.PlanarTolerance, 12);
    }

    [Fact]
    public void A_flipped_mesh_beside_a_block_is_measured_and_cut_with_its_warning()
    {
        int[] c = (int[])BoxMesh.Corners.Clone();
        (c[7], c[8]) = (c[8], c[7]);
        Shape beside = Compound.Create([Block(), new TriangleMesh(BoxMesh.Points, c).ToFace()]);
        Result<MassProperties> volume = beside.Measure(Dimension.Volume);
        Assert.Equal(6125, volume.Value.Mass, 6);
        Assert.Equal(MeshDiagnostics.Flipped, Assert.Single(volume.Diagnostics).Code);
        Solid pin = Solid.Cylinder(2, 100, new Frame3D(new Point3D(5, 10, -35), Direction3D.UnitZ)).Value;
        Assert.Contains(BooleanOperations.Cut([beside], [pin]).Diagnostics, d => d.Code == MeshDiagnostics.Flipped);
    }
}

