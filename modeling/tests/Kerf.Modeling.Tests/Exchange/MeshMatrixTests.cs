using Kerf.Meshing;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;

/// <summary>
/// The kernel's decision 3806 in the modelling layer: wherever a shape holds a mesh (alone, beside a block, a compound
/// down, split over two faces, open), every measure and Boolean is right, or fails with the mesh's own code.
/// </summary>
public class MeshMatrixTests
{
    private static readonly double[] P = [0, 0, 0, 10, 0, 0, 10, 20, 0, 0, 20, 0, 0, 0, 30, 10, 0, 30, 10, 20, 30, 0, 20, 30];
    private static readonly int[] C = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];

    private static Shape Block() => new Box(5, 5, 5, align: Align.Min).Located(new Location(new Point3D(50, 0, 0))).AsShape();

    private static Shape Stl() => new TriangleMesh(P, C).ToFace();

    private static Shape Split() => Compound.Make([new TriangleMesh(P, C[..18]).ToFace(), new TriangleMesh(P, C[18..]).ToFace()]);

    private static Shape Open() => new TriangleMesh(P, C[3..]).ToFace();

    public static TheoryData<string> Shapes => ["alone", "beside", "nested", "split", "split beside", "open beside"];

    private static (Shape Shape, bool Block, bool Open) Make(string name) => name switch
    {
        "alone" => (Stl(), false, false),
        "beside" => (Compound.Make([Block(), Stl()]), true, false),
        "nested" => (Compound.Make([Block(), Compound.Make([Stl()])]), true, false),
        "split" => (Split(), false, false),
        "split beside" => (Compound.Make([Block(), Split()]), true, false),
        "open beside" => (Compound.Make([Block(), Open()]), true, true),
        _ => throw new ArgumentException(name),
    };

    [Theory]
    [MemberData(nameof(Shapes))]
    public void Every_measure_counts_the_mesh_or_fails_with_its_code(string name)
    {
        var (shape, block, open) = Make(name);
        double area = (open ? 2100 : 2200) + (block ? 150 : 0);
        Assert.Equal(area, shape.Area, 6);
        var bounds = shape.Bounds();
        Check.AlmostEqual(block ? 55 : 10, bounds.Max.X, 5);
        Check.AlmostEqual(30, bounds.Max.Z, 5);
        Check.AlmostEqual(0, bounds.Min.X, 5);
        Check.AlmostEqual(block ? 55 : 10, shape.Bounds(optimal: false).Max.X, 4);
        var boxCentre = shape.Center(CenterOf.BoundingBox)!.Value;
        Check.AlmostEqual(block ? 27.5 : 5, boxCentre.X, 5);
        if (open)
        {
            Assert.Equal("mesh.open", Assert.Throws<ModelingException>(() => shape.Volume).Error.Code.Value);
            Assert.Equal("mesh.open", Assert.Throws<ModelingException>(() => shape.Center()).Error.Code.Value);
            return;
        }

        double volume = 6000 + (block ? 125 : 0);
        Assert.Equal(volume, shape.Volume, 6);
        var centre = shape.Center();
        Check.AlmostEqual(block ? (6000 * 5 + 125 * 52.5) / 6125 : 5, centre.X, 6);
        Check.AlmostEqual(block ? (6000 * 15 + 125 * 2.5) / 6125 : 15, centre.Z, 6);
        Check.AlmostEqual(centre.X, shape.Center(CenterOf.Mass)!.Value.X, 9);
    }

    [Theory]
    [MemberData(nameof(Shapes))]
    public void Every_Boolean_takes_the_mesh_as_its_solid_or_fails_with_its_code(string name)
    {
        var (shape, block, open) = Make(name);
        Shape pin = Solid.MakeCylinder(2, 100, new Plane(new Point3D(5, 10, -35)));
        Shape lid = new Box(10, 20, 5, align: Align.Min).Located(new Location(new Point3D(0, 0, 30))).AsShape();
        Part hold = new Box(100, 100, 100, align: Align.Min).Located(new Location(new Point3D(-20, -20, -20)));
        double rest = block ? 125 : 0;
        if (open)
        {
            foreach (Action operation in new Action[] { () => shape.Cut(pin), () => shape.Fuse(lid), () => shape.Intersect([lid]), () => shape.Split(new Plane(new Point3D(0, 0, 10))) })
            {
                var failed = Assert.Throws<ModelingException>(operation);
                Assert.Contains(failed.Diagnostics, d => d.Code.Value == "mesh.open");
                Assert.Contains("MeshToSolid", failed.Message);
            }

            var subtracted = hold.Subtract(shape);
            Assert.Contains(subtracted.Diagnostics, d => d.Code.Value == "mesh.open");
            return;
        }

        Assert.Equal(6000 - Math.PI * 4 * 30 + rest, shape.Cut(pin).Volume, 4);
        Assert.Equal(7000 + rest, shape.Fuse(lid).Volume, 4);
        Assert.Equal(0, shape.Intersect([lid]).Sum(s => s.Volume), 4);
        Assert.Equal(1e6 - 6000 - rest, hold.Subtract(shape).Value.Volume, 3);
        Assert.Equal(1e6, hold.Add(shape).Value.Volume, 3);
        // Split by a plane at z = 10: the part below holds a third of the box and all the block
        var below = shape.Split(new Plane(new Point3D(0, 0, 10)), Keep.Bottom);
        Assert.Equal(2000 + rest, below.Sum(s => s.Volume), 4);
    }
}
