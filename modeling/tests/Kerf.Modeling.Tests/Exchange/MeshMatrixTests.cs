using Kerf.Meshing;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;

/// <summary>
/// The kernel's decision 2808 in the modelling layer: wherever a shape holds a mesh (alone, beside a block, a compound
/// down, split over two faces, open), every measure and Boolean is right, or fails with the mesh's own code.
/// </summary>
public class MeshMatrixTests
{
    private static readonly double[] P = [0, 0, 0, 10, 0, 0, 10, 20, 0, 0, 20, 0, 0, 0, 30, 10, 0, 30, 10, 20, 30, 0, 20, 30];
    private static readonly int[] C = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];

    private static Shape Block() => new Box(5, 5, 5, align: Align.Minimum).Located(Placement.At(new Point3D(50, 0, 0))).Shape;

    // The box with its third triangle wound the wrong way, and in the same mesh a 2 × 2 × 2 box at x = 20 inside out:
    // 6008 once turned round, both warned of, so a route that read the triangles as they come would be seen
    private static (double[] P, int[] C) Wound()
    {
        int[] c = (int[])C.Clone();
        (c[7], c[8]) = (c[8], c[7]);
        double[] small = [20, 0, 0, 22, 0, 0, 22, 2, 0, 20, 2, 0, 20, 0, 2, 22, 0, 2, 22, 2, 2, 20, 2, 2];
        int[] s = [.. C.Select(i => i + 8)];
        for (int t = 0; t < s.Length; t += 3)
            (s[t + 1], s[t + 2]) = (s[t + 2], s[t + 1]);
        return ([.. P, .. small], [.. c, .. s]);
    }

    private static Shape Stl() => new TriangleMesh(Wound().P, Wound().C).ToFace();

    private static Shape Split() => Compound.Create(((IEnumerable<Face>)[new TriangleMesh(Wound().P, Wound().C[..18]).ToFace(), new TriangleMesh(Wound().P, Wound().C[18..]).ToFace()]).Select(shape => ((IShape)shape).AsShape()));

    private static Shape Open() => new TriangleMesh(Wound().P, Wound().C[3..]).ToFace();

    private static void Warned(IEnumerable<Diagnostic> diagnostics)
    {
        var codes = diagnostics.Select(d => d.Code.Value).ToList();
        Assert.Contains("mesh.flipped", codes);
        Assert.Contains("mesh.inside-out", codes);
    }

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
        double area = (open ? 2100 : 2200) + 24 + (block ? 150 : 0);
        Assert.Equal(area, shape.Area, 6);
        var bounds = shape.Bounds().Value;
        Check.AlmostEqual(block ? 55 : 22, bounds.Maximum.X, 5);
        Check.AlmostEqual(30, bounds.Maximum.Z, 5);
        Check.AlmostEqual(0, bounds.Minimum.X, 5);
        Check.AlmostEqual(block ? 55 : 22, shape.Bounds(optimal: false).Value.Maximum.X, 4);
        var boxCentre = shape.Center(CenterOf.BoundingBox)!.Value;
        Check.AlmostEqual(block ? 27.5 : 11, boxCentre.X, 5);
        if (open)
        {
            Assert.Equal("mesh.open", Assert.Throws<ModelingException>(() => shape.Volume).Error.Code.Value);
            Assert.Equal("mesh.open", Assert.Throws<ModelingException>(() => shape.Center()).Error.Code.Value);
            return;
        }

        // A measure's value has nowhere to carry the mesh's warnings: asked alone it throws the first, as the failure it is
        // there (decision 60001); asked in a step, as an operation asks it, the step carries them
        Assert.Contains(Assert.Throws<ModelingException>(() => shape.Volume).Error.Code.Value, (string[])["mesh.flipped", "mesh.inside-out"]);
        using var step = WarningLog.Open();
        double volume = 6008 + (block ? 125 : 0);
        using (var warnings = WarningLog.Open())
        {
            Assert.Equal(volume, shape.Volume, 6);
            Warned(warnings.Raised);
        }

        var centre = shape.Center();
        Check.AlmostEqual((6000 * 5 + 8 * 21 + (block ? 125 * 52.5 : 0)) / volume, centre.X, 6);
        Check.AlmostEqual((6000 * 15 + 8 + (block ? 125 * 2.5 : 0)) / volume, centre.Z, 6);
        Check.AlmostEqual(centre.X, shape.Center(CenterOf.Mass)!.Value.X, 9);
    }

    [Theory]
    [MemberData(nameof(Shapes))]
    public void Every_Boolean_takes_the_mesh_as_its_solid_or_fails_with_its_code(string name)
    {
        var (shape, block, open) = Make(name);
        Shape pin = global::Kerf.Construction.Primitives.Cylinder(2, 100, Frame3D.At(new Point3D(5, 10, -35))).Value.Shape;
        Shape lid = new Box(10, 20, 5, align: Align.Minimum).Located(Placement.At(new Point3D(0, 0, 30))).Shape;
        Part hold = new Box(100, 100, 100, align: Align.Minimum).Located(Placement.At(new Point3D(-20, -20, -20)));
        double rest = 8 + (block ? 125 : 0);
        if (open)
        {
            foreach (Action operation in new Action[] { () => shape.Cut(pin), () => shape.Fuse(lid), () => shape.Intersect([lid]), () => shape.Split(Frame3D.At(new Point3D(0, 0, 10))) })
            {
                var failed = Assert.Throws<ModelingException>(operation);
                Assert.Contains(failed.Diagnostics, d => d.Code.Value == "mesh.open");
                Assert.Contains("MeshToSolid", failed.Message);
            }

            var subtracted = hold.Subtract(shape);
            Assert.Contains(subtracted.Diagnostics, d => d.Code.Value == "mesh.open");
            return;
        }

        // The kernel shapes' Booleans are the layer's own (internal since unit ERR): run in a step, which carries the mesh's
        // warnings, as the algebra's are
        using var step = WarningLog.Open();
        Assert.Equal(6000 - Math.PI * 4 * 30 + rest, shape.Cut(pin).Volume, 4);
        Assert.Equal(7000 + rest, shape.Fuse(lid).Volume, 4);
        Assert.Equal(0, shape.Intersect([lid]).Sum(s => s.Volume), 4);
        Result<Part> cutOut = hold.Subtract(shape);
        Assert.Equal(1e6 - 6000 - rest, cutOut.Value.Volume, 3);
        Warned(cutOut.Diagnostics);
        Assert.Equal(1e6, hold.Add(shape).Value.Volume, 3);
        // Split by a plane at z = 10: the part below holds a third of the box and all the block
        var below = shape.Split(Frame3D.At(new Point3D(0, 0, 10)), Keep.Bottom);
        Assert.Equal(2000 + rest, below.Sum(s => s.Volume), 4);
        // The queries take the mesh as its solid
        Assert.Equal(3, shape.DistanceTo(new Box(1, 1, 1, align: Align.Minimum).Located(Placement.At(new Point3D(13, 5, 5))).Shape), 6);
    }
}
