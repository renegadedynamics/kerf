using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Immutability;

using Kerf.Modeling;

/// <summary>
/// Extrusions, revolutions, sweeps and lofts of faces taken from other parts (Kerf unit 10H3): the part the face came
/// from is untouched, BRep text for BRep text, and the result shares what the kernel's sweep leaves unchanged: the
/// extruded face itself and its edges (decisions 468 and 1102).
/// </summary>
public class ConstructionInputsUnchangedTests
{
    private static Box Part() => new(10, 6, 4);

    private static Face Top(Shape part) => part.Faces().OrderBy(Axis3D.ZAxis).Last();

    private static Face Side(Shape part) => part.Faces().OrderBy(Axis3D.XAxis).Last();

    private static byte[] Text(Shape shape) => Extras.WriteBRep(shape);

    private static bool Holds(Shape result, Shape sub) =>
        TopoUtil.Typed(sub) switch
        {
            Face => result.Faces().Any(f => f.IsSame(sub)),
            Vertex => result.Vertices().Any(v => v.IsSame(sub)),
            _ => result.Edges().Any(e => e.IsSame(sub)),
        };

    private static Shape Untouched(Shape part, Func<Shape> construction)
    {
        byte[] before = Text(part);
        Shape result = construction();
        Assert.True(before.AsSpan().SequenceEqual(Text(part)), "the part the face came from changed");
        Assert.True(result.Volume > 0);
        return result;
    }

    [Fact]
    public void ExtrudingAFaceOfAPartSharesTheFace()
    {
        Box part = Part();
        Face top = Top(part);
        Shape result = Untouched(part, () => Ops.Extrude(top, 3, new ModelExtrudeOptions { Clean = false }).Value);
        Assert.True(Holds(result, top));
        Assert.All(top.Edges(), e => Assert.True(Holds(result, e)));
        Shape solid = Untouched(part, () => (Solid)global::Kerf.Construction.Sweeps.Extrude(top, new Vector3D(0, 0, 3)).Value.Shape);
        Assert.True(Holds(solid, top));
    }

    [Fact]
    public void RevolvingAFaceOfAPartLeavesThePartAlone()
    {
        // build123d revolves with copy (BRepPrimAPI_MakeRevol's last argument): the solid shares nothing with the face
        Box part = Part();
        Face side = Side(part);
        Untouched(part, () => Ops.Revolve(side, Axis3D.Through(new Point3D(5.0, 20.0, 0.0), new Vector3D(0.0, 0.0, 1.0)), Angle.FromDegrees(90), new ModelRevolveOptions { Clean = false }).Value);
    }

    [Fact]
    public void SweepingAFaceOfAPartLeavesThePartAlone()
    {
        Box part = Part();
        Face top = Top(part);
        Edge path = new ThreePointArc(new Point3D(5, 3, 4), new Point3D(5, 8, 9), new Point3D(5, 13, 4)).Edge;
        Untouched(part, () => Ops.Sweep(top, path, new ModelSweepOptions { Clean = false }).Value.Shape);
    }

    [Fact]
    public void LoftingFacesOfPartsLeavesThePartsAlone()
    {
        Box part = Part();
        Box other = new(4, 4, 4);
        Shape moved = other.Moved(Placement.At(new Point3D(0.0, 0.0, 10.0)));
        byte[] otherBefore = Text(other);
        Untouched(part, () => Ops.Loft([Top(part), Top(moved)]).Value.Part);
        Assert.True(otherBefore.AsSpan().SequenceEqual(Text(other)));
        Untouched(part, () => Ops.Loft([Top(part), Top(moved)], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part);
    }
}
