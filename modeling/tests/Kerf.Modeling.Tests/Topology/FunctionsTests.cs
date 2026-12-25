// Ported from build123d tests/test_direct_api/test_functions.py.
// Omitted:
// - Functions.parse_intersect_args: a TypeError for intersecting with a tuple of strings, which the compiler rules out.
// - MakeTopodsFaceFromWires.builder_failure: patches BRepBuilderAPI_MakeFace with a MagicMock.

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class FunctionsTests
{
    [Fact]
    public void EdgesToWires()
    {
        var squareEdges = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.Edges();
        var rectangleEdges = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(5, 0, 0))))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.Edges();
        var wires = Operations.ConnectEdges(squareEdges.AddRange(rectangleEdges), 1e-6).Value;
        Assert.Equal(2, wires.Count);
        Check.AlmostEqual(4, wires[0].Length, 5);
        Check.AlmostEqual(6, wires[1].Length, 5);
    }

    [Fact]
    public void Polar()
    {
        var pnt = TopologyUtils.Polar(1, 30);
        Check.AlmostEqual(Math.Sqrt(3) / 2, pnt.X, 5);
        Check.AlmostEqual(0.5, pnt.Y, 5);
    }

    [Fact]
    public void NewEdges()
    {
        var c = global::Kerf.Construction.Primitives.Cylinder(1, 5).Value.Shape;
        var s = global::Kerf.Construction.Primitives.Sphere(2).Value.Shape;
        var sMinusC = s - c;
        var seams = TopologyUtils.NewEdges([c, s], sMinusC);
        Assert.Single(seams);
        Check.AlmostEqual(1, seams[0].Radius!.Value, 5);
    }

    [Fact]
    public void Delta()
    {
        var cyl = global::Kerf.Construction.Primitives.Cylinder(1, 5).Value.Shape;
        var sph = global::Kerf.Construction.Primitives.Sphere(2).Value.Shape;
        var con = global::Kerf.Construction.Primitives.Cone(2, 1, 2).Value.Shape;
        var plug = TopologyUtils.Delta([cyl, sph, con], [sph, con]);
        Assert.Single(plug);
        Assert.True(plug[0] == cyl);
    }

    [Fact]
    public void UnwrapTopodsCompound()
    {
        // Complex Compound
        var b1 = CompoundObjects.Box(1, 1, 1).SingleSolid();
        var b2 = CompoundObjects.Box(2, 2, 2).SingleSolid();
        var c1 = Compound.Create(((IEnumerable<Solid>)[b1, b2]).Select(shape => ((IShape)shape).AsShape()));
        var c2 = Compound.Create([b1, c1]);
        var c3 = Compound.Create(((IEnumerable<Compound>)[c2]).Select(shape => ((IShape)shape).AsShape()));
        var c4 = Compound.Create(((IEnumerable<Compound>)[c3]).Select(shape => ((IShape)shape).AsShape()));
        Assert.Equal(1, c4.ChildCount);
        var c5 = (Compound)(TopoUtil.UnwrapCompound(((Compound)c4), false));
        Assert.Equal(2, c5.ChildCount);

        // unwrap fully
        var c0 = Compound.Create(((IEnumerable<Solid>)[b1]).Select(shape => ((IShape)shape).AsShape()));
        c1 = Compound.Create(((IEnumerable<Compound>)[c0]).Select(shape => ((IShape)shape).AsShape()));
        var result = (TopoUtil.UnwrapCompound(((Compound)c1), true));
        Check.Is<Solid>(result);

        // unwrap not fully
        result = (TopoUtil.UnwrapCompound(((Compound)c1), false));
        Check.Is<Compound>(result);
    }
}

/// <summary>
/// Face() rejects open wires with its own message, so these guards are only reachable through the helper itself.
/// </summary>
public class MakeTopodsFaceFromWiresTests
{
    readonly Wire _outer = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / 2.0, 0))], closed: true).Value;
    readonly Wire _inner = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 0.5)).Value]).Value;
    readonly Wire _openWire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(5, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(5, 0, 0), new Point3D(5, 5, 0)).Value]).Value;

    [Fact]
    public void OpenOuterWire()
    {
        var error = Assert.Throws<ModelingException>(() => TopoUtil.MakeFaceFromWires(_openWire, [_inner]));
        Assert.Equal(ModelingDiagnostics.LoopNotClosed, error.Error.Code);
        Assert.Contains("outer wire isn't closed", error.Error.Message);
    }

    [Fact]
    public void OpenInnerWire()
    {
        var error = Assert.Throws<ModelingException>(() => TopoUtil.MakeFaceFromWires(_outer, [_openWire]));
        Assert.Equal(ModelingDiagnostics.LoopNotClosed, error.Error.Code);
        Assert.Contains("inner wires isn't closed", error.Error.Message);
    }
}

public class DimensionWeighedTests
{
    [Fact]
    public void SingleShape() =>
        Assert.Equal(Kerf.Measurement.Dimension.Volume, TopoUtil.DimensionWeighed(CompoundObjects.Box(1, 1, 1).SingleSolid()));

    [Fact]
    public void UniformCompound()
    {
        var compound = Compound.Create(((IEnumerable<Solid>)[CompoundObjects.Box(1, 1, 1).SingleSolid(), CompoundObjects.Box(2, 2, 2).SingleSolid()]).Select(shape => ((IShape)shape).AsShape()));
        Assert.Equal(Kerf.Measurement.Dimension.Volume, TopoUtil.DimensionWeighed(compound));
    }

    [Fact]
    public void MixedCompound()
    {
        var compound = Compound.Create([CompoundObjects.Box(1, 1, 1).SingleSolid(), global::Kerf.Construction.ShapeFactory.Line(new Point3D(5, 0, 0), new Point3D(6, 0, 0)).Value]);
        Assert.Equal(Kerf.Measurement.Dimension.Volume, TopoUtil.DimensionWeighed(compound));
    }
}
