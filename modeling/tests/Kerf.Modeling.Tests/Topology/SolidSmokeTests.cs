using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>Smoke tests of the 3D topology ahead of the ported test suites.</summary>
public class SolidSmokeTests
{
    const double BlockVolume = 1000.0 - Math.PI * 9.0 * 10.0;   // 10mm cube minus a r3 x 10 cylinder

    [Fact]
    public void BoxMinusCylinder()
    {
        var box = global::Kerf.Construction.Primitives.Box(10, 10, 10, Frame3D.At(new Point3D(-5, -5, -5))).Value.Shape;
        var cylinder = global::Kerf.Construction.Primitives.Cylinder(3, 10, Frame3D.At(new Point3D(0, 0, -5))).Value.Shape;
        var block = new Part(box) - cylinder;
        Check.AlmostEqual(BlockVolume, block.Volume, 6);
        Check.Is<Solid>(block.SingleSolid());
        Assert.Equal(7, block.Faces().Count);
        Assert.Single(block.Faces().Where(GeometryKind.Cylinder));
        // The face the cut brought in, from the tool; it isn't new, as it descends from the cylinder's face
        var last = block.Faces(Select.Last).Value;
        Assert.Single(last);
        Assert.Equal(GeometryKind.Cylinder, last[0].GeometryKind);
        Assert.Empty(block.Faces(Select.New).Value);
        // The top face is the last along Z
        var top = block.Faces().OrderBy(Axis3D.ZAxis).Last();
        Check.AlmostEqual(5, top.Center().Z);
        Assert.Equal(2, top.Wires().Count);
    }

    [Fact]
    public void FilletTheTopEdges()
    {
        var box = global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape;
        var topEdges = box.Edges().GroupBy(Axis3D.ZAxis).Last();
        Assert.Equal(4, topEdges.Count);
        var filleted = box.FilletedOrThrow(1, topEdges);
        Assert.True(filleted.IsValid);
        Assert.Equal(10, filleted.Faces().Count);
        Assert.True(filleted.Volume < 1000);
        Assert.All(box.Edges().Where(e => true).ToShapeList(), e => Assert.Equal(Convexity.Convex, box.ConvexityOf(e)));
    }

    [Fact]
    public void PocketEdgesAreConcave()
    {
        var pocket = global::Kerf.Construction.Primitives.Box(20, 20, 10).Value.Shape - global::Kerf.Construction.Primitives.Box(10, 10, 10, Frame3D.At(new Point3D(5, 5, 5))).Value.Shape;
        // Four round the pocket's floor and four up its walls
        var concave = pocket.Edges().Where(Convexity.Concave);
        Assert.Equal(8, concave.Count);
        Assert.Equal(4, concave.Count(e => Math.Abs(e.Center().Z - 5) < 1e-6));
    }

    [Fact]
    public void BoundingBoxesAndCenters()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 2, 3).Value.Shape;
        var bb = box.Bounds().Value;
        Check.AlmostEqual(new Point3D(0, 0, 0), bb.Minimum, 5);
        Check.AlmostEqual(new Point3D(1, 2, 3), bb.Maximum, 5);
        Check.AlmostEqual(new Point3D(0.5, 1, 1.5), box.Center());
        Check.AlmostEqual(22, box.Area);
        Assert.True(box.IsManifold);
    }

    [Fact]
    public void FusedBoxesMakeAPartWhenDisjoint()
    {
        var a = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var b = global::Kerf.Construction.Primitives.Box(1, 1, 1, Frame3D.At(new Point3D(5, 0, 0))).Value.Shape;
        var both = a + b;
        Check.AlmostEqual(2, both.Volume);
        Assert.Equal(2, both.Solids().Count);
    }

    [Fact]
    public void SplitByAPlane()
    {
        var box = global::Kerf.Construction.Primitives.Box(2, 2, 2).Value.Shape;
        var (top, bottom) = box.SplitBoth(Frame3D.At(new Point3D(0, 0, 0.5)));
        Check.AlmostEqual(6, top.Sum(s => s.Volume));
        Check.AlmostEqual(2, bottom.Sum(s => s.Volume));
    }

    [Fact]
    public void ForkingIsPlainAssignment()
    {
        var base_ = new Part(global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape).WithLabel("base");
        var forkA = base_ - global::Kerf.Construction.Primitives.Cylinder(2, 10).Value.Shape;
        var forkB = base_.Moved(Placement.At(new Point3D(20, 0, 0)));
        Check.AlmostEqual(1000, base_.Volume);
        Assert.True(forkA.Volume < 1000);
        Check.AlmostEqual(25, forkB.Center().X);
        Assert.Equal("base", forkB.Label);
        Assert.Equal("base", forkA.Label);
    }

    [Fact]
    public void ShellAndFaceFromWires()
    {
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 2 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 2 / 2.0, 0))], closed: true).Value).Value;
        Check.AlmostEqual(8, face.Area);
        Assert.True(face.TryGetPlane(out _));
        Check.AlmostEqual(4, face.Length!.Value);
        Check.AlmostEqual(2, face.Width!.Value);
        Assert.Equal(PolygonKind.Rectangle, face.PolygonKind);
        var prism = (Solid)global::Kerf.Construction.Sweeps.Extrude(face, new Vector3D(0, 0, 3)).Value.Shape;
        Check.AlmostEqual(24, prism.Volume);
        var axes = face.AxesOfSymmetry;
        Assert.Equal(2, axes.Count);
    }
}
