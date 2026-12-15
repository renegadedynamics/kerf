// Ported from build123d tests/test_direct_api/test_projection.py. Compound.make_text is Text.Make's shape
// (unit 13E); build123d's default font, Arial, is Liberation Sans where it isn't installed.
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class ProjectionTests
{
    [Fact]
    public void FlatProjection()
    {
        var sphere = global::Kerf.Construction.Primitives.Sphere(50).Value.Shape;
        var projectionDirection = new Vector3D(0, -1, 0);
        var planarTextFaces = Text.Make("Flat", 30, new ModelTextOptions { Align = new Alignment(Align.Center, Align.Center) }).Value
            .Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Faces();
        var projectedTextFaces = planarTextFaces.Select(f => f.ProjectToShape(sphere, projectionDirection)[0]).ToList();
        Assert.Equal(4, projectedTextFaces.Count);
    }

    [Fact]
    public void TextProjection()
    {
        var sphere = global::Kerf.Construction.Primitives.Sphere(50).Value.Shape;
        var archPath = sphere.Cut(global::Kerf.Construction.Primitives.Cylinder(80, 100, Frame3D.At(new Point3D(-50, 0, -70), zDirection: new Vector3D(1, 0, 0))).Value.Shape)
            .Edges().OrderBy(Axis3D.ZAxis)[0];
        var projectedText = sphere.ProjectFaces(Text.Make("dog", 14).Value.Faces(), archPath, start: 0.01);
        Assert.Empty(projectedText.SelectMany(f => f.Solids()));
        Assert.Equal(3, projectedText.Count);
    }

    [Fact]
    public void MultipleOutputWires()
    {
        var target = CompoundObjects.Box(10, 10, 4) - Placement.Translation(0, 0, 2) * CompoundObjects.Box(5, 5, 2);
        var circle = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(10), 3)).Value]).Value;
        var projection = circle.ProjectToShape(target, new Vector3D(0, 0, -1));
        var bbox = projection[0].Bounds().Value;
        Check.AlmostEqual(new Point3D(-3, -3, 1), bbox.Minimum, 2);
        Check.AlmostEqual(new Point3D(3, 3, 2), bbox.Maximum, 2);
        bbox = projection[1].Bounds().Value;
        Check.AlmostEqual(new Point3D(-3, -3, -2), bbox.Minimum, 2);
        Check.AlmostEqual(new Point3D(3, 3, -2), bbox.Maximum, 2);
    }

    [Fact]
    public void ErrorHandling()
    {
        var sphere = global::Kerf.Construction.Primitives.Sphere(50).Value.Shape;
        var circle = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value;
        KerfAssert.Throws<ArgumentException>(() => circle.ProjectToShape(sphere, center: null, direction: null));
    }

    [Fact]
    public void ProjectEdge()
    {
        var projection = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(-5), 1)).Value.ProjectToShape(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, new Vector3D(0, 0, 1));
        Check.AlmostEqual(new Point3D(1, 0, 0), projection[0].PositionAt(1), 5);
        Check.AlmostEqual(new Point3D(0, 1, 0), projection[0].PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), projection[0].ArcCenter!.Value, 5);
    }

    /// <summary>Verify that the projected edge result is one edge - wire was cleaned.</summary>
    [Fact]
    public void ProjectCleanWire()
    {
        double radiusX = 45, radiusY = 30, width = 25, openingAngle = 80;
        var centerArc = global::Kerf.Construction.ShapeFactory.Arc(new Ellipse3D(Frame3D.XY, radiusX, radiusY), Angle.FromDegrees(270 + openingAngle / 2), Angle.FromDegrees(270 - openingAngle / 2 + 360)).Value;
        var centerSurface = (Face)(-((Face)global::Kerf.Construction.Sweeps.Extrude(centerArc, new Vector3D(0, 0, 2 * width)).Value.Shape).Moved(Placement.At(new Point3D(0, 0, -width), Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(180))));
        var tipCenterLoc = centerSurface.PlacementAt(centerArc.PositionAt(1), xDirection: new Vector3D(1, 0, 0));
        var normalAtTipCenter = Axis3D.Through(tipCenterLoc.Frame.Origin, tipCenterLoc.Frame.ZDirection).Direction;

        var planarTipArc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, width / 2), Angle.FromDegrees(270), Angle.FromDegrees(450)).Value).Value.Located(tipCenterLoc);
        var tipArc = planarTipArc.ProjectToShape(centerSurface, -normalAtTipCenter)[0];
        Check.Is<Edge>(tipArc);
        Check.AlmostEqual(planarTipArc.PositionAt(0), tipArc.PositionAt(0), 5);
        Check.AlmostEqual(planarTipArc.PositionAt(1), tipArc.PositionAt(1), 5);
    }
}
