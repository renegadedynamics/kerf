// Ported from build123d tests/test_direct_api/test_projection.py. Compound.make_text is Operations.MakeText's shape
// (unit 13E); build123d's default font, Arial, is Liberation Sans where it isn't installed.
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class ProjectionTests
{
    [Fact]
    public void FlatProjection()
    {
        var sphere = Solid.MakeSphere(50);
        var projectionDirection = new Vector3D(0, -1, 0);
        var planarTextFaces = Operations.MakeText("Flat", 30, align: new Alignment(Align.Center, Align.Center)).Value
            .Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Faces();
        var projectedTextFaces = planarTextFaces.Select(f => f.ProjectToShape(sphere, projectionDirection)[0]).ToList();
        Assert.Equal(4, projectedTextFaces.Count);
    }

    [Fact]
    public void TextProjection()
    {
        var sphere = Solid.MakeSphere(50);
        var archPath = sphere.Cut(Solid.MakeCylinder(80, 100, Frame3D.At(new Point3D(-50, 0, -70), zDirection: new Vector3D(1, 0, 0))))
            .Edges().OrderBy(Axis3D.ZAxis)[0];
        var projectedText = sphere.ProjectFaces(Operations.MakeText("dog", 14).Value.Faces(), archPath, start: 0.01);
        Assert.Empty(projectedText.SelectMany(f => f.Solids()));
        Assert.Equal(3, projectedText.Count);
    }

    [Fact]
    public void MultipleOutputWires()
    {
        var target = CompoundObjects.Box(10, 10, 4) - Placement.Translation(0, 0, 2) * CompoundObjects.Box(5, 5, 2);
        var circle = Wire.MakeCircle(3, Frame3D.XY.Offset(10));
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
        var sphere = Solid.MakeSphere(50);
        var circle = Wire.MakeCircle(1);
        Assert.Throws<ArgumentException>(() => circle.ProjectToShape(sphere, center: null, direction: null));
    }

    [Fact]
    public void ProjectEdge()
    {
        var projection = Edge.MakeCircle(1, Frame3D.XY.Offset(-5)).ProjectToShape(Solid.MakeBox(1, 1, 1), new Vector3D(0, 0, 1));
        Check.AlmostEqual(new Point3D(1, 0, 0), projection[0].PositionAt(1), 5);
        Check.AlmostEqual(new Point3D(0, 1, 0), projection[0].PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), projection[0].ArcCenter!.Value, 5);
    }

    /// <summary>Verify that the projected edge result is one edge - wire was cleaned.</summary>
    [Fact]
    public void ProjectCleanWire()
    {
        double radiusX = 45, radiusY = 30, width = 25, openingAngle = 80;
        var centerArc = Edge.MakeEllipse(radiusX, radiusY, startAngle: Angle.FromDegrees(270 + openingAngle / 2), endAngle: Angle.FromDegrees(270 - openingAngle / 2));
        var centerSurface = (Face)(-(Face)Face.Extrude(centerArc, new Vector3D(0, 0, 2 * width)).Moved(Placement.At(new Point3D(0, 0, -width), Angle.FromDegrees((new Vector3D(0, 0, 180)).X), Angle.FromDegrees((new Vector3D(0, 0, 180)).Y), Angle.FromDegrees((new Vector3D(0, 0, 180)).Z))));
        var tipCenterLoc = centerSurface.PlacementAt(centerArc.PositionAt(1), xDirection: new Vector3D(1, 0, 0));
        var normalAtTipCenter = Axis3D.Through(tipCenterLoc.Frame.Origin, tipCenterLoc.Frame.ZDirection).Direction;

        var planarTipArc = (Edge)Edge.MakeCircle(width / 2, startAngle: Angle.FromDegrees(270), endAngle: Angle.FromDegrees(450)).Located(tipCenterLoc);
        var tipArc = planarTipArc.ProjectToShape(centerSurface, -normalAtTipCenter)[0];
        Check.Is<Edge>(tipArc);
        Check.AlmostEqual(planarTipArc.PositionAt(0), tipArc.PositionAt(0), 5);
        Check.AlmostEqual(planarTipArc.PositionAt(1), tipArc.PositionAt(1), 5);
    }
}
