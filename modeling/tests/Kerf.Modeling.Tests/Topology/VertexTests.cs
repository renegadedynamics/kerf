// Ported from build123d tests/test_direct_api/test_vertex.py. The convexity cases build boxes, sketches and
// extrusions, and follow with the 3D topology and the objects.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class VertexTests
{
    [Fact]
    public void BasicVertex()
    {
        var v = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0));
        Assert.Equal(0, v.X);
        Assert.True(default(Vertex).IsEmpty);

        v = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 1, 1));
        Assert.Equal(1, v.X);
        Assert.IsType<Point3D>(v.Center());

        Check.AlmostEqual(new Point3D(1, 2, 3), (global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3)).Point), 7);
        Check.AlmostEqual(new Point3D(4, 5, 6), (global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(4, 5, 6)).Point), 7);
        Check.AlmostEqual(new Point3D(8, 9, 0), (global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(8, 9, 0)).Point), 7);
    }

    [Fact]
    public void CoordinatesIncludeLocation()
    {
        var vertex = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 0, 0)).Moved(Placement.At(new Point3D(1, 2, 3)));
        Assert.Equal((2.0, 2.0, 3.0), (vertex.X, vertex.Y, vertex.Z));
    }

    [Fact]
    public void VertexVolume() => Check.AlmostEqual(0, global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 1, 1)).Volume, 5);

    [Fact]
    public void VertexAdd()
    {
        var v = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0));
        Check.AlmostEqual(new Point3D(100, -40, 10), (v + new Vector3D(100, -40, 10)).Point, 7);
        Check.AlmostEqual(new Point3D(100, -40, 10), (v + global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(100, -40, 10)).Point.ToVector()).Point, 7);
    }

    [Fact]
    public void VertexSub()
    {
        var v = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0));
        Check.AlmostEqual(new Point3D(-100, 40, -10), (v - new Vector3D(100, -40, 10)).Point, 7);
        Check.AlmostEqual(new Point3D(-100, 40, -10), (v - global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(100, -40, 10)).Point.ToVector()).Point, 7);
    }

    [Fact]
    public void VertexStr() => Assert.Equal("Vertex(0, 0, 0)", global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)).Describe());

    [Fact]
    public void NoIntersect() =>
        Assert.True((global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3)) & global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(5, 6, 7))).IsDefault);   // apart, they have nothing in common

    [Fact]
    public void ALoneVertexHasNothingToClassifyAgainst()
    {
        var e = Assert.Throws<InvalidOperationException>(() => default(Compound).ConvexityOf(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3))));
        Assert.Contains("not selected from a shape", e.Message);
    }
}

/// <summary>Smoke tests of the topology core through edges and wires, ahead of the full test port.</summary>
public class EdgeWireSmokeTests
{
    [Fact]
    public void LineHasLengthEndsAndTangent()
    {
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(3, 4, 0)).Value;
        Check.AlmostEqual(5, line.Length);
        Check.AlmostEqual(new Point3D(0, 0, 0), line.StartPoint());
        Check.AlmostEqual(new Point3D(3, 4, 0), line.EndPoint());
        Check.AlmostEqual(new Point3D(1.5, 2, 0), line.PositionAt(0.5));
        Check.AlmostEqual(new Vector3D(3, 4, 0).Normalized(), line.TangentAt(0.2));
        Assert.Equal(GeometryKind.Line, line.GeomType);
        Assert.Equal(2, line.Vertices().Count);
        Check.AlmostEqual(0.25, line.ParameterAtPoint(new Point3D(0.75, 1, 0)));
    }

    [Fact]
    public void CircleHasRadiusAndCenter()
    {
        var circle = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value;
        Check.AlmostEqual(2, circle.Radius!.Value);
        Check.AlmostEqual(4 * Math.PI, circle.Length);
        Check.AlmostEqual(new Point3D(0, 0, 0), circle.ArcCenter!.Value);
        Assert.True(circle.IsClosed);
        var arc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        Check.AlmostEqual(new Point3D(1, 0, 0), arc.StartPoint());
        Check.AlmostEqual(new Point3D(0, 1, 0), arc.EndPoint());
    }

    [Fact]
    public void RectangleWireHasFourEdgesInOrder()
    {
        var rect = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 2 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 2 / 2.0, 0))], closed: true).Value;
        var edges = rect.Edges();
        Assert.Equal(4, edges.Count);
        Assert.True(rect.IsClosed);
        Check.AlmostEqual(12, rect.Length);
        for (int i = 0; i < 4; i++)
            Check.AlmostEqual(edges[i].EndPoint(), edges[(i + 1) % 4].StartPoint());
        // Each edge knows the wire it was taken from
        Check.Same(rect, edges.Origin!);
        Assert.Equal(2, edges.ParallelTo(Axis3D.XAxis).Count);
        Check.AlmostEqual(-1, edges.OrderBy(Axis3D.YAxis)[0].Center().Y);
    }

    [Fact]
    public void EdgesJoinIntoAWire()
    {
        var a = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var b = global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value;
        var joined = a + b;
        var wire = Check.Is<Wire>(joined);
        Assert.Equal(2, wire.Edges().Count);
        Check.AlmostEqual(2, wire.Length);
    }

    [Fact]
    public void MovedSharesGeometryAndKeepsClass()
    {
        var edge = new Curve((Shape)global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value).WithLabel("e");
        var moved = Placement.At(new Point3D(0, 0, 5)) * edge;
        Assert.Equal("e", moved.Label);
        Check.AlmostEqual(5, moved.Center().Z);
        Check.AlmostEqual(0, edge.Center().Z);   // the original is unchanged
        Assert.True(moved.Shape.SharesGeometryWith(edge.Shape));
    }

    [Fact]
    public void SplineThroughPointsAndTrim()
    {
        var spline = new Spline([new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)]).Edge;
        Assert.Equal(GeometryKind.BSpline, spline.GeomType);
        Check.AlmostEqual(new Point3D(1, 1, 0), spline.PositionAt(spline.ParameterAtPoint(new Point3D(1, 1, 0))), 6);
        var half = spline.Trim(0, 0.5);
        Check.AlmostEqual(spline.Length / 2, half.Length, 6);
    }

    [Fact]
    public void CommonPlaneOfAnArc()
    {
        var arc = new ThreePointArc(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)).Edge;
        var plane = arc.CommonPlane();
        Assert.NotNull(plane);
        Check.AlmostEqual(1, Math.Abs(plane.Value.ZDirection.Z));
    }

    [Fact]
    public void LinesCrossAtAVertex()
    {
        var a = global::Kerf.Construction.ShapeFactory.Line(new Point3D(-1, 0, 0), new Point3D(1, 0, 0)).Value;
        var b = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, -1, 0), new Point3D(0, 1, 0)).Value;
        var hit = a.Intersect(b);
        var vertex = Check.Is<Vertex>(Assert.Single(hit));
        Check.AlmostEqual(new Point3D(0, 0, 0), vertex.Point);
    }
}
