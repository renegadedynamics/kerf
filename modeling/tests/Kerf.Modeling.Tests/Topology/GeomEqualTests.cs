// Ported from build123d tests/test_direct_api/test_geom_equal.py.
// Omitted:
// - TestGeomEqualTypeMismatch.test_edge_vs_non_edge, test_wire_vs_non_wire: GeomEqual is typed (Edge with Edge, Wire
//   with Wire), so comparing an edge with a wire doesn't compile.
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>The direct-API equivalents of the sketch and curve objects the Python tests use.</summary>
internal static class GeomEqualObjects
{
    public static Edge CircleEdge(double radius) => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, radius)).Value]).Value).Value.SingleEdge();

    public static Edge EllipseEdge(double xRadius, double yRadius) => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, xRadius, yRadius))).Value]).Value).Value.SingleEdge();

    public static Wire RectangleWire(double width, double height) => global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-width * 0.5, width * 0.5), new Interval(-height * 0.5, height * 0.5)), checkResult: true).Value.SingleWire();

    public static Edge Spline(params Point3D[] points) => new global::Kerf.Modeling.Spline(points).Edge;

    public static Edge Bezier(params Point3D[] points) => new global::Kerf.Modeling.Bezier(points).Edge;

    /// <summary>An edge on an OCCT B-spline built from its poles, knots and multiplicities (and weights).</summary>
    public static Edge BSpline(Point3D[] poles, double[] knots, int[] mults, int degree, double[]? weights = null)
    {
        Point3D[] poleArray = [.. poles.Select(p => p)];
        var curve = weights is null
            ? new BSplineCurve3D(poleArray, knots, mults, degree, false)
            : new BSplineCurve3D(poleArray, knots, mults, degree, false, weights);
        return global::Kerf.Construction.ShapeFactory.FromCurve(curve).Value;
    }
}

public class EdgeGeomEqualLineTests
{
    [Fact]
    public void SameLine()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value;
        Assert.Equal(GeometryKind.Line, e1.GeometryKind);
        Assert.True(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentLine()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 2)).Value;
        Assert.False(e1.IsGeometricallyEqual(e2));
    }
}

public class EdgeGeomEqualCircleTests
{
    [Fact]
    public void DifferentCircleFromRevolve()
    {
        // Two circles with same radius/endpoints but different center/axis
        var f1 = Ops.FillOutline(new RadiusArc(new Point3D(5, 0, 0), new Point3D(-5, 0, 0), 15) + new Line(new Point3D(5, 0, 0), new Point3D(-5, 0, 0))).Value;
        var p1 = Ops.Revolve(f1, Axis3D.XAxis, Angle.FromDegrees(90)).Value;
        var circles = p1.Edges().Where(GeometryKind.Circle);
        Assert.Equal(2, circles.Count);
        var value1 = circles[0];
        var value2 = circles[1].Reversed();
        // These circles have same endpoints after reversal but different center/axis
        Assert.False(value1.IsGeometricallyEqual(value2));
    }

    [Fact]
    public void SameCircle()
    {
        var e1 = GeomEqualObjects.CircleEdge(10);
        var e2 = GeomEqualObjects.CircleEdge(10);
        Assert.Equal(GeometryKind.Circle, e1.GeometryKind);
        Assert.True(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentRadius() =>
        Assert.False(GeomEqualObjects.CircleEdge(10).IsGeometricallyEqual(GeomEqualObjects.CircleEdge(11)));

    [Fact]
    public void SameArc()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        Assert.True(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentArcAngle()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentLocation()
    {
        // Circles with same radius but different center location
        var e1 = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value.Located(Placement.At(new Point3D(5, 0, 0)));
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void SameLocation()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value.Located(Placement.At(new Point3D(5, 5, 0)));
        var e2 = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value.Located(Placement.At(new Point3D(5, 5, 0)));
        Assert.True(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentAxis()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XZ, 10)).Value;
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void SameAxis()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.YZ, 10)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.YZ, 10)).Value;
        Assert.True(e1.IsGeometricallyEqual(e2));
    }
}

public class EdgeGeomEqualEllipseTests
{
    [Fact]
    public void SameEllipse()
    {
        var e1 = GeomEqualObjects.EllipseEdge(10, 5);
        var e2 = GeomEqualObjects.EllipseEdge(10, 5);
        Assert.Equal(GeometryKind.Ellipse, e1.GeometryKind);
        Assert.True(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentMajorRadius() =>
        Assert.False(GeomEqualObjects.EllipseEdge(10, 5).IsGeometricallyEqual(GeomEqualObjects.EllipseEdge(11, 5)));

    [Fact]
    public void DifferentMinorRadius() =>
        Assert.False(GeomEqualObjects.EllipseEdge(10, 5).IsGeometricallyEqual(GeomEqualObjects.EllipseEdge(10, 6)));

    [Fact]
    public void DifferentLocation()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 10, 5))).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 10, 5))).Value.Located(Placement.At(new Point3D(5, 0, 0)));
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void SameLocation()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 10, 5))).Value.Located(Placement.At(new Point3D(5, 5, 0)));
        var e2 = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 10, 5))).Value.Located(Placement.At(new Point3D(5, 5, 0)));
        Assert.True(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentAxis()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 10, 5))).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XZ, 10, 5))).Value;
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void SameAxis()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.YZ, 10, 5))).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.YZ, 10, 5))).Value;
        Assert.True(e1.IsGeometricallyEqual(e2));
    }
}

public class EdgeGeomEqualHyperbolaTests
{
    private static Edge Hyperbola(double xRadius, double yRadius, Frame3D? plane = null) =>
        global::Kerf.Construction.ShapeFactory.Arc(new Hyperbola3D(plane ?? Frame3D.XY, xRadius, yRadius), Angle.FromDegrees(-45).Radians, Angle.FromDegrees(45).Radians).Value;

    [Fact]
    public void SameHyperbola()
    {
        var e1 = Hyperbola(10, 5);
        var e2 = Hyperbola(10, 5);
        Assert.Equal(GeometryKind.Hyperbola, e1.GeometryKind);
        Assert.True(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentXRadius() => Assert.False(Hyperbola(10, 5).IsGeometricallyEqual(Hyperbola(11, 5)));

    [Fact]
    public void DifferentYRadius() => Assert.False(Hyperbola(10, 5).IsGeometricallyEqual(Hyperbola(10, 6)));

    [Fact]
    public void DifferentLocation() =>
        Assert.False(Hyperbola(10, 5).IsGeometricallyEqual(Hyperbola(10, 5).Located(Placement.At(new Point3D(5, 0, 0)))));

    [Fact]
    public void SameLocation() =>
        Assert.True(Hyperbola(10, 5).Located(Placement.At(new Point3D(5, 5, 0))).IsGeometricallyEqual(Hyperbola(10, 5).Located(Placement.At(new Point3D(5, 5, 0)))));

    [Fact]
    public void DifferentAxis() => Assert.False(Hyperbola(10, 5, Frame3D.XY).IsGeometricallyEqual(Hyperbola(10, 5, Frame3D.XZ)));

    [Fact]
    public void SameAxis() => Assert.True(Hyperbola(10, 5, Frame3D.YZ).IsGeometricallyEqual(Hyperbola(10, 5, Frame3D.YZ)));
}

public class EdgeGeomEqualParabolaTests
{
    private static Edge Parabola(double focalLength, Frame3D? plane = null) =>
        global::Kerf.Construction.ShapeFactory.Arc(new Parabola3D(plane ?? Frame3D.XY, focalLength), Angle.FromDegrees(0).Radians, Angle.FromDegrees(60).Radians).Value;

    [Fact]
    public void SameParabola()
    {
        var e1 = Parabola(5);
        var e2 = Parabola(5);
        Assert.Equal(GeometryKind.Parabola, e1.GeometryKind);
        Assert.True(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentFocalLength() => Assert.False(Parabola(5).IsGeometricallyEqual(Parabola(6)));

    [Fact]
    public void DifferentLocation() =>
        Assert.False(Parabola(5).IsGeometricallyEqual(Parabola(5).Located(Placement.At(new Point3D(5, 0, 0)))));

    [Fact]
    public void SameLocation() =>
        Assert.True(Parabola(5).Located(Placement.At(new Point3D(5, 5, 0))).IsGeometricallyEqual(Parabola(5).Located(Placement.At(new Point3D(5, 5, 0)))));

    [Fact]
    public void DifferentAxis() => Assert.False(Parabola(5, Frame3D.XY).IsGeometricallyEqual(Parabola(5, Frame3D.XZ)));

    [Fact]
    public void SameAxis() => Assert.True(Parabola(5, Frame3D.YZ).IsGeometricallyEqual(Parabola(5, Frame3D.YZ)));
}

public class EdgeGeomEqualBezierTests
{
    [Fact]
    public void SameBezier()
    {
        Point3D[] pts = [new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)];
        var e1 = GeomEqualObjects.Bezier(pts);
        var e2 = GeomEqualObjects.Bezier(pts);
        Assert.Equal(GeometryKind.Bezier, e1.GeometryKind);
        Assert.True(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentBezier()
    {
        var e1 = GeomEqualObjects.Bezier(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0));
        var e2 = GeomEqualObjects.Bezier(new Point3D(0, 0, 0), new Point3D(1, 2, 0), new Point3D(2, 0, 0));
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentDegree()
    {
        // Quadratic (degree 2, 3 points)
        var e1 = GeomEqualObjects.Bezier(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0));
        // Cubic (degree 3, 4 points) - adjusted to have same endpoints
        var e2 = GeomEqualObjects.Bezier(new Point3D(0, 0, 0), new Point3D(0.5, 1, 0), new Point3D(1.5, 1, 0), new Point3D(2, 0, 0));
        Assert.Equal(GeometryKind.Bezier, e1.GeometryKind);
        Assert.Equal(GeometryKind.Bezier, e2.GeometryKind);
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void RationalBezierDifferentWeights()
    {
        Point3D[] pts = [new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)];
        var e1 = new Bezier(pts, weights: [1.0, 2.0, 1.0]).Edge;
        var e2 = new Bezier(pts, weights: [1.0, 3.0, 1.0]).Edge;
        Assert.Equal(GeometryKind.Bezier, e1.GeometryKind);
        Assert.False(e1.IsGeometricallyEqual(e2));
    }
}

public class EdgeGeomEqualBSplineTests
{
    [Fact]
    public void SameSpline()
    {
        Point3D[] v = [new Point3D(-2, 0, 0), new Point3D(-1, 0, 0), new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(2, 0, 0)];
        var e1 = GeomEqualObjects.Spline(v);
        var e2 = GeomEqualObjects.Spline(v);
        Assert.Equal(GeometryKind.BSpline, e1.GeometryKind);
        Assert.True(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentSpline()
    {
        var e1 = GeomEqualObjects.Spline(new Point3D(-2, 0, 0), new Point3D(-1, 0, 0), new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(2, 0, 0));
        var e2 = GeomEqualObjects.Spline(new Point3D(-2, 0, 0), new Point3D(-1, 1, 0), new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(2, 0, 0));
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void ComplexSpline()
    {
        Point3D[] v = [new Point3D(-2, 0, 0), new Point3D(-1, 0, 0), new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(2, 0, 0), new Point3D(3, 0.1, 0), new Point3D(4, 1, 0), new Point3D(5, 2.2, 0), new Point3D(6, 3, 0), new Point3D(7, 2, 0), new Point3D(8, -1, 0)];
        Assert.True(GeomEqualObjects.Spline(v).IsGeometricallyEqual(GeomEqualObjects.Spline(v)));
    }

    [Fact]
    public void DifferentPeriodicity()
    {
        // Same control points, different periodicity
        Point3D[] pts = [new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0), new Point3D(1, -1, 0)];
        var e1 = new Spline(pts, periodic: false).Edge;
        var e2 = new Spline(pts, periodic: true).Edge;
        Assert.Equal(GeometryKind.BSpline, e1.GeometryKind);
        Assert.Equal(GeometryKind.BSpline, e2.GeometryKind);
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentPoleCount()
    {
        var e1 = GeomEqualObjects.Spline(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0), new Point3D(3, 1, 0), new Point3D(4, 0, 0));
        var e2 = GeomEqualObjects.Spline(new Point3D(0, 0, 0), new Point3D(0.8, 0.8, 0), new Point3D(1.6, 0.2, 0), new Point3D(2.4, 0.8, 0), new Point3D(3.2, 0.2, 0), new Point3D(4, 0, 0));
        Assert.Equal(GeometryKind.BSpline, e1.GeometryKind);
        Assert.Equal(GeometryKind.BSpline, e2.GeometryKind);
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentKnotValues()
    {
        // 5 poles for degree 3 with one internal knot
        Point3D[] poles = [new Point3D(0, 0, 0), new Point3D(1, 2, 0), new Point3D(2, 2, 0), new Point3D(3, 2, 0), new Point3D(4, 0, 0)];
        int[] mults = [4, 1, 4];
        var e1 = GeomEqualObjects.BSpline(poles, [0.0, 0.5, 1.0], mults, 3);
        // Internal knot at 0.3 - different position changes shape
        var e2 = GeomEqualObjects.BSpline(poles, [0.0, 0.3, 1.0], mults, 3);

        Assert.Equal(GeometryKind.BSpline, e1.GeometryKind);
        Assert.True(e1.PositionAt(0.5) != e2.PositionAt(0.5));
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void DifferentMultiplicities()
    {
        // Same 7 poles and 4 knots for both curves
        Point3D[] poles = [new Point3D(0, 0, 0), new Point3D(1, 2, 0), new Point3D(2, 1, 0), new Point3D(3, 2, 0), new Point3D(4, 1, 0), new Point3D(5, 2, 0), new Point3D(6, 0, 0)];
        double[] knots = [0.0, 0.33, 0.67, 1.0];
        // Multiplicities [4, 1, 2, 4] - sum = 11 = 7 + 3 + 1
        var e1 = GeomEqualObjects.BSpline(poles, knots, [4, 1, 2, 4], 3);
        // Multiplicities [4, 2, 1, 4] - same sum, swapped internal mults
        var e2 = GeomEqualObjects.BSpline(poles, knots, [4, 2, 1, 4], 3);

        Assert.Equal(GeometryKind.BSpline, e1.GeometryKind);
        Assert.Equal(GeometryKind.BSpline, e2.GeometryKind);
        Assert.True(e1.PositionAt(0.5) != e2.PositionAt(0.5));
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void RationalBSplineDifferentWeights()
    {
        Point3D[] poles = [new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 1, 0), new Point3D(3, 0, 0)];
        double[] knots = [0.0, 1.0];
        int[] mults = [4, 4];
        var e1 = GeomEqualObjects.BSpline(poles, knots, mults, 3, [1.0, 2.0, 2.0, 1.0]);
        var e2 = GeomEqualObjects.BSpline(poles, knots, mults, 3, [1.0, 3.0, 3.0, 1.0]);
        Assert.Equal(GeometryKind.BSpline, e1.GeometryKind);
        Assert.False(e1.IsGeometricallyEqual(e2));
    }
}

public class EdgeGeomEqualOffsetTests
{
    /// <summary>An edge on an offset curve; Offset2D fits splines to those it makes.</summary>
    private static Edge OffsetEdge(double distance, Vector3D? direction = null)
    {
        var spline = GeomEqualObjects.Spline(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0), new Point3D(3, 1, 0));
        double first, last;
        var adaptor = spline.AsCurve();
        (first, last) = (adaptor.Range.Minimum, adaptor.Range.Maximum);
        var topoEdge = ((Edge)spline);
        Assert.True(topoEdge.TryGetCurve(out var basis, out _));
        var dir = (direction ?? new Vector3D(0, 0, 1)).ToDirection();
        var curve = new OffsetCurve3D(basis, distance, dir);
        var edge = global::Kerf.Construction.ShapeFactory.FromCurve(curve, new(first, last)).Value;
        Assert.Equal(GeometryKind.Offset, edge.GeometryKind);
        return edge;
    }

    [Fact]
    public void SameOffset() => Assert.True(OffsetEdge(0.1).IsGeometricallyEqual(OffsetEdge(0.1)));

    [Fact]
    public void DifferentOffsetValue() => Assert.False(OffsetEdge(0.1).IsGeometricallyEqual(OffsetEdge(0.2)));

    [Fact]
    public void DifferentOffsetDirection() => Assert.False(OffsetEdge(0.1).IsGeometricallyEqual(OffsetEdge(0.1, new Vector3D(0, 0, -1))));
}

public class EdgeGeomEqualToleranceTests
{
    [Fact]
    public void CircleRadiusWithinTolerance() =>
        Assert.True(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10.0)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10.0 + 1e-7)).Value));   // within the default 1e-6

    [Fact]
    public void CircleRadiusOutsideTolerance() =>
        Assert.False(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10.0)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10.0 + 1e-5)).Value));

    [Fact]
    public void TolParameterAccepted()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value;
        Assert.True(e1.IsGeometricallyEqual(e2, tolerance: 1e-9));
        Assert.True(e1.IsGeometricallyEqual(e2, tolerance: 0.1));
    }

    [Fact]
    public void LineEndpointWithinTolerance() =>
        Assert.True(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1 + 1e-7, 1, 1)).Value));

    [Fact]
    public void LineEndpointOutsideTolerance() =>
        Assert.False(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1.001, 1, 1)).Value));
}

public class EdgeGeomEqualReversedTests
{
    [Fact]
    public void LineReversedNotEqual() =>
        Assert.False(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(0, 0, 0)).Value));

    [Fact]
    public void ArcReversedNotEqual()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value.Reversed();
        // Reversed edge has swapped start/end points
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void SplineReversedNotEqual()
    {
        var e1 = GeomEqualObjects.Spline(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0), new Point3D(3, 1, 0));
        var e2 = e1.Reversed();
        Assert.False(e1.IsGeometricallyEqual(e2));
    }
}

public class EdgeGeomEqualArcVariationsTests
{
    [Fact]
    public void FullCircleEqual() => Assert.True(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value));

    [Fact]
    public void ArcDifferentStartSameSweep()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(90), Angle.FromDegrees(180)).Value).Value;
        // Same radius and sweep angle, but different positions
        Assert.False(e1.IsGeometricallyEqual(e2));
    }

    [Fact]
    public void ArcSameEndpointsDifferentDirection()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90), counterclockwise: true).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90), counterclockwise: false).Value;
        // These trace different paths (short arc vs long arc)
        Assert.False(e1.IsGeometricallyEqual(e2));
    }
}

public class EdgeGeomEqualNumericalTests
{
    [Fact]
    public void VerySmallEdge() =>
        Assert.True(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1e-6, 1e-6, 0)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1e-6, 1e-6, 0)).Value));

    [Fact]
    public void VeryLargeCoordinates() =>
        Assert.True(global::Kerf.Construction.ShapeFactory.Line(new Point3D(1e6, 1e6, 0), new Point3D(1e6 + 1, 1e6 + 1, 0)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Line(new Point3D(1e6, 1e6, 0), new Point3D(1e6 + 1, 1e6 + 1, 0)).Value));

    [Fact]
    public void LargeCoordinatesSmallDifference() =>
        // Difference is above tolerance
        Assert.False(global::Kerf.Construction.ShapeFactory.Line(new Point3D(1e6, 1e6, 0), new Point3D(1e6 + 1, 1e6 + 1, 0)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Line(new Point3D(1e6, 1e6, 0), new Point3D(1e6 + 1 + 1e-5, 1e6 + 1, 0)).Value));
}

public class EdgeGeomEqual3DPositioningTests
{
    [Fact]
    public void SameShapeDifferentZ() =>
        Assert.False(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value.Located(Placement.At(new Point3D(0, 0, 5)))));

    [Fact]
    public void LineIn3D() => Assert.True(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 2, 3)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 2, 3)).Value));

    [Fact]
    public void LineIn3DDifferent() =>
        Assert.False(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value));
}

public class EdgeGeomEqualSplineVariationsTests
{
    [Fact]
    public void SplineControlPointWithinTolerance() =>
        Assert.True(GeomEqualObjects.Spline(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)).IsGeometricallyEqual(GeomEqualObjects.Spline(new Point3D(0, 0, 0), new Point3D(1 + 1e-7, 1, 0), new Point3D(2, 0, 0))));

    [Fact]
    public void SplineControlPointOutsideTolerance() =>
        Assert.False(GeomEqualObjects.Spline(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)).IsGeometricallyEqual(GeomEqualObjects.Spline(new Point3D(0, 0, 0), new Point3D(1.001, 1, 0), new Point3D(2, 0, 0))));

    [Fact]
    public void SplineDifferentPointCount() =>
        // Different number of poles
        Assert.False(GeomEqualObjects.Spline(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)).IsGeometricallyEqual(GeomEqualObjects.Spline(new Point3D(0, 0, 0), new Point3D(0.5, 0.5, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0))));
}

public class EdgeGeomEqualUnknownTypeTests
{
    [Fact]
    public void InterpolationPointsUsed()
    {
        var e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value;
        // Even with different numInterpolationPoints, these should be equal
        Assert.True(e1.IsGeometricallyEqual(e2, interpolationPointCount: 3));
        Assert.True(e1.IsGeometricallyEqual(e2, interpolationPointCount: 10));
    }
}

public class WireGeomEqualTests
{
    [Fact]
    public void SameRectangleWire() =>
        Assert.True(GeomEqualObjects.RectangleWire(10, 5).IsGeometricallyEqual(GeomEqualObjects.RectangleWire(10, 5)));

    [Fact]
    public void DifferentRectangleWire() =>
        Assert.False(GeomEqualObjects.RectangleWire(10, 5).IsGeometricallyEqual(GeomEqualObjects.RectangleWire(10, 6)));

    [Fact]
    public void SameSplineWire()
    {
        Point3D[] v = [new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0), new Point3D(3, 1, 0)];
        var w1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([GeomEqualObjects.Spline(v)]).Value;
        var w2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([GeomEqualObjects.Spline(v)]).Value;
        Assert.True(w1.IsGeometricallyEqual(w2));
    }

    [Fact]
    public void DifferentEdgeCount()
    {
        var w1 = GeomEqualObjects.RectangleWire(10, 5);
        var w2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value]).Value;
        Assert.False(w1.IsGeometricallyEqual(w2));
    }

    [Fact]
    public void IdenticalEdgeObjects()
    {
        // Two wires sharing the same edge objects
        var e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value;
        var e3 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(0, 0, 0)).Value;
        var w1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([e1, e2, e3]).Value;
        var w2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([e1, e2, e3]).Value;
        Assert.True(w1.IsGeometricallyEqual(w2));
    }

    private static Wire Triangle() =>
        global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(0, 0, 0)).Value]).Value;

    [Fact]
    public void GeometricallyEqualEdges() => Assert.True(Triangle().IsGeometricallyEqual(Triangle()));

    [Fact]
    public void EdgesDifferentStartPoint()
    {
        // Two closed wires with same geometry but different starting vertex are not equal
        var w1 = Triangle();
        var w2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(0, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value]).Value;
        Assert.False(w1.IsGeometricallyEqual(w2));
    }

    [Fact]
    public void OneEdgeReversed()
    {
        var w1 = Triangle();
        // Middle edge is reversed (direction (1,1) -> (1,0) instead of (1,0) -> (1,1))
        var w2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(0, 0, 0)).Value]).Value;
        // OrderEdges should correct the orientation
        Assert.True(w1.IsGeometricallyEqual(w2));
    }

    [Fact]
    public void ClosedWire()
    {
        static Wire Square() => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(2, 0, 0)).Value,
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 0, 0), new Point3D(2, 2, 0)).Value,
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 2, 0), new Point3D(0, 2, 0)).Value,
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 2, 0), new Point3D(0, 0, 0)).Value,
            ]).Value;
        var w1 = Square();
        var w2 = Square();
        Assert.True(w1.IsClosed);
        Assert.True(w2.IsClosed);
        Assert.True(w1.IsGeometricallyEqual(w2));
    }

    [Fact]
    public void MixedEdgeTypes()
    {
        // Wire with line + arc + line
        static Wire Make() => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value,
                global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 0.5), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value.Located(Placement.At(new Point3D(1.5, 0, 0))),
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 0, 0), new Point3D(3, 0, 0)).Value,
            ]).Value;
        Assert.True(Make().IsGeometricallyEqual(Make()));
    }

    [Fact]
    public void MixedEdgeTypesDifferent()
    {
        // Wire 1: line + arc
        var w1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value,
                global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 0.5), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value.Located(Placement.At(new Point3D(1.5, 0, 0))),
            ]).Value;
        // Wire 2: line + different arc (different radius)
        var w2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value,
                global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 0.6), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value.Located(Placement.At(new Point3D(1.6, 0, 0))),
            ]).Value;
        Assert.False(w1.IsGeometricallyEqual(w2));
    }

    [Fact]
    public void AllEdgesReversedNotEqual()
    {
        // Wire 1: (0,0) -> (3,0)
        var w1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(2, 1, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 1, 0), new Point3D(3, 0, 0)).Value]).Value;
        // Wire 2: (3,0) -> (0,0) - same path but opposite direction
        var e1b = global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(0, 0, 0)).Value;
        var e2b = global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 1, 0), new Point3D(1, 0, 0)).Value;
        var e3b = global::Kerf.Construction.ShapeFactory.Line(new Point3D(3, 0, 0), new Point3D(2, 1, 0)).Value;
        var w2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([e3b, e2b, e1b]).Value;
        Assert.False(w1.IsGeometricallyEqual(w2));
    }

    [Fact]
    public void OpenWireDifferentStart()
    {
        var w1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(2, 1, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 1, 0), new Point3D(3, 0, 0)).Value]).Value;
        // Different edges entirely (shifted)
        var w2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(2, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 0, 0), new Point3D(3, 1, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(3, 1, 0), new Point3D(4, 0, 0)).Value]).Value;
        Assert.False(w1.IsGeometricallyEqual(w2));
    }

    [Fact]
    public void WireWithSplineEdges()
    {
        Point3D[] pts1 = [new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0), new Point3D(3, 1, 0), new Point3D(4, 0, 0)];
        Point3D[] pts2 = [new Point3D(4, 0, 0), new Point3D(5, 1, 0), new Point3D(6, 0, 0)];
        var w1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([GeomEqualObjects.Spline(pts1), GeomEqualObjects.Spline(pts2)]).Value;
        var w2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([GeomEqualObjects.Spline(pts1), GeomEqualObjects.Spline(pts2)]).Value;
        Assert.True(w1.IsGeometricallyEqual(w2));
    }

    [Fact]
    public void SingleEdgeWire() =>
        Assert.True(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(5, 5, 0)).Value]).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(5, 5, 0)).Value]).Value));

    [Fact]
    public void SingleEdgeWireReversedNotEqual() =>
        // Opposite direction means not equal
        Assert.False(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(5, 5, 0)).Value]).Value.IsGeometricallyEqual(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(5, 5, 0), new Point3D(0, 0, 0)).Value]).Value));
}

public class GeomEqualTypeMismatchTests
{
    [Fact]
    public void DifferentGeomTypes()
    {
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value;
        var circle = GeomEqualObjects.CircleEdge(10);
        Assert.False(line.IsGeometricallyEqual(circle));
    }
}
