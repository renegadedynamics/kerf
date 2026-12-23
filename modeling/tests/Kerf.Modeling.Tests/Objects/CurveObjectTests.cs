// Ported from build123d tests/test_build_line.py and the curve parts of tests/test_algebra.py, in algebra form: the
// objects are built directly rather than in a BuildLine, and an object on a builder's workplane is checked as
// workplane * object.
// Omitted (builder behaviour, phase 5):
// - test_base_curve_object_firewall, test_private_curve_not_published, test_failed_curve_not_published,
//   test_wires_select_last, test_obj_name, test_basic_functions (Select.LAST/ALL of the builder's vertices/edges),
//   and the NotImplementedError (bl.faces(), bl.solids()) parts of test_error_conditions.
// - test_polyline_with_list: Polyline((0, 0), [(1, 0), (1, 1)], (0, 1)) mixes points and lists of points, which the
//   C# overloads (points or one list) don't; test_polyline covers the same polyline.

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class CurveObjectTests
{
    private static Vector3D V(double x, double y, double z = 0) => new(x, y, z);

    [Fact]
    public void CanadianFlag()
    {
        // Many of the features: a Canadian flag maple leaf
        var l1 = new Polyline(new Point3D(0.0000, 0.0771, 0), new Point3D(0.0187, 0.0771, 0), new Point3D(0.0094, 0.2569, 0));
        var l2 = new Polyline(new Point3D(0.0325, 0.2773, 0), new Point3D(0.2115, 0.2458, 0), new Point3D(0.1873, 0.3125, 0));
        var a1 = new RadiusArc(l1.PositionAt(1), l2.PositionAt(0), 0.0271);
        var l3 = new Polyline(new Point3D(0.1915, 0.3277, 0), new Point3D(0.3875, 0.4865, 0), new Point3D(0.3433, 0.5071, 0));
        var a2 = new TangentArc(l2.PositionAt(1), l3.PositionAt(0), tangent: l2.TangentAt(1));
        var l4 = new Polyline(new Point3D(0.3362, 0.5235, 0), new Point3D(0.375, 0.6427, 0), new Point3D(0.2621, 0.6188, 0));
        var a3 = new SagittaArc(l3.PositionAt(1), l4.PositionAt(0), 0.003);
        var l5 = new Polyline(new Point3D(0.2469, 0.6267, 0), new Point3D(0.225, 0.6781, 0), new Point3D(0.1369, 0.5835, 0));
        var a4 = new ThreePointArc(l4.PositionAt(1), ((l4.PositionAt(1).ToVector() + l5.PositionAt(0).ToVector()) * 0.5 + V(-0.002, -0.002)).ToPoint(), l5.PositionAt(0));
        var l6 = new Polyline(new Point3D(0.1138, 0.5954, 0), new Point3D(0.1562, 0.8146, 0), new Point3D(0.0881, 0.7752, 0));
        var s1 = new Spline([new SplinePoint(l5.PositionAt(1)) { Tangents = [new SplineTangent.Along(l5.TangentAt(1))], Weight = 2 }, new SplinePoint(l6.PositionAt(0)) { Tangents = [new SplineTangent.Along(l6.TangentAt(0))], Weight = 2 }]);
        var l7 = new Line(new Point3D(0.0692, 0.7808, 0), new Point3D(0.0000, 0.9167, 0));
        var a5 = new TangentArc(l6.PositionAt(1), l7.PositionAt(0), tangent: l6.TangentAt(1));
        Shape[] outline = [l1, l2, a1, l3, a2, l4, a3, l5, a4, l6, s1, l7, a5];
        var edges = outline.SelectMany(s => s.Edges()).ToList();
        edges.AddRange(edges.Select(e => e.Mirrored(Frame3D.YZ)).ToList());
        var leaf = global::Kerf.Construction.ShapeFactory.FromWire(Operations.ConnectEdges(edges).Value[0]).Value;
        Check.AlmostEqual(0.2741600685288115, leaf.Area, 5);
    }

    [Fact]
    public void ThreeD()
    {
        // 3D lines with a helix
        var powerup = new Spline([new SplinePoint(new Point3D(0, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(1, 0, 0))], Weight = 0.5 }, new Point3D(50, 0, 50), new SplinePoint(new Point3D(100, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(1, 0, 0))], Weight = 2 }]);
        var corner = new RadiusArc(powerup.PositionAt(1), new Point3D(100, 60, 0), -30);
        var screw = new Helix(75, 150, 15, center: new Point3D(75, 40, 15), direction: new Vector3D(-1, 0, 0));
        // The weights are the lengths build123d gives these tangents: its own depend on how the model is turned (decision 82802)
        var s1 = new Spline([new SplinePoint(corner.PositionAt(1)) { Tangents = [new SplineTangent.Along(corner.TangentAt(1))], Weight = 1.4055638569974525 }, new SplinePoint(screw.PositionAt(0)) { Tangents = [new SplineTangent.Along(screw.TangentAt(0))], Weight = 1.0002902730211014 }]);
        var s2 = new Spline([new SplinePoint(screw.PositionAt(1)) { Tangents = [new SplineTangent.Along(screw.TangentAt(1))], Weight = 1.4713670301211845 }, new Point3D(-100, 30, 10), new SplinePoint(powerup.PositionAt(0)) { Tangents = [new SplineTangent.Along(powerup.TangentAt(0))], Weight = 3.065990522137294 }]);
        var rollerCoaster = Operations.ConnectEdges([powerup, corner, screw, s1, s2]).Value[0];
        // Python's 678.9785865257071 is of the objects built in a BuildLine, and agrees; built directly, Python gave 678.99108, too few Gauss points (decision 1768)
        Check.AlmostEqual(678.9785864926869, rollerCoaster.Length, 5);
    }

    [Fact]
    public void Bezier()
    {
        Point3D[] pts = [new Point3D(0, 0, 0), new Point3D(20, 20, 0), new Point3D(40, 0, 0), new Point3D(0, -40, 0), new Point3D(-60, 0, 0), new Point3D(0, 100, 0), new Point3D(100, 0, 0)];
        double[] wts = [1.0, 1.0, 2.0, 3.0, 4.0, 2.0, 1.0];
        var b1 = new Bezier(pts, weights: wts);
        Check.AlmostEqual(225.98213358906875, b1.Length, 5); // native said 225.98662: too few Gauss points (decision 1768)
        Check.IsShape(b1);
    }

    [Fact]
    public void BSpline()
    {
        Point3D[] controlPoints = [new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)];
        double[] knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        var spline = new BSpline(controlPoints, knots, degree: 2);
        Check.IsShape(spline);
        Assert.Equal(GeometryKind.BSpline, spline.GeometryKind);
        Assert.Single(spline.Edges());
        Check.AlmostEqual(new Point3D(0, 0, 0), spline.StartPoint(), 5);
        Check.AlmostEqual(new Point3D(2, 0, 0), spline.EndPoint(), 5);
        KerfAssert.Throws<ArgumentException>(() => new BSpline(controlPoints, knots: [], degree: 2));
    }

    [Fact]
    public void DoubleTangentArc()
    {
        var l1 = new Line(new Point3D(10, 0, 0), new Point3D(30, 20, 0));
        var l2 = new DoubleTangentArc(new Point3D(0, 5, 0), new Vector3D(1, 0, 0), l1);
        var (_, p1, p2) = l1.DistanceToWithClosestPoints(l2);
        Check.AlmostEqual(p1, p2, 5);
        Check.AlmostEqual(l1.TangentAt(p1), l2.TangentAt(p2), 5);

        var l3 = new Line(new Point3D(10, 0, 0), new Point3D(20, -10, 0));
        var l4 = new DoubleTangentArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), l3);
        (_, p1, p2) = l3.DistanceToWithClosestPoints(l4);
        Check.AlmostEqual(p1, p2, 5);
        Check.AlmostEqual(l3.TangentAt(p1), l4.TangentAt(p2), 5);

        var l5 = new Polyline(new Point3D(20, -10, 0), new Point3D(10, 0, 0), new Point3D(20, 10, 0));
        var l6 = new DoubleTangentArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), l5, keep: Keep.Bottom);
        (_, p1, p2) = l5.DistanceToWithClosestPoints(l6);
        Check.AlmostEqual(p1, p2, 5);
        Check.AlmostEqual(l5.TangentAt(p1), l6.TangentAt(p2) * -1, 5);

        var l9 = new EllipticalCenterArc(new Point3D(15, 0, 0), 10, 5, startAngle: Angle.FromDegrees(90), sweepAngle: Angle.FromDegrees(180));
        KerfAssert.Throws<ArgumentException>(() => new DoubleTangentArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), l9, keep: Keep.Both));
        Assert.Throws<ModelingException>(() => new DoubleTangentArc(new Point3D(0, 0, 0), new Vector3D(0, 0, 1), l9));

        var l11 = new Line(new Point3D(10, 0, 0), new Point3D(20, 0, 0));
        Assert.Throws<ModelingException>(() => new DoubleTangentArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), l11));
    }

    [Fact]
    public void EllipticalStartArc()
    {
        var a = new EllipticalStartArc(new Point3D(1, 1, 0), new Vector3D(0, 1, 0), 3, 1, Angle.FromDegrees(90), majorAxisDirection: new Vector3D(1, 1, 0));
        Check.AlmostEqual(new Point3D(-1.2360679775, -0.7888543819998, 0), a.Edge.ArcCenter!.Value, 5);
        // On BuildLine(Frame3D.XZ)
        Check.AlmostEqual(new Point3D(-1.2360679775, 0, -0.7888543819998), (Frame3D.XZ * a).Edge.ArcCenter!.Value, 5);
        Check.IsShape(a);

        var b = new EllipticalStartArc(new Point3D(0, 1, 0), new Vector3D(-1, 0, 0), 5, 1, Angle.FromDegrees(180), startAngle: Angle.FromDegrees(90));
        Check.AlmostEqual(new Point3D(0, 0, 0), b.Edge.ArcCenter!.Value, 5);
        Check.AlmostEqual(new Point3D(0, -1, 0), b.PositionAt(1), 5);

        var e = KerfAssert.Throws<ArgumentException>(() => new EllipticalStartArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), 5, 3, Angle.FromDegrees(90)));
        Assert.Contains("a start angle or a major axis direction", e.Message);

        var c = new EllipticalStartArc(new Point3D(1, 1, 0), new Vector3D(0, 1, 0), 3, 1, Angle.FromDegrees(-45), startAngle: Angle.FromDegrees(45));
        Assert.True(5 > c.Length);
    }

    [Fact]
    public void EllipticalCenterArc()
    {
        var e1 = new EllipticalCenterArc(new Point3D(0, 0, 0), 10, 5, Angle.FromDegrees(0), sweepAngle: Angle.FromDegrees(180));
        var bbox = e1.Bounds().Value;
        Assert.True(bbox.Minimum.X >= -10);
        Assert.True(bbox.Minimum.Y >= 0);
        Assert.True(bbox.Maximum.X <= 10);
        Assert.True(bbox.Maximum.Y <= 5);
        Check.IsShape(e1);
    }

    [Fact]
    public void EllipticalCenterArcLimits()
    {
        var l1 = new Line(new Point3D(0, 0, 0), new Point3D(0, 2, 0));
        var e1 = new EllipticalCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(0), arcExtent: l1);
        Check.AlmostEqual(new Point3D(0, 1, 0), e1.PositionAt(1), 5);

        var l2 = new Line(new Point3D(0, 0, 0), new Point3D(0, -2, 0));
        var e2 = new EllipticalCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(0), arcExtent: l2);
        Check.AlmostEqual(new Point3D(0, -1, 0), e2.PositionAt(1), 5);

        Assert.Throws<ModelingException>(() => new EllipticalCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(0), arcExtent: new Point3D(0, 5, 0)));
    }

    [Fact]
    public void EllipticalCenterArcLimitFromStart()
    {
        // The arc to a limit begins at the start angle, not at the x radius
        var limit = global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, -2, 0), new Point3D(1, 2, 0)).Value;
        var r200 = 200 * Constants.DegToRad;
        (double StartAngle, Point3D Start, double? EndY)[] cases =
        [
            (0, new Point3D(2, 0, 0), null),
            (90, new Point3D(0, 1, 0), Math.Sqrt(0.75)),
            (200, new Point3D(2 * Math.Cos(r200), Math.Sin(r200), 0), -Math.Sqrt(0.75)),
        ];
        foreach (var (startAngle, start, endY) in cases)
        {
            var arc = new EllipticalCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(startAngle), arcExtent: limit);
            Check.AlmostEqual(start, arc.PositionAt(0), 5);
            Check.AlmostEqual(1, arc.PositionAt(1).X, 5);
            if (endY is { } y)
                Check.AlmostEqual(y, arc.PositionAt(1).Y, 5);
        }

        // y radius larger than x radius, and a moved and rotated ellipse
        var tall = new EllipticalCenterArc(new Point3D(0, 0, 0), 1, 2, Angle.FromDegrees(0), arcExtent: global::Kerf.Construction.ShapeFactory.Line(new Point3D(-5, 1, 0), new Point3D(0, 1, 0)).Value);
        Check.AlmostEqual(new Point3D(1, 0, 0), tall.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(-Math.Sqrt(0.75), 1, 0), tall.PositionAt(1), 5);

        var turned = new EllipticalCenterArc(new Point3D(10, 5, 0), 2, 1, Angle.FromDegrees(45), arcExtent: Axis3D.Through(new Point3D(0, 6, 0), new Vector3D(1, 0, 0)), rotation: Angle.FromDegrees(90));
        Check.AlmostEqual(new Point3D(10 - Math.Sqrt(0.5), 5 + Math.Sqrt(2), 0), turned.PositionAt(0), 5);
        Check.AlmostEqual(6, turned.PositionAt(1).Y, 5);
    }

    [Fact]
    public void ParabolicCenterArc()
    {
        // General conic section equation: (1+K)x^2-2Rx+y^2=0; parabola (K = -1) => -2Rx+y^2=0
        const double C = 1, R = 1 / C, focalLength = R / 2;
        var e1 = new ParabolicCenterArc(new Point3D(0, 0, 0), focalLength, Angle.FromDegrees(0), sweepAngle: Angle.FromDegrees(90), rotation: Angle.FromDegrees(0));
        var bbox = e1.Bounds().Value;
        Assert.True(bbox.Minimum.X >= -10);
        Assert.True(bbox.Minimum.Y >= 0);
        Assert.True(bbox.Maximum.X <= 10);
        Assert.True(bbox.Maximum.Y <= 5);
        Check.IsShape(e1);
    }

    [Fact]
    public void ParabolicCenterArcLimits()
    {
        var l1 = new Line(new Point3D(0, 1, 0), new Point3D(5, 1, 0));
        var e1 = new ParabolicCenterArc(new Point3D(0, 0, 0), 0.5, Angle.FromDegrees(0), arcExtent: l1);
        Check.AlmostEqual(new Point3D(0.5, 1, 0), e1.PositionAt(1), 5);

        var l2 = new Line(new Point3D(1, -2, 0), new Point3D(1, 2, 0));
        var e2 = new ParabolicCenterArc(new Point3D(0, 0, 0), 0.5, Angle.FromDegrees(0), arcExtent: l2);
        Check.AlmostEqual(new Point3D(1, Math.Sqrt(2), 0), e2.PositionAt(1), 5);

        Assert.Throws<ModelingException>(() => new ParabolicCenterArc(new Point3D(0, 0, 0), 0.5, Angle.FromDegrees(0), arcExtent: new Point3D(0, 5, 0)));
    }

    [Fact]
    public void ParabolicCenterArcLimitFromStart()
    {
        // Issue #1432: the arc starts at the start angle whichever way it goes round the parabola, and reaches a limit
        // however far along it is
        Point3D start = new Point3D(Math.PI * Math.PI / 32, Math.PI / 2, 0);
        foreach (var (limitX, endY) in new[] { (2.0, 4.0), (0.2, Math.Sqrt(1.6)), (3.0, Math.Sqrt(24)), (40.0, Math.Sqrt(320)) })
        {
            var limit = global::Kerf.Construction.ShapeFactory.Line(new Point3D(limitX, 0, 0), new Point3D(limitX, 60, 0)).Value;
            var arc = new ParabolicCenterArc(new Point3D(0, 0, 0), 2, Angle.FromDegrees(90), arcExtent: limit);
            Check.AlmostEqual(start, arc.PositionAt(0), 5);
            Check.AlmostEqual(new Point3D(limitX, endY, 0), arc.PositionAt(1), 5);
        }
    }

    [Fact]
    public void ParabolicCenterArcUnboundedLimits()
    {
        Point3D start = new Point3D(Math.PI * Math.PI / 32, Math.PI / 2, 0);
        foreach (var limit in new CurveExtent[] { Axis3D.Through(new Point3D(3, 0, 0), new Vector3D(0, 1, 0)), Frame3D.YZ.Offset(3) })
        {
            var arc = new ParabolicCenterArc(new Point3D(0, 0, 0), 2, Angle.FromDegrees(90), arcExtent: limit);
            Check.AlmostEqual(start, arc.PositionAt(0), 5);
            Check.AlmostEqual(new Point3D(3, Math.Sqrt(24), 0), arc.PositionAt(1), 5);
        }

        var behind = new ParabolicCenterArc(new Point3D(0, 0, 0), 2, Angle.FromDegrees(90), arcExtent: Placement.At(new Point3D(0.5, -2, 0)));
        Check.AlmostEqual(start, behind.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(0.5, -2, 0), behind.PositionAt(1), 5);

        var moved = new ParabolicCenterArc(new Point3D(10, 20, 0), 2, Angle.FromDegrees(90), arcExtent: Axis3D.Through(new Point3D(0, 26, 0), new Vector3D(1, 0, 0)), rotation: Angle.FromDegrees(90));
        Check.AlmostEqual(new Point3D(10 - Math.PI / 2, 20 + Math.PI * Math.PI / 32, 0), moved.PositionAt(0), 5);
        Check.AlmostEqual(26, moved.PositionAt(1).Y, 5);

        Assert.Throws<ModelingException>(() => new ParabolicCenterArc(new Point3D(0, 0, 0), 2, Angle.FromDegrees(90), arcExtent: Axis3D.Through(new Point3D(-1, 0, 0), new Vector3D(0, 1, 0))));
    }

    [Fact]
    public void ParabolicCenterArcArcSize()
    {
        var e1 = new ParabolicCenterArc(new Point3D(0, 0, 0), 0.5, Angle.FromDegrees(0), sweepAngle: Angle.FromDegrees(90));
        Check.AlmostEqual(new Point3D(0, 0, 0), e1.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(1.23370055, 1.57079633, 0), e1.PositionAt(1), 5);

        var e2 = new ParabolicCenterArc(new Point3D(0, 0, 0), 0.5, Angle.FromDegrees(0), sweepAngle: Angle.FromDegrees(-90));
        Check.AlmostEqual(new Point3D(1.23370055, -1.57079633, 0), e2.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), e2.PositionAt(1), 5);
    }

    [Fact]
    public void HyperbolicCenterArc()
    {
        // General conic section equation: (1+K)x^2-2Rx+y^2=0; hyperbola (K < -1)
        const double C = 1, R = 1 / C, K = -2;
        double a = R / (-K - 1), b = R / Math.Sqrt(-K - 1);
        var e1 = new HyperbolicCenterArc(new Point3D(0, 0, 0), b, a, Angle.FromDegrees(0), sweepAngle: Angle.FromDegrees(90), rotation: Angle.FromDegrees(0));
        var bbox = e1.Bounds().Value;
        Assert.True(bbox.Minimum.X >= -10);
        Assert.True(bbox.Minimum.Y >= 0);
        Assert.True(bbox.Maximum.X <= 10);
        Assert.True(bbox.Maximum.Y <= 5);
        Check.IsShape(e1);
    }

    [Fact]
    public void HyperbolicCenterArcLimits()
    {
        var l1 = new Line(new Point3D(0, 1, 0), new Point3D(10, 1, 0));
        var e1 = new HyperbolicCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(0), arcExtent: l1);
        Check.AlmostEqual(new Point3D(Math.Sqrt(8), 1, 0), e1.PositionAt(1), 4);

        var l2 = new Line(new Point3D(3, -2, 0), new Point3D(3, 2, 0));
        var e2 = new HyperbolicCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(0), arcExtent: l2);
        Check.AlmostEqual(new Point3D(3, Math.Sqrt(5) / 2, 0), e2.PositionAt(1), 4);

        Assert.Throws<ModelingException>(() => new HyperbolicCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(0), arcExtent: new Point3D(0, 5, 0)));
    }

    [Fact]
    public void HyperbolicCenterArcLimitFromStart()
    {
        var start = new HyperbolicCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(30), sweepAngle: Angle.FromDegrees(10)).PositionAt(0);
        foreach (var limitY in new[] { 3.0, -3.0, 40.0 })
        {
            var arc = new HyperbolicCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(30), arcExtent: Axis3D.Through(new Point3D(0, limitY, 0), new Vector3D(1, 0, 0)));
            Check.AlmostEqual(start, arc.PositionAt(0), 5);
            Check.AlmostEqual(new Point3D(2 * Math.Sqrt(1 + limitY * limitY), limitY, 0), arc.PositionAt(1), 4);
        }

        // y_radius larger than x_radius: the branch opens along Y
        start = new HyperbolicCenterArc(new Point3D(0, 0, 0), 1, 2, Angle.FromDegrees(100), sweepAngle: Angle.FromDegrees(10)).PositionAt(0);
        foreach (var limitX in new[] { 6.0, -6.0 })
        {
            var arc = new HyperbolicCenterArc(new Point3D(0, 0, 0), 1, 2, Angle.FromDegrees(100), arcExtent: Axis3D.Through(new Point3D(limitX, 0, 0), new Vector3D(0, 1, 0)));
            Check.AlmostEqual(start, arc.PositionAt(0), 5);
            Check.AlmostEqual(new Point3D(limitX, 2 * Math.Sqrt(37), 0), arc.PositionAt(1), 4);
        }

        Assert.Throws<ModelingException>(() => new HyperbolicCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(30), arcExtent: Axis3D.Through(new Point3D(1, 0, 0), new Vector3D(0, 1, 0))));
    }

    [Fact]
    public void HyperbolicCenterArcArcSize()
    {
        var e1 = new HyperbolicCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(0), sweepAngle: Angle.FromDegrees(90));
        Check.AlmostEqual(new Point3D(2, 0, 0), e1.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(5.01835696, 2.3012989, 0), e1.PositionAt(1), 5);

        var e2 = new HyperbolicCenterArc(new Point3D(0, 0, 0), 2, 1, Angle.FromDegrees(0), sweepAngle: Angle.FromDegrees(-90));
        Check.AlmostEqual(new Point3D(5.01835696, -2.3012989, 0), e2.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(2, 0, 0), e2.PositionAt(1), 5);
    }

    [Fact]
    public void FilletPolyline()
    {
        // The objects are on BuildLine(Frame3D.YZ) in Python, which doesn't change their edges
        var p = new FilletPolyline([new Point3D(0, 0, 0), new Point3D(0, 10, 2), new Point3D(0, 10, 10), new Point3D(5, 20, 10)], radius: 2);
        Assert.Equal(5, p.Edges().Count);
        Assert.Equal(2, p.Edges().Where(GeometryKind.Circle).Count);
        Assert.Equal(3, p.Edges().Where(GeometryKind.Line).Count);

        p = new FilletPolyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], radii: [1, 2, 3, 0], close: true);
        Assert.Equal(3, p.Edges().Where(GeometryKind.Circle).Count);
        Assert.Equal(4, p.Edges().Where(GeometryKind.Line).Count);

        KerfAssert.Throws<ArgumentException>(() => new FilletPolyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], radii: [1, 2, 3, 4], close: false));
        KerfAssert.Throws<ArgumentException>(() => new FilletPolyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], radius: -1, close: true));
        KerfAssert.Throws<ArgumentException>(() => new FilletPolyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], radii: [1, 2], close: true));

        p = new FilletPolyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], radii: [1, 2, 3, 4], close: true);
        Assert.Equal(8, p.Edges().Count);
        Assert.Equal(4, p.Edges().Where(GeometryKind.Circle).Count);
        Assert.Equal(4, p.Edges().Where(GeometryKind.Line).Count);

        p = new FilletPolyline([new Point3D(0, 0, 0), new Point3D(0, 0, 10), new Point3D(10, 2, 10), new Point3D(10, 0, 0)], radius: 2, close: true);
        Assert.Equal(8, p.Edges().Count);
        Assert.Equal(4, p.Edges().Where(GeometryKind.Circle).Count);
        Assert.Equal(4, p.Edges().Where(GeometryKind.Line).Count);
        Check.IsShape(p);

        KerfAssert.Throws<ArgumentException>(() => new FilletPolyline([new Point3D(0, 0, 0)], radius: 0.1));
        KerfAssert.Throws<ArgumentException>(() => new FilletPolyline([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0)], radius: -1));

        // Middle corner radius 0: the current fillet is null
        p = new FilletPolyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(20, 10, 0)], radii: [0, 1], close: false);
        Assert.Single(p.Edges().Where(GeometryKind.Circle));

        // The second corner sharp: the next fillet is null
        p = new FilletPolyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], radii: [1, 0], close: false);
        Assert.NotEmpty(p.Edges());

        // A polyline closed by the user
        var l1 = new FilletPolyline([new Point3D(0, 0, 0), new Point3D(2, 6, 0), new Point3D(0, 5, 0), new Point3D(-2, 6, 0), new Point3D(0, 0, 0)], radii: [0, 0.1, 0, 0]);
        Assert.All(l1.Vertices(), v => Assert.Equal(2, l1.Edges().Count(e => e.Vertices().Contains(v, ShapeComparer<Vertex>.Same))));
        Assert.Single(l1.Edges().Where(GeometryKind.Circle));
    }

    [Fact]
    public void IntersectingLine()
    {
        var l1 = new Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0));
        var l2 = new IntersectingLine(new Point3D(5, 10, 0), new Vector3D(0, -1, 0), l1);
        Check.AlmostEqual(10, l2.Length, 5);

        var l3 = new Line(new Point3D(0, 0, 0), new Point3D(10, 10, 0));
        var l4 = new IntersectingLine(new Point3D(0, 10, 0), new Vector3D(1, -1, 0), l3);
        Check.AlmostEqual(new Point3D(5, 5, 0), l4.PositionAt(1), 5);
        Check.IsShape(l4);

        Assert.Throws<ModelingException>(() => new IntersectingLine(new Point3D(0, 10, 0), new Vector3D(1, 1, 0), l3));
    }

    [Fact]
    public void JernArc()
    {
        var j1 = new TangentRadiusArc(new Point3D(1, 0, 0), new Vector3D(0, 1, 0), 1, Angle.FromDegrees(90));
        Check.AlmostEqual(new Point3D(0, 1, 0), j1.PositionAt(1), 5);
        Check.AlmostEqual(1, j1.Radius!.Value);
        Check.AlmostEqual(Math.PI / 2, j1.Length);

        // On BuildLine(Frame3D.XY.offset(1))
        var off1 = new TangentRadiusArc(new Point3D(1, 0, 0), new Vector3D(0, 1, 0), 1, Angle.FromDegrees(90));
        Check.AlmostEqual(new Point3D(0, 1, 1), (Frame3D.XY.Offset(1) * off1).PositionAt(1), 5);
        Check.AlmostEqual(1, off1.Radius!.Value);
        Check.AlmostEqual(Math.PI / 2, off1.Length);

        // On BuildLine(Plane.isometric)
        var iso1 = new TangentRadiusArc(new Point3D(0, 0, 0), new Vector3D(0, 1, 0), 1, Angle.FromDegrees(180));
        Check.AlmostEqual(new Point3D(-Math.Sqrt(2), -Math.Sqrt(2), 0), (Frame3D.Isometric * iso1).PositionAt(1), 5);
        Check.AlmostEqual(1, iso1.Radius!.Value);
        Check.AlmostEqual(Math.PI, iso1.Length);

        // On BuildLine(Frame3D.YZ)
        var jv1 = new TangentRadiusArc(start: new Point3D(5, 4, 0), tangent: new Vector3D(0, 1, 0), radius: 1, sweepAngle: Angle.FromDegrees(90));
        Check.AlmostEqual(new Point3D(4, 5, 0), jv1.PositionAt(1), 5);
        Check.AlmostEqual(new Point3D(0, 4, 5), (Frame3D.YZ * jv1).PositionAt(1), 5);
        Check.AlmostEqual(1, jv1.Radius!.Value);
        Check.AlmostEqual(Math.PI / 2, jv1.Length);

        var full = new TangentRadiusArc(start: new Point3D(0, 0, 0), tangent: new Vector3D(1, 0, 0), radius: 1, sweepAngle: Angle.FromDegrees(360));
        var partial = new TangentRadiusArc(start: new Point3D(0, 0, 0), tangent: new Vector3D(1, 0, 0), radius: 1, sweepAngle: Angle.FromDegrees(300));
        Assert.True(full.IsClosed);
        Assert.False(partial.IsClosed);
        var circleFace = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([full]).Value).Value;
        Check.AlmostEqual(Math.PI, circleFace.Area, 5);
        Check.AlmostEqual(new Point3D(0, 1, 0), circleFace.Center(), 5);
        Check.AlmostEqual(full.SingleVertex().Point, partial.Start, 5);

        var l1 = new TangentRadiusArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), 1, Angle.FromDegrees(90));
        Check.AlmostEqual(new Point3D(1, 1, 0), l1.PositionAt(1), 5);
        Check.IsShape(l1);

        var vertical = new TangentRadiusArc(new Point3D(0, 0, 0), new Vector3D(0, 0, 1), 1, Angle.FromDegrees(90));
        Check.AlmostEqual(new Vector3D(0, 0, 1), vertical.TangentAt(0), 5);
        Check.AlmostEqual(1, vertical.Radius!.Value, 5);

        var diagonal = new TangentRadiusArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 1), 1, Angle.FromDegrees(90));
        Check.AlmostEqual(V(1, 0, 1).Normalized(), diagonal.TangentAt(0), 5);
        Check.AlmostEqual(1, diagonal.Radius!.Value, 5);

        var verticalFull = new TangentRadiusArc(new Point3D(0, 0, 0), new Vector3D(0, 0, 1), 1, Angle.FromDegrees(360));
        Assert.True(verticalFull.IsClosed);
        Check.AlmostEqual(1, verticalFull.Radius!.Value, 5);
    }

    [Fact]
    public void JernArcLimits()
    {
        var l1 = new Line(new Point3D(1, 0, 0), new Point3D(2, 1, 0));
        var j1 = new TangentRadiusArc(new Point3D(1, 0, 0), new Vector3D(0, 1, 0), 1, l1);
        Check.AlmostEqual(new Point3D(2, 1, 0), j1.PositionAt(1), 5);

        var l2 = new Line(new Point3D(1, 0, 0), new Point3D(0, 1, 0));
        var j2 = new TangentRadiusArc(new Point3D(1, 0, 0), new Vector3D(0, 1, 0), 1, l2);
        Check.AlmostEqual(new Point3D(0, 1, 0), j2.PositionAt(1), 5);

        Assert.Throws<ModelingException>(() => new TangentRadiusArc(new Point3D(1, 0, 0), new Vector3D(0, 1, 0), 1, (CurveExtent)new Point3D(5, 0, 0)));
    }

    [Fact]
    public void PolarLine()
    {
        // 2D and 3D polar lines
        var a1 = new PolarLine(new Point3D(0, 0, 0), Math.Sqrt(2), Angle.FromDegrees(45));
        var d1 = new PolarLine(new Point3D(0, 0, 0), Math.Sqrt(2), direction: new Vector3D(1, 1, 0));
        Check.AlmostEqual(new Point3D(1, 1, 0), a1.PositionAt(1), 5);
        Check.AlmostEqual(a1.PositionAt(1), d1.PositionAt(1), 5);
        Check.IsShape(a1);
        Check.IsShape(d1);

        var a2 = new PolarLine(new Point3D(0, 0, 0), 1, Angle.FromDegrees(30));
        var d2 = new PolarLine(new Point3D(0, 0, 0), 1, direction: new Vector3D(Math.Sqrt(3), 1, 0));
        Check.AlmostEqual(new Point3D(Math.Sqrt(3) / 2, 0.5, 0), a2.PositionAt(1), 5);
        Check.AlmostEqual(a2.PositionAt(1), d2.PositionAt(1), 5);

        var a3 = new PolarLine(new Point3D(0, 0, 0), 1, Angle.FromDegrees(150));
        var d3 = new PolarLine(new Point3D(0, 0, 0), 1, direction: new Vector3D(-Math.Sqrt(3), 1, 0));
        Check.AlmostEqual(new Point3D(-Math.Sqrt(3) / 2, 0.5, 0), a3.PositionAt(1), 5);
        Check.AlmostEqual(a3.PositionAt(1), d3.PositionAt(1), 5);

        var a4 = new PolarLine(new Point3D(0, 0, 0), 1, angle: Angle.FromDegrees(30), lengthMode: LengthMode.Horizontal);
        var d4 = new PolarLine(new Point3D(0, 0, 0), 1, direction: new Vector3D(Math.Sqrt(3), 1, 0), lengthMode: LengthMode.Horizontal);
        Check.AlmostEqual(new Point3D(1, 1 / Math.Sqrt(3), 0), a4.PositionAt(1), 5);
        Check.AlmostEqual(a4.PositionAt(1), d4.PositionAt(1), 5);

        // On BuildLine(Frame3D.XZ)
        var a5 = new PolarLine(new Point3D(0, 0, 0), 1, angle: Angle.FromDegrees(30), lengthMode: LengthMode.Vertical);
        var d5 = new PolarLine(new Point3D(0, 0, 0), 1, direction: new Vector3D(Math.Sqrt(3), 1, 0), lengthMode: LengthMode.Vertical);
        Check.AlmostEqual(new Point3D(Math.Sqrt(3), 1, 0), a5.PositionAt(1), 5);
        Check.AlmostEqual(a5.PositionAt(1), d5.PositionAt(1), 5);
        Check.AlmostEqual(new Point3D(Math.Sqrt(3), 0, 1), (Frame3D.XZ * a5).PositionAt(1), 5);

        KerfAssert.Throws<ArgumentException>(() => new PolarLine(new Point3D(0, 0, 0), 1));
    }

    [Fact]
    public void PolarLineLimits()
    {
        Sketch Rect() => new Rectangle(1, 1, align: new Alignment(Align.Maximum, Align.Minimum));
        CurveExtent[] limits =
        [
            new Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)),
            new CenterArc(new Point3D(0, 0, 0), 1, Angle.FromDegrees(45), Angle.FromDegrees(90)),
            Rect().Rotated(Axis3D.ZAxis, Angle.FromDegrees(-45)).SingleWire(),
            Rect().Rotated(Axis3D.ZAxis, Angle.FromDegrees(-45)),
            new Curve(Rect().Rotated(Axis3D.ZAxis, Angle.FromDegrees(-45)).Edges()),
            new Box(1, 1, 1, align: new Alignment(Align.Maximum, Align.Minimum, Align.Center)).Rotated(Axis3D.ZAxis, Angle.FromDegrees(-45)),
            Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(1, 1, 0)),
            Placement.At(new Point3D(Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0), Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(1)),
            Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 1, 0), new Vector3D(-1, 1, 0)),
            new Vector3D(1, 0, 0).Rotated(Axis3D.ZAxis, Angle.FromDegrees(45)).ToPoint(),
            new Point3D(Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0),
        ];
        foreach (var limit in limits)
        {
            var polarLine = new PolarLine(new Point3D(Math.Sqrt(2), 0, 0), lengthExtent: limit, angle: Angle.FromDegrees(135));
            Check.AlmostEqual(1, polarLine.Length, 5);
        }

        Assert.Throws<ModelingException>(() => new PolarLine(new Point3D(Math.Sqrt(2), 0, 0), lengthExtent: new Point3D(0, 2, 0), angle: Angle.FromDegrees(135)));
        Assert.Throws<ModelingException>(() => new PolarLine(new Point3D(Math.Sqrt(2), 0, 0), lengthExtent: new Line(new Point3D(3, 0, 0), new Point3D(3, 1, 0)), angle: Angle.FromDegrees(135)));
        // The "behind" case
        Assert.Throws<ModelingException>(() => new PolarLine(new Point3D(1, 0, 0), lengthExtent: Frame3D.YZ, angle: Angle.FromDegrees(45)));
    }

    [Fact]
    public void Spline()
    {
        // A spline with no tangents
        var s1 = new Spline(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0));
        Check.AlmostEqual(new Point3D(2, 0, 0), s1.PositionAt(1), 5);
        Check.IsShape(s1);
    }

    [Fact]
    public void RadiusArc()
    {
        var c = new Circle(10);
        var e = c.Edges()[0];
        var r = e.Radius!.Value;
        var (p1, p2) = (e.PositionAt(0.3), e.PositionAt(0.9));

        var arc1 = new RadiusArc(p1, p2, r);
        Check.AlmostEqual(2 * r * Math.PI * 0.4, arc1.Length, 6);
        Check.AlmostEqual(c.Bounds().Value.Maximum.X, arc1.Bounds().Value.Maximum.X);

        var arc2 = new RadiusArc(p1, p2, r, shortSagitta: false);
        Check.AlmostEqual(2 * r * Math.PI * 0.6, arc2.Length, 6);
        Check.AlmostEqual(c.Bounds().Value.Minimum.X, arc2.Bounds().Value.Minimum.X);

        var arc3 = new RadiusArc(p1, p2, -r);
        Check.AlmostEqual(2 * r * Math.PI * 0.4, arc3.Length, 6);
        Assert.True(arc3.Bounds().Value.Minimum.X > c.Bounds().Value.Minimum.X);
        Assert.True(arc3.Bounds().Value.Minimum.X < c.Bounds().Value.Maximum.X);

        var arc4 = new RadiusArc(p1, p2, -r, shortSagitta: false);
        Check.AlmostEqual(2 * r * Math.PI * 0.6, arc4.Length, 6);
        Assert.True(arc4.Bounds().Value.Maximum.X > c.Bounds().Value.Maximum.X);

        Check.IsShape(arc1);
    }

    [Fact]
    public void SagittaArc()
    {
        var l1 = new SagittaArc(new Point3D(0, 0, 0), new Point3D(1, 0, 0), 0.1);
        Check.AlmostEqual(0.1, l1.PositionAt(0.5).Y, 5);
        Check.IsShape(l1);
    }

    [Fact]
    public void CenterArc()
    {
        // Center arc as arc and circle
        var arc = new CenterArc(new Point3D(0, 0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(180));
        Check.AlmostEqual(new Point3D(-10, 0, 0), arc.PositionAt(1), 5);
        arc = new CenterArc(new Point3D(0, 0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360));
        Check.AlmostEqual(arc.PositionAt(0), arc.PositionAt(1), 5);
        // On BuildLine(Frame3D.XZ)
        Assert.True(global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([Frame3D.XZ * arc]).Value).Value.IsCoplanar(Frame3D.XZ));

        arc = new CenterArc(new Point3D(-100, 0, 0), 100, Angle.FromDegrees(-45), Angle.FromDegrees(90));
        Check.AlmostEqual(new Point3D(0, 0, 0), (Frame3D.XZ * arc).PositionAt(0.5), 5);

        arc = new CenterArc(new Point3D(-100, 0, 0), 100, Angle.FromDegrees(0), Angle.FromDegrees(360));
        Assert.True(global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([arc]).Value).Value.IsCoplanar(Frame3D.XY));
        Check.AlmostEqual(new Point3D(0, 100, 0), arc.Bounds().Value.Maximum, 5);
        Check.IsShape(arc);
    }

    [Fact]
    public void CenterArcLimits()
    {
        var l1 = new Line(new Point3D(1, 0, 0), new Point3D(2, 1, 0));
        var c1 = new CenterArc(new Point3D(1, 0, 0), 1, Angle.FromDegrees(0), l1);
        Check.AlmostEqual(Math.PI / 4, c1.Length, 5);
        Check.AlmostEqual(new Vector3D(0, 1, 0), c1.TangentAt(0), 5);

        var l2 = new Line(new Point3D(1, 0, 0), new Point3D(2, -1, 0));
        var c2 = new CenterArc(new Point3D(1, 0, 0), 1, Angle.FromDegrees(0), l2);
        Check.AlmostEqual(Math.PI / 4, c2.Length, 5);
        Check.AlmostEqual(new Vector3D(0, -1, 0), c2.TangentAt(0), 5);

        Assert.Throws<ModelingException>(() => new CenterArc(new Point3D(1, 0, 0), 1, Angle.FromDegrees(0), (CurveExtent)new Point3D(5, 0, 0)));
    }

    [Fact]
    public void Polyline()
    {
        // Edge generation and close
        var p1 = new Polyline([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0), new Point3D(0, 1, 0)], close: true);
        var edges = p1.Edges();
        Check.AlmostEqual(0, (edges[0].PositionAt(0) - edges[^1].PositionAt(1)).Magnitude, 5);
        Assert.Equal(4, edges.Count);
        Check.AlmostEqual(4, p1.Length);
        Check.IsShape(p1);
    }

    [Fact]
    public void LineWithList()
    {
        var l = new Line([new Point3D(0, 0, 0), new Point3D(10, 0, 0)]);
        Check.AlmostEqual(10, l.Length, 5);
    }

    [Fact]
    public void ErrorConditions()
    {
        KerfAssert.Throws<ArgumentException>(() => new Line([new Point3D(0, 0, 0)]));   // two points needed
        KerfAssert.Throws<ArgumentException>(() => new Polyline(new Point3D(0, 0, 0)));   // two points needed
        Assert.Throws<ModelingException>(() => new RadiusArc(new Point3D(0, 0, 0), new Point3D(1, 0, 0), 0.1));   // radius too small
        KerfAssert.Throws<ArgumentException>(() => new TangentArc([new Point3D(0, 0, 0)], tangent: new Vector3D(1, 1, 0)));   // two points needed
        KerfAssert.Throws<ArgumentException>(() => new ThreePointArc([new Point3D(0, 0, 0), new Point3D(1, 1, 0)]));   // three points needed
    }

    // ---- test_algebra.py ----

    [Fact]
    public void AlgebraLine()
    {
        var e = new Line(new Point3D(1, 2, 0), new Point3D(4, 4, 0));
        Check.IsShape(e);
        Check.TupleAlmostEqual([2.5, 3.0, 0.0], Check.Of(e.Center()), 6);
        Check.TupleAlmostEqual([1.0, 2.0, 0.0], Check.Of(e.PositionAt(0)), 6);
        Check.TupleAlmostEqual([4.0, 4.0, 0.0], Check.Of(e.PositionAt(1)), 6);
    }

    [Fact]
    public void CurvePlusContinuous()
    {
        var l1 = new Polyline(new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0));
        var l2 = new Line(new Point3D(1, 1, 0), new Point3D(0, 0, 0));
        var l = l1 + l2;
        var wire = Check.Is<Wire>(l);
        Assert.True(wire.IsClosed);
        Check.TupleAlmostEqual([0.6464466094067263, 0.35355339059327373, 0.0], Check.Of(l.Center(CenterOf.Mass)!.Value), 6);
    }

    [Fact]
    public void CurveMinus()
    {
        var l1 = new Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0));
        var l2 = new Line(new Point3D(0.25, 0.25, 0), new Point3D(0.75, 0.75, 0));
        var l = l1 - l2;
        var vertices = l.Vertices().OrderBy(Axis3D.XAxis);
        Assert.Equal(4, vertices.Count);
        Check.TupleAlmostEqual([0.0, 0.0, 0.0], Check.Of(vertices[0].Point), 6);
        Check.TupleAlmostEqual([0.25, 0.25, 0.0], Check.Of(vertices[1].Point), 6);
        Check.TupleAlmostEqual([0.75, 0.75, 0.0], Check.Of(vertices[2].Point), 6);
        Check.TupleAlmostEqual([1.0, 1.0, 0.0], Check.Of(vertices[3].Point), 6);
    }

    [Fact]
    public void CurveAnd()
    {
        var l1 = new Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0));
        var l2 = new Line(new Point3D(0.25, 0.25, 0), new Point3D(0.75, 0.75, 0));
        var l = l1 & l2;
        var vertices = l.Vertices().OrderBy(Axis3D.XAxis);
        Assert.Equal(2, vertices.Count);
        Check.TupleAlmostEqual(Check.Of(l2.PositionAt(0)), Check.Of(vertices[0].Point), 6);
        Check.TupleAlmostEqual(Check.Of(l2.PositionAt(1)), Check.Of(vertices[1].Point), 6);
    }

    [Fact]
    public void CurveOperators()
    {
        var l1 = new CenterArc(new Point3D(0, 0, 0), 1, Angle.FromDegrees(0), Angle.FromDegrees(180));
        var l2 = new CenterArc(new Point3D(2, 0, 0), 1, Angle.FromDegrees(0), Angle.FromDegrees(-180));
        var l = (new Curve() + new Shape[] { l1, l2 }).SingleWire();   // joined into a wire
        Check.TupleAlmostEqual([2.0, -1.0, 0.0], Check.Of(l.PositionAt(0.25)), 6);
        Check.TupleAlmostEqual([-1.0, 0.0, 0.0], Check.Of(l.TangentAt(0.25)), 6);
        Check.TupleAlmostEqual(Check.Of(l.PositionAt(0.25)), Check.Of((l.PlacementAt(0.25)).Origin), 6);
        Check.TupleAlmostEqual([0.0, -90.0, 90.0], Check.Of((l.PlacementAt(0.25)).Orientation), 6);
    }

    [Fact]
    public void OneDTwoDMinus()
    {
        var line = new Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0));
        var rectangle = new Rectangle(1, 1);
        var vertices = (line - rectangle).Vertices();
        Assert.Equal(2, vertices.Count);
        Check.TupleAlmostEqual([0.5, 0.5, 0.0], Check.Of(vertices[0].Point), 6);
        Check.TupleAlmostEqual([1.0, 1.0, 0.0], Check.Of(vertices[1].Point), 6);
        KerfAssert.Throws<ArgumentException>(() => rectangle - line);
    }
}
