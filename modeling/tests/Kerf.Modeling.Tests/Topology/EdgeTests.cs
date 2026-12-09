// Ported from build123d tests/test_direct_api/test_edge.py.
// Omitted:
// - TestEdge.test_trim_invalid_parameter, test_init: run-time argument-type checks the compiler rules out.
// - TestEdge.test_make_spline_failure, test_make_spline_approx_failure: patch OCCT classes with mocks.
// - TestEdgeParamAt.test_param_at_point_fallback_returns_native_parameter_in_both_modes,
//   test_param_at_point_search_fallback, test_param_at_point_not_found: patch OCCT classes with mocks.
using Kerf.Construction;
using static Kerf.Modeling.Operations;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class EdgeTests
{
    [Fact]
    public void Close()
    {
        Check.AlmostEqual(Math.PI + 2, Edge.MakeCircle(1, endAngle: Angle.FromDegrees(180)).Close().Length, 5);
        Check.AlmostEqual(2 * Math.PI, ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.Close().Length, 5);
    }

    [Fact]
    public void MakeHalfCircle()
    {
        var halfCircle = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        Check.AlmostEqual(new Point3D(1, 0, 0), halfCircle.StartPoint(), 3);
        Check.AlmostEqual(new Point3D(-1, 0, 0), halfCircle.EndPoint(), 3);
    }

    [Fact]
    public void MakeHalfCircle2()
    {
        var halfCircle = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(270), Angle.FromDegrees(90)).Value).Value;
        Check.AlmostEqual(new Point3D(0, -1, 0), halfCircle.StartPoint(), 3);
        Check.AlmostEqual(new Point3D(0, 1, 0), halfCircle.EndPoint(), 3);
    }

    [Fact]
    public void MakeClockwiseHalfCircle()
    {
        var halfCircle = Edge.MakeCircle(1, startAngle: Angle.FromDegrees(180), endAngle: Angle.FromDegrees(0), angularDirection: AngularDirection.Clockwise);
        Check.AlmostEqual(new Point3D(1, 0, 0), halfCircle.EndPoint(), 3);
        Check.AlmostEqual(new Point3D(-1, 0, 0), halfCircle.StartPoint(), 3);
    }

    [Fact]
    public void MakeClockwiseHalfCircle2()
    {
        var halfCircle = Edge.MakeCircle(1, startAngle: Angle.FromDegrees(90), endAngle: Angle.FromDegrees(-90), angularDirection: AngularDirection.Clockwise);
        Check.AlmostEqual(new Point3D(0, 1, 0), halfCircle.StartPoint(), 3);
        Check.AlmostEqual(new Point3D(0, -1, 0), halfCircle.EndPoint(), 3);
    }

    [Fact]
    public void ArcCenter()
    {
        Check.AlmostEqual(new Point3D(0, 0, 0), ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 2, 1))).Value.ArcCenter!.Value, 5);
        Assert.Null(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 1)).Value.ArcCenter);
    }

    [Fact]
    public void SplineWithParameters()
    {
        var spline = Edge.MakeSpline([new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)], parameters: [0.0, 0.4, 1.0]);
        Check.AlmostEqual(new Point3D(2, 0, 0), spline.EndPoint(), 5);
        Assert.Throws<ArgumentException>(() => Edge.MakeSpline([new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)], parameters: [0.0, 1.0]));
        Assert.Throws<ArgumentException>(() => new Spline([new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)], [new Vector3D(1, 1, 0)]).Edge);
    }

    [Fact]
    public void SplineApprox()
    {
        var spline = Edge.MakeSplineApprox([new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 1, 0), new Point3D(3, 0, 0)]);
        Check.AlmostEqual(new Point3D(3, 0, 0), spline.EndPoint(), 5);
        spline = Edge.MakeSplineApprox([new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 1, 0), new Point3D(3, 0, 0)], smoothing: (1.0, 5.0, 10.0));
        Check.AlmostEqual(new Point3D(3, 0, 0), spline.EndPoint(), 5);

        // smoothing needs degree 6 for C2; a lower max_deg is raised to suit rather than failing the approximation
        spline = Edge.MakeSplineApprox([.. Enumerable.Range(0, 8).Select(i => new Point3D(i, i % 3 * 1.5, 0))],
                                       smoothing: (1.0, 1.0, 1.0), maxDegree: 3);
        Check.AlmostEqual(new Point3D(7, 1.5, 0), spline.EndPoint(), 5);
    }

    [Fact]
    public void MakeBSpline()
    {
        Point3D[] controlPoints = [new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)];
        double[] knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];

        var spline = new BSpline(controlPoints, knots, degree: 2).Edge;
        var weightedSpline = new BSpline(controlPoints, knots, degree: 2, weights: [1.0, 2.0, 1.0]).Edge;

        foreach (var edge in new[] { spline, weightedSpline })
        {
            Assert.Equal(GeometryKind.BSpline, edge.GeomType);
            Check.AlmostEqual(new Point3D(0, 0, 0), edge.StartPoint(), 5);
            Check.AlmostEqual(new Point3D(2, 0, 0), edge.EndPoint(), 5);
        }

        Assert.True(weightedSpline.PositionAt(0.5).Y > spline.PositionAt(0.5).Y);
    }

    [Fact]
    public void DistributeLocations()
    {
        var line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value;
        var locs = line.DistributePlacements(3);
        double[] xs = [0, 5, 10];
        for (int i = 0; i < xs.Length; i++)
            Check.AlmostEqual(new Point3D(xs[i], 0, 0), locs[i].Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 90, 180), locs[0].Orientation, 5);

        locs = line.DistributePlacements(3, positionsOnly: true);
        for (int i = 0; i < xs.Length; i++)
            Check.AlmostEqual(new Point3D(xs[i], 0, 0), locs[i].Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 0), locs[0].Orientation, 5);
    }

    [Fact]
    public void ToWire()
    {
        var edge = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value;
        foreach (var end in new[] { 0, 1 })
            Check.AlmostEqual(edge.PositionAt(end), ShapeFactory.FromEdgesInAnyOrder([edge]).Value.PositionAt(end), 5);
    }

    [Fact]
    public void ArcCenter2()
    {
        Edge[] edges =
        [
            Edge.MakeCircle(1, plane: Frame3D.At(new Point3D(1, 2, 3)), endAngle: Angle.FromDegrees(30)),
            Edge.MakeEllipse(1, 0.5, plane: Frame3D.At(new Point3D(1, 2, 3)), endAngle: Angle.FromDegrees(30)),
        ];
        foreach (var edge in edges)
            Check.AlmostEqual(new Point3D(1, 2, 3), edge.ArcCenter!.Value, 5);
        Assert.Null(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value.ArcCenter);
    }

    [Fact]
    public void FindIntersectionPoints()
    {
        var circle = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value;
        var line = ShapeFactory.Line(new Point3D(0, -2, 0), new Point3D(0, 2, 0)).Value;
        var crosses = circle.FindIntersectionPoints(line);
        Point3D[] targets = [new Point3D(0, 1, 0), new Point3D(0, -1, 0)];
        foreach (var (target, actual) in targets.Zip(crosses))
            Check.AlmostEqual(target, actual.Point, 5);

        Assert.Throws<ArgumentException>(() => circle.FindIntersectionPoints(ShapeFactory.Line(new Point3D(0, 0, -1), new Point3D(0, 0, 1)).Value));
        Assert.Throws<ArgumentException>(() => circle.FindIntersectionPoints(ShapeFactory.Line(new Point3D(0, 0, -1), new Point3D(0, 0, 1)).Value));

        var selfIntersect = new Spline([new Point3D(-3, 2, 0), new Point3D(3, -2, 0), new Point3D(4, 0, 0), new Point3D(3, 2, 0), new Point3D(-3, -2, 0)]).Edge;
        Check.AlmostEqual(new Point3D(-2.6861636507066047, 0, 0), selfIntersect.FindIntersectionPoints()[0].Point, 5);
        line = ShapeFactory.Line(new Point3D(1, -2, 0), new Point3D(1, 2, 0)).Value;
        var axisCrosses = line.FindIntersectionPoints(Axis3D.XAxis);
        Check.AlmostEqual(new Point3D(1, 0, 0), axisCrosses[0].Point, 5);


        circle = default(Edge);
        Assert.Throws<InvalidOperationException>(() => circle.FindIntersectionPoints(line));
    }

    [Fact]
    public void Trim()
    {
        var line = ShapeFactory.Line(new Point3D(-2, 0, 0), new Point3D(2, 0, 0)).Value;
        Check.AlmostEqual(new Point3D(-1, 0, 0), line.Trim(0.25, 0.75).PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(1, 0, 0), line.Trim(0.25, 0.75).PositionAt(1), 5);

        var l1 = CurveObjects.CenterArc(new Point3D(0, 0, 0), 1, 0, 180);
        var l2 = l1.Trim(0, l1.PositionAt(0.5));
        Check.AlmostEqual(new Point3D(1, 0, 0), l2.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(0, 1, 0), l2.PositionAt(1), 5);

        var l3 = l1.Trim(new Point3D(1, 0, 0), new Point3D(0, 1, 0));
        Check.AlmostEqual(new Point3D(1, 0, 0), l3.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(0, 1, 0), l3.PositionAt(1), 5);

        var l4 = l1.Trim(0.5, new Point3D(-1, 0, 0));
        Check.AlmostEqual(new Point3D(0, 1, 0), l4.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(-1, 0, 0), l4.PositionAt(1), 5);

        var l5 = l1.Trim(0.5, ShapeFactory.VertexAt(new Point3D(-1, 0, 0)));
        Check.AlmostEqual(new Point3D(0, 1, 0), l5.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(-1, 0, 0), l5.PositionAt(1), 5);

        var spline = new Spline([new Point3D(0, 0, 0), new Point3D(10, 8, 0), new Point3D(20, 0, 0), new Point3D(30, -4, 0)]).Edge;
        var l7 = spline.Trim(0, new Point3D(20, 0, 0));
        Check.AlmostEqual(new Point3D(20, 0, 0), l7.PositionAt(1), 6);

        line = default(Edge);
        Assert.Throws<InvalidOperationException>(() => line.Trim(0.1, 0.9));
    }

    [Fact]
    public void TrimToLength()
    {
        var e1 = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 10, 0)).Value;
        var e1Trim = e1.TrimToLength(0.0, 10);
        Check.AlmostEqual(10, e1Trim.Length, 5);

        var e2 = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        var e2Trim = e2.TrimToLength(0.5, 1);
        Check.AlmostEqual(1, e2Trim.Length, 5);
        Check.AlmostEqual(new Vector3D(10, 0, 0).Rotated(Axis3D.ZAxis, Angle.FromDegrees(45)), e2Trim.PositionAt(0).ToVector(), 5);

        var e3 = new Spline([new Point3D(0, 10, 0), new Point3D(-4, 5, 2), new Point3D(0, 0, 0)], [new Vector3D(-1, 0, 0), new Vector3D(1, 0, 0)]).Edge;
        var e3Trim = e3.TrimToLength(0, 7);
        Check.AlmostEqual(7, e3Trim.Length, 5);

        var a4 = Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(1, 1, 1));
        var e4Trim = ShapeFactory.FromCurve(new LineCurve3D(a4.Origin, a4.Direction)).Value.TrimToLength(0.5, 2);
        Check.AlmostEqual(2, e4Trim.Length, 5);

        var e5 = e1.TrimToLength(new Point3D(5, 5, 0), 1);
        Check.AlmostEqual(new Point3D(5, 5, 0), e5.PositionAt(0), 5);
        Check.AlmostEqual(1, e5.Length, 5);

        e1 = default(Edge);
        Assert.Throws<InvalidOperationException>(() => e1.TrimToLength(0.1, 2));
    }

    /// <summary>
    /// A length past what the edge has beyond the start is refused, naming both lengths (decision 2970): a spline gave
    /// its whole rest, shorter than asked, without a word, and a line or arc ran on past the edge. Up to the end, and back
    /// to the start with a negative length, it trims as before; a closed periodic edge may wrap round its seam, up to its
    /// whole length.
    /// </summary>
    [Fact]
    public void TrimToLengthPastTheEndIsRefused()
    {
        var spline = new Spline([new Point3D(0, 10, 0), new Point3D(-4, 5, 2), new Point3D(0, 0, 0)], [new Vector3D(-1, 0, 0), new Vector3D(1, 0, 0)]).Edge;
        var line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value;
        var arc = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        foreach (var edge in new[] { spline, line, arc, line.Reversed(), arc.Reversed() })
        {
            double length = edge.Length;
            // Up to the end, within its tolerance, and back to the start
            Check.AlmostEqual(0.5 * length, edge.TrimToLength(0.5, 0.5 * length).Length, 5);
            Check.AlmostEqual(0.5 * length, edge.TrimToLength(0.5, 0.5 * length + 1e-7).Length, 5);
            Check.AlmostEqual(0.25 * length, edge.TrimToLength(0.25, -0.25 * length).Length, 5);
            foreach (var (start, asked) in new[] { (0.5, 0.6 * length), (0.0, 2 * length), (0.25, -0.3 * length) })
            {
                var e = Assert.Throws<ModelingException>(() => edge.TrimToLength(start, asked));
                Assert.Equal("measurement.length-past-end", e.Error.Code.Value);
                Assert.Contains(length.ToString("G9", System.Globalization.CultureInfo.InvariantCulture), e.Error.Message);
                Assert.Contains(Math.Abs(asked).ToString("G9", System.Globalization.CultureInfo.InvariantCulture), e.Error.Message);
            }
        }

        // A whole circle wraps round its seam, up to its whole length, and no further
        var circle = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value;
        var wrapped = circle.TrimToLength(0.75, 0.5 * circle.Length);
        Check.AlmostEqual(0.5 * circle.Length, wrapped.Length, 5);
        Check.AlmostEqual(circle.PositionAt(0.75), wrapped.PositionAt(0), 5);
        Check.AlmostEqual(circle.PositionAt(0.25), wrapped.PositionAt(1), 5);
        Assert.Throws<ModelingException>(() => circle.TrimToLength(0.75, 1.5 * circle.Length));
    }

    [Fact]
    public void TrimToLengthReversedEdge()
    {
        // A reversed edge is trimmed from its own start, in its own direction
        var line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value.Reversed();
        foreach (var start in new CurvePosition[] { 0.2, line.PositionAt(0.2) })
        {
            var trimmed = line.TrimToLength(start, 3);
            Check.AlmostEqual(3, trimmed.Length, 5);
            Check.AlmostEqual(new Point3D(8, 0, 0), trimmed.PositionAt(0), 5);
            Check.AlmostEqual(new Point3D(5, 0, 0), trimmed.PositionAt(1), 5);
            Check.AlmostEqual(new Vector3D(-1, 0, 0), trimmed.TangentAt(0), 5);
        }

        var arc = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value.Reversed();
        var trimmedArc = arc.TrimToLength(0.25, 5);
        Check.AlmostEqual(5, trimmedArc.Length, 5);
        Check.AlmostEqual(arc.PositionAt(0.25), trimmedArc.PositionAt(0), 5);
        Check.AlmostEqual(arc.TangentAt(0.25), trimmedArc.TangentAt(0), 5);
    }

    [Fact]
    public void TrimToOther()
    {
        // Trimming open and closed edges to all other objects
        Edge[] baseEdges =
        [
            CurveObjects.CenterArc(new Point3D(0, 0, 0), 1, 0, 180),
            CurveObjects.CenterArc(new Point3D(0, 0, 0), 1, 0, 360),
        ];
        // Rectangle(1, 1, align=(Align.MAX, Align.MIN)) and Box(1, 1, 1, align=(Align.MAX, Align.MIN, Align.CENTER))
        Face Rect() => ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(-0.5, 0.5, 0))))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        CurveExtent[] others =
        [
            ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value,
            CurveObjects.CenterArc(new Point3D(0, 0, 0), 1, 45, 90),
            Rect().Rotated(Axis3D.ZAxis, Angle.FromDegrees(-45)).SingleWire(),
            Rect().Rotated(Axis3D.ZAxis, Angle.FromDegrees(-45)),
            new Curve(Rect().Rotated(Axis3D.ZAxis, Angle.FromDegrees(-45)).Edges()),
            Primitives.Box(1, 1, 1, Frame3D.At(new Point3D(-1, 0, -0.5))).Value.Shape.Rotated(Axis3D.ZAxis, Angle.FromDegrees(-45)),
            Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(1, 1, 0)),
            Placement.At(new Point3D(Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0), Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(1)),
            Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 1, 0), new Vector3D(-1, 1, 0)),
            new Vector3D(1, 0, 0).Rotated(Axis3D.ZAxis, Angle.FromDegrees(45)).ToPoint(),
            new Point3D(Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0),
            new Point3D(0, 2, 0),
        ];
        foreach (var baseEdge in baseEdges)
            for (int i = 0; i < others.Length; i++)
            {
                var result = baseEdge.TrimToOther(others[i]);
                if (i == others.Length - 1)
                    Assert.True(result.IsEmpty);   // they don't intersect
                else
                    Check.AlmostEqual(Math.PI / 4, result.Length, 5);
            }
    }

    [Fact]
    public void Bezier()
    {
        Assert.Throws<ArgumentException>(() => new global::Kerf.Modeling.Bezier(new Point3D(1, 1, 0)).Edge);
        var cntlPnts = Enumerable.Repeat(new Point3D(1, 2, 3), 30).ToArray();
        Assert.Throws<ArgumentException>(() => new global::Kerf.Modeling.Bezier(cntlPnts).Edge);
        Assert.Throws<ArgumentException>(() => new global::Kerf.Modeling.Bezier([new Point3D(0, 0, 0), new Point3D(1, 1, 1)], weights: [1.0]).Edge);

        var bezier = new global::Kerf.Modeling.Bezier(new Point3D(0, 0, 0), new Point3D(0, 1, 0), new Point3D(1, 1, 0), new Point3D(1, 0, 0)).Edge;
        var bbox = bezier.Bounds().Value;
        Check.AlmostEqual(new Point3D(0, 0, 0), bbox.Minimum, 5);
        Check.AlmostEqual(new Point3D(1, 0.75, 0), bbox.Maximum, 5);
    }

    [Fact]
    public void MidWay()
    {
        var mid = Edge.MakeMidWay(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 1, 0)).Value, ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value, 0.25);
        Check.AlmostEqual(new Point3D(0.25, 0, 0), mid.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(0.25, 1, 0), mid.PositionAt(1), 5);
    }

    [Fact]
    public void MidWayReversedEdges()
    {
        // Issue #1038: the ends are paired by the way each edge runs, whether that comes from how it was built or
        // from a reversed orientation
        var first = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value;
        var second = ShapeFactory.Line(new Point3D(1, 5, 0), new Point3D(9, 5, 0)).Value;
        var opposite = ShapeFactory.Line(new Point3D(9, 5, 0), new Point3D(1, 5, 0)).Value;
        (Edge, Edge)[] cases =
        [
            (first, second),                         // same direction
            (first, opposite),                       // built in opposite directions
            (first, second.Reversed()),              // second reversed
            (first, opposite.Reversed()),            // second built opposite and reversed
            (first.Reversed(), second),              // first reversed
            (first.Reversed(), second.Reversed()),   // both reversed
        ];
        foreach (var (a, b) in cases)
        {
            var mid = Edge.MakeMidWay(a, b);
            Check.AlmostEqual(9, mid.Length, 5);
            Check.AlmostEqual(new Point3D(5, 2.5, 0), mid.PositionAt(0.5), 5);
            var ends = new[] { mid.PositionAt(0).X, mid.PositionAt(1).X }.Order().ToArray();
            Check.AlmostEqual(0.5, ends[0], 5);
            Check.AlmostEqual(9.5, ends[1], 5);
        }
    }

    [Fact]
    public void DistributeLocations2()
    {
        Assert.Throws<ArgumentException>(() => ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.DistributePlacements(1));

        var locs = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.DistributePlacements(5, positionsOnly: true);
        for (int i = 0; i < locs.Count; i++)
        {
            Check.AlmostEqual(new Vector3D(1, 0, 0).Rotated(Axis3D.ZAxis, Angle.FromDegrees(i * 90)), locs[i].Origin.ToVector(), 5);
            Check.AlmostEqual(new Vector3D(0, 0, 0), locs[i].Orientation, 5);
        }
    }

    [Fact]
    public void FindTangent()
    {
        var circle = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value;
        var parm = circle.ParametersWithTangentAngle(Angle.FromDegrees(135))[0];
        Check.AlmostEqual(new Point3D(Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0), circle.PositionAt(parm), 5);
        var line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value;
        parm = line.ParametersWithTangentAngle(Angle.FromDegrees(45))[0];
        Check.AlmostEqual(0, parm, 5);
        Assert.Empty(line.ParametersWithTangentAngle(Angle.FromDegrees(0)));
    }

    [Fact]
    public void ParamAtPoint()
    {
        var u = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.ParameterAtPoint(new Point3D(0, 1, 0));
        Check.AlmostEqual(0.25, u, 5);

        u = 0.3;
        var edge = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(34, 56, 0)).Value;
        var pnt = edge.PositionAt(u);
        Check.AlmostEqual(u, edge.ParameterAtPoint(pnt), 5);

        var ca = CurveObjects.CenterArc(new Point3D(0, 0, 0), 1, -200, 220);
        foreach (var v in new[] { 0.3, 1.0 })
        {
            pnt = ca.PositionAt(v);
            Check.AlmostEqual(v, ca.ParameterAtPoint(pnt), 5);
        }

        var ea = CurveObjects.EllipticalCenterArc(new Vector3D(15, 0, 0), 10, 5, startAngle: 90, arcSize: 180);
        foreach (var v in new[] { 0.3, 0.9 })
        {
            pnt = ea.PositionAt(v);
            Check.AlmostEqual(v, ea.ParameterAtPoint(pnt), 5);
        }

        Assert.Throws<ArgumentException>(() => edge.ParameterAtPoint(new Point3D(-1, 1, 0)));

        ea = default(Edge);
        Assert.Throws<InvalidOperationException>(() => ea.ParameterAtPoint(new Point3D(15, 5, 0)));
    }

    [Fact]
    public void ParamAtPointBSpline()
    {
        // A complex spline with inflections and non-monotonic behaviour
        var curve = new Spline([new Point3D(-2, 0, 0), new Point3D(-10, 1, 0), new Point3D(0, 0, 0), new Point3D(1, -2, 0), new Point3D(2, 0, 0), new Point3D(1, 1, 0)]).Edge;

        // Points sampled along the curve with PositionAt come back to the same parameter
        const int n = 20;
        for (int i = 0; i < n; i++)
        {
            var u = i / (double)(n - 1);
            var p = curve.PositionAt(u);
            var uBack = curve.ParameterAtPoint(p);
            Assert.True(Math.Abs(u - uBack) <= 1e-6, $"u={u}, u_back={uBack}");
        }
    }

    [Fact]
    public void ParamAtPointReversedEdge()
    {
        // Issue #726: the parameter of a point is the one PositionAt takes, at the vertices and, without the rounding
        // of the search, between them
        Edge[] edges =
        [
            ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 20, 0)).Value,
            new ThreePointArc(new Point3D(4, 3, 0), new Point3D(3, 5, 0), new Point3D(1, 5, 0)).Edge,
            new Spline([new Point3D(0, 0, 0), new Point3D(2, 3, 0), new Point3D(5, 1, 0), new Point3D(7, 4, 0)]).Edge,
            Edge.MakeEllipse(5, 2, startAngle: Angle.FromDegrees(20), endAngle: Angle.FromDegrees(200)),
        ];
        foreach (var forwardEdge in edges)
        {
            var edge = forwardEdge.Reversed();
            Assert.False(edge.IsForward);
            foreach (var uValue in new[] { 0, 0.123456789, 0.5, 0.8, 1 })
            {
                var point = edge.PositionAt(uValue);
                Check.AlmostEqual(uValue, edge.ParameterAtPoint(point), 9);
            }
        }
    }

    [Fact]
    public void ConicalHelix()
    {
        var helix = new Helix(1, 4, 1, direction: new Vector3D(-1, 0, 0), coneAngle: Angle.FromDegrees(10), leftHanded: true).Edge;
        Check.AlmostEqual(-4, helix.Bounds().Value.Minimum.X, 5);
    }

    [Fact]
    public void Reverse()
    {
        var e1 = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value;
        Check.AlmostEqual(new Point3D(0.1, 0.1, 0), e1.PositionAt(0.1), 5);
        Check.AlmostEqual(new Point3D(0.9, 0.9, 0), e1.Reversed().PositionAt(0.1), 5);

        var e2 = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        var e2r = e2.Reversed();
        Check.AlmostEqual(e2.PositionAt(0.1).X, -e2r.PositionAt(0.1).X, 5);

        e2r = e2.Reversed(reconstruct: true);
        Check.AlmostEqual(e2.PositionAt(0.1).X, -e2r.PositionAt(0.1).X, 5);

        e2 = default(Edge);
        Assert.Throws<InvalidOperationException>(() => e2.Reversed(reconstruct: false));
    }

    [Fact]
    public void IsInterior()
    {
        var path = new RegularPolygon(5, 5).SingleFace().OuterWire().Value;
        var profile = path.PlacementAt(0) * (new Circle(0.6) & new Rectangle(2, 1));
        var target = Sweep(profile, path, new ModelSweepOptions { Transition = TransitionMode.RightCorner }).Value;
        var insideEdges = target.Edges().Where(Convexity.Concave);
        Assert.Equal(5, insideEdges.Count);
        Assert.All(insideEdges, e => Assert.Equal(GeometryKind.Ellipse, e.GeomType));
    }

    private static Shape Cross() => (new Rectangle(8, 2) + new Rectangle(2, 8)).SingleFace();

    [Fact]
    public void ConvexityMoved()
    {
        // A moved copy of an extracted solid still names the unmoved container as its topo_parent; the faces have to
        // be found by TShape, not Location
        var moved = Placement.Translation(10) * Extrude(Cross(), 2).Value.SingleSolid();
        var insideEdges = moved.Edges().Where(Convexity.Concave);
        Assert.Equal(4, insideEdges.Count);
        Assert.All(insideEdges, e => Assert.True(e.Center().X > 5));
    }

    [Fact]
    public void ConvexityOfCreases()
    {
        var box = new Box(10, 10, 10);
        Assert.All(box.Edges(), e => Assert.Equal(Convexity.Convex, box.ConvexityOf(e)));

        var cross = Extrude(Cross(), 2).Value;
        var concave = cross.Edges().Where(Convexity.Concave);
        Assert.Equal(4, concave.Count);
        Assert.All(concave, e => Assert.Equal(Convexity.Concave, cross.ConvexityOf(e)));
        Assert.Equal(32, cross.Edges().Where(Convexity.Convex).Count);
        // the re-entrant edges are the vertical ones nearest the axis
        Assert.All(concave, e => Assert.True(Math.Abs(e.Center().X) == 1 && Math.Abs(e.Center().Y) == 1));
    }

    [Fact]
    public void ConvexitySmooth()
    {
        // a fillet meets the faces it blends into without a crease
        var box = new Box(10, 10, 10);
        var rounded = Fillet(box, box.Edges(), 2).Value;
        Assert.All(rounded.Edges(), e => Assert.Equal(Convexity.Smooth, rounded.ConvexityOf(e)));
        Assert.DoesNotContain(rounded.Edges(), e => rounded.ConvexityOf(e) == Convexity.Concave);
        // a seam has the same face on both sides
        Solid Cylinder() => Primitives.Cylinder(3, 5, Frame3D.At(new Point3D(0, 0, -2.5))).Value.Shape;
        var cylinder = Cylinder();
        var seam = cylinder.Edges().Where(GeometryKind.Line)[0];
        Assert.Equal(Convexity.Smooth, cylinder.ConvexityOf(seam));
        Assert.Equal(2, Cylinder().Edges().Where(Convexity.Convex).Count);
    }

    [Fact]
    public void ConvexitySaddle()
    {
        // a wall twisting about its shared edge, from going down at one end to going up at the other, is convex
        // there and concave here
        var plate = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(0, -2.5, 0))))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-5 * 0.5, 5 * 0.5)), checkResult: true).Value;
        var along = ShapeFactory.Line(new Point3D(-10, 0, 0), new Point3D(10, 0, 0)).Value;
        var rim = new Spline([.. Enumerable.Range(0, 11).Select(i => -10 + 2 * i).Select(x =>
            new Point3D(x, 5 * Math.Cos(Math.PI / 2 * x / 10), 5 * Math.Sin(Math.PI / 2 * x / 10)))]).Edge;
        var wall = (Face)Sweeps.Ruled(along, rim).Value.Shape;
        var shell = (Shell)TopoUtil.SewFaces([plate, wall], 1e-6);
        var shared = shell.Edges().Where(e => e.GeomType == GeometryKind.Line && Math.Abs(e.Center().Y) < 1e-6).ToList();
        Assert.Single(shared);
        Assert.Equal(Convexity.Saddle, shell.ConvexityOf(shared[0]));
    }

    [Fact]
    public void ConvexityErrors()
    {
        var e = Assert.Throws<InvalidOperationException>(() => default(Compound).ConvexityOf(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value));
        Assert.Contains("no valid parent", e.Message);
        // An edge on one face only has no crease to classify: null, not a throw
        var rect = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Assert.Null(rect.ConvexityOf(rect.Edges()[0]));
    }

    [Fact]
    public void PositionAt()
    {
        var line = ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(2, 2, 0)).Value;
        Check.Near(new Point3D(1, 1, 0), line.PositionAt(0));
        Check.Near(new Point3D(2, 2, 0), line.PositionAt(1));
        Check.Near(new Point3D(2, 2, 0), line.Reversed().PositionAt(0));
        Check.Near(new Point3D(1, 1, 0), line.Reversed().PositionAt(1));

        Check.Near(new Point3D(1, 1, 0) + new Vector3D(Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0),
                     line.PositionAt(1, PositionMode.Length));
        Check.Near(new Point3D(2, 2, 0) - new Vector3D(Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0),
                     line.Reversed().PositionAt(1, PositionMode.Length));
    }

    [Fact]
    public void TangentAt()
    {
        var arc = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        Check.Near(new Vector3D(0, 1, 0), arc.TangentAt(0));
        Check.Near(new Vector3D(0, -1, 0), arc.TangentAt(1));
        Check.Near(new Vector3D(0, 1, 0), (arc.Reversed()).TangentAt(0));
        Check.Near(new Vector3D(0, -1, 0), (arc.Reversed()).TangentAt(1));
        Check.Near(new Point3D(-1, 0, 0), arc.Reversed().PositionAt(0));
        Check.Near(new Point3D(1, 0, 0), arc.Reversed().PositionAt(1));

        Check.Near(new Vector3D(0, -1, 0), arc.TangentAt(Math.PI, PositionMode.Length));
        Check.Near(new Vector3D(1, 0, 0), arc.Reversed().TangentAt(Math.PI / 2, PositionMode.Length));
    }

    [Fact]
    public void LocationAt()
    {
        var arc = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        Check.Near(new Point3D(1, 0, 0), arc.PlacementAt(0).Origin);
        Check.Near(new Point3D(-1, 0, 0), arc.PlacementAt(1).Origin);
        Check.Near(new Vector3D(0, 1, 0), Axis3D.Through(arc.PlacementAt(0).Frame.Origin, arc.PlacementAt(0).Frame.ZDirection).Direction);
        Check.Near(new Vector3D(0, -1, 0), Axis3D.Through(arc.PlacementAt(1).Frame.Origin, arc.PlacementAt(1).Frame.ZDirection).Direction);

        Check.Near(new Point3D(-1, 0, 0), arc.Reversed().PlacementAt(0).Origin);
        Check.Near(new Point3D(1, 0, 0), arc.Reversed().PlacementAt(1).Origin);
        Check.Near(new Vector3D(0, 1, 0), Axis3D.Through(arc.Reversed().PlacementAt(0).Frame.Origin, arc.Reversed().PlacementAt(0).Frame.ZDirection).Direction);
        Check.Near(new Vector3D(0, -1, 0), Axis3D.Through(arc.Reversed().PlacementAt(1).Frame.Origin, arc.Reversed().PlacementAt(1).Frame.ZDirection).Direction);

        Check.Near(new Point3D(-1, 0, 0), arc.PlacementAt(Math.PI, PositionMode.Length).Origin);
        Check.Near(new Point3D(1, 0, 0), arc.Reversed().PlacementAt(Math.PI, PositionMode.Length).Origin);
    }

    [Fact]
    public void AsCurve()
    {
        var line = default(Edge);
        Assert.Throws<InvalidOperationException>(() => line.AsCurve());
    }
}

/// <summary>Edge.ParamAt regression tests (Issue #1095).</summary>
public class EdgeParamAtTests
{
    /// <summary>The point at a native OCCT parameter of the edge's curve.</summary>
    static Point3D Evaluate(Edge edge, double param)
    {
        var adaptor = edge.AsCurve();
        var p = adaptor.Evaluate(param);
        return p;
    }

    [Fact]
    public void ParamAtPointNormalizedModesMatchAndRawIsNative()
    {
        // Normalized and native parameters on common curve types
        Edge[] edges =
        [
            ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value,
            ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value,
            Edge.MakeEllipse(5, 2, startAngle: Angle.FromDegrees(30), endAngle: Angle.FromDegrees(220)),
            new Spline([new Point3D(0, 0, 0), new Point3D(2, 3, 0), new Point3D(5, 1, 0), new Point3D(7, 4, 0)]).Edge,
        ];
        foreach (var edge in edges)
        {
            var point = edge.PositionAt(0.37);
            var @default = edge.ParameterAtPoint(point);
            var normalized = edge.ParameterAtPoint(point, normalize: true);
            var native = edge.ParameterAtPoint(point, normalize: false);
            var evaluated = Evaluate(edge, native);

            Assert.Equal(@default, normalized);
            Assert.True((evaluated - point).Magnitude < 1e-6);
        }
    }

    [Fact]
    public void ParamAtPointNativeEndpointsOnReversedEdges()
    {
        // Native parameters at both endpoints and edge orientations
        var line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value;
        foreach (var edge in new[] { line, line.Reversed() })
            foreach (var point in new[] { edge.StartPoint(), edge.EndPoint() })
            {
                var @default = edge.ParameterAtPoint(point);
                var normalized = edge.ParameterAtPoint(point, normalize: true);
                var native = edge.ParameterAtPoint(point, normalize: false);

                Assert.Equal(@default, normalized);
                Assert.True((Evaluate(edge, native) - point).Magnitude < 1e-6);
            }
    }

    [Fact]
    public void ParamAtPointPeriodicEndpointUsesNativePoint()
    {
        // A closed curve endpoint by its evaluated native point
        var circle = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value;
        var point = circle.StartPoint();

        var native = circle.ParameterAtPoint(point, normalize: false);

        Assert.True((Evaluate(circle, native) - point).Magnitude < 1e-6);
    }

    [Fact]
    public void ParamAtPointProjectedPointReturnsNativeParameter()
    {
        // Projection returns the native line parameter
        var edge = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value;
        var point = new Point3D(7, 1e-8, 0);

        var normalized = edge.ParameterAtPoint(point, normalize: true);
        var native = edge.ParameterAtPoint(point, normalize: false);

        Check.AlmostEqual(0.7, normalized, 6);
        Check.AlmostEqual(7.0, native, 6);
        Assert.True((Evaluate(edge, native) - point).Magnitude < 1e-6);
    }

    [Fact]
    public void ParamAtPointNormalizePreservesErrors()
    {
        // Empty-edge and off-curve errors in both modes
        var edge = default(Edge);
        foreach (var normalize in new[] { true, false })
        {
            var e = Assert.Throws<InvalidOperationException>(() => edge.ParameterAtPoint(new Point3D(0, 0, 0), normalize));
            Assert.Contains("Can't find param on empty edge", e.Message);
        }

        edge = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value;
        foreach (var normalize in new[] { true, false })
        {
            var e = Assert.Throws<ArgumentException>(() => edge.ParameterAtPoint(new Point3D(7, 1, 0), normalize));
            Assert.Matches("is .* from edge", e.Message);
        }
    }

    [Fact]
    public void ParamAtReversedEdge()
    {
        // ParamAt measures a reversed edge from its own start, like PositionAt
        Edge[] edges =
        [
            ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value,
            ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value,
            new Spline([new Point3D(0, 0, 0), new Point3D(2, 3, 0), new Point3D(5, 1, 0), new Point3D(7, 4, 0)]).Edge,
        ];
        foreach (var edge in edges)
        {
            var reversedEdge = edge.Reversed();
            foreach (var position in new[] { 0.0, 0.25, 0.7, 1.0 })
            {
                var param = reversedEdge.ParameterAt(position);
                var evaluated = Evaluate(reversedEdge, param);
                Check.AlmostEqual(reversedEdge.PositionAt(position), evaluated, 5);
                Check.AlmostEqual(reversedEdge.ParameterAtPoint(reversedEdge.PositionAt(position), normalize: false), param, 5);
            }
        }
        // The oriented ends are the curve's range the other way round
        var line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value.Reversed();
        Check.AlmostEqual(10, line.ParameterAt(0), 5);
        Check.AlmostEqual(0, line.ParameterAt(1), 5);
    }

    [Fact]
    public void ParamAtLineMidpoint()
    {
        // On a straight line, arc length is linear in parameter: ParamAt(0.5) is the geometric midpoint
        var edge = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(4, 0, 0)).Value;
        var u = edge.ParameterAt(0.5);
        var mid = Evaluate(edge, u);
        Check.AlmostEqual(2.0, mid.X, 6);
        Check.AlmostEqual(0.0, mid.Y, 6);
        Check.AlmostEqual(0.0, mid.Z, 6);
    }

    [Fact]
    public void ParamAtArcQuarterPoint()
    {
        // Unit semicircle (0° → 180°). Arc-length quarter point is at 45°.
        var edge = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1.0), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        var u = edge.ParameterAt(0.25);
        var pt = Evaluate(edge, u);
        Check.AlmostEqual(Math.Cos(Math.PI / 4), pt.X, 5);
        Check.AlmostEqual(Math.Sin(Math.PI / 4), pt.Y, 5);
    }

    [Fact]
    public void ParamAtEllipseIsNotLinearInParameter()
    {
        // On an ellipse, a naive linear parameter map does NOT follow arc length: ParamAt uses arc length
        var edge = Edge.MakeEllipse(4.0, 2.0, Frame3D.XY, Angle.FromDegrees(0), Angle.FromDegrees(180));
        // Arc-length quarter point (0.25 of length)
        var uLen = edge.ParameterAt(0.25);
        var ptLen = Evaluate(edge, uLen);

        // Naive "parameter space" quarter, as if the parameter were the normalized length
        double first, last;
        var adaptor = edge.AsCurve();
        (first, last) = (adaptor.Range.Minimum, adaptor.Range.Maximum);
        var uNaive = first + 0.25 * (last - first);
        var ptNaive = Evaluate(edge, uNaive);

        // These should differ measurably on an ellipse
        Assert.True((ptLen - ptNaive).Magnitude > 1e-3, "Ellipse arc-length mapping appears linear in parameter (unexpected).");
    }

    [Fact]
    public void ParamAtArcEndpointsAreExact()
    {
        // ParamAt(0.0) and ParamAt(1.0) map to the arc's start and end
        var edge = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 3.0), Angle.FromDegrees(30), Angle.FromDegrees(150)).Value).Value;

        var p0 = Evaluate(edge, edge.ParameterAt(0.0));
        var p1 = Evaluate(edge, edge.ParameterAt(1.0));

        var expectedStart = new Point3D(3.0 * Math.Cos(Math.PI / 6), 3.0 * Math.Sin(Math.PI / 6), 0.0);
        var expectedEnd = new Point3D(3.0 * Math.Cos(5 * Math.PI / 6), 3.0 * Math.Sin(5 * Math.PI / 6), 0.0);

        Check.AlmostEqual(expectedStart.X, p0.X, 5);
        Check.AlmostEqual(expectedStart.Y, p0.Y, 5);
        Check.AlmostEqual(expectedEnd.X, p1.X, 5);
        Check.AlmostEqual(expectedEnd.Y, p1.Y, 5);
    }
}

/// <summary>
/// The build123d curve objects these tests use, built exactly as objects_curve.py builds them outside a builder
/// (the objects themselves are ported in phase 3).
/// </summary>
internal static class CurveObjects
{
    /// <summary>CenterArc(center, radius, start_angle, arc_size) with a numeric arc size.</summary>
    public static Edge CenterArc(Point3D center, double radius, double startAngle, double arcSize)
    {
        var direction = arcSize > 0 ? AngularDirection.Counterclockwise : AngularDirection.Clockwise;
        var normalizedArcSize = ((arcSize + 360.0) % 360.0 + 360.0) % 360.0;   // Python's modulo
        var endAngle = startAngle + normalizedArcSize;
        startAngle = normalizedArcSize == 360.0 ? endAngle : startAngle;
        return Edge.MakeCircle(radius, Frame3D.At(center), Angle.FromDegrees(startAngle), Angle.FromDegrees(endAngle), direction);
    }

    /// <summary>EllipticalCenterArc(center, x_radius, y_radius, start_angle, arc_size, rotation) with a numeric arc size.</summary>
    public static Edge EllipticalCenterArc(Vector3D center, double xRadius, double yRadius, double startAngle = 0.0,
                                           double arcSize = 90.0, double rotation = 0.0)
    {
        var direction = arcSize >= 0 ? AngularDirection.Counterclockwise : AngularDirection.Clockwise;
        return Edge.MakeEllipse(xRadius, yRadius, startAngle: Angle.FromDegrees(startAngle), endAngle: Angle.FromDegrees(startAngle + arcSize),
                                angularDirection: direction)
            .Rotated(Axis3D.ZAxis, Angle.FromDegrees(rotation)).Translated(center);
    }

    /// <summary>Polyline(*points, close): lines between the points, combined into a wire.</summary>
    public static Wire Polyline(Point3D[] points, bool close = false)
    {
        var edges = Enumerable.Range(0, points.Length - 1).Select(i => ShapeFactory.Line(points[i], points[i + 1]).Value).ToList();
        if (close && (edges[0].PositionAt(0) - edges[^1].PositionAt(1)).Magnitude > 1e-5)
            edges.Add(ShapeFactory.Line(edges[^1].PositionAt(1), edges[0].PositionAt(0)).Value);
        return Operations.ConnectEdges(edges).Value[0];
    }

    /// <inheritdoc cref="Polyline(Point3D[], bool)"/>
    public static Wire Polyline(params Point3D[] points) => Polyline(points, false);
}
