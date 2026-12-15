// Ported from build123d tests/test_direct_api/test_wire.py.
// Omitted:
// - TestWire.test_fillet_2d, test_fillet_non_planar, test_bad_vertex, test_fillet_non_plane_xy: ported in
//   Objects/Fillet2DTests.cs.
// - TestWire.test_offset_2d_fits_splines_to_offset_curves: the STEP round trip of the extruded ring (no STEP exporter yet).
// - TestWire.test_constructor: Wire(bob="fred") is a run-time argument check the compiler rules out.
// - TestWireFilletHelpers: the cases that don't use mocks are ported in Objects/Fillet2DTests.cs.
// - TestWireParamAtExceptions (all), TestWireValidation.test_make_wire_empty, test_make_wire_non_manifold,
//   test_chamfer_2d_internal_error, test_param_at_point_no_extrema, test_to_bspline_add_failure,
//   test_to_bspline_edge_failure: patch OCCT classes with mocks.
// - TestWireValidation.test_fillet_2d_vertex_not_on_wire: ported in Objects/Fillet2DTests.cs.
// test_param_at_point_reversed_edges's BuildLine on Frame3D.YZ is the filleted line placed on Frame3D.YZ.
// Python's random u values in test_param_at_point are fixed values here.
using Ops = Kerf.Modeling.Operations;
using Rot = global::Kerf.Topology.Placement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class WireTests
{
    private static Wire Polyline(params Point3D[] points) => global::Kerf.Construction.ShapeFactory.Polygon([.. points], closed: false).Value;

    [Fact]
    public void EllipseArc()
    {
        var fullEllipse = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 2, 1))).Value]).Value;
        var arc = global::Kerf.Construction.ShapeFactory.Arc(new Ellipse3D(Frame3D.XY, 2, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value;
        var halfEllipse = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([arc, global::Kerf.Construction.ShapeFactory.Line(arc.EndPoint(), arc.StartPoint()).Value]).Value;
        Check.AlmostEqual(fullEllipse.Area / 2, halfEllipse.Area, 5);
    }

    [Fact]
    public void Stitch()
    {
        var halfEllipse1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Arc(new Ellipse3D(Frame3D.XY, 2, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value]).Value;
        var halfEllipse2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Arc(new Ellipse3D(Frame3D.XY, 2, 1), Angle.FromDegrees(180), Angle.FromDegrees(360)).Value]).Value;
        var ellipse = halfEllipse1.Stitch(halfEllipse2);
        Assert.Single(ellipse.Wires());
    }

    // Stitch adds the other wire's edges in its order, each meeting the wire so far: one whose first edge is away from this
    // wire fails, naming that edge, where its edge was left out and the rest stitched on (decision 3000)
    [Fact]
    public void StitchFailsOnAnEdgeThatDoesNotMeet()
    {
        var self = Polyline(new(0, 0, 0), new(1, 0, 0));
        var other = Polyline(new(5, 0, 0), new(3, 0, 0), new(1, 0, 0));
        var ex = Assert.Throws<ModelingException>(() => self.Stitch(other));
        var error = ex.Diagnostics.First(d => d.Code.Value == "construction.wire-not-connected");
        Assert.True(error.TryGetValue("edge", out var index));
        Assert.Equal(1, index);
        // In this layer's words, not the kernel's calls
        Assert.EndsWith("Edge 1 doesn't meet the wire of edge 0: its ends, at (5, 0, 0) and (3, 0, 0), are 4 and 2 from the "
                        + "wire's open ends at (0, 0, 0) and (1, 0, 0). Stitch adds this wire's edges, then the other's, each "
                        + "meeting the wire so far; Wire.FromEdgesInAnyOrder takes edges in any order.", error.Message);
        Assert.DoesNotContain("Wire.FromEdges takes", error.Message);
        // The other way round, each edge meets the wire so far
        Assert.Equal(3, other.Stitch(self).Edges().Count);
    }

    // Wire.Combine connects edges in any order into as many wires as they make, leaving none out
    [Fact]
    public void CombineKeepsEveryEdge()
    {
        Edge[] square = [global::Kerf.Construction.ShapeFactory.Line(new(0, 0, 0), new(10, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new(10, 10, 0), new(0, 10, 0)).Value,
                         global::Kerf.Construction.ShapeFactory.Line(new(10, 0, 0), new(10, 10, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new(0, 10, 0), new(0, 0, 0)).Value];
        var one = Operations.ConnectEdges(square).Value;
        Assert.Single(one);
        Assert.Equal(4, one[0].Edges().Count);
        var two = Operations.ConnectEdges([.. square, global::Kerf.Construction.ShapeFactory.Line(new(20, 0, 0), new(30, 0, 0)).Value]).Value;
        Assert.Equal(2, two.Count);
        Assert.Equal(5, two.Sum(w => w.Edges().Count));
    }

    [Fact]
    public void Chamfer2D()
    {
        var square = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value;
        var squaroid = square.Chamfer2DOrThrow(0.1, 0.1, square.Vertices());
        Check.AlmostEqual(4 * (1 - 2 * 0.1 + 0.1 * Math.Sqrt(2)), squaroid.Length, 5);
        // An empty vertex is skipped
        List<Vertex> verts = [default(Vertex), .. square.Vertices().Skip(1)];
        var threeCorners = square.Chamfer2DOrThrow(0.1, 0.1, verts);
        Assert.Equal(7, threeCorners.Edges().Count);

        var empty = default(Wire);
        Assert.Throws<InvalidOperationException>(() => empty.Chamfer2DOrThrow(0.1, 0.1, empty.Vertices()));
    }

    [Fact]
    public void Close()
    {
        var t = global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(0, 1, 0)], closed: true).Value;
        Check.Same(t, t.Close());
    }

    [Fact]
    public void Chamfer2DEdge()
    {
        var square = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value;
        var edge = square.Edges().OrderBy(Axis3D.YAxis)[0];
        var vertex = edge.Vertices().OrderBy(Axis3D.XAxis)[0];
        square = square.Chamfer2DOrThrow(distance: 0.1, secondDistance: 0.2, vertices: [vertex], edge: edge);
        Check.AlmostEqual(0.9, square.Edges().OrderBy(Axis3D.YAxis)[0].Length);
    }

    [Fact]
    public void MakeConvexHull()
    {
        Edge[] adjoiningEdges =
        [
            global::Kerf.Construction.ShapeFactory.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(45)).Value,
            global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(315), Angle.FromDegrees(360)).Value).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(-10, 10, 0), new Point3D(-10, -10, 0)).Value,
        ];
        var hullWire = Ops.ConvexHull(adjoiningEdges).Value.Faces()[0].OuterWire().Value;
        Check.AlmostEqual(319.9612, global::Kerf.Construction.ShapeFactory.FromWire(hullWire).Value.Area, 4);
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(1e-8)]
    [InlineData(1e-7)]
    [InlineData(5e-7)]
    [InlineData(1e-6)]
    public void MakePolygon_EndsWithinToleranceClose(double gap)
    {
        // Decision 1994: ends 1e-7 to 1e-6 apart were taken as closed but not closed, so the wire was open. Wire.MakePolygon
        // was deleted (decision 3039); the Polygon object's outline is the same polygon wire
        var polygon = new global::Kerf.Modeling.Polygon(new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(0, 1, 0), new Point3D(gap, 0, 0)).Faces()[0];
        var wire = polygon.OuterWire().Value;
        Assert.True(wire.IsClosed);
        Assert.Equal(3, wire.Edges().Count);
        Assert.Equal(0.5, polygon.Area, 12);
        // Not closed when asked not to be
        Assert.False(global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(0, 1, 0), new Point3D(0.5, 0.5, 0)], closed: false).Value.IsClosed);
    }

    [Fact]
    public void FixDegenerateEdges() =>
        Assert.Throws<InvalidOperationException>(() => default(Wire).FixDegenerateEdges(0.1));

    [Fact]
    public void Trim()
    {
        var e0 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 0, 0), new Point3D(1, 0, 0)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 0, 0), new Point3D(3, 0, 0)).Value;
        var w1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([e0, e1, e2]).Value;
        var t1 = w1.Trim(0.2, 0.9).Moved(Placement.At(new Point3D(0, 0.1, 0)));
        Check.AlmostEqual(2.1, t1.Length, 5);

        var e = new ThreePointArc(new Point3D(0, -20, 0), new Point3D(5, 0, 0), new Point3D(0, 20, 0)).Edge;
        // Three edges are created 0->0.5->0.75->1.0
        var o = (Wire)e.Offset2D(10, side: Side.Right, closed: false);
        var t2 = o.Trim(0.1, 0.9);
        Check.AlmostEqual(o.Length * 0.8, t2.Length, 5);

        var t3 = o.Trim(0.5, 1.0);
        Check.AlmostEqual(o.Length * 0.5, t3.Length, 5);

        var t4 = o.Trim(0.5, 0.75);
        Check.AlmostEqual(o.Length * 0.25, t4.Length, 5);

        var w0 = Polyline(new Point3D(0, 0, 0), new Point3D(0, 1, 0), new Point3D(1, 1, 0), new Point3D(1, 0, 0));
        var w2 = w0.Trim(0, new Point3D(0.5, 1, 0));
        Check.AlmostEqual(new Point3D(0.5, 1, 0), w2.PositionAt(1), 5);

        // Edge.MakeSpline with unscaled tangents, deleted (decision 3039): the kernel's interpolation, as the factory asked for it
        var spline = global::Kerf.Construction.ShapeFactory.FromCurve(BSplineCurve3D.Interpolate([new Point3D(0, 0, 0), new Point3D(0, 10, 0)],
            new InterpolationOptions { Tangents = [new Vector3D(0, 0, 2), new Vector3D(0, 0, -2)], ScaleTangents = false, Tolerance = 1e-6 }).Value).Value;
        var half = spline.Trim(0.5, 1);
        Check.AlmostEqual(spline.PositionAt(0.5), half.PositionAt(0), 4);
        Check.AlmostEqual(spline.PositionAt(1), half.PositionAt(1), 4);

        var w = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-3 * 0.5, 3 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.SingleWire();
        var t5 = w.Trim(0, 0.5);
        Check.AlmostEqual(4, t5.Length, 5);
        var t6 = w.Trim(0.5, 1);
        Check.AlmostEqual(4, t6.Length, 5);

        // RegularPolygon(10, 20)
        var polygonPoints = Enumerable.Range(0, 21)
            .Select(i => new Point3D(10 * Math.Cos(i * 2 * Math.PI / 20), 10 * Math.Sin(i * 2 * Math.PI / 20), 0));
        var p = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([.. polygonPoints], closed: true).Value).Value.SingleWire();
        var t7 = p.Trim(0.1, 0.2);
        Check.AlmostEqual(p.Length * 0.1, t7.Length, 5);

        var c = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value]).Value).Value.SingleWire();
        var t8 = c.Trim(0.4, 0.9);
        Check.AlmostEqual(c.Length * 0.5, t8.Length, 5);

        var reversedArc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.At(new Point3D(5, 3, 0)), 3), Angle.FromDegrees(-90), Angle.FromDegrees(0)).Value).Value.Reversed();
        var explicitReversedWire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(5, 0, 0)).Value, reversedArc, global::Kerf.Construction.ShapeFactory.Line(new Point3D(8, 3, 0), new Point3D(12, 3, 0)).Value]).Value;
        var trimmedReversedWire = explicitReversedWire.Trim(0.2, 0.8);
        Assert.Equal(3, trimmedReversedWire.Edges().Count);
        Check.AlmostEqual(8.227433388230814, trimmedReversedWire.Length, 5);
        Check.AlmostEqual(new Point3D(2.7424777960769386, 0, 0), trimmedReversedWire.PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(9.257522203923063, 3, 0), trimmedReversedWire.PositionAt(1), 5);
    }

    [Fact]
    public void ParamAtPoint()
    {
        var e = new ThreePointArc(new Point3D(0, -20, 0), new Point3D(5, 0, 0), new Point3D(0, 20, 0)).Edge;
        // Three edges are created 0->0.5->0.75->1.0
        var o = (Wire)e.Offset2D(10, side: Side.Right, closed: false);

        var e0 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 0, 0), new Point3D(1, 0, 0)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 0, 0), new Point3D(3, 0, 0)).Value;
        var w1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([e0, e1, e2]).Value;
        foreach (var wire in new[] { o, w1 })
            foreach (var uValue in new[] { 0.137, 0.42, 0.5, 0.83 })
            {
                var position = wire.PositionAt(uValue);
                Check.AlmostEqual(uValue, wire.ParameterAtPoint(position), 4);
            }

        KerfAssert.Throws<ArgumentException>(() => o.ParameterAtPoint(new Point3D(-1, 1, 0)));
        KerfAssert.Throws<ArgumentException>(() => w1.ParameterAtPoint(new Point3D(20, 20, 20)));
        Assert.Throws<InvalidOperationException>(() => default(Wire).ParameterAtPoint(new Point3D(0, 0, 0)));
    }

    [Fact]
    public void ParamAtPointReversedEdges()
    {
        var l1 = new Line(new Point3D(0, 65, 0), new Point3D(80.0 / 2 + 1.526 * 4, 65, 0));
        var l2 = new PolarLine(l1.PositionAt(1), 20.371288916, direction: new Vector3D(0, 1, 0).Rotated(Axis3D.XAxis, Angle.FromDegrees(-75)));
        var joined = l1 + l2;
        var w = Frame3D.YZ * (Wire)Ops.Fillet(joined, joined.Vertices(), 7).Value;
        var parameters = Enumerable.Range(0, 21).Select(i => w.ParameterAtPoint(w.PositionAt(i / 20.0))).ToList();
        Assert.Equal(parameters.Order(), parameters);
        for (int i = 0; i < parameters.Count; i++)
            Check.AlmostEqual(i / 20.0, parameters[i], 6);
    }

    [Fact]
    public void ParamAtPointNativeParameterOnMultiedgeAndReversedWires()
    {
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(10, 10, 0)).Value]).Value;
        var reversedWire = ((Wire)wire.Reversed());

        foreach (var candidate in new[] { wire, reversedWire })
            foreach (var position in new[] { 0.25, 0.5, 0.6 })
            {
                var point = candidate.PositionAt(position);
                var @default = candidate.ParameterAtPoint(point);
                var normalized = candidate.ParameterAtPoint(point, normalize: true);
                var native = candidate.ParameterAtPoint(point, normalize: false);
                var adaptor = candidate.AsCurve();
                var value = adaptor.Evaluate(native);
                var evaluated = value;

                Assert.Equal(@default, normalized);
                Assert.True((evaluated - point).Magnitude < 1e-6, $"forward={candidate.IsForward} position={position}");
            }
    }

    [Fact]
    public void ParamAtPointNormalizePreservesErrors()
    {
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(10, 10, 0)).Value]).Value;
        foreach (var normalize in new[] { true, false })
        {
            var ex = KerfAssert.Throws<ArgumentException>(() => wire.ParameterAtPoint(new Point3D(20, 20, 20), normalize: normalize));
            Assert.Matches("is .* from wire", ex.Message);
        }

        var empty = default(Wire);
        foreach (var normalize in new[] { true, false })
        {
            var ex = Assert.Throws<InvalidOperationException>(() => empty.ParameterAtPoint(new Point3D(0, 0, 0), normalize: normalize));
            Assert.Contains("Can't find point on empty wire", ex.Message);
        }
    }

    [Fact]
    public void LocationAtReversedWire()
    {
        // LocationAt agrees with PositionAt on a reversed wire
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(
            [
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value,
                global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.At(new Point3D(10, 5, 0)), 5), Angle.FromDegrees(270), Angle.FromDegrees(360)).Value).Value,
            ]).Value;
        var reversedWire = ((Wire)wire.Reversed());
        Assert.False(reversedWire.IsForward);
        foreach (var position in new[] { 0.0, 0.25, 0.6, 1.0 })
            foreach (var mode in new[] { PositionMode.Parameter, PositionMode.Length })
            {
                var value = mode == PositionMode.Parameter ? position : position * reversedWire.Length;
                var expected = reversedWire.PositionAt(value, mode);
                var location = reversedWire.PlacementAt(value, mode);
                Check.AlmostEqual(expected, location.Origin, 5);
                if (mode == PositionMode.Length)
                {
                    var corrected = reversedWire.PlacementAt(value, mode, CurveFrameMode.MinimalTwist);
                    Check.AlmostEqual(expected, corrected.Origin, 5);
                }
            }
    }

    [Fact]
    public void TangentAtReversedEdges()
    {
        // TangentRadiusArc((0, 1), (0, 1), 1, -90) is the tangent arc from (0, 1) to (1, 2)
        var w = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 1, 0)).Value,
                new TangentArc(new Point3D(0, 1, 0), new Point3D(1, 2, 0), new Vector3D(0, 1, 0)).Edge.Reversed(reconstruct: true),
            ]).Value;
        Check.AlmostEqual(new Vector3D(0, 1, 0), w.TangentAt(0), 6);
        Check.AlmostEqual(new Vector3D(1, 0, 0), w.TangentAt(1), 6);
    }

    [Fact]
    public void OrderEdges()
    {
        var w1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value,
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(1, 0, 0)).Value,
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 1, 0), new Point3D(1, 1, 0)).Value,
            ]).Value;
        var orderedEdges = w1.OrderEdges();
        Check.AlmostEqual(new Point3D(0, 0, 0), orderedEdges[0].PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(1, 0, 0), orderedEdges[1].PositionAt(0), 5);
        Check.AlmostEqual(new Point3D(1, 1, 0), orderedEdges[2].PositionAt(0), 5);
    }

    [Fact]
    public void EdgesOfBranchingWire()
    {
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(30, 0, 0)).Value;
        var star = line + Placement.Rotation(z: Angle.FromDegrees(-120)) * line + Placement.Rotation(z: Angle.FromDegrees(120)) * line;
        var starWire = Check.Is<Wire>(star);
        Assert.Equal(3, star.Edges().Count);
        Check.AlmostEqual(90, starWire.Length, 5);
        var both = Check.Is<Wire>(star + Placement.Rotation(z: Angle.FromDegrees(60)) * star);
        Assert.Equal(6, both.Edges().Count);
        Check.AlmostEqual(180, both.Length, 5);
    }

    [Fact]
    public void EdgesConnectionOrder()
    {
        var edges = global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0), new Point3D(0, 1, 0)], closed: true).Value.Edges();
        Assert.Equal(4, edges.Count);
        foreach (var (first, second) in edges.Zip(edges.Skip(1)))
            Check.AlmostEqual(first.EndPoint(), second.StartPoint(), 5);
    }

    /// <summary>Wires the kernel marks as reversed, as those of a mirrored sketch are.</summary>
    private static Dictionary<string, Wire> ReversedWires()
    {
        static Wire Flipped(Wire wire) => ((Wire)wire.Reversed());

        var mixed = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(4, 0, 0)).Value,
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(4, 3, 0), new Point3D(4, 0, 0)).Value,
                new ThreePointArc(new Point3D(4, 3, 0), new Point3D(3, 5, 0), new Point3D(1, 5, 0)).Edge,
            ]).Value;
        var wires = new Dictionary<string, Wire>
        {
            ["open"] = Flipped(Polyline(new Point3D(0, 0, 0), new Point3D(4, 0, 0), new Point3D(4, 3, 0), new Point3D(1, 5, 0))),
            ["open, edges in both directions"] = Flipped(mixed),
            ["single edge"] = Flipped(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(4, 0, 0)).Value]).Value),
            ["mirrored rectangle"] = new Sketch([global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value]).Mirrored(Frame3D.XY).SingleWire(),
            ["mirrored rounded rectangle"] = new RectangleRounded(4, 3, 0.5).Mirrored(Frame3D.YZ).SingleWire(),
            ["outer wire of a flipped face"] = ((Face)(-global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value)).OuterWire().Value,
        };
        Assert.DoesNotContain(wires.Values, w => w.IsForward);
        return wires;
    }

    [Fact]
    public void ParamAtPointReversedWire()
    {
        // Issue #1149: the parameter of a point is the one PositionAt takes
        foreach (var (name, wire) in ReversedWires())
            foreach (var uValue in new[] { 0.1, 0.3, 0.45, 0.625, 0.8, 0.95 })
            {
                var point = wire.PositionAt(uValue);
                Assert.True(Math.Round(Math.Abs(wire.ParameterAtPoint(point) - uValue), 5) == 0, $"{name} at {uValue}");
            }

        var mirrored = new Sketch([global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value]).Mirrored(Frame3D.XY).SingleWire();
        Check.AlmostEqual(new Point3D(1, 0, 0), mirrored.PositionAt(mirrored.ParameterAtPoint(new Point3D(1, 0, 0))), 5);
    }

    [Fact]
    public void SortByReversedWire()
    {
        foreach (var (name, wire) in ReversedWires())
        {
            var sortedEdges = wire.Edges().OrderBy(wire);
            Assert.True(sortedEdges[0].DistanceTo(wire.PositionAt(0.01)) < 1e-5, name);
            Assert.True(sortedEdges[^1].DistanceTo(wire.PositionAt(0.99)) < 1e-5, name);
        }
    }

    [Fact]
    public void TrimReversedWire()
    {
        foreach (var (_, wire) in ReversedWires())
            foreach (var byPoint in new[] { false, true })
            {
                Point3D start = wire.PositionAt(0.2), end = wire.PositionAt(0.7);
                var trimmed = byPoint ? wire.Trim(start, end) : wire.Trim(0.2, 0.7);
                Check.AlmostEqual(wire.Length / 2, trimmed.Length, 5);
                Check.AlmostEqual(start, trimmed.PositionAt(0), 5);
                Check.AlmostEqual(end, trimmed.PositionAt(1), 5);
            }
    }

    [Fact]
    public void OrderEdgesReversedWire()
    {
        // The edges stay in the kernel's order, each joined to the next
        foreach (var (_, wire) in ReversedWires())
        {
            var orderedEdges = wire.OrderEdges();
            foreach (var (edge, kernelEdge) in orderedEdges.Zip(wire.Edges()))
            {
                Check.AlmostEqual(kernelEdge.PositionAt(0), edge.PositionAt(0), 5);
                Check.AlmostEqual(kernelEdge.PositionAt(1), edge.PositionAt(1), 5);
            }
            foreach (var (edge, nextEdge) in orderedEdges.Zip(orderedEdges.Skip(1)))
                Check.AlmostEqual(nextEdge.PositionAt(0), edge.PositionAt(1), 5);
        }
    }

    [Fact]
    public void Offset2DFitsSplinesToOffsetCurves()
    {
        // Issue #1073: the kernel's own offset curves cannot be written to STEP
        var ellipse = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(Ellipse3D.FromRadii(Frame3D.XY, 50, 100))).Value]).Value;
        foreach (Placement placement in new[] { Placement.Identity, Placement.At(new Point3D(5, 6, 7), Angle.FromDegrees(30), Angle.FromDegrees(0), Angle.FromDegrees(0)) })
        {
            var placed = placement * ellipse;
            var grown = placed.Offset2D(50);
            Assert.True(grown.IsValid);
            Assert.True(grown.IsClosed);
            var kinds = grown.Edges().Select(e => e.GeometryKind).ToHashSet();
            Assert.DoesNotContain(GeometryKind.Offset, kinds);
            Assert.Contains(GeometryKind.BSpline, kinds);
            foreach (var edge in grown.Edges())
                foreach (var uValue in new[] { 0.0, 0.5, 1.0 })
                    Check.AlmostEqual(50, placed.DistanceTo(edge.PositionAt(uValue)), 5);
        }
    }

    [Fact]
    public void Offset2DWithoutCurvesIsUnchanged()
    {
        var grown = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 5.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 5.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 5.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 5.0 / 2.0, 0))], closed: true).Value.Offset2D(1);
        var kinds = grown.Edges().Select(e => e.GeometryKind).ToHashSet();
        Assert.Equal(new HashSet<GeometryKind> { GeometryKind.Line, GeometryKind.Circle }, kinds);
    }

    [Fact]
    public void Offset2DAsBSpline()
    {
        var spline = new Spline([new Point3D(0, 0, 0), new Point3D(2, 1, 0), new Point3D(4, 0, 0)]).Edge;
        var ellipse = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 3, 2))).Value]).Value;
        IShape1D[] curves = [spline, ellipse];

        // The kernel's offset curves are kept on request
        foreach (var curve in curves)
        {
            var kept = curve.Offset2D(0.3, asBSpline: false);
            var kinds = kept.Edges().Select(e => e.GeometryKind).ToHashSet();
            Assert.Contains(GeometryKind.Offset, kinds);
            Assert.DoesNotContain(GeometryKind.BSpline, kinds);
        }

        // Either way it is the same outline, wound the same way
        foreach (var curve in curves)
        {
            var fitted = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(curve.Offset2D(0.3).Edges()).Value).Value;
            var kept = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(curve.Offset2D(0.3, asBSpline: false).Edges()).Value).Value;
            Check.AlmostEqual(fitted.Area, kept.Area, 5);
            Check.AlmostEqual(fitted.NormalAt(), kept.NormalAt(), 5);
            Check.AlmostEqual(new Vector3D(0, 0, 1), fitted.NormalAt(), 5);
        }
    }

    [Fact]
    public void AsCurve()
    {
        var w = Polyline(new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0));
        var adaptor = w.AsCurve();
        Assert.IsType<WireCurve>(adaptor);
        Assert.Throws<InvalidOperationException>(() => default(Wire).AsCurve());
    }

    [Fact]
    public void Constructor()
    {
        var e0 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value;
        var w0 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value;
        var w1 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([e0]).Value;
        Assert.True(w1.IsValid);
        var w2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([e0]).Value;
        Check.AlmostEqual(1, w2.Length, 5);
        Assert.True(w2.IsValid);
        var w3 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([e0, e1]).Value;
        Assert.True(w3.IsValid);
        Check.AlmostEqual(2, w3.Length, 5);
        var w4 = ((Wire)w0);
        Assert.True(w4.IsValid);
        var w5 = ((Wire)w0);
        Assert.True(w5.IsValid);
        var w6 = new Curve((Shape)(Wire)w0, "w6", Color.Parse("red"));
        Assert.True(w6.IsValid);
        Assert.Equal("w6", w6.Label);
        Assert.NotNull(w6.Color);
        Check.TupleAlmostEqual([1.0, 0.0, 0.0, 1.0], Check.Of(w6.Color.Value), 5);
        var w7 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(w6.Edges()).Value;
        Assert.True(w7.IsValid);
        var c0 = Polyline(new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0));
        var w8 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(c0.Edges()).Value;
        Assert.True(w8.IsValid);
        var w9 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(new Curve([e0, e1]).Edges()).Value;
        Assert.True(w9.IsValid);
    }
}

public class WireToBSplineTests
{
    // A simple rectilinear, multi-segment wire:
    // p0 ── p1
    //       │
    //       p2 ── p3
    private readonly Point3D _p0 = new(0, 0, 0);
    private readonly Point3D _p1 = new(20, 0, 0);
    private readonly Point3D _p2 = new(20, 10, 0);
    private readonly Point3D _p3 = new(35, 10, 0);
    private readonly Wire _wire;

    public WireToBSplineTests()
    {
        var e01 = global::Kerf.Construction.ShapeFactory.Line(_p0, _p1).Value;
        var e12 = global::Kerf.Construction.ShapeFactory.Line(_p1, _p2).Value;
        var e23 = global::Kerf.Construction.ShapeFactory.Line(_p2, _p3).Value;
        _wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([e01, e12, e23]).Value;
    }

    [Fact]
    public void ToBSplineBasicProperties()
    {
        var bs = _wire.ToBSpline();

        // 1) Type/geom check
        Check.Is<Edge>(bs);
        Assert.Equal(GeometryKind.BSpline, bs.GeometryKind);

        // 2) Endpoint preservation
        Assert.True((bs.Vertices()[0].Point - _p0).Magnitude < Constants.Tolerance);
        Assert.True((bs.Vertices()[^1].Point - _p3).Magnitude < Constants.Tolerance);

        // 3) Length preservation (within numerical tolerance)
        Assert.Equal(_wire.Length, bs.Length, 1e-6);

        // 4) Topology collapse: single edge has only 2 vertices (start/end)
        Assert.Equal(2, bs.Vertices().Count);

        // 5) The composite BSpline should pass through former junctions
        foreach (var junction in new[] { _p1, _p2 })
            Assert.True(bs.DistanceTo(junction) < 1e-6);

        // 6) Normalized parameter increases along former junctions
        var uP1 = bs.ParameterAtPoint(_p1);
        var uP2 = bs.ParameterAtPoint(_p2);
        Assert.True(uP1 > 0.0);
        Assert.True(uP2 < 1.0);
        Assert.True(uP1 < uP2);

        // 7) Re-evaluating at those parameters should be close to the junctions
        Assert.True((bs.PositionAt(uP1) - _p1).Magnitude < 1e-6);
        Assert.True((bs.PositionAt(uP2) - _p2).Magnitude < 1e-6);

        Assert.Throws<InvalidOperationException>(() => default(Wire).ToBSpline());
    }

    [Fact]
    public void ToBSplineOrientation()
    {
        // Ensure the BSpline follows the wire's topological order
        var bs = _wire.ToBSpline();

        // Start ~ p0, end ~ p3
        Assert.True((bs.PositionAt(0.0) - _p0).Magnitude < 1e-6);
        Assert.True((bs.PositionAt(1.0) - _p3).Magnitude < 1e-6);

        // Parameters at interior points should sit between 0 and 1
        var u0 = bs.ParameterAtPoint(_p1);
        var u1 = bs.ParameterAtPoint(_p2);
        Assert.True(u0 is > 0.0 and < 1.0);
        Assert.True(u1 is > 0.0 and < 1.0);
    }
}

/// <summary>Regression test for Issue #1095: PositionMode.Length is incorrect on some composite wires.</summary>
public class WireParamAtLengthModeTests
{
    /// <summary>
    /// Composite wire from two semicircular arcs with different radii. Total length = 3π. The arc-length midpoint
    /// (position=0.5) falls into the second arc at 25% of its length.
    /// </summary>
    private static Wire MakeTwoArcWire()
    {
        var arc1 = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1.0), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;   // center (0,0), from (1,0) to (-1,0)
        // arc2: radius 2, center shifted to (1,0), spans 180° → 360°
        var arc2 = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 2.0), Angle.FromDegrees(180), Angle.FromDegrees(360)).Value).Value.Moved(Placement.At(new Point3D(1, 0, 0)));
        return global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([arc1, arc2]).Value;
    }

    [Fact]
    public void WireTwoArcsMidpoint()
    {
        var wire = MakeTwoArcWire();
        var pt = wire.PositionAt(0.5, mode: PositionMode.Parameter);

        const double tol = 1e-4;
        Assert.Equal(1.0 - Math.Sqrt(2), pt.X, tol);
        Assert.Equal(-Math.Sqrt(2), pt.Y, tol);
        Assert.Equal(0.0, pt.Z, tol);
    }
}

/// <summary>Guards on Wire operations that reject unusable input.</summary>
public class WireValidationTests
{
    private readonly Wire _wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(10, 10, 0)).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(10, 10, 0), new Point3D(0, 10, 0)).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 10, 0), new Point3D(0, 0, 0)).Value,
        ]).Value;

    [Fact]
    public void ProjectToShapeEmptyTarget()
    {
        // Python projects onto []; the empty Face here
        var ex = Assert.Throws<InvalidOperationException>(() => _wire.ProjectToShape(default(Face), direction: new Vector3D(0, 0, -1)));
        Assert.Contains("Can't project empty Wires", ex.Message);
    }

    [Fact]
    public void StitchEmptyWire()
    {
        var ex = Assert.Throws<InvalidOperationException>(() => _wire.Stitch(default(Wire)));
        Assert.Contains("Can't stitch empty wires", ex.Message);
    }
}
