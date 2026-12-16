// Ported from build123d tests/test_direct_api/test_mixin1_d.py.
// Omitted:
// - TestMixin1D.test_positions_missing_arguments, test_tangent_at_error, test_locations_missing_arguments: argument
//   checks the compiler rules out.
// - TestMixin1D.test_positions_deflection_failure, test_offset_2d_builder_failure: patch OCCT classes with mocks.
// - TestMixin1D.test_offset_2d's offset of the outline of an "h": needs Compound.make_text (text, phase 7).
// - TestMixin1D.test_edge_mass, test_wire_mass: mass() is not yet ported.
// - TestMixin1D.test_topo_path_survives_copying: uses the copy module.
// - TestMixin1D.test_topo_parent_assignment_replaces_the_path: assigns topo_parent, which has no public counterpart.
// - TestMixin1D.test_project_to_viewport: project_to_viewport is not yet ported.
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class Shape1DTests
{
    [Fact]
    public void PositionAt()
    {
        Check.AlmostEqual(new Point3D(0.5, 0.5, 0.5), global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value.PositionAt(0.5), 5);
        // Not sure what PARAMETER mode returns - but it's in the ballpark
        var point = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value.PositionAt(0.5, PositionMode.Parameter);
        Assert.All(Check.Of(point), v => Assert.True(v > 0.0 && v < 1.0));

        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value]).Value;
        Check.AlmostEqual(new Point3D(3, 0, 0), wire.PositionAt(0.3), 5);
        Check.AlmostEqual(new Point3D(3, 0, 0), wire.PositionAt(3, PositionMode.Length), 5);
        Check.AlmostEqual(new Point3D(3, 0, 0), wire.SingleEdge().PositionAt(0.3), 5);
        Check.AlmostEqual(new Point3D(3, 0, 0), wire.SingleEdge().PositionAt(3, PositionMode.Length), 5);

        var circleWire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
            global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value,
            global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(180), Angle.FromDegrees(360)).Value).Value,
        ]).Value;
        var p1 = circleWire.PositionAt(Math.PI, PositionMode.Length);
        var p2 = circleWire.PositionAt(Math.PI / circleWire.Length);
        Check.AlmostEqual(new Point3D(-1, 0, 0), p1, 14);
        Check.AlmostEqual(new Point3D(-1, 0, 0), p2, 14);
        Check.AlmostEqual(p1, p2, 14);

        var circleEdge = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value;
        var p3 = circleEdge.PositionAt(Math.PI, PositionMode.Length);
        var p4 = circleEdge.PositionAt(Math.PI / circleEdge.Length);
        Check.AlmostEqual(new Point3D(-1, 0, 0), p3, 14);
        Check.AlmostEqual(new Point3D(-1, 0, 0), p4, 14);
        Check.AlmostEqual(p3, p4, 14);

        var circle = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
            global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 2), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value,
            global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 2), Angle.FromDegrees(180), Angle.FromDegrees(360)).Value).Value,
        ]).Value;
        Check.AlmostEqual(new Point3D(-2, 0, 0), circle.PositionAt(0.5), 5);
        Check.AlmostEqual(new Point3D(-2, 0, 0), circle.PositionAt(2 * Math.PI, PositionMode.Length), 5);
    }

    [Fact]
    public void PositionsWithDistances()
    {
        var e = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value;
        var distances = Enumerable.Range(0, 3).Select(i => i / 4.0);
        var pts = e.Positions(distances);
        for (int i = 0; i < pts.Count; i++)
            Check.AlmostEqual(new Point3D(i / 4.0, i / 4.0, i / 4.0), pts[i], 5);
    }

    [Fact]
    public void PositionsDeflectionLine()
    {
        // Deflection sampling on a straight line yields exactly 2 points
        var e = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value;
        var pts = e.Positions(deflection: 0.1);

        Assert.Equal(2, pts.Count);
        Check.AlmostEqual(new Point3D(0, 0, 0), pts[0], 7);
        Check.AlmostEqual(new Point3D(10, 0, 0), pts[1], 7);
    }

    [Fact]
    public void PositionsDeflectionCircle()
    {
        // Deflection on a C2 curve (circle) produces multiple points
        var e = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 5)).Value;

        var pts = e.Positions(deflection: 0.1);

        // More than just two points
        Assert.True(pts.Count > 2);

        // The ends match the curve's
        var curve = e.AsCurve();
        var first = curve.Evaluate(curve.Range.Minimum);
        var last = curve.Evaluate(curve.Range.Maximum);
        Check.AlmostEqual(first, pts[0], 7);
        Check.AlmostEqual(last, pts[^1], 7);
    }

    [Fact]
    public void PositionsDeflectionResolution()
    {
        // A smaller deflection tolerance produces more points
        var e = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value;

        var ptsCoarse = e.Positions(deflection: 0.5);
        var ptsFine = e.Positions(deflection: 0.05);

        Assert.True(ptsFine.Count > ptsCoarse.Count);
    }

    [Fact]
    public void PositionsDeflectionC0Curve()
    {
        // A C0 spline uses QuasiUniformDeflection and still succeeds
        var e = CurveObjects.Polyline(new Point3D(0, 0, 0), new Point3D(1, 2, 0), new Point3D(2, 0, 0)).ToBSpline();   // C0
        var pts = e.Positions(deflection: 0.1);

        Assert.True(pts.Count > 2);
    }

    [Fact]
    public void TangentAt()
    {
        Check.AlmostEqual(new Vector3D(-1, 0, 0), global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value.TangentAt(1.0), 5);
        var tangent = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value.TangentAt(0.0, PositionMode.Parameter);
        Assert.All(Check.Of(tangent), v => Assert.InRange(v, 0.0, 1.0));

        Check.AlmostEqual(new Vector3D(-1, 0, 0),
                          global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value.TangentAt(Math.PI / 2, PositionMode.Length), 5);
    }

    [Fact]
    public void TangentAtPoint()
    {
        var circle = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([
            global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value,
            global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(180), Angle.FromDegrees(360)).Value).Value,
        ]).Value;
        var pntOnCircle = new Point3D(Math.Cos(Math.PI / 4), Math.Sin(Math.PI / 4), 0);
        var tan = circle.TangentAt(pntOnCircle);
        Check.AlmostEqual(new Vector3D(-Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0), tan, 5);
    }

    [Fact]
    public void TangentAtByLength()
    {
        var circle = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value;
        var tan = circle.TangentAt(circle.Length * 0.5, PositionMode.Length);
        Check.AlmostEqual(new Vector3D(0, -1, 0), tan, 5);
    }

    [Fact]
    public void Normal()
    {
        Check.AlmostEqual(new Vector3D(1, 0, 0),
                          global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.At(new Point3D(0, 0, 0), zDirection: new Vector3D(1, 0, 0)), 1), Angle.FromDegrees(0), Angle.FromDegrees(60)).Value).Value.Normal()!.Value, 5);
        Check.AlmostEqual(new Vector3D(Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0),
                          global::Kerf.Construction.ShapeFactory.Arc(new Ellipse3D(Frame3D.At(new Point3D(0, 0, 0), zDirection: new Vector3D(1, 1, 0)), 1, 0.5), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value.Normal()!.Value, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1),
                          new Spline([new SplinePoint(new Point3D(1, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 1, 0))] }, new Point3D(Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0), new SplinePoint(new Point3D(0, 1, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(-1, 0, 0))] }]).Edge.Normal()!.Value, 5);
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value;
        // A line lies in no single plane: no normal, null rather than a throw; an empty edge is still misuse
        Assert.Null(line.Normal());
        line = default(Edge);
        Assert.Throws<InvalidOperationException>(() => line.Normal());
    }

    [Fact]
    public void Center()
    {
        var c = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        Check.AlmostEqual(new Point3D(0, 1, 0), c.Center(), 5);
        Check.AlmostEqual(new Point3D(0, 0.6366197723675814, 0), c.Center(CenterOf.Mass)!.Value, 5);
        Check.AlmostEqual(new Point3D(0, 0.5, 0), c.Center(CenterOf.BoundingBox)!.Value, 5);
        c = default(Edge);
        Assert.Throws<InvalidOperationException>(() => c.Center());
    }

    [Fact]
    public void LocationAt()
    {
        var loc = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.PlacementAt(0.25);
        Check.AlmostEqual(new Point3D(0, 1, 0), loc.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, -90, -90), loc.Orientation, 5);

        loc = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.PlacementAt(Math.PI / 2, PositionMode.Length);
        Check.AlmostEqual(new Point3D(0, 1, 0), loc.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, -90, -90), loc.Orientation, 5);

        // The minimal-twist frame (the default since 0.12) carries the x axis on round the polyline's corners; Frenet's, on a
        // straight edge with no curvature to follow, was turned half round from it
        var path = CurveObjects.Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0));
        loc = path.PlacementAt(0.75);
        Check.AlmostEqual(new Point3D(7.5, 10, 0), loc.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, -90, 0), loc.Orientation, 5);

        loc = path.PlacementAt(0.75 * 30, PositionMode.Length);
        Check.AlmostEqual(new Point3D(7.5, 10, 0), loc.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, -90, 0), loc.Orientation, 5);

        loc = path.PlacementAt(0.75, frameMode: CurveFrameMode.Frenet);
        Check.AlmostEqual(new Vector3D(0, -90, 180), loc.Orientation, 5);
    }

    [Fact]
    public void LocationAtXDir()
    {
        var path = CurveObjects.Polyline([new Point3D(-50, -40, 0), new Point3D(50, -40, 0), new Point3D(50, 40, 0), new Point3D(-50, 40, 0)], close: true);
        var l1 = path.PlacementAt(0);
        var l2 = path.PlacementAt(0, xDirection: new Vector3D(0, 1, 0));
        Check.AlmostEqual(l1.Origin, l2.Origin, 5);
        Check.AlmostEqual(Axis3D.Through(l1.Frame.Origin, l1.Frame.ZDirection).Origin, Axis3D.Through(l2.Frame.Origin, l2.Frame.ZDirection).Origin, 5);
        Check.AlmostEqual(Axis3D.Through(l1.Frame.Origin, l1.Frame.ZDirection).Direction, Axis3D.Through(l2.Frame.Origin, l2.Frame.ZDirection).Direction, 5);
        Assert.NotEqual(Axis3D.Through(l1.Frame.Origin, l1.Frame.XDirection), Axis3D.Through(l2.Frame.Origin, l2.Frame.XDirection));
        var expected = Axis3D.Through(path.PositionAt(0), new Vector3D(0, 1, 0));
        Check.AlmostEqual(expected.Origin, Axis3D.Through(l2.Frame.Origin, l2.Frame.XDirection).Origin, 5);
        Check.AlmostEqual(expected.Direction, Axis3D.Through(l2.Frame.Origin, l2.Frame.XDirection).Direction, 5);

        // Along the tangent needs the curve to tell: a failure, not an argument exception (decision 3034)
        Assert.Throws<ModelingException>(() => path.PlacementAt(0, xDirection: new Vector3D(1, 0, 0)));
    }

    [Fact]
    public void Locations()
    {
        var locs = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.Placements(Enumerable.Range(0, 4).Select(i => i / 4.0));
        Check.AlmostEqual(new Point3D(1, 0, 0), locs[0].Origin, 5);
        Check.AlmostEqual(new Vector3D(-90, 0, -180), locs[0].Orientation, 5);
        Check.AlmostEqual(new Point3D(0, 1, 0), locs[1].Origin, 5);
        Check.AlmostEqual(new Vector3D(0, -90, -90), locs[1].Orientation, 5);
        Check.AlmostEqual(new Point3D(-1, 0, 0), locs[2].Origin, 5);
        Check.AlmostEqual(new Vector3D(90, 0, 0), locs[2].Orientation, 5);
        Check.AlmostEqual(new Point3D(0, -1, 0), locs[3].Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 90, 90), locs[3].Orientation, 5);
    }

    [Fact]
    public void LocationsDeflectionEdge()
    {
        // Deflection locations on a circle sit on it, framed by its tangent and normal
        var circle = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value;
        var locs = circle.Placements(deflection: 0.1);
        var pts = circle.Positions(deflection: 0.1);
        Assert.Equal(pts.Count, locs.Count);
        foreach (var (loc, pnt) in locs.Zip(pts))
        {
            Check.AlmostEqual(pnt, loc.Origin, 5);
            // z along the tangent, so perpendicular to the radius; x along the normal, into the centre
            Check.AlmostEqual(0, Axis3D.Through(loc.Frame.Origin, loc.Frame.ZDirection).Direction.Dot(loc.Origin.ToVector()), 5);
            Check.AlmostEqual(-loc.Origin.ToVector().Normalized(), Axis3D.Through(loc.Frame.Origin, loc.Frame.XDirection).Direction, 5);
        }
    }

    [Fact]
    public void LocationsDeflectionWire()
    {
        // A wire of many edges is located in one pass over its composite curve
        const double radius = 10;
        const int edgeCount = 64;
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(Enumerable.Range(0, edgeCount)
            .Select(i => CurveObjects.CenterArc(new Point3D(0, 0, 0), radius, 360.0 * i / edgeCount, 360.0 / edgeCount))).Value;
        var locs = wire.Placements(deflection: 0.1);
        Assert.Equal(wire.Positions(deflection: 0.1).Count, locs.Count);
        Assert.True(locs.Count > edgeCount);
        foreach (Placement loc in locs)
        {
            Check.AlmostEqual(radius, loc.Origin.ToVector().Magnitude, 5);
            Check.AlmostEqual(0, Axis3D.Through(loc.Frame.Origin, loc.Frame.ZDirection).Direction.Dot(loc.Origin.ToVector()), 5);
            Check.AlmostEqual(-loc.Origin.ToVector().Normalized(), Axis3D.Through(loc.Frame.Origin, loc.Frame.XDirection).Direction, 5);
        }
    }

    [Fact]
    public void LocationsDeflectionCorrectedFrenet()
    {
        // The corrected frame keeps a constant x direction along a planar polyline
        var path = CurveObjects.Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0));
        var locs = path.Placements(deflection: 0.1, frameMode: CurveFrameMode.MinimalTwist);
        Assert.True(locs.Count >= 4);
        foreach (Placement loc in locs)
        {
            Check.AlmostEqual(Axis3D.Through(locs[0].Frame.Origin, locs[0].Frame.XDirection).Direction, Axis3D.Through(loc.Frame.Origin, loc.Frame.XDirection).Direction, 5);
            Check.AlmostEqual(1, Axis3D.Through(loc.Frame.Origin, loc.Frame.ZDirection).Direction.ToVector().Magnitude, 5);
        }
    }

    [Fact]
    public void LocationsDeflectionXDir()
    {
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value;
        var locs = line.Placements(deflection: 0.1, xDirection: new Vector3D(0, 1, 0));
        Assert.Equal(2, locs.Count);
        Check.AlmostEqual(new Point3D(0, 0, 0), locs[0].Origin, 5);
        Check.AlmostEqual(new Point3D(10, 0, 0), locs[1].Origin, 5);
        foreach (Placement loc in locs)
        {
            Check.AlmostEqual(new Vector3D(0, 1, 0), Axis3D.Through(loc.Frame.Origin, loc.Frame.XDirection).Direction, 5);
            Check.AlmostEqual(new Vector3D(1, 0, 0), Axis3D.Through(loc.Frame.Origin, loc.Frame.ZDirection).Direction, 5);
        }
        Assert.Throws<ModelingException>(() => line.Placements(deflection: 0.1, xDirection: new Vector3D(1, 0, 0)));
    }

    [Fact]
    public void LocationsDeflectionReversed()
    {
        // A reversed edge is framed as LocationAt frames it, from its start (since 0.12, decision 89301; its end before)
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(4, 0, 0)).Value.Reversed();
        var locs = line.Placements(deflection: 0.1);
        Assert.Equal(2, locs.Count);
        var (first, last) = (locs[0], locs[1]);
        Check.AlmostEqual(line.PlacementAt(0).Origin, first.Origin, 5);
        Check.AlmostEqual(Axis3D.Through(line.PlacementAt(0).Frame.Origin, line.PlacementAt(0).Frame.ZDirection).Direction, Axis3D.Through(first.Frame.Origin, first.Frame.ZDirection).Direction, 5);
        Check.AlmostEqual(line.PlacementAt(1).Origin, last.Origin, 5);
        Check.AlmostEqual(Axis3D.Through(line.PlacementAt(1).Frame.Origin, line.PlacementAt(1).Frame.ZDirection).Direction, Axis3D.Through(last.Frame.Origin, last.Frame.ZDirection).Direction, 5);
    }

    [Fact]
    public void LocationAtCorrectedFrenetPosition()
    {
        // The Corrected frame is placed where PositionAt puts it, in both modes
        var path = CurveObjects.Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0));
        foreach (var position in new[] { 0.0, 0.25, 0.6, 1.0 })
            foreach (var mode in new[] { PositionMode.Parameter, PositionMode.Length })
            {
                var value = mode == PositionMode.Parameter ? position : position * path.Length;
                var location = path.PlacementAt(value, mode, frameMode: CurveFrameMode.MinimalTwist);
                Check.AlmostEqual(path.PositionAt(value, mode), location.Origin, 5);
            }
    }

    [Fact]
    public void LocationAtCorrectedFrenet()
    {
        // A polyline with sharp corners - problematic for classic Frenet
        var path = CurveObjects.Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0));

        // Several locations along the curve
        var locations = new[] { 0.0, 0.25, 0.5, 0.75, 1.0 }
            .Select(t => path.PlacementAt(t, frameMode: CurveFrameMode.MinimalTwist)).ToList();
        // All have the same orientation, to five places: a frame read from a placement carries the quaternion's noise
        // (1.2e-16 here), no longer rounded away at 14 places (decision 3060)
        Assert.All(locations.Skip(1), l => Assert.True(locations[0].Frame.XDirection.IsNear(l.Frame.XDirection), $"{l.Frame.XDirection}"));

        // The Z axis is orthogonal to the X axis
        foreach (Placement loc in locations)
            Assert.True(Math.Abs(Axis3D.Through(loc.Frame.Origin, loc.Frame.ZDirection).Direction.Dot(Axis3D.Through(loc.Frame.Origin, loc.Frame.XDirection).Direction)) < 1e-6);

        // The rotation is continuous: the x axes don't flip by more than ~90 degrees
        for (int i = 0; i < locations.Count - 1; i++)
        {
            var angle = Axis3D.Through(locations[i].Frame.Origin, locations[i].Frame.XDirection).Direction.ToVector().AngleTo(Axis3D.Through(locations[i + 1].Frame.Origin, locations[i + 1].Frame.XDirection).Direction.ToVector()).Degrees;
            Assert.True(Math.Abs(angle) < 90);
        }
    }

    [Fact]
    public void Project()
    {
        var target = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY.Rotated(Angle.FromDegrees(0), Angle.FromDegrees(45), Angle.FromDegrees(0))))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var circle = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.Located(Placement.At(new Point3D(0, 0, 10)));
        var ellipse = circle.Project(target, new Vector3D(0, 0, -1))[0];
        var bbox = ellipse.BoxWithWarnings();
        Check.AlmostEqual(new Point3D(-1, -1, -1), bbox.Minimum, 5);
        Check.AlmostEqual(new Point3D(1, 1, 1), bbox.Maximum, 5);
        circle = default(Edge);
        Assert.Throws<InvalidOperationException>(() => circle.Project(target, new Vector3D(0, 0, -1)));
    }

    [Fact]
    public void Project2()
    {
        var target = global::Kerf.Construction.Primitives.Cylinder(1, 10, Frame3D.At(new Point3D(0, 0, -5))).Value.Shape.Faces().WhereNot(GeometryKind.Plane)[0];
        var square = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.YZ.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.YZ.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.YZ.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.YZ.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value.Located(Placement.At(new Point3D(10, 0, 0)));
        var projections = square.Project(target, direction: new Vector3D(-1, 0, 0), closest: false);
        Assert.Equal(2, projections.Count);
    }

    [Fact]
    public void IsForward()
    {
        var plate = global::Kerf.Construction.Primitives.Box(10, 10, 1, Frame3D.At(new Point3D(-5, -5, -0.5))).Value.Shape
                    - global::Kerf.Construction.Primitives.Cylinder(1, 1, Frame3D.At(new Point3D(0, 0, -0.5))).Value.Shape;
        var holeEdges = plate.Edges().Where(GeometryKind.Circle);
        Assert.True(holeEdges.OrderBy(Axis3D.ZAxis).Last().IsForward);
        Assert.False(holeEdges.OrderBy(Axis3D.ZAxis)[0].IsForward);
        var e = default(Edge);
        Assert.Throws<InvalidOperationException>(() => e.IsForward);
    }

    [Fact]
    public void Offset2D()
    {
        var baseWire = global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0)], closed: false).Value;
        var corner = baseWire.Vertices().GroupBy(Axis3D.YAxis)[0].OrderBy(Axis3D.XAxis)[^1];
        baseWire = baseWire.Fillet2DOrThrow(0.4, [corner]);
        var offsetWire = baseWire.Offset2D(0.1, side: Side.Left);
        Assert.True(offsetWire.IsClosed);
        Assert.Equal(6, offsetWire.Edges().Where(GeometryKind.Line).Count);
        Assert.Equal(2, offsetWire.Edges().Where(GeometryKind.Circle).Count);
        var offsetWireRight = baseWire.Offset2D(0.1, side: Side.Right);
        Check.AlmostEqual(0.5, offsetWireRight.Edges().Where(GeometryKind.Circle).OrderBy(ShapeKey.Radius)[^1].Radius!.Value, 4);
    }

    [Fact]
    public void EdgesTopoParent()
    {
        var phoneCasePlan = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-80 * 0.5, 80 * 0.5), new Interval(-150 * 0.5, 150 * 0.5)), checkResult: true).Value - global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(-20, 55, 0))))), (new Interval(-25 * 0.5, 25 * 0.5), new Interval(-25 * 0.5, 25 * 0.5)), checkResult: true).Value;
        var phoneCase = Ops.Extrude(phoneCasePlan, 2).Value;
        var windowEdges = phoneCase.Faces().OrderBy(Axis3D.ZAxis)[^1].InnerWires()[0].Edges();
        var phoneCaseF = Ops.Fillet(phoneCase, windowEdges, 1).Value;
        Assert.True(phoneCaseF.Volume < phoneCase.Volume);
        var perimeter = phoneCaseF.Faces().OrderBy(Axis3D.ZAxis)[^1].OuterWire().Value.Edges();
        var phoneCaseFF = Ops.Fillet(phoneCaseF, perimeter, 1).Value;
        Assert.True(phoneCaseFF.Volume < phoneCaseF.Volume);
    }

    [Fact]
    public void Offset2DSidesOnAnyPlane()
    {
        // Left and right are those of the plane the wire was made on: the inside of a left turn is on the left
        var corner = CurveObjects.Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 8, 0));
        var tilted = Frame3D.XY.Rotated(Angle.FromDegrees(30), Angle.FromDegrees(20), Angle.FromDegrees(0)).Offset(5);
        foreach (Frame3D plane in new[] { Frame3D.XY, Frame3D.XZ, Frame3D.YZ, tilted })
        {
            var placed = plane * corner;
            var left = placed.Offset2D(1, side: Side.Left, closed: false);
            var right = placed.Offset2D(1, side: Side.Right, closed: false);
            Check.AlmostEqual(16, left.Length, 5);
            Check.AlmostEqual(16 + 2 + Math.PI / 2, right.Length, 5);
            foreach (var offsetWire in new[] { left, right })
                foreach (var vertex in offsetWire.Vertices())
                    Check.AlmostEqual(0, plane.ToLocalCoordinates(vertex).Z, 5);
        }
    }

    [Fact]
    public void Offset2DClosedWireSides()
    {
        // Issue #739: a closed wire has an inside and an outside, which are its left and right according to the way
        // round it runs
        var counterClockwise = CurveObjects.Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 8, 0), new Point3D(0, 8, 0), new Point3D(0, 0, 0));
        var clockwise = CurveObjects.Polyline(new Point3D(0, 0, 0), new Point3D(0, 8, 0), new Point3D(10, 8, 0), new Point3D(10, 0, 0), new Point3D(0, 0, 0));
        double inside = 2 * (9.5 + 7.5), outside = 2 * (10 + 8) + 0.5 * Math.PI;
        foreach (Frame3D plane in new[] { Frame3D.XY, Frame3D.XZ })
            foreach (var (wire, left, right) in new[] { (counterClockwise, inside, outside), (clockwise, outside, inside) })
            {
                var placed = plane * wire;
                Check.AlmostEqual(left, placed.Offset2D(0.25, side: Side.Left).Length, 5);
                Check.AlmostEqual(right, placed.Offset2D(0.25, side: Side.Right).Length, 5);
            }
    }

    [Fact]
    public void Offset2DCollapsedSide()
    {
        // Issue #1091: beyond its radius an arc has no offset on the inside
        var arc = CurveObjects.CenterArc(new Point3D(0, 0, 0), 5, 0, 90);
        var outside = arc.Offset2D(8, side: Side.Right, closed: false);
        Check.AlmostEqual(13 * Math.PI / 2, outside.Length, 5);
        var e = KerfAssert.Throws<ArgumentException>(() => arc.Offset2D(8, side: Side.Left, closed: false));
        Assert.Contains("LEFT side", e.Message);
    }

    [Fact]
    public void Offset2DStraightLine()
    {
        // Issue #604: a straight line is offset in the plane it was made on
        var onXz = Frame3D.XZ * global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 10, 0)).Value;
        var around = onXz.Offset2D(1);
        Check.AlmostEqual(2 * Math.Sqrt(200) + 2 * Math.PI, around.Length, 5);
        Check.AlmostEqual(0, around.BoxWithWarnings().Size.Y, 5);

        var left = (Frame3D.XZ * global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value).Offset2D(1, side: Side.Left, closed: false);
        Check.AlmostEqual(new Point3D(5, 0, 1), left.PositionAt(0.5), 5);

        // a line with nothing to say which plane it is in takes one
        var inSpace = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 10)).Value;
        var given = inSpace.Offset2D(1, frame: Frame3D.XZ);
        Check.AlmostEqual(0, given.BoxWithWarnings().Size.Y, 5);
        // without one the kernel picks the plane, as it always has
        var eitherSide = new[] { Side.Left, Side.Right }.Select(side => inSpace.Offset2D(1, side: side, closed: false)).ToList();
        foreach (var sideLine in eitherSide)
            Check.AlmostEqual(inSpace.Length, sideLine.Length, 5);
        var apart = (eitherSide[0].PositionAt(0.5) - eitherSide[1].PositionAt(0.5)).Magnitude;
        Check.AlmostEqual(2, apart, 5);
    }

    [Fact]
    public void CommonPlane()
    {
        // Straight and circular lines
        var l = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(5, 0, 0)).Value;
        var c = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XZ, 2), Angle.FromDegrees(-90), Angle.FromDegrees(90)).Value).Value;
        var common = l.CommonPlane(c)!.Value;
        Check.AlmostEqual(0, common.ZDirection.X, 5);
        Check.AlmostEqual(1, Math.Abs(common.ZDirection.Y), 5);   // the direction isn't known
        Check.AlmostEqual(0, common.ZDirection.Z, 5);

        // Co-axial straight lines
        var l1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value;
        var l2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0.25, 0.25, 0), new Point3D(0.75, 0.75, 0)).Value;
        common = l1.CommonPlane(l2)!.Value;
        // the z_dir isn't know
        Check.AlmostEqual(0, common.XDirection.Z, 5);

        // Parallel lines
        l1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        l2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 1, 0), new Point3D(1, 1, 0)).Value;
        common = l1.CommonPlane(l2)!.Value;
        Check.AlmostEqual(0, common.ZDirection.X, 5);
        Check.AlmostEqual(0, common.ZDirection.Y, 5);
        Check.AlmostEqual(1, Math.Abs(common.ZDirection.Z), 5);   // the direction isn't known

        // Many lines
        var edges = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / 2.0, 0))], closed: true).Value.Edges();
        common = edges[0].CommonPlane(edges[1..])!.Value;
        Check.AlmostEqual(0, common.ZDirection.X, 5);
        Check.AlmostEqual(0, common.ZDirection.Y, 5);
        Check.AlmostEqual(1, Math.Abs(common.ZDirection.Z), 5);   // the direction isn't known

        // Wire and Edges
        var circle = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.YZ, 1)).Value]).Value;
        var lines = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.YZ.FromLocalCoordinates(new Point3D(2 / 2.0, 2 / 2.0, 0)), Frame3D.YZ.FromLocalCoordinates(new Point3D(2 / 2.0, 2 / -2.0, 0)), Frame3D.YZ.FromLocalCoordinates(new Point3D(2 / -2.0, 2 / -2.0, 0)), Frame3D.YZ.FromLocalCoordinates(new Point3D(2 / -2.0, 2 / 2.0, 0))], closed: true).Value.Edges();
        common = circle.CommonPlane(lines)!.Value;
        Check.AlmostEqual(1, Math.Abs(common.ZDirection.X), 5);   // the direction isn't known
        Check.AlmostEqual(0, common.ZDirection.Y, 5);
        Check.AlmostEqual(0, common.ZDirection.Z, 5);
    }

    [Fact]
    public void EdgeVolume()
    {
        var edge = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 0)).Value;
        Check.AlmostEqual(0, edge.Volume, 5);
    }

    [Fact]
    public void WireVolume()
    {
        var wire = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value;
        Check.AlmostEqual(0, wire.Volume, 5);
    }

    [Fact]
    public void Edges()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var topX = box.Faces().OrderBy(Axis3D.ZAxis).Last().Edges().OrderBy(Axis3D.XAxis).Last();
        Check.Same(box, box.Edges().Origin!);
        Check.Is<Edge>(topX);
        Check.AlmostEqual(new Point3D(1, 0.5, 1), topX.Center(), 5);
    }

    [Fact]
    public void EdgesTopoPath()
    {
        // An extracted shape records the whole route it was selected by, so an edge knows the face it was picked off
        // as well as the solid
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var face = box.Faces().OrderBy(Axis3D.XAxis).Last();
        var edges = face.Edges().OrderBy(Axis3D.YAxis);
        Check.Same(face, edges.Origin!);
        Check.Same(box, box.Faces().OrderBy(Axis3D.XAxis).Origin!);
        Check.Same(edges[0], edges[0..1].SingleEdge());

        Check.Same(edges[0], edges[0].Vertices().Origin!);
    }

    [Fact]
    public void IsClosed()
    {
        Assert.True(global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value.IsClosed);
        Assert.True(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.OuterWire().Value.IsClosed);
        Assert.False(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value.IsClosed);
        var e = default(Edge);
        Assert.Throws<InvalidOperationException>(() => e.IsClosed);
    }

    [Fact]
    public void Add()
    {
        var e = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var ePlus = e + Array.Empty<Shape>();
        Assert.True(e.IsSame(ePlus.Edges()[0]));
        KerfAssert.Throws<ArgumentNullException>(() => e + (ModelShape)null!);
    }

    [Fact]
    public void DerivativeAt() =>
        Check.AlmostEqual(new Vector3D(0, 0, 0), global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value.DerivativeAt(new Point3D(0, 0, 0), 2), 5);

    [Fact]
    public void Split()
    {
        // nothing to split leaves nothing on either side
        Assert.Empty(default(Edge).Split(Frame3D.XZ.Offset(0.5)));
        var (top, bottom) = default(Edge).SplitBoth(Frame3D.XZ.Offset(0.5));
        Assert.True(top.Count == 0 && bottom.Count == 0);
        Assert.Empty(default(Edge).Split(Frame3D.XZ.Offset(0.5), Keep.All));
        var e = KerfAssert.Throws<ArgumentException>(() => global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value.Split(default(Face)));
        Assert.Contains("empty tool", e.Message);
    }

    [Fact]
    public void Extrude()
    {
        var pnt = default(Vertex);
        Assert.ThrowsAny<ArgumentException>(() => (Edge)global::Kerf.Construction.Sweeps.Extrude(pnt, new Vector3D(0, 0, 1)).Value.Shape);
    }
}

public class CurvatureCombTests
{
    [Fact]
    public void RaisesIfNotOnXY()
    {
        var lineXz = CurveObjects.Polyline(new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(0, 0, 1));
        Assert.Throws<InvalidOperationException>(() => lineXz.CurvatureComb());
    }

    [Fact]
    public void EmptyCurve()
    {
        var c = default(Edge);
        Assert.Throws<InvalidOperationException>(() => c.CurvatureComb());
    }

    [Fact]
    public void CircleConstantHeightAndCount()
    {
        const double radius = 5.0;
        const int count = 64;
        const double maxTooth = 2.0;

        // A closed circle in the XY plane
        var c = CurveObjects.CenterArc(new Point3D(0, 0, 0), radius, 0, 360);
        var comb = c.CurvatureComb(count: count, maxToothSize: maxTooth);

        // For a closed curve the endpoint is excluded but there are still `count` samples
        Assert.Equal(count, comb.Count);

        // On a circle, kappa = 1/R, so all teeth have the same length, max_tooth
        Assert.All(comb, edge => Assert.True(Math.Abs(edge.Length - maxTooth) <= Constants.Tolerance));

        // The teeth are radial (perpendicular to the tangent), aligned with start_point - center
        var center = new Point3D(0, 0, 0);
        int step = Math.Max(1, comb.Count / 8);
        for (int i = 0; i < comb.Count; i += step)
        {
            var p0 = comb[i].PositionAt(0.0);
            var p1 = comb[i].PositionAt(1.0);
            var toothDir = (p1 - p0).Normalized();
            var radial = (p0 - center).Normalized();
            // either direction (outward or inward): check they're colinear
            Assert.True(toothDir.Cross(radial).Magnitude <= 1e-3);
        }
    }

    [Fact]
    public void LineNearZeroTeethAndCount()
    {
        // Straight segment in XY: curvature is 0 everywhere
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value;

        var comb = line.CurvatureComb(count: 25, maxToothSize: 3.0);

        Assert.Empty(comb);   // They are 0 length so skipped
    }

    [Fact]
    public void OpenArcCountAndVariation()
    {
        // Open arc: teeth count == requested count
        var arc = CurveObjects.CenterArc(new Point3D(0, 0, 0), 5, 0, 180);   // open, CCW half-circle
        const int count = 40;
        var comb = arc.CurvatureComb(count: count, maxToothSize: 1.0);
        Assert.Equal(count, comb.Count);
        // For a circular arc, curvature is constant, so the lengths are constant
        var lengths = comb.Select(e => e.Length).ToList();
        Assert.True(lengths.Max() - lengths.Min() <= 1e-6);
    }
}
