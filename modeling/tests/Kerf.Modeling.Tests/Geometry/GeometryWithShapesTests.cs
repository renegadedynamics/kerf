// Ported from build123d tests/test_direct_api/test_axis.py, test_plane.py, test_bound_box.py,
// test_oriented_bound_box.py, test_vector.py, test_location.py, test_rotation.py and test_matrix.py: the cases
// that need topology, which the Geometry/*Tests.cs ports left out. One class per source file. Omitted:
// - test_axis: the bad-edge ValueError and Axis(gp_ax1=edge) TypeError in test_axis_init: the compiler rules them
//   out (an Edge can't wrap a vertex; the other constructors take no edge).
// - test_plane: Plane(edge), to_local_coords("box"), shift_origin(edge) TypeErrors: the compiler rules them out.
// - test_plane: copy.deepcopy of a plane: planes are immutable.
// - test_plane_from_face_with_origin_warns: Plane(face) takes no origin in the port.
// - test_shift_origin_axis/_vertex/_vector: the BuildPart (insert, a BuildSketch on the plane, a subtracting extrude)
//   is written in algebra form.
// - test_local_coords_of_an_unknown_shape_type: a Solid can't be made to wrap a TopoDS_CompSolid.
// - test_bound_box test_constructor_errors: argument-type validation is the compiler's job.
// - test_bound_box find_outside_box_2d (in test_basic_bounding_box): deprecated, not ported.
// - test_combined_center_of_boundbox: empty in Python.
// - test_oriented_bound_box test_requires_a_bnd_obb_or_a_shape: argument-type validation.
// (test_location test_intersection's e1.intersect("line") is kept as the ArgumentException the port's object
// overload throws.)
// - test_rotation.py and test_matrix.py: no cases use topology.
using Ops = Kerf.Modeling.Operations;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

file static class Objects
{
    /// <summary>build123d's Box(l, w, h): centred on the origin.</summary>
    public static Solid Box(double l, double w, double h) => global::Kerf.Construction.Primitives.Box(l, w, h, Frame3D.At(new Point3D(-l / 2, -w / 2, -h / 2))).Value.Shape;
}

public class AxisWithShapesTests
{
    [Fact]
    public void AxisInit()
    {
        var axis = Axis3D.Of(global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 2, 3), new Point3D(1, 2, 4)).Value);
        Check.AlmostEqual(new Point3D(1, 2, 3), axis.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), axis.Direction, 5);

        axis = Axis3D.Of(global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 2, 3), new Point3D(1, 2, 4)).Value);
        Check.AlmostEqual(new Point3D(1, 2, 3), axis.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), axis.Direction, 5);
    }

    [Fact]
    public void AxisAsEdge()
    {
        var edge = global::Kerf.Construction.ShapeFactory.FromCurve(new LineCurve3D(Axis3D.XAxis.Origin, Axis3D.XAxis.Direction)).Value;
        Check.Is<Edge>(edge);
        var common = (edge & global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value).SingleEdge();
        Check.AlmostEqual(1, common.Length, 5);
    }

    [Fact]
    public void AxisIntersect()
    {
        var common = Axis3D.XAxis.Intersect(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value).SingleEdge();
        Check.AlmostEqual(1, common.Length, 5);
        common = (Axis3D.XAxis.Intersect(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value)).SingleEdge();
        Check.AlmostEqual(1, common.Length, 5);

        var arc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 20), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        var ax0 = Axis3D.Through(new Point3D(-20, 30, 0), new Vector3D(4, -3, 0));
        var intersections = arc.Intersect(ax0).Vertices().OrderBy(Axis3D.XAxis);
        Check.TupleAlmostEqual([-5.6, 19.2, 0], Check.Of(intersections[0].Point), 4);
        Check.TupleAlmostEqual([20, 0, 0], Check.Of(intersections[1].Point), 4);

        intersections = ax0.Intersect(arc).Vertices().OrderBy(Axis3D.XAxis);
        Check.TupleAlmostEqual([-5.6, 19.2, 0], Check.Of(intersections[0].Point), 4);
        Check.TupleAlmostEqual([20, 0, 0], Check.Of(intersections[1].Point), 4);

        var l = (global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 1), new Point3D(0, 0, 2)).Value).PlacementAt(1);
        var i = Assert.IsType<Placement>(Axis3D.ZAxis.Intersect(l));
        Check.AlmostEqual(l.Origin, i.Origin, 5);
        Check.AlmostEqual(l.Orientation, i.Orientation, 5);

        Assert.Null(Axis3D.ZAxis.Intersect(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 1), new Point3D(1, 0, 0)).Value.PlacementAt(1)));
        Assert.Null(Axis3D.ZAxis.Intersect(global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 1), new Point3D(1, 0, 2)).Value.PlacementAt(1)));
    }
}

public class PlaneWithShapesTests
{
    static readonly double R2 = Math.Sqrt(2) / 2;

    [Fact]
    public void PlaneInit()
    {
        // From a face
        var f = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value.Located(Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees(45), Angle.FromDegrees(0), Angle.FromDegrees(45)));
        var pFromFace = Frame3D.Of(f);
        var pln = new Plane3D(new CoordinateSystem(pFromFace));
        foreach (Frame3D p in new[] { pFromFace, Frame3D.Of(f), Frame3D.Of(pln) })
        {
            Check.AlmostEqual(new Point3D(1, 2, 3), p.Origin, 6);
            Check.AlmostEqual(new Vector3D(R2, 0.5, 0.5), p.XDirection, 6);
            Check.AlmostEqual(new Vector3D(-R2, 0.5, 0.5), p.YDirection, 6);
            Check.AlmostEqual(new Vector3D(0, -R2, R2), p.ZDirection, 6);
            Check.AlmostEqual(Check.LocationOf(f).Origin, Placement.FromFrame(p).Origin, 6);
            Check.AlmostEqual(Check.LocationOf(f).Orientation, Placement.FromFrame(p).Orientation, 6);
        }

        // From a face with an x direction
        f = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        Vector3D x = new Vector3D(1, 1, 0), y = new Vector3D(-1, 1, 0);
        foreach (Frame3D p in new[] { Frame3D.Of(f, x), Frame3D.Of(f, x), Frame3D.Of(f, x) })
        {
            Check.AlmostEqual(new Point3D(0, 0, 0), p.Origin, 6);
            Check.AlmostEqual(x.Normalized(), p.XDirection, 6);
            Check.AlmostEqual(y.Normalized(), p.YDirection, 6);
            Check.AlmostEqual(new Vector3D(0, 0, 1), p.ZDirection, 6);
        }

        // From planar faces of surface types other than Geom_Plane: this loft's trapezoid faces are B-spline surfaces
        var loftedSolid = (Solid)global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Wire>)[global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-3 * 0.5, 3 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.SingleWire(), Placement.Translation(0, 0, 1) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.SingleWire()]).Select(shape => ((IShape)shape).AsShape())]).Value.Shape;   // Rectangle(...).wire()
        (Direction3D X, Direction3D Y, Direction3D Z)[] expected =
        [
            (Axis3D.XAxis.Direction, Axis3D.ZAxis.Direction, -Axis3D.YAxis.Direction),   // trapezoid face, negative y
            (-Axis3D.XAxis.Direction, Axis3D.ZAxis.Direction, Axis3D.YAxis.Direction),   // trapezoid face, positive y
        ];
        var faces = loftedSolid.Faces().ParallelTo(Frame3D.XZ).OrderBy(Axis3D.YAxis);
        Assert.Equal(2, faces.Count);
        for (int i = 0; i < faces.Count; i++)
        {
            var p = Frame3D.Of(faces[i]);
            var face = faces[i];
            var centre = global::Kerf.Measurement.MeasureOperations.MassProperties(face, global::Kerf.Measurement.Dimension.Area).CenterOfMass;
            Check.AlmostEqual(centre, p.Origin, 6);
            Check.AlmostEqual(expected[i].X.ToVector(), p.XDirection, 6);
            Check.AlmostEqual(expected[i].Y.ToVector(), p.YDirection, 6);
            Check.AlmostEqual(expected[i].Z.ToVector(), p.ZDirection, 6);
        }
    }

    [Fact]
    public void PlaneMulShape()
    {
        var p = Frame3D.XY.Offset(2);
        Assert.Equal(Objects.Box(1, 2, 3).Translated(new Vector3D(0, 0, 2)).Bounds().Value.Describe(),
                     (p * Objects.Box(1, 2, 3)).Bounds().Value.Describe());
    }

    [Fact]
    public void PlaneMethods()
    {
        var p = Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0));
        var localBox = p.ToLocalCoordinates(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape);
        var vertices = localBox.Vertices();
        double[][] targets =
        [
            [0, -1, 0], [0, 0, 0], [0, -1, 1], [0, 0, 1],
            [1, -1, 0], [1, 0, 0], [1, -1, 1], [1, 0, 1],
        ];
        Assert.Equal(targets.Length, vertices.Count);
        for (int i = 0; i < targets.Length; i++)
            Check.TupleAlmostEqual(targets[i], [vertices[i].X, vertices[i].Y, vertices[i].Z], 7);
    }

    [Fact]
    public void LocalizeVertex()
    {
        var random = new Random();
        double x = random.NextDouble(), y = random.NextDouble(), z = random.NextDouble();
        var vertex = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(x, y, z));
        Check.AlmostEqual(new Point3D(y, z, x), Frame3D.YZ.ToLocalCoordinates(vertex).Point, 5);
        Check.AlmostEqual(new Point3D(y, z, x), Frame3D.YZ.ToLocalCoordinates(vertex).Point, 5);
    }

    [Fact]
    public void FromNonPlanarFace()
    {
        Assert.IsType<Frame3D>(Frame3D.Of(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value));
        var cyl = global::Kerf.Construction.Primitives.Cylinder(1, 4).Value.Shape.Faces().WhereNot(GeometryKind.Plane)[0];
        KerfAssert.Throws<ArgumentException>(() => Frame3D.Of(cyl));
    }

    [Fact]
    public void ShiftOriginAxis()
    {
        var cyl = new Cylinder(1, 2, align: Align.Minimum);
        var top = cyl.Faces().OrderBy(Axis3D.ZAxis)[^1];
        var pln = Frame3D.Of(top).ShiftOrigin(Axis3D.ZAxis);
        var p = cyl - Ops.Extrude(pln * (Placement.Translation(1, 1) * new Circle(0.5)), -2).Value;
        Check.AlmostEqual(Math.PI * (1 - 0.5 * 0.5) * 2, p.Volume, 5);
    }

    [Fact]
    public void ShiftOriginVertex()
    {
        var box = new Box(1, 1, 1, align: Align.Minimum);
        var front = box.Faces().OrderBy(Axis3D.XAxis)[^1];
        var pln = Frame3D.Of(front).ShiftOrigin(front.Vertices().GroupBy(Axis3D.ZAxis)[^1].OrderBy(Axis3D.YAxis)[^1]);
        var p = box - Ops.Extrude(pln * (Placement.Translation(-0.5, 0.5) * new Circle(0.5)), -1).Value;
        Check.AlmostEqual(1 - Math.PI * 0.5 * 0.5 * 1, p.Volume, 5);
    }

    [Fact]
    public void ShiftOriginVector()
    {
        var plate = new Box(4, 4, 2);
        var b = Ops.Fillet(plate, plate.Edges().ParallelTo(Axis3D.ZAxis), 0.5).Value;
        var top = b.Faces().OrderBy(Axis3D.ZAxis)[^1];
        var reference = top.Edges().Where(GeometryKind.Circle).GroupBy(Axis3D.XAxis)[^1].OrderBy(Axis3D.YAxis)[0].ArcCenter!.Value;
        var pln = Frame3D.Of(top, new Vector3D(0, 1, 0)).ShiftOrigin(reference);
        var p = b - Ops.Extrude(pln * (Placement.Translation(0.5, 0.5) * new Rectangle(2, 2, align: Align.Minimum)), -1).Value;
        Check.AlmostEqual(b.Volume - 2 * 2 * 1, p.Volume, 5);
    }

    [Fact]
    public void ShiftOriginError() => KerfAssert.Throws<ArgumentException>(() => Frame3D.XY.ShiftOrigin(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 1, 1))));

    [Fact]
    public void PlaneIntersect()
    {
        var section = Frame3D.XY.Intersect(global::Kerf.Construction.Primitives.Box(1, 2, 3, Frame3D.XY.Offset(-1.5)).Value.Shape);
        Assert.Empty(section.Solids());
        Assert.Single(section.Faces());
        Check.AlmostEqual(2, section.SingleFace().Area);

        section = Frame3D.XY.Intersect(global::Kerf.Construction.Primitives.Box(1, 2, 3, Frame3D.XY.Offset(-1.5)).Value.Shape);
        Assert.Empty(section.Solids());
        Assert.Single(section.Faces());
        Check.AlmostEqual(2, section.SingleFace().Area);
    }
}

public class BoundBoxWithShapesTests
{
    static BoundingBox Box(Point3D min, Point3D max)
    {
        var box = new global::Kerf.Geometry.BoundingBox(new global::Kerf.Geometry.Point3D(min.X, min.Y, min.Z),
                                                       new global::Kerf.Geometry.Point3D(max.X, max.Y, max.Z));
        return box;
    }

    [Fact]
    public void ShapeConstructor()
    {
        var shape = global::Kerf.Construction.Primitives.Box(1, 2, 3).Value.Shape;
        var expected = shape.Bounds().Value;
        var bbox = shape.Bounds().Value;
        Check.AlmostEqual(expected.Minimum, bbox.Minimum, 7);
        Check.AlmostEqual(expected.Maximum, bbox.Maximum, 7);

        var expectedNonoptimal = shape.Bounds(optimal: false).Value;
        var bboxNonoptimal = shape.Bounds(optimal: false).Value;
        Check.AlmostEqual(expectedNonoptimal.Minimum, bboxNonoptimal.Minimum, 7);
        Check.AlmostEqual(expectedNonoptimal.Maximum, bboxNonoptimal.Maximum, 7);
    }

    [Fact]
    public void EmptyShapeConstructor()
    {
        var emptyShape = default(Solid);
        var expected = emptyShape.BoxWithWarnings();
        var bbox = emptyShape.BoxWithWarnings();
        Assert.True(bbox.IsEmpty);
        Assert.Equal(expected, bbox);   // the kernel's box has no corners when empty, where the layer's had the origin
        Assert.Throws<InvalidOperationException>(() => bbox.Minimum);
        Assert.Equal(expected.Size, bbox.Size);
    }

    [Fact]
    public void EmptyBoxPredicates()
    {
        var empty = default(Solid).BoxWithWarnings();
        var box = Box(new Point3D(0, 0, 0), new Point3D(1, 1, 1));
        Assert.False(empty.Covers(box));
        Assert.False(empty.CoveredBy(box));
        Assert.False(empty.Contains(box));
        Assert.False(empty.ContainsProperly(box));
        Assert.False(empty.Within(box));
        Assert.False(empty.IntersectsNear(box));
        Assert.True(empty.Disjoint(box));
        Assert.False(empty.Touches(box));
        Assert.False(empty.Overlaps(box));
    }

    [Fact]
    public void BasicBoundingBox()
    {
        var v = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 1, 1));
        var v2 = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(2, 2, 2));
        Assert.IsType<BoundingBox>(v.Bounds().Value);
        Assert.IsType<BoundingBox>(v2.Bounds().Value);

        var bb1 = v.Bounds().Value.Union(v2.Bounds().Value);
        // OCC uses some approximations
        Check.AlmostEqual(1.0, bb1.Size.X, 1);
        Check.AlmostEqual(1.0, bb1.Measure, 5);

        // Adding to an existing bounding box
        var v0 = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0));
        var bb2 = v0.Bounds().Value.Union(v.Bounds().Value);
        var bb3 = bb1.Union(bb2);
        Check.AlmostEqual(new Vector3D(2, 2, 2), bb3.Size, 7);
        Check.AlmostEqual(8, bb3.Measure, 5);

        bb3 = bb2.Including(new Point3D(3, 3, 3));
        Check.AlmostEqual(new Vector3D(3, 3, 3), bb3.Size, 7);
        bb3 = bb2.Including(new Point3D(3, 3, 3));
        Check.AlmostEqual(new Vector3D(3, 3, 3), bb3.Size, 7);

        // 2D bounding boxes
        bb2 = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)).Bounds().Value.Union(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(3, 3, 0)).Bounds().Value);
        Check.AlmostEqual(9, bb2.Measure, 5);

        // A box from a shape: low accuracy, as the box is a little larger than the shape
        var cylinder = global::Kerf.Construction.Primitives.Cylinder(1, 1).Value.Shape;
        bb1 = cylinder.Bounds(optimal: false).Value;
        Check.AlmostEqual(new Vector3D(2, 2, 1), bb1.Size, 1);

        var small = global::Kerf.Construction.Primitives.Cylinder(0.5, 0.5).Value.Shape.Translated(new Vector3D(0, 0, 0.1));
        bb2 = small.Bounds(optimal: false).Value;
        Assert.True(bb2.Within(bb1));
    }

    [Fact]
    public void BoundingBoxRepr() =>
        Assert.Equal("bbox: 0 <= x <= 1, 0 <= y <= 1, 0 <= z <= 1", global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Bounds().Value.Describe());

    [Fact]
    public void CenterOfBoundbox() => Check.AlmostEqual(new Point3D(0.5, 0.5, 0.5), global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Bounds().Value.Center, 5);

    [Fact]
    public void CleanBoundbox()
    {
        var s = global::Kerf.Construction.Primitives.Sphere(3).Value.Shape;
        Check.AlmostEqual(new Vector3D(6, 6, 6), s.Bounds().Value.Size, 5);
        // A mesh no longer changes the shape (the kernel meshes in an overlay): meshing leaves the box clean
        s.Triangulate(1e-3);
        Check.AlmostEqual(new Vector3D(6, 6, 6), s.Bounds().Value.Size, 5);
    }
}

public class OrientedBoundBoxWithShapesTests
{
    [Fact]
    public void SizeAndDiagonal()
    {
        var obb = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.OrientedBounds().Value;
        var size = obb.Size;
        Check.AlmostEqual(1.0, size.X, 6);
        Check.AlmostEqual(1.0, size.Y, 6);
        Check.AlmostEqual(1.0, size.Z, 6);
        Check.AlmostEqual(Math.Sqrt(3), obb.Diagonal, 6);
    }

    [Fact]
    public void Center()
    {
        var center = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.OrientedBounds().Value.Center;
        Check.AlmostEqual(0.5, center.X, 6);
        Check.AlmostEqual(0.5, center.Y, 6);
        Check.AlmostEqual(0.5, center.Z, 6);
    }

    [Fact]
    public void DirectionsAreUnitVectors()
    {
        var obb = (Placement.Rotation(Angle.FromDegrees(45), Angle.FromDegrees(45), Angle.FromDegrees(0)) * global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape).OrientedBounds().Value;
        foreach (var direction in new[] { obb.XDirection, obb.YDirection, obb.ZDirection })
            Check.AlmostEqual(1.0, direction.ToVector().Magnitude, 6);
    }

    [Fact]
    public void IsOutside()
    {
        var obb = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.OrientedBounds().Value;
        Assert.False(!obb.Contains(obb.Center));
        Assert.True(!obb.Contains(new Point3D(10, 10, 10)));
    }

    [Fact]
    public void IsCompletelyInside()
    {
        var largeObb = global::Kerf.Construction.Primitives.Box(2, 2, 2).Value.Shape.OrientedBounds().Value;
        var smallObb = (Placement.Translation(0.5, 0.5, 0.5) * global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape).OrientedBounds().Value;
        Assert.True(largeObb.Contains(smallObb));
        Assert.False(smallObb.Contains(largeObb));
    }

    [Fact]
    public void Plane()
    {
        // The plane's orientation may not be consistent across platforms
        var rect = Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(10)) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        var pln = rect.OrientedBounds().Value.Frame;
        Check.AlmostEqual(1.0, Math.Abs(pln.ZDirection.Dot(new Vector3D(0, 0, 1))), 6);
        Assert.Contains(new[] { pln.XDirection, pln.YDirection, pln.ZDirection },
                        d => Math.Abs(d.Dot(new Vector3D(1, 0, 0).Rotated(Axis3D.ZAxis, Angle.FromDegrees(10)))) > 0.999);
    }

    [Fact]
    public void Repr()
    {
        // The kernel's box, since 0.11 (Kerf.Modeling's OrientedBox merged into it): its centre, axes and half-size
        var rep = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.OrientedBounds().Value.ToString();
        Assert.StartsWith("OrientedBox(centre ", rep, StringComparison.Ordinal);
        Assert.Contains(", half-size ", rep, StringComparison.Ordinal);
        Assert.Equal("OrientedBox(empty)", OrientedBox.Empty.ToString());
    }

    [Fact]
    public void RotatedCubeCorners()
    {
        var obb = (Placement.Rotation(Angle.FromDegrees(45), Angle.FromDegrees(45), Angle.FromDegrees(45)) * Objects.Box(2, 2, 2)).OrientedBounds().Value;
        var corners = obb.DistinctCorners;
        Assert.Equal(8, corners.Count);
        var center = obb.Center;
        foreach (var corner in corners)
            Check.AlmostEqual(Math.Sqrt(3), (corner - center).Magnitude, 6);
    }

    [Fact]
    public void PlanarFaceCorners()
    {
        var corners = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value.OrientedBounds().Value.DistinctCorners;
        var uniquePoints = corners.Select(pt => (Math.Round(pt.X, 6), Math.Round(pt.Y, 6), Math.Round(pt.Z, 6))).ToHashSet();
        Assert.Equal(4, uniquePoints.Count);

        // Orientation
        foreach (Frame3D pln in new[] { Frame3D.XY, Frame3D.XZ, Frame3D.YZ })
        {
            var rect = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(pln))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
            var poly = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([.. rect.OrientedBounds().Value.DistinctCorners], closed: true).Value).Value;   // Polygon(*corners, align=None)
            var area = rect.Intersect(poly).Faces().Sum(f => f.Area);
            Check.AlmostEqual(rect.Area, area, 5);
        }

        foreach (var face in Objects.Box(1, 2, 3).Faces())
        {
            var poly = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([.. face.OrientedBounds().Value.DistinctCorners], closed: true).Value).Value;
            var area = face.Intersect(poly).Faces().Sum(f => f.Area);
            Check.AlmostEqual(face.Area, area, 5);
        }
    }

    [Fact]
    public void LineCorners()
    {
        var corners = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value.OrientedBounds().Value.DistinctCorners;
        var uniquePoints = corners.Select(pt => (Math.Round(pt.X, 6), Math.Round(pt.Y, 6), Math.Round(pt.Z, 6))).ToHashSet();
        Assert.Equal(2, uniquePoints.Count);

        // Orientation
        foreach (var end in new Point3D[] { new Point3D(1, 0, 0), new Point3D(0, 1, 0), new Point3D(0, 0, 1) })
        {
            corners = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), end).Value.OrientedBounds().Value.DistinctCorners;
            Assert.Equal(2, corners.Count);
            Assert.Contains(corners, c => c.IsNear(end));
        }
    }

    [Fact]
    public void Location()
    {
        var obb = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.OrientedBounds().Value;
        var loc = obb.Placement;
        Assert.IsType<global::Kerf.Topology.Placement>(loc);

        var center = obb.Center;
        Check.AlmostEqual(center.X, loc.Origin.X, 6);
        Check.AlmostEqual(center.Y, loc.Origin.Y, 6);
        Check.AlmostEqual(center.Z, loc.Origin.Z, 6);

        var plane = obb.Frame;
        Check.TupleAlmostEqual(Check.Of(plane.XDirection), Check.Of(Axis3D.Through(loc.Frame.Origin, loc.Frame.XDirection).Direction), 6);
        Check.TupleAlmostEqual(Check.Of(plane.ZDirection), Check.Of(Axis3D.Through(loc.Frame.Origin, loc.Frame.ZDirection).Direction), 6);
    }
}

public class VectorWithShapesTests
{
    [Fact]
    public void VectorConstructors()
    {
        var vertex = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)).Moved(Placement.Translation(0, 0, 10));
        Check.AlmostEqual(new Point3D(0, 0, 10), vertex.Point, 4);
    }

    [Fact]
    public void Intersect()
    {
        var v1 = new Point3D(1, 2, 3);
        Check.AlmostEqual(new Point3D(1, 2, 3), ((v1.Intersect(global::Kerf.Construction.Primitives.Box(2, 4, 5).Value.Shape)).SingleVertex().Point), 5);
        Assert.Empty(v1.Intersect(global::Kerf.Construction.Primitives.Box(0.5, 0.5, 0.5).Value.Shape));
        Assert.Empty(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(-10, -10, -10)).Intersect(global::Kerf.Construction.Primitives.Box(0.5, 0.5, 0.5).Value.Shape));
    }
}

public class LocationWithShapesTests
{
    [Fact]
    public void MultIterable()
    {
        var locs = Placement.At(new Point3D(1, 2, 0)) * new GridPlacements(4, 4, 2, 1);
        Check.AlmostEqual(new Point3D(-1, 2, 0), locs[0].Origin, 5);
        Check.AlmostEqual(new Point3D(3, 2, 0), locs[1].Origin, 5);
    }

    [Fact]
    public void Intersection()
    {
        var e = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).Value;
        var l0 = e.PlacementAt(0);
        var l1 = e.PlacementAt(1);
        Assert.Null(l0.Intersect(l1));
        Assert.Equal(l1, l1.Intersect(l1));

        Check.AlmostEqual(new Point3D(1, 1, 1), Assert.IsType<Point3D>(l1.Intersect(new Point3D(1, 1, 1))), 5);
        Assert.Equal(l1, Assert.IsType<Placement>(l1.Intersect(Axis3D.Through(new Point3D(0.5, 0.5, 0.5), new Vector3D(1, 1, 1)))));

        var p = Frame3D.XY.Rotated(Angle.FromDegrees(45), Angle.FromDegrees(0), Angle.FromDegrees(0)).ShiftOrigin(new Point3D(1, 0, 0));
        var l = Placement.At(new Point3D(1, 0, 0)) * Placement.Rotation(new Axis3D(Point3D.Origin, (new Vector3D(1, 0, 0)).ToDirection()), Angle.FromDegrees(45));
        var i = Assert.IsType<Placement>(l.Intersect(p));
        Check.AlmostEqual(new Point3D(1, 0, 0), i.Origin, 5);
        Check.AlmostEqual(l.Orientation, i.Orientation, 5);

        var b = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        l = Placement.At(new Point3D(0.5, 0.5, 0.5)) * Placement.Rotation(new Axis3D(Point3D.Origin, (new Vector3D(1, 0, 0)).ToDirection()), Angle.FromDegrees(45));
        var vertex = Check.Is<Vertex>((l.Intersect(b)).SingleVertex());
        Check.AlmostEqual(new Point3D(0.5, 0.5, 0.5), vertex.Point, 5);

        var e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, -1, 0), new Point3D(2, 1, 0)).Value;
        var e2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 1, 0), new Point3D(2, -1, 0)).Value;
        var e3 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(2, 0, 0)).Value;
        var found = e1.Intersect(e2, e3);
        Check.AlmostEqual(new Point3D(1, 0, 0), (Check.Is<Vertex>(found[0]).Point), 5);

        var e4 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, -1, 0), new Point3D(1, 1, 0)).Value;
        var e5 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, -1, 0), new Point3D(2, 1, 0)).Value;
        Assert.Empty(e3.Intersect(e4, e5));

        Assert.Empty(b.Intersect(b.Moved(Placement.Translation(10))));

        // Common vertices (endpoint-endpoint contacts are touches, not intersections)
        e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        e2 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value;
        e3 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(2, 0, 0)).Value;
        found = e1.Intersect([e2], includeTouched: true);
        Assert.Single(found.Vertices());
        var v = found.SingleVertex();
        Assert.Equal((1.0, 0.0, 0.0), (v.X, v.Y, v.Z));
        found = e1.Intersect([e3], includeTouched: true);
        Assert.Single(found.Vertices());
        v = found.SingleVertex();
        Assert.Equal((1.0, 0.0, 0.0), (v.X, v.Y, v.Z));

        // With a plane
        e1 = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(2, 0, 0)).Value;
        var p1 = Frame3D.YZ.Offset(1);
        found = e1.Intersect(p1);
        Assert.Single(found.Vertices());
        v = found.SingleVertex();
        Assert.Equal((1.0, 0.0, 0.0), (v.X, v.Y, v.Z));

        e2 = global::Kerf.Construction.ShapeFactory.Line(p1.Origin, p1.Origin + 2 * p1.XDirection).Value;
        found = e2.Intersect(p1);
        Assert.Equal(2, found.Vertices().Count);
        Assert.Single(found.Edges());
        Check.AlmostEqual(2, found.SingleEdge().Length, 5);
    }
}
