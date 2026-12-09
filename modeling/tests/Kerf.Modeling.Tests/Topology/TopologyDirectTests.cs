// Unit 11J: the rest of what tools/direct-members.cs listed in Kerf.Modeling: shapes' moves and measures, selection,
// sheets, export options and small values. Each is named here and its result checked by a law or a worked value.
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class TopologyDirectTests
{
    private static Solid Cube(double size = 2) => global::Kerf.Construction.Primitives.Box(size, size, size).Value.Shape;

    private static Edge Segment(double x1, double y1, double x2, double y2) =>
        global::Kerf.Construction.ShapeFactory.Line(new Point3D(x1, y1, 0), new Point3D(x2, y2, 0)).Value;

    // ---- Moves ----

    [Fact]
    public void Moving_by_a_plane_puts_the_shape_on_that_plane()
    {
        Frame3D plane = Frame3D.XY.Offset(5);
        Solid moved = Cube().Moved(plane);
        Assert.Equal(5, moved.Bounds().Value.Minimum.Z, 7);
        Assert.Equal(8, moved.Volume, 7);
        Part part = new Box(2, 2, 2);
        Part movedPart = part.Moved(plane);
        Assert.Equal(5, movedPart.Center().Z, 7);
        Assert.Equal(0, part.Center().Z, 7);
    }

    [Fact]
    public void Setting_a_location_replaces_the_one_it_had()
    {
        Solid moved = Cube().Moved(Placement.At(new Point3D(9, 9, 9)));
        Solid placed = moved.Located(Placement.At(new Point3D(1, 0, 0)));
        Check.Near(new Point3D(1, 0, 0), placed.Bounds().Value.Minimum);
        Check.Near(new Point3D(9, 9, 9), moved.Bounds().Value.Minimum);
    }

    [Fact]
    public void An_object_scaled_unevenly_stays_its_class_and_measures_by_the_factors()
    {
        Part part = new Box(1, 1, 1);
        Part scaled = part.Scaled(new Vector3D(2, 3, 4), new Point3D(0, 0, 0));
        Assert.Equal(24, scaled.Volume, 6);
        Assert.Equal(1, part.Volume, 7);
        Assert.Throws<ArgumentException>(() => part.Scaled(new Vector3D(2, 0, 4)));
        // a flat sketch has nothing for a zero to collapse along its normal
        Sketch flat = new Rectangle(1, 2);
        Assert.Equal(4, ((Sketch)flat.Scaled(new Vector3D(2, 1, 0))).Area, 6);
    }

    [Fact]
    public void Explicit_conversions_of_an_object_give_its_kernel_shape_or_refuse()
    {
        Part solid = new Box(1, 1, 1);
        // the one solid in a part, where the part is
        Assert.Equal(1, ((Solid)solid).Volume, 7);
        Assert.Equal(5, ((Solid)(Part)(Placement.Translation(0, 0, 5) * solid)).Center().Z, 7);
        // two aren't one
        Part two = new Box(1, 1, 1) + Placement.Translation(5, 0, 0) * new Box(1, 1, 1);
        Assert.Throws<InvalidCastException>(() => (Solid)two);
        Assert.Throws<InvalidCastException>(() => (Face)solid);
        Assert.Throws<InvalidCastException>(() => (Edge)solid);
        Assert.Throws<InvalidCastException>(() => (Wire)solid);
        Assert.Throws<InvalidCastException>(() => (Vertex)solid);
        Assert.Throws<InvalidCastException>(() => (Shell)solid);

        Sketch face = new Rectangle(1, 2);
        Assert.Equal(2, ((Face)face).Area, 7);
        Curve line = new Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0));
        Assert.Equal(1, ((Edge)line).Length, 7);
        var wrapped = new Assembly((Shape)global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value, "w", null);
        Assert.Equal(2 * Math.PI, ((Wire)wrapped).Length, 7);
        var vertex = new Assembly((Shape)global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3)), "v", null);
        Check.Near(new Point3D(1, 2, 3), ((Vertex)vertex).Point);
        var shell = new Assembly((Shape)Shell.Create([global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value]), "s", null);
        Assert.Equal(1, ((Shell)shell).Area, 7);
    }

    // ---- Measures ----

    [Fact]
    public void The_closest_points_to_a_point_are_on_the_shape_and_at_the_point()
    {
        var (onThis, onOther) = Cube().ClosestPoints(new Point3D(5, 1, 1));
        Check.Near(new Point3D(2, 1, 1), onThis);
        Check.Near(new Point3D(5, 1, 1), onOther);
        Assert.Equal(onThis.DistanceTo(onOther), Cube().DistanceTo(new Point3D(5, 1, 1)), 9);
        // a point inside a solid touches it
        Assert.Equal(0, Cube().DistanceTo(new Point3D(1, 1, 1)), 9);
    }

    [Fact]
    public void A_face_s_convexity_and_a_line_through_a_face()
    {
        Solid cylinder = global::Kerf.Construction.Primitives.Cylinder(1, 2).Value.Shape;
        Face side = cylinder.Faces().First(f => f.GeomType == GeometryKind.Cylinder);
        Assert.Equal(side.Convexity, cylinder.ConvexityOf(side));
        Assert.Equal(Convexity.Convex, cylinder.ConvexityOf(side));

        Face plate = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        IReadOnlyList<(Point3D Point, Vector3D Normal)> hits = plate.FindIntersectionPoints(Axis3D.Through(new Point3D(0.5, 0.5, -3), new Vector3D(0, 0, 1)));
        Assert.Single(hits);
        Check.Near(new Point3D(0.5, 0.5, 0), hits[0].Point);
        Check.Near(new Vector3D(0, 0, 1), hits[0].Normal);
        Assert.Empty(plate.FindIntersectionPoints(Axis3D.Through(new Point3D(5, 5, -3), new Vector3D(0, 0, 1))));
        Assert.Empty(plate.FindIntersectionPoints(Axis3D.Through(new Point3D(0, 0, 1), new Vector3D(1, 0, 0))));
    }

    [Fact]
    public void Cutting_a_list_takes_each_away()
    {
        Solid cube = Cube();
        var cutters = new List<Solid> { global::Kerf.Construction.Primitives.Box(1, 2, 2).Value.Shape, global::Kerf.Construction.Primitives.Box(1, 2, 1, Frame3D.At(new Point3D(1, 0, 0))).Value.Shape };
        Shape left = ShapeExtensions.Cut(cube, cutters);
        Assert.Equal(8 - 4 - 2, left.Volume, 7);
        Assert.Equal(8, cube.Volume, 7);
    }

    [Fact]
    public void Lines_in_a_common_plane_find_it_and_skew_ones_do_not()
    {
        Edge a = Segment(0, 0, 1, 0);
        var others = new List<IShape1D> { Segment(0, 1, 1, 2), Segment(3, 3, 4, 3) };
        Frame3D? plane = a.CommonPlane(others.AsEnumerable());
        Assert.NotNull(plane);
        Assert.Equal(1, Math.Abs(plane!.Value.ZDirection.Z), 9);
        Edge skew = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 5), new Point3D(0, 1, 6)).Value;
        Assert.Null(a.CommonPlane(new List<IShape1D> { skew }.AsEnumerable()));
        // nothing else: any plane through the line will do
        Assert.NotNull(a.CommonPlane(new List<IShape1D>().AsEnumerable()));
    }

    // ---- Selection ----

    [Fact]
    public void Sorting_by_distance_to_a_shape_and_along_a_path()
    {
        ShapeList<Vertex> vertices = new([global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(5, 0, 0)), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 0, 0)), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(3, 0, 0))]);
        ShapeList<Vertex> byDistance = vertices.OrderByDistanceTo((Shape)global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)));
        Assert.Equal([1.0, 3.0, 5.0], byDistance.Select(v => v.Point.X));
        Assert.Equal([5.0, 3.0, 1.0], vertices.OrderByDescendingDistanceTo((Shape)global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0))).Select(v => v.Point.X));

        Edge along = Segment(0, 0, 10, 0);
        Assert.Equal([5.0, 3.0, 1.0], vertices.OrderByDescending((IShape1D)along).Select(v => v.Point.X));
    }

    [Fact]
    public void Groups_enumerate_in_order()
    {
        Solid box = Cube();
        var groups = box.Faces().GroupBy(Axis3D.ZAxis);
        var heights = new List<int>();
        using IEnumerator<ShapeList<Face>> each = groups.GetEnumerator();
        while (each.MoveNext())
        {
            heights.Add(each.Current.Count);
        }
        // bottom, the four sides, top
        Assert.Equal([1, 4, 1], heights);
    }

    [Fact]
    public void A_selector_s_steps_keep_what_built_them()
    {
        var geometry = new Selector.OfGeometryKind(GeometryKind.Plane);
        Assert.Equal(GeometryKind.Plane, geometry.GeometryKind);
        var parallel = new Selector.ParallelTo(Axis3D.ZAxis);
        Assert.Equal(Axis3D.ZAxis, parallel.Axis);
        var byAxis = new Selector.GroupByAxis(Axis3D.XAxis, 2);
        Assert.Equal(Axis3D.XAxis, byAxis.Axis);
        Assert.Equal(2, byAxis.Index);
        var byKey = new Selector.GroupByKey(ShapeKey.Area, -1);
        Assert.Equal(ShapeKey.Area, byKey.Key);
        Assert.Equal(-1, byKey.Index);
    }

    [Fact]
    public void Axes_and_locations_compare_by_value()
    {
        Assert.True(Axis3D.ZAxis.Equals(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(0, 0, 1))));
        Assert.False(Axis3D.ZAxis.Equals(Axis3D.XAxis));
        Assert.False(Axis3D.ZAxis.Equals(null));

        var at = Placement.At(new Point3D(1, 2, 3));
        Assert.True(at.Equals(Placement.At(new Point3D(1, 2, 3))));
        Assert.False(at.Equals(Placement.At(new Point3D(1, 2, 4))));
        Assert.True(at != Placement.At(new Point3D(1, 2, 4)));
        Assert.False(at != Placement.At(new Point3D(1, 2, 3)));
    }

    // ---- Wires, sheets and sweeps ----

    [Fact]
    public void Curves_combine_into_as_many_wires_as_they_connect()
    {
        var pieces = new List<IShape1D> { Segment(0, 0, 1, 0), Segment(1, 0, 1, 1), Segment(5, 5, 6, 5) };
        ShapeList<Wire> wires = Operations.ConnectEdges(pieces).Value;
        Assert.Equal(2, wires.Count);
        Assert.Equal(3, wires.Sum(w => w.Length), 7);
        Assert.Empty(Operations.ConnectEdges(new List<IShape1D>()).Value);
    }

    [Fact]
    public void The_reference_edge_comes_first_at_a_chamfered_corner()
    {
        Edge a = Segment(0, 0, 1, 0);
        Edge b = Segment(1, 0, 1, 1);
        Assert.Equal((a, b), Wire.OrderChamferEdges(null, (a, b)));
        Assert.Equal((a, b), Wire.OrderChamferEdges(a, (a, b)));
        Assert.Equal((b, a), Wire.OrderChamferEdges(b, (a, b)));
        Assert.Throws<ArgumentException>(() => Wire.OrderChamferEdges(Segment(7, 7, 8, 8), (a, b)));
    }

    [Fact]
    public void Faces_sew_into_a_sheet_and_loose_or_curved_faces_are_refused()
    {
        Face left = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        Face right = left.Moved(Placement.At(new Point3D(2, 0, 0)));
        Shell keeping = Shell.MakeSheet(new List<Face> { left, right });
        Assert.Equal(2, keeping.Faces().Count);
        Assert.Equal(8, keeping.Area, 7);
        Shell merged = Shell.MakeSheet(new List<Face> { left, right }, mergeCoplanar: true);
        Assert.Single(merged.Faces());
        Assert.Equal(8, merged.Area, 7);

        Face far = left.Moved(Placement.At(new Point3D(50, 0, 0)));
        Assert.Throws<ArgumentException>(() => Shell.MakeSheet(new List<Face> { left, far }));
        Assert.Throws<ArgumentException>(() => Shell.MakeSheet(new List<Face> { global::Kerf.Construction.Primitives.Sphere(1).Value.Shape.Faces()[0] }));
    }

    [Fact]
    public void A_sweep_through_wires_blends_between_them()
    {
        Wire low = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2, 2 / 2, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2, 2 / -2, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2, 2 / -2, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2, 2 / 2, 0))], closed: true).Value;
        Wire high = Wire.MakeRect(2, 2, Frame3D.XY.Offset(4));
        Edge path = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 4)).Value;
        Solid swept = Solid.SweepMulti(new List<Wire> { low, high }, path);
        Assert.Equal(16, swept.Volume, 2);
    }

    // ---- Options' defaults, as their documents say ----

    [Fact]
    public void Export_options_default_as_documented()
    {
        // Where no options are given, the modelling layer writes with its own defaults (the kernel's records, merged in 0.11)
        StepWriteOptions step = ExportTolerances.Step;
        Assert.Equal(LengthUnit.Millimeter, step.Unit);
        Assert.True(step.WriteParametricCurves);
        Assert.Equal(StepUncertainty.Average, step.Uncertainty);
        Assert.Null(step.Timestamp);
        Assert.False(step.CleanDuplicates);

        StlWriteOptions stl = ExportTolerances.Stl;
        Assert.Equal(0.01, stl.LinearDeflection);
        Assert.Equal(0.1, stl.AngularDeflection?.Radians);
        Assert.Equal("Kerf.Modeling", stl.Producer);
        Assert.False(stl.Ascii);

        GltfWriteOptions gltf = ExportTolerances.Gltf;
        Assert.Equal(LengthUnit.Millimeter, gltf.Unit);
        Assert.False(gltf.Binary);
        Assert.Equal(0.01, gltf.LinearDeflection);
        Assert.Equal(0.1, gltf.AngularDeflection?.Radians);

        ThreeMfWriteOptions threeMf = ExportTolerances.ThreeMf;
        Assert.Equal(LengthUnit.Millimeter, threeMf.Unit);
        Assert.Equal(0.01, threeMf.LinearDeflection);
        Assert.Equal(0.1, threeMf.AngularDeflection?.Radians);

        ReadLimits limits = ReadLimits.Default;
        Assert.Equal(1L << 30, limits.MaxBytes);
        Assert.Equal(20_000_000, limits.MaxEntities);
        Assert.Equal(1_000, limits.MaxDepth);
        Assert.Equal(50_000_000, limits.MaxTriangles);
        Assert.Equal(1_000_000, limits.MaxNodes);
        Assert.Equal(2_000_000, limits.MaxExpandedShapes);
    }

    [Fact]
    public void Smaller_values_say_what_they_were_given()
    {
        CurvePosition number = 0.25;
        Assert.Equal(0.25, number.Value);
        Assert.Null(number.Point);
        CurvePosition point = new Point3D(1, 2, 3);
        Assert.Null(point.Value);
        Assert.Equal(new Point3D(1, 2, 3), point.Point);

        Edge edge = Segment(0, 0, 1, 0);
        Tangent toEdge = edge;
        Assert.Equal(edge, toEdge.Edge);
        Assert.Null(toEdge.Point);
        Assert.Equal(Tangency.Any, toEdge.Tangency);
        Tangent toPoint = new Point3D(1, 2, 3);
        Assert.Equal(new Point3D(1, 2, 3), toPoint.Point);
        Assert.Null(toPoint.Edge);

        Assert.Equal("kerf.invalid-argument", DiagnosticCode.InvalidArgument.Value);
    }

    [Fact]
    public void A_grid_knows_its_size_and_corners_whichever_way_it_is_aligned()
    {
        var centered = new GridPlacements(2, 3, 3, 2);
        Check.Near(new Vector3D(4, 3, 0), centered.Size);
        Check.Near(new Point3D(-2, -1.5, 0), centered.Minimum);
        Check.Near(new Point3D(2, 1.5, 0), centered.Maximum);
        Assert.Equal(6, centered.Count);

        var corner = new GridPlacements(2, 3, 3, 2, Align.Minimum);
        Check.Near(new Point3D(0, 0, 0), corner.Minimum);
        Check.Near(new Point3D(4, 3, 0), corner.Maximum);

        // a single location has no size
        var one = new GridPlacements(2, 3, 1, 1);
        Check.Near(new Vector3D(0, 0, 0), one.Size);
        Assert.Throws<ArgumentException>(() => new GridPlacements(2, 3, 0, 1));
    }

    [Fact]
    public void The_history_of_shapes_is_null_for_none_and_its_own_for_one()
    {
        Assert.Null(ModelHistory.Of(new List<Solid> { Cube() }));
        Assert.Null(ModelHistory.Of(new List<Solid>()));
        using var log = HistoryLog.Open();
        Solid box = Cube();
        Shape filleted = box.Fillet(0.1, box.Edges().GroupBy(Axis3D.ZAxis).Last());
        ModelHistory? history = ModelHistory.Of(new List<Shape> { filleted });
        Assert.NotNull(history);
        Assert.Same(filleted.History, history);
    }
}
