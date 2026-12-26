// Unit 11J: what tools/direct-members.cs listed in Kerf.Modeling's operations and objects. Each is named here and its
// result checked by a law or a worked value, with the empty inputs, units and failures a user could meet.
using Kerf.Construction;
using Kerf.Geometry;
using static Kerf.Modeling.Operations;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class OperationsDirectTests
{
    private static Solid Cube(double size = 2) => Primitives.Box(size, size, size).Value.Shape;

    // ---- BoundingBox ----

    [Fact]
    public void The_bounding_box_of_a_list_of_solids_is_each_ones_box()
    {
        Solid a = Cube().Moved(Placement.At(new Point3D(10, 0, 0)));
        var box = BoundingBox(new List<Shape> { a }).Value;
        Assert.IsType<Part>(box);
        Assert.Equal(8, box.Volume, 7);
        Check.Near(new Point3D(10, 0, 0), box.Bounds().Value.Minimum);
    }

    [Fact]
    public void The_bounding_box_of_a_sphere_contains_it_and_touches_it()
    {
        var box = BoundingBox(new List<Shape> { (Shape)new Sphere(2) }).Value;
        Assert.Equal(64, box.Volume, 3);
    }

    [Fact]
    public void The_bounding_box_of_nothing_is_empty()
    {
        Assert.True(BoundingBox(new List<Shape>()).Value.IsEmpty);
        Assert.True(BoundingBox(new List<Shape> { default(Compound) }.Where(s => false)).Value.IsEmpty);
        KerfAssert.Throws<ArgumentNullException>(() => BoundingBox((IEnumerable<Shape>)null!));
    }

    [Fact]
    public void The_bounding_box_of_a_sketch_stays_at_the_sketchs_height()
    {
        // on the plane the sketch is on, not on the world's XY
        Face f = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY.Offset(5)))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        var box = BoundingBox(new List<Shape> { f }).Value;
        Assert.Equal(8, box.Area, 7);
        Assert.Equal(5, box.Bounds().Value.Minimum.Z, 7);
        Assert.Equal(5, box.Bounds().Value.Maximum.Z, 7);
    }

    [Fact]
    public void The_bounding_box_of_a_sketch_out_of_XY_is_a_rectangle_in_its_plane()
    {
        Face f = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XZ))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        var box = BoundingBox(new List<Shape> { f }).Value;
        Assert.Equal(8, box.Area, 7);
        Assert.Equal(0, box.Bounds().Value.Size.Y, 7);
    }

    [Fact]
    public void The_bounding_box_of_a_straight_edge_is_refused_as_it_has_no_volume_to_make()
    {
        Edge line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        // a failed result, not a thrown one: the geometry decides it (decision 3374)
        var flat = BoundingBox(new List<Shape> { line });
        Assert.False(flat.IsSuccess);
        Assert.Equal(ModelingDiagnostics.ConstructionFailed, flat.Diagnostics.Single(d => d.IsError).Code);
        Assert.Contains("A box needs extent along every axis", flat.Diagnostics.Single(d => d.IsError).Message);
        // a curve with extent along every axis is boxed
        Edge slanted = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 2, 3)).Value;
        Assert.Equal(6, BoundingBox(new List<Shape> { slanted }).Value.Volume, 6);
    }

    [Fact]
    public void The_bounding_box_of_a_tilted_sketch_is_a_solid_with_its_depth()
    {
        Face tilted = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 1))))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        var box = BoundingBox(new List<Shape> { tilted }).Value;
        Assert.IsType<Part>(box);
        Assert.Equal(2 * 2 * Math.Sqrt(0.5) * 2 * Math.Sqrt(0.5), box.Volume, 6);
    }

    // ---- ProjectPoints ----

    [Fact]
    public void Points_project_to_the_plane_in_its_local_coordinates()
    {
        Frame3D plane = Frame3D.XY.Offset(3);
        IReadOnlyList<Point3D> local = ProjectPoints(new List<Point3D> { new(1, 2, 10), new(-1, 4, -10), new(5, 6, 3) }, plane);
        Assert.Equal(3, local.Count);
        Check.Near(new Point3D(1, 2, 0), local[0]);
        Check.Near(new Point3D(-1, 4, 0), local[1]);
        Check.Near(new Point3D(5, 6, 0), local[2]);
    }

    [Fact]
    public void The_plane_s_own_origin_projects_to_zero()
    {
        Frame3D plane = Frame3D.At(new Point3D(1, 2, 3));
        Check.Near(new Point3D(0, 0, 0), ProjectPoints(new List<Point3D> { new(1, 2, 3) }, plane)[0]);
    }

    [Fact]
    public void Projection_to_a_tilted_plane_agrees_with_its_local_coordinates()
    {
        Frame3D plane = Frame3D.At(new Point3D(1, 1, 1), new Vector3D(1, 0, 0), new Vector3D(0, 1, 1));
        var p = new Point3D(3, -2, 7);
        Point3D local = plane.ToLocalCoordinates(p);
        Point3D projected = ProjectPoints(new List<Point3D> { p }, plane)[0];
        Assert.Equal(local.X, projected.X, 7);
        Assert.Equal(local.Y, projected.Y, 7);
        Assert.Equal(0, projected.Z, 7);
    }

    [Fact]
    public void Projecting_no_points_gives_none() =>
        Assert.Empty(ProjectPoints(new List<Point3D>(), Frame3D.XY));

    // ---- Scale ----

    [Fact]
    public void Scaling_a_curve_keeps_its_class_and_scales_its_length()
    {
        var line = new Line(new Point3D(0, 0, 0), new Point3D(2, 0, 0));
        ModelShape twice = Scale((Curve)line, 2.0, null);
        Assert.IsAssignableFrom<Curve>(twice);
        Assert.Equal(4, twice.Edges().Sum(e => e.Length), 7);

        ModelShape stretched = Scale((Curve)line, new Vector3D(3, 1, 1), null);
        Assert.IsAssignableFrom<Curve>(stretched);
        Assert.Equal(6, stretched.Edges().Sum(e => e.Length), 7);
    }

    [Fact]
    public void Scaling_about_a_point_keeps_that_point_fixed()
    {
        Solid cube = Cube();
        var about = new Point3D(2, 2, 2);
        ModelShape scaled = Scale(new List<Shape> { cube }, new Vector3D(2, 2, 2), about);
        Assert.Equal(64, scaled.Volume, 6);
        Check.Near(new Point3D(-2, -2, -2), scaled.Bounds().Value.Minimum);
        Check.Near(about, scaled.Bounds().Value.Maximum);
    }

    [Fact]
    public void Uneven_scaling_multiplies_the_volume_by_the_factors()
    {
        ModelShape scaled = Scale(new List<Part> { new Box(1, 1, 1) }, new Vector3D(2, 3, 4), new Point3D(0, 0, 0));
        Assert.Equal(24, scaled.Volume, 6);
        Vector3D size = scaled.Bounds().Value.Size;
        Check.Near(new Vector3D(2, 3, 4), size);
    }

    [Fact]
    public void Scaling_a_list_scales_each_and_a_factor_of_one_changes_nothing()
    {
        ModelShape scaled = Scale(new List<Part> { new Box(1, 1, 1), Placement.Translation(5, 0, 0) * new Box(1, 1, 1) }, 2.0, new Point3D(0, 0, 0));
        Assert.Equal(16, scaled.Volume, 6);
        Assert.Equal(2, scaled.Solids().Count);
        Assert.Equal(1, Scale(new List<Part> { new Box(1, 1, 1) }, 1.0).Volume, 7);
        Assert.True(Scale(new List<Part>(), 2.0).IsEmpty);
    }

    [Fact]
    public void A_negative_factor_mirrors_through_the_point_and_keeps_the_solid_positive()
    {
        ModelShape scaled = Scale(new List<Part> { new Box(2, 2, 2) }, -1.0, new Point3D(0, 0, 0));
        Assert.Equal(8, scaled.Volume, 6);
        Assert.True(scaled.IsValid);
    }

    [Fact]
    public void A_zero_factor_is_refused_rather_than_collapsing_a_shape()
    {
        KerfAssert.Throws<ArgumentException>(() => Scale(new List<Part> { new Box(2, 2, 2) }, 0.0));
        KerfAssert.Throws<ArgumentException>(() => Scale(new List<Part> { new Box(2, 2, 2) }, new Vector3D(1, 0, 1)));
        KerfAssert.Throws<ArgumentException>(() => Scale(new List<Part> { new Box(2, 2, 2) }, double.NaN));
    }

    // ---- Split by a face ----

    [Fact]
    public void A_split_by_a_face_keeps_the_side_asked_for()
    {
        Solid cube = Primitives.Box(2, 2, 2, Frame3D.At(new Point3D(-1, -1, -1))).Value.Shape;
        Face cutter = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        ModelShape top = Split(new List<Shape> { cube }, cutter, Keep.Top).Value;
        ModelShape bottom = Split(new List<Shape> { cube }, cutter, Keep.Bottom).Value;
        ModelShape both = Split(new List<Shape> { cube }, cutter, Keep.Both).Value;
        Assert.Equal(4, top.Volume, 6);
        Assert.Equal(4, bottom.Volume, 6);
        Assert.Equal(8, both.Volume, 6);
        Assert.Equal(2, both.Solids().Count);
        Assert.Equal(1, top.Bounds().Value.Maximum.Z, 6);
        Assert.Equal(0, top.Bounds().Value.Minimum.Z, 6);
        Assert.Equal(-1, bottom.Bounds().Value.Minimum.Z, 6);
    }

    [Fact]
    public void A_split_by_a_face_that_misses_keeps_all_on_its_side()
    {
        Solid cube = Primitives.Box(2, 2, 2).Value.Shape;
        Face below = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY.Offset(-5)))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        Assert.Equal(8, Split(new List<Shape> { cube }, below, Keep.Top).Value.Volume, 6);
        Assert.True(Split(new List<Shape> { cube }, below, Keep.Bottom).Value.IsEmpty);
    }

    // ---- Revolve ----

    [Fact]
    public void A_full_revolution_of_a_rectangle_is_a_ring_by_Pappus()
    {
        Face square = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(3, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, -1, 0))))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Result<Part> ring = Revolve(new List<Face> { square }, Axis3D.ZAxis, Angle.FromDegrees(360.0));
        // Pappus: area times the path of its centroid
        Assert.Equal(1 * 2 * Math.PI * 3, ring.Value.Volume, 5);

        Result<Part> quarter = Revolve(new List<Face> { square }, Axis3D.ZAxis, Angle.FromDegrees(90.0));
        Assert.Equal(1 * 2 * Math.PI * 3 / 4, quarter.Value.Volume, 5);
        // against the other way, the same amount of material
        Result<Part> back = Revolve(new List<Face> { square }, Axis3D.ZAxis, Angle.FromDegrees(-90.0));
        Assert.Equal(quarter.Value.Volume, back.Value.Volume, 5);
    }

    [Fact]
    public void Revolving_a_full_turn_either_way_is_one_and_more_or_none_is_refused()
    {
        Face square = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(3, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, -1, 0))))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        // One rule for every angle past a full turn (decision 87601): two turns were one until 0.14.0
        Assert.ThrowsAny<ArgumentException>(() => Revolve(new List<Face> { square }, Axis3D.ZAxis, Angle.FromDegrees(720.0)));
        Assert.Equal(2 * Math.PI * 3, Revolve(new List<Face> { square }, Axis3D.ZAxis, Angle.FromDegrees(-360.0)).Value.Volume, 5);
        Assert.ThrowsAny<ArgumentException>(() => Revolve(new List<Face> { square }, Axis3D.ZAxis, Angle.FromDegrees(0.0)));
    }

    // ---- Fillet and chamfer at vertices ----

    [Fact]
    public void A_vertex_fillet_on_a_target_takes_off_the_corner_by_its_formula()
    {
        Face plate = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        Vertex corner = plate.Vertices()[0];
        Result<ModelShape> filleted = Fillet((Shape)plate, new List<Vertex> { corner }, 1.0);
        // the square's corner less a quarter circle: 1 - pi/4
        Assert.Equal(16 - (1 - Math.PI / 4), filleted.Value.Area, 6);
    }

    [Fact]
    public void A_vertex_chamfer_on_a_target_takes_off_its_triangle()
    {
        Face plate = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        Vertex corner = plate.Vertices()[0];
        Result<ModelShape> even = Chamfer((Shape)plate, new List<Vertex> { corner }, 1.0);
        Assert.Equal(16 - 0.5, even.Value.Area, 6);
        Result<ModelShape> uneven = Chamfer((Shape)plate, new List<Vertex> { corner }, 1.0, 2.0);
        Assert.Equal(16 - 1, uneven.Value.Area, 6);
    }

    [Fact]
    public void A_vertex_fillet_of_no_vertices_or_too_large_a_radius_fails()
    {
        Face plate = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        Vertex corner = plate.Vertices()[0];
        Result<ModelShape> tooLarge = Fillet((Shape)plate, new List<Vertex> { corner }, 100.0);
        Assert.True(tooLarge.IsFailure);
        // A radius below zero is the caller's to get right, an argument exception (decision 3034)
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Fillet((Shape)plate, new List<Vertex> { corner }, -1.0));
        // So is a chamfer of no length: the kernel's argument exception passes through (decision 3034)
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Chamfer((Shape)plate, new List<Vertex> { corner }, 0.0));
    }

    // ---- Options: the defaults their documents promise, and that each does something ----

    [Fact]
    public void Extrude_options_default_as_documented_and_each_has_its_effect()
    {
        ModelExtrudeOptions d = ModelExtrudeOptions.Default;
        Assert.Null(d.Direction);
        Assert.False(d.BothDirections);
        Assert.Equal(0, d.Taper.Degrees);
        Assert.True(d.Clean);

        var square = new Rectangle(2, 2);
        Assert.Equal(8, Extrude(square, 2, d).Value.Volume, 7);
        Assert.Equal(16, Extrude(square, 2, d with { BothDirections = true }).Value.Volume, 7);
        // a frustum, narrowing by tan(10 degrees) each side: V = h/3 (A + sqrt(A a) + a)
        double top = 2 - 2 * 2 * Math.Tan(10 * Math.PI / 180);
        Assert.Equal(2.0 / 3 * (4 + 2 * top + top * top), Extrude(square, 2, d with { Taper = Angle.FromDegrees(10) }).Value.Volume, 6);
        Part sheared = (Part)Extrude(square, 2, d with { Direction = new Vector3D(1, 0, 1) }).Value;
        // two along the slant is sqrt(2) up
        Assert.Equal(4 * Math.Sqrt(2), sheared.Volume, 6);
    }

    [Fact]
    public void Sweep_options_default_as_documented()
    {
        ModelSweepOptions d = ModelSweepOptions.Default;
        Assert.False(d.Multisection);
        Assert.Equal(ModelSweepFrame.MinimalTwist, d.Frame);
        Assert.Equal(SweepCorners.Refuse, d.Corners);
        Assert.True(d.Clean);

        // straight along Z, a prism whichever frame it takes
        var section = new Rectangle(1, 1);
        Edge path = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 3)).Value;
        Assert.Equal(3, Sweep(section, path, d).Value.Shape.Volume, 6);
        Assert.Equal(3, Sweep(section, path, d with { Frame = ModelSweepFrame.Up(new Vector3D(1, 0, 0)) }).Value.Shape.Volume, 6);
    }

    [Fact]
    public void Offset_options_default_as_documented_and_each_has_its_effect()
    {
        ModelOffsetOptions d = ModelOffsetOptions.Default;
        Assert.Empty(d.Openings);
        Assert.Equal(JoinKind.Arc, d.Join);
        Assert.Equal(Side.Both, d.Side);
        Assert.True(d.Closed);
        Assert.Null(d.MinEdgeLength);

        var square = new Rectangle(2, 2);
        // rounded corners against mitred ones: 4 + 8 r + pi r^2 and (2 + 2 r)^2
        Assert.Equal(4 + 8 + Math.PI, Offset(square, 1, d).Value.Area, 6);
        Assert.Equal(16, Offset(square, 1, d with { Join = JoinKind.Intersection }).Value.Area, 6);
    }

    [Fact]
    public void Thicken_options_default_as_documented_and_each_has_its_effect()
    {
        ModelThickenOptions d = ModelThickenOptions.Default;
        Assert.Null(d.NormalOverride);
        Assert.False(d.BothDirections);
        Assert.True(d.Clean);

        Face plate = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        Part up = (Part)Thicken(plate, 1, d).Value;
        Assert.Equal(4, up.Volume, 6);
        Assert.Equal(1, up.Bounds().Value.Maximum.Z, 6);
        Assert.Equal(8, Thicken(plate, 1, d with { BothDirections = true }).Value.Volume, 6);
        // told that up is down
        Part down = (Part)Thicken(plate, 1, d with { NormalOverride = new Vector3D(0, 0, -1) }).Value;
        Assert.Equal(-1, down.Bounds().Value.Minimum.Z, 6);
    }

    // ---- Algebra over lists ----

    [Fact]
    public void Common_over_a_list_is_the_overlap_and_of_disjoint_shapes_is_empty()
    {
        Part a = new Box(2, 2, 2);
        Shape overlap = Placement.Translation(1, 0, 0) * (Shape)new Box(2, 2, 2);
        Assert.Equal(4, a.Intersect(new List<Shape> { overlap }).Value.Volume, 6);
        Shape far = Placement.Translation(100, 0, 0) * (Shape)new Box(2, 2, 2);
        Assert.True(a.Intersect(new List<Shape> { far }).Value.IsEmpty);
    }

    [Fact]
    public void Subtracting_a_list_from_a_part_by_the_operator_leaves_the_rest()
    {
        Part a = new Box(2, 2, 2);
        IEnumerable<Shape> cutters = new List<Shape> { Placement.Translation(1, 0, 0) * (Shape)new Box(2, 2, 2), Placement.Translation(-1, 0, 0) * (Shape)new Box(2, 2, 2) };
        Assert.True((a - cutters).IsEmpty);
        Assert.Equal(8, (a - new List<Shape>()).Volume, 7);
    }

    [Fact]
    public void Sketches_and_curves_keep_only_what_is_common_or_left()
    {
        Sketch s = new Rectangle(2, 2);
        Shape shifted = Placement.Translation(1, 0, 0) * (Shape)new Rectangle(2, 2);
        Assert.Equal(2, s.Intersect(new List<Shape> { shifted }).Value.Area, 7);
        Assert.Equal(2, s.Subtract(new List<Shape> { shifted }).Value.Area, 7);
        Assert.Equal(4, s.Subtract(new List<Shape>()).Value.Area, 7);

        Curve c = new Line(new Point3D(0, 0, 0), new Point3D(2, 0, 0));
        Shape over = (Shape)new Line(new Point3D(1, 0, 0), new Point3D(3, 0, 0));
        Assert.Equal(1, c.Intersect(new List<Shape> { over }).Value.Edges().Sum(e => e.Length), 7);
        Assert.Equal(1, c.Subtract(new List<Shape> { over }).Value.Edges().Sum(e => e.Length), 7);
    }

    [Fact]
    public void A_list_of_the_wrong_dimension_is_refused()
    {
        Part a = new Box(2, 2, 2);
        KerfAssert.Throws<ArgumentException>(() => a - new List<Shape> { ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value }.AsEnumerable());
    }

    // ---- Objects' constructors and accessors ----

    [Fact]
    public void A_curve_of_wires_or_shapes_keeps_their_length_label_and_colour()
    {
        Wire w = ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0)], closed: false).Value;
        var ofWires = new Curve(new List<Wire> { w }, "w", new Color(1, 0, 0));
        Assert.Equal(2, ofWires.Edges().Sum(e => e.Length), 7);
        Assert.Equal("w", ofWires.Label);
        Assert.Equal(new Color(1, 0, 0), ofWires.Color);

        var ofShapes = new Curve(new List<Shape> { w, ShapeFactory.Line(new Point3D(5, 5, 0), new Point3D(6, 5, 0)).Value }, "s", null);
        Assert.Equal(3, ofShapes.Edges().Sum(e => e.Length), 7);
        Assert.Null(ofShapes.Color);
    }

    [Fact]
    public void An_assembly_around_a_shape_is_a_leaf_of_it()
    {
        var leaf = new Assembly((Shape)Cube(), "leaf", new Color(0, 1, 0));
        Assert.Empty(leaf.Children);
        Assert.Equal(8, leaf.Volume, 7);
        Assert.Equal("leaf", leaf.Label);
        Assert.Equal(new Color(0, 1, 0), leaf.Color);
    }

    [Fact]
    public void A_line_object_is_its_wire_and_a_bezier_its_control_polygon_s_curve()
    {
        var polyline = new Polyline(new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 2, 0));
        Assert.Equal(3, polyline.Wire.Length, 7);
        // a quadratic: its midpoint halfway between the middle pole and the chord's middle
        var bezier = new Bezier(new Point3D(0, 0, 0), new Point3D(1, 2, 0), new Point3D(2, 0, 0));
        Check.Near(new Point3D(1, 1, 0), bezier.Edge.PositionAt(0.5));
        Check.Near(new Point3D(0, 0, 0), bezier.Edge.StartPoint());
        Check.Near(new Point3D(2, 0, 0), bezier.Edge.EndPoint());
    }

    [Theory]
    [InlineData(6, 2.0, true, 2.0)]
    [InlineData(6, 2.0, false, 2.3094010767585)]
    [InlineData(4, 1.0, false, 1.4142135623731)]
    public void A_regular_polygon_s_radius_is_the_circumscribed_one(int sides, double radius, bool major, double expected)
    {
        var polygon = new RegularPolygon(radius, sides, major);
        Assert.Equal(expected, polygon.Radius, 9);
        // the apothem's law, and the area of n triangles
        Assert.Equal(expected * Math.Cos(Math.PI / sides), polygon.Apothem, 9);
        Assert.Equal(sides * expected * expected * Math.Sin(2 * Math.PI / sides) / 2, polygon.Area, 7);
    }

    [Fact]
    public void A_triangle_s_edges_face_their_corners()
    {
        var t = new Triangle(sideA: 3, sideB: 4, sideC: 5);
        Assert.Equal(3, t.EdgeA.Length, 7);
        Assert.Equal(4, t.EdgeB.Length, 7);
        Assert.Equal(5, t.EdgeC.Length, 7);
        Assert.Equal(90, t.AngleC.Degrees, 7);
        // each edge lies opposite the vertex of its letter
        Assert.True(t.EdgeA.DistanceTo(t.VertexA.Point) > 1);
        Assert.True(t.EdgeB.DistanceTo(t.VertexB.Point) > 1);
        Assert.True(t.EdgeC.DistanceTo(t.VertexC.Point) > 1);
    }

    [Theory]
    [InlineData("2412", 0.02, 0.4, 0.12)]
    [InlineData("NACA2412", 0.02, 0.4, 0.12)]
    [InlineData("NACA 0012", 0, 0, 0.12)]
    [InlineData("2412.5", 0.02, 0.4, 0.125)]
    public void A_NACA_code_parses_to_camber_position_and_thickness(string code, double camber, double position, double thickness)
    {
        var (m, p, t) = Airfoil.ParseNaca4(code);
        Assert.Equal(camber, m, 12);
        Assert.Equal(position, p, 12);
        Assert.Equal(thickness, t, 12);
    }

    [Theory]
    [InlineData("")]
    [InlineData("NACA")]
    [InlineData("24")]
    [InlineData("24a2")]
    [InlineData("23012")]
    [InlineData("24.5")]
    [InlineData("-412")]
    [InlineData("2412.")]
    public void A_code_that_isn_t_a_four_digit_NACA_code_is_refused(string code) =>
        KerfAssert.Throws<ArgumentException>(() => Airfoil.ParseNaca4(code));

    [Theory]
    [InlineData(Align.Minimum, -1, -2, -3)]
    [InlineData(Align.Maximum, -4, -6, -8)]
    [InlineData(Align.Center, -2.5, -4, -5.5)]
    [InlineData(Align.None, 0, 0, 0)]
    public void An_alignment_moves_the_box_s_corner_or_centre_to_the_origin(Align align, double x, double y, double z)
    {
        Alignment alignment = align;
        Assert.Equal(1, alignment.Count);
        Check.Near(new Vector3D(x, y, z), alignment.Offset(new Point3D(1, 2, 3), new Point3D(4, 6, 8)));
        // and the same per axis
        var three = new Alignment(align, align, align);
        Assert.Equal(3, three.Count);
        Check.Near(new Vector3D(x, y, z), three.Offset(new Point3D(1, 2, 3), new Point3D(4, 6, 8)));
    }

    [Fact]
    public void A_two_axis_alignment_leaves_Z_and_an_explicit_centre_replaces_the_midpoint()
    {
        var two = new Alignment(Align.Minimum, Align.Maximum);
        Assert.Equal(2, two.Count);
        Check.Near(new Vector3D(-1, -6, 0), two.Offset(new Point3D(1, 2, 3), new Point3D(4, 6, 8)));
        Alignment center = Align.Center;
        Check.Near(new Vector3D(-7, -7, -7), center.Offset(new Point3D(1, 2, 3), new Point3D(4, 6, 8), new Point3D(7, 7, 7)));
    }

    // ---- Plane ----

    [Fact]
    public void The_named_planes_face_as_their_names_say()
    {
        Check.Near(new Vector3D(-1, 0, 0), Frame3D.Left.ZDirection.ToVector());
        Check.Near(new Vector3D(1, 0, 0), Frame3D.YZ.ZDirection.ToVector());
        Check.Near(new Vector3D(0, 0, 1), Frame3D.XY.ZDirection.ToVector());
        Check.Near(new Vector3D(0, 0, -1), Frame3D.Bottom.ZDirection.ToVector());
        foreach (Frame3D p in new[] { Frame3D.Left, Frame3D.YZ, Frame3D.XY, Frame3D.Bottom })
        {
            // right-handed and orthonormal
            Assert.Equal(0, p.XDirection.ToVector().Dot(p.ZDirection.ToVector()), 12);
            Check.Near(p.ZDirection.ToVector(), p.XDirection.ToVector().Cross(p.YDirection.ToVector()));
        }
    }

    [Fact]
    public void A_plane_contains_points_and_axes_to_the_tolerance_given()
    {
        Frame3D plane = Frame3D.XY.Offset(1);
        Assert.True(plane.Contains(new Point3D(5, 5, 1)));
        Assert.False(plane.Contains(new Point3D(5, 5, 1.01)));
        Assert.True(plane.Contains(new Point3D(5, 5, 1.01), 0.1));

        Assert.True(plane.Contains(Axis3D.Through(new Point3D(1, 1, 1), new Vector3D(1, 0, 0))));
        // parallel but off it, and crossing it through a point of it
        Assert.False(plane.Contains(Axis3D.Through(new Point3D(1, 1, 2), new Vector3D(1, 0, 0))));
        Assert.False(plane.Contains(Axis3D.Through(new Point3D(1, 1, 1), new Vector3D(0, 0, 1))));
        Assert.True(plane.Contains(Axis3D.Through(new Point3D(1, 1, 1.01), new Vector3D(1, 0, 0)), 0.1));
    }

    [Fact]
    public void Local_coordinates_of_a_shape_undo_the_plane_s_placement()
    {
        Frame3D plane = Frame3D.At(new Point3D(1, 2, 3), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0));
        Solid cube = Cube();
        Solid global = plane.FromLocalCoordinates(cube);
        Assert.Equal(8, global.Volume, 7);
        Check.Near(plane.FromLocalCoordinates(new Point3D(0, 0, 0)), global.Vertices().OrderBy(v => v.Point.DistanceTo(plane.Origin)).First().Point);
        Solid back = plane.ToLocalCoordinates(global);
        Check.Near(cube.Bounds().Value.Minimum, back.Bounds().Value.Minimum);
        Check.Near(cube.Bounds().Value.Maximum, back.Bounds().Value.Maximum);
    }

    // ---- Value types' forms ----

    [Fact]
    public void A_signed_angle_turns_by_the_right_hand_about_its_normal()
    {
        var x = new Vector3D(1, 0, 0);
        var y = new Vector3D(0, 1, 0);
        // build123d's default normal is -Z, so a turn anticlockwise from above is negative; Kerf takes the normal explicitly
        var down = new Vector3D(0, 0, -1);
        Assert.Equal(-90, x.SignedAngleTo(y, down).Degrees, 9);
        Assert.Equal(90, y.SignedAngleTo(x, down).Degrees, 9);
        Assert.Equal(90, x.SignedAngleTo(y, new Vector3D(0, 0, 1)).Degrees, 9);
        Assert.Equal(0, x.SignedAngleTo(x, down).Degrees, 9);
        Assert.Equal(180, Math.Abs(x.SignedAngleTo(-x, down).Degrees), 9);

        Direction3D d = new(1, 0, 0);
        Assert.Equal(-90, d.ToVector().SignedAngleTo(y, down).Degrees, 9);
        Assert.Equal(90, d.ToVector().SignedAngleTo(y, new Vector3D(0, 0, 1)).Degrees, 9);
    }

    [Fact]
    public void Describing_a_direction_and_rounding_a_vector()
    {
        Direction3D d = new(0, 0, 1);
        Assert.Equal("(0.00, 0.00, 1.00)", d.Describe("F2"));
        Vector3D v = new Vector3D(1.23456, -1.23456, 0.5).Rounded(2);
        Check.Near(new Vector3D(1.23, -1.23, 0.5), v);
        Assert.Equal(1.23, v.X, 12);
    }

    [Fact]
    public void A_general_transform_of_a_point_stretches_it()
    {
        GeneralTransform3D stretch = GeneralTransform3D.FromValues(new double[,] { { 2, 0, 0, 0 }, { 0, 1, 0, 0 }, { 0, 0, 1, 0 } });
        var p = new Point3D(1, 2, 3).Transformed(stretch);
        Check.Near(new Point3D(2, 2, 3), p);
    }

    [Fact]
    public void Rounded_points_compare_equal_with_equal_hashes()
    {
        PointComparer near = PointComparer.Rounded;
        var a = new Point3D(1, 2, 3);
        var b = new Point3D(1 + 1e-9, 2, 3);
        Assert.True(near.Equals(a, b));
        Assert.Equal(near.GetHashCode(a), near.GetHashCode(b));
        Assert.False(near.Equals(a, new Point3D(1.001, 2, 3)));
        Assert.Single(new HashSet<Point3D>(new[] { a, b }, near));
    }
}
