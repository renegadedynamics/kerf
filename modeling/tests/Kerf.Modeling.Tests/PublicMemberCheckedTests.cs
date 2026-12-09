// Unit 11I's slice of 11J: the members of Kerf.Modeling that docs/public-members.md listed as uncalled, each called here
// directly and its result checked against a worked value.
using Kerf.Exchange;
using Kerf.Geometry;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class PublicMemberCheckedTests
{
    private static Line Segment(double x1, double x2) => new(new Point3D(x1, 0, 0), new Point3D(x2, 0, 0));

    private static double Len(Curve curve) => curve.Edges().Sum(e => e.Length);

    [Fact]
    public void Objects_keep_their_parameters()
    {
        var box = new Box(1, 2, 3, Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(90)));
        Assert.Equal((1.0, 2.0, 3.0), (box.Length, box.Width, box.Height));
        Assert.Equal(Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(90)), box.Placement);
        Assert.Equal(6.0, box.Volume, 9);

        Alignment min = new(Align.Minimum, Align.Minimum);
        var sector = new Circle(2, Angle.FromDegrees(90), min);
        Assert.Equal((2.0, 90.0), (sector.Radius, sector.SweepAngle.Degrees));
        Assert.Equal(min, sector.Align);
        Assert.Equal(Math.PI, sector.Area, 9);

        // a slot's area: its middle rectangle and a whole circle
        var slot = new SlotOverall(10, 2);
        Assert.Equal((10.0, 2.0), (slot.Width, slot.Height));
        Assert.Equal(8 * 2 + Math.PI, slot.Area, 9);
    }

    [Fact]
    public void Box_corners_become_a_bounding_box()
    {
        BoundingBox box = new BoxCorners(new Point3D(1, 2, 3), new Point3D(4, 6, 8)).ToBoundingBox();
        Check.Near(new Point3D(1, 2, 3), box.Minimum);
        Check.Near(new Point3D(4, 6, 8), box.Maximum);
        // and a reversed pair still fits round both
        BoundingBox reversed = new BoxCorners(new Point3D(4, 6, 8), new Point3D(1, 2, 3)).ToBoundingBox();
        Check.Near(new Point3D(1, 2, 3), reversed.Minimum);
    }

    [Fact]
    public void A_curve_with_a_list_of_shapes()
    {
        Curve two = new Curve(Segment(0, 1).Shape) + new ModelShape[] { Segment(1, 3) };
        Assert.Equal(3.0, Len(two), 9);
        // subtracting the second part of the line leaves the first
        Curve one = two - new ModelShape[] { Segment(1, 3) };
        Assert.Equal(1.0, Len(one), 9);
    }

    [Fact]
    public void Curve_limits_hold_what_they_were_made_from()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var face = box.Faces()[0];
        var shell = (Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[face]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        var vertex = box.Vertices()[0];
        var compound = Compound.Create([box.AsShape()]);

        CurveExtent fromShape = box.AsShape(), fromVertex = vertex, fromFace = face, fromShell = shell, fromSolid = box, fromCompound = compound;

        Assert.True(((Shape)fromSolid.Target).IsSame(box.AsShape()));
        Assert.True(((Shape)fromShape.Target).IsSame(box.AsShape()));
        Assert.True(((Shape)fromVertex.Target).IsSame(vertex.AsShape()));
        Assert.True(((Shape)fromFace.Target).IsSame(face.AsShape()));
        Assert.True(((Shape)fromShell.Target).IsSame(shell.AsShape()));
        Assert.True(((Shape)fromCompound.Target).IsSame(compound.AsShape()));
    }

    [Fact]
    public void The_export_options_change_the_export()
    {
        // a coarser tolerance writes fewer triangles of a sphere
        static long Size(Action<Stream> write)
        {
            using var stream = new MemoryStream();
            write(stream);
            return stream.Length;
        }

        long fineStl = Size(s => Exporters3D.ExportStl(new Sphere(5), s, new StlWriteOptions { LinearDeflection = 1e-3, AngularDeflection = Angle.FromRadians(0.1) }));
        long coarseStl = Size(s => Exporters3D.ExportStl(new Sphere(5), s, new StlWriteOptions { LinearDeflection = 1, AngularDeflection = Angle.FromRadians(1) }));
        Assert.True(coarseStl < fineStl, $"{coarseStl} against {fineStl}");

        long fineGltf = Size(s => Exporters3D.ExportGltf(new Sphere(5), s, new GltfWriteOptions { LinearDeflection = 1e-3, AngularDeflection = Angle.FromRadians(0.1), Unit = LengthUnit.Millimeter }));
        long coarseGltf = Size(s => Exporters3D.ExportGltf(new Sphere(5), s, new GltfWriteOptions { LinearDeflection = 1, AngularDeflection = Angle.FromRadians(1), Unit = LengthUnit.Millimeter }));
        Assert.True(coarseGltf < fineGltf, $"{coarseGltf} against {fineGltf}");

        long fine3mf = Size(s => Exporters3D.ExportThreeMf(new Sphere(5), s, new ThreeMfWriteOptions { LinearDeflection = 1e-3, AngularDeflection = Angle.FromRadians(0.1), Unit = LengthUnit.Millimeter }));
        long coarse3mf = Size(s => Exporters3D.ExportThreeMf(new Sphere(5), s, new ThreeMfWriteOptions { LinearDeflection = 1, AngularDeflection = Angle.FromRadians(1), Unit = LengthUnit.Millimeter }));
        Assert.True(coarse3mf < fine3mf, $"{coarse3mf} against {fine3mf}");
    }

    [Fact]
    public void Cleaning_duplicates_from_a_step_export_shrinks_the_file_and_keeps_the_shape()
    {
        static (long Size, double Volume) Write(bool theClean)
        {
            using var stream = new MemoryStream();
            Assert.True(Exporters3D.ExportStep(new Box(1, 2, 3), stream, new StepWriteOptions { CleanDuplicates = theClean }).IsSuccess);
            long size = stream.Length;
            stream.Position = 0;
            return (size, Importers.ImportStep(stream).Value.Volume);
        }

        var plain = Write(false);
        var cleaned = Write(true);
        Assert.True(cleaned.Size < plain.Size, $"{cleaned.Size} against {plain.Size}");
        Assert.Equal(6.0, plain.Volume, 6);
        Assert.Equal(6.0, cleaned.Volume, 6);
    }

    [Fact]
    public void A_model_shape_compares_by_its_shape()
    {
        ModelShape a = new Box(1, 1, 1), sameShape = ModelShape.For(a.Shape), other = new Box(2, 2, 2);
        Assert.True(a.Equals((object)sameShape));
        Assert.False(a.Equals((object)other));
        Assert.False(a.Equals("a box"));
        Assert.True(a != other);
        Assert.False(a != sameShape);
    }

    [Fact]
    public void A_model_shape_wraps_a_compound_a_shell_and_a_wire_for_their_dimensions()
    {
        var solid = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        ModelShape compound = Compound.Create([solid.AsShape()]);
        Assert.Equal(1.0, compound.Volume, 9);
        ModelShape shell = (Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[solid.Faces()[0]]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        Assert.Equal(1.0, shell.Area, 9);
        ModelShape wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Line(new Point3D(0, 0, 0), new Point3D(2, 0, 0)).Edge]).Value;
        Assert.Equal(2.0, wire.Edges().Sum(e => e.Length), 9);
    }

    [Fact]
    public void A_model_shape_moves_and_transforms()
    {
        ModelShape box = new Box(2, 2, 2);

        ModelShape moved = box.Translated(new Vector3D(1, 2, 3));
        Check.Near(new Point3D(1, 2, 3), moved.Center());
        Assert.Equal(8.0, moved.Volume, 9);

        ModelShape oriented = new Box(2, 4, 6).WithEulerAngles(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(90));
        // the x and y extents swap
        Assert.Equal(4.0, oriented.Bounds().Size.X, 6);
        Assert.Equal(2.0, oriented.Bounds().Size.Y, 6);

        GeneralTransform3D doubled = new GeneralTransform3D().WithValue(1, 1, 2).WithValue(2, 2, 2).WithValue(3, 3, 2);
        Assert.Equal(64.0, box.TransformGeometry(doubled).Volume, 6);
        // a transformation of the shape keeps its geometry, so it must be rigid: this one moves it
        GeneralTransform3D along = new GeneralTransform3D().WithValue(1, 4, 5);
        ModelShape alongX = box.TransformShape(along);
        Check.Near(new Point3D(5, 0, 0), alongX.Center());
        Assert.All(alongX.Faces(), f => Assert.Equal(GeometryKind.Plane, f.GeomType));
        Assert.Throws<InvalidOperationException>(() => box.TransformShape(doubled));

        // ShapeCustom_RestrictionParameters's defaults: an extrusion becomes a spline; planes and spheres stay what they are
        ModelShape extruded = (Face)global::Kerf.Construction.Sweeps.Extrude(new Spline([new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)]).Edge, new Vector3D(0, 0, 3)).Value.Shape;
        Assert.Equal(GeometryKind.Extrusion, extruded.Faces()[0].GeomType);
        ModelShape splines = extruded.ToSplines(degree: 5, tolerance: 1e-4);
        Assert.Equal(GeometryKind.BSpline, splines.Faces()[0].GeomType);
        Assert.Equal(extruded.Area, splines.Area, 3);
        Assert.All(box.ToSplines().Faces(), f => Assert.Equal(GeometryKind.Plane, f.GeomType));
        // A sphere stays one, and its edges are made to fit it (decision 1817; native's aren't, and it's invalid)
        ModelShape approximated = new Sphere(2).ToSplines();
        Assert.All(approximated.Faces(), f => Assert.Equal(GeometryKind.Sphere, f.GeomType));
        Assert.Equal(new Sphere(2).Volume, ((Part)approximated).Volume, 1);
    }

    [Fact]
    public void The_bounding_box_operation_on_a_shape_and_a_sketch()
    {
        Shape box = global::Kerf.Construction.Primitives.Box(1, 2, 3).Value.Shape.AsShape();
        Assert.Equal(6.0, ((Part)BoundingBox(box).Value).Volume, 9);

        // a circle of radius 2's box: a square of side 4
        Sketch sketch = new Circle(2);
        Assert.Equal(16.0, ((Sketch)BoundingBox(sketch).Value).Area, 6);
        Assert.True(((Sketch)BoundingBox(new Sketch()).Value).IsEmpty);
    }

    [Fact]
    public void Mirror_and_split_of_a_list()
    {
        Part box = new Box(2, 2, 2, align: new Alignment(Align.Minimum, Align.Minimum, Align.Minimum));
        ModelShape mirrored = Mirror(new[] { box }, Frame3D.YZ);
        Check.Near(new Point3D(-1, 1, 1), mirrored.Center());
        Assert.Equal(8.0, mirrored.Volume, 6);

        ModelShape top = Split(new Part[] { new Box(2, 2, 2) }, Frame3D.XY, Keep.Top).Value;
        Assert.Equal(4.0, top.Volume, 6);
        Assert.True(top.Center().Z > 0);
        ModelShape bottom = Split(new Part[] { new Box(2, 2, 2) }, Frame3D.XY, Keep.Bottom).Value;
        Assert.True(bottom.Center().Z < 0);

        // a planar face bisects as its plane does
        Face bisector = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        IShape2D shape2D = bisector;
        ModelShape byFace = Split(new Part[] { new Box(2, 2, 2) }, shape2D, Keep.Top).Value;
        Assert.Equal(4.0, byFace.Volume, 6);
    }

    [Fact]
    public void Sweep_every_remaining_section()
    {
        // along a straight path of 5: a section's area or length times 5
        Shape path = new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 5)).Shape;
        Face square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;

        Assert.Equal(20.0, ((Part)Sweep(new[] { new Sketch(square.AsShape()) }, path).Value).Volume, 6);
        Assert.Equal(20.0, ((Part)Sweep(new Shape[] { square.AsShape() }, path.Edges()).Value).Volume, 6);
        Assert.Equal(20.0, Sweep(new[] { new Sketch(square.AsShape()) }, path.Edges()).Value.Volume, 6);
        Assert.Equal(20.0, Sweep((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[square]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape, path).Value.Volume, 6);

        Line section = new(new Point3D(0, 0, 0), new Point3D(2, 0, 0));
        Assert.Equal(10.0, Sweep(section, path).Value.Area, 6);
        Assert.Equal(10.0, Sweep(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([section.Edge]).Value, path).Value.Area, 6);

        // a line object of two straight parts, as such and as a wire: its length 2 + 2, times 5
        Polyline corner = new(new Point3D(0, 0, 0), new Point3D(2, 0, 0), new Point3D(2, 2, 0));
        Assert.Equal(4.0, corner.Wire.Edges().Sum(e => e.Length), 6);
        Assert.Equal(20.0, Sweep(corner, path).Value.Area, 6);
    }

    [Fact]
    public void A_part_and_a_sketch_with_lists()
    {
        Part base_ = new Box(2, 2, 2);
        Part cut = base_.Subtract(new[] { new Part(new Box(4, 4, 2, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Shape) }).Value;
        Assert.Equal(4.0, cut.Volume, 6);

        Part far = new(new Box(2, 2, 2).Translated(new Vector3D(10, 0, 0)).Shape);
        Part both = base_ + new ModelShape[] { far };
        Assert.Equal(16.0, both.Volume, 6);

        Sketch one = new Circle(1);
        Sketch two = one + new ModelShape[] { new Circle(1).Translated(new Vector3D(5, 0, 0)) };
        Assert.Equal(2 * Math.PI, two.Area, 6);
    }

    [Fact]
    public void Points_and_directions_read_and_round()
    {
        Assert.Equal("Direction: (X=1, Y=0, Z=0)", new Direction3D(1, 0, 0).Describe());
        Point3D rounded = new Point3D(1.2345, 2.3456, 3.4567).Rounded(2);
        Assert.Equal((1.23, 2.35, 3.46), (rounded.X, rounded.Y, rounded.Z));
        Check.Near(new Point3D(1, 2, 3), Placement.Translation(new Vector3D(1, 2, 3)).Origin);
    }

    [Fact]
    public void A_curves_tangent_by_default_is_at_its_middle()
    {
        // along a quarter circle, at 45 degrees
        var arc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        Check.AlmostEqual(new Vector3D(-Math.Sqrt(0.5), Math.Sqrt(0.5), 0), arc.TangentAt());
    }

    [Fact]
    public void Shape_copies_with_a_changed_position_or_for_construction()
    {
        Solid box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        Check.Near(new Point3D(5, 6, 7), box.WithPosition(new Point3D(5, 6, 7)).Placement.Origin);
        Assert.True(box.WithForConstruction().ForConstruction);
        Assert.False(box.WithForConstruction(false).ForConstruction);
    }

    [Fact]
    public void Locations_and_planes_multiply_a_shape_into_a_list()
    {
        Solid box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var byLocations = new[] { Placement.At(new Point3D(1, 0, 0)), Placement.At(new Point3D(2, 0, 0)) } * box;
        Assert.Equal(2, byLocations.Count());
        Check.Near(new Point3D(2.5, 0.5, 0.5), byLocations.Last().Center());

        var byPlanes = new[] { Frame3D.XY, Frame3D.XY.Offset(10) } * box;
        Assert.Equal(2, byPlanes.Count());
        Check.Near(new Point3D(0.5, 0.5, 10.5), byPlanes.Last().Center());
    }

    [Fact]
    public void A_shape_less_a_list_of_its_type()
    {
        Solid box = global::Kerf.Construction.Primitives.Box(2, 2, 2).Value.Shape;
        Shape left = box - new[] { global::Kerf.Construction.Primitives.Box(2, 2, 1).Value.Shape };
        Assert.Equal(4.0, ((ModelShape)left).Volume, 6);
    }

    [Fact]
    public void A_sheets_fold_lines_and_rims()
    {
        // two coplanar squares side by side: one edge is shared, and all the others are free
        Face a = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value, b = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value.Translated(new Vector3D(2, 0, 0));
        Shell sheet = (Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[a, b]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        Assert.Single(sheet.FoldLines());
        Assert.Equal(6, sheet.Rims().Count());
    }

    [Fact]
    public void Vertices_add_and_subtract_as_points()
    {
        Vertex a = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3)), b = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(10, 20, 30));
        Check.Near(new Point3D(11, 22, 33), (a + b).Point);
        Check.Near(new Point3D(9, 18, 27), (b - a).Point);
    }
}
