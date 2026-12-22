// Ported from build123d tests/test_algebra.py (OperationsTests) and tests/test_build_generic.py, rewritten in algebra
// form: what a builder test checked of the builder's object is checked of the operation's result. Curve objects (Line,
// Polyline, Spline, PolarLine, …) are made directly rather than in a BuildLine. Omitted:
// - InsertTests, test_deprecated_add, HexArrayTests, LocationsTests, PolarLocationsTests, RectangularArrayTests: builder
//   mode (insert needs a builder; the location tests are of builder contexts).
// - BoundingBoxTests.test_uses_the_builder_object_by_default, test_errors; ChamferTests/FilletTests.test_errors cases
//   with no objects in a builder (TypeError); ScaleTests.test_error_checking's scale(by="a") and ProjectionTests'
//   GroupBy arguments: type errors the compiler rules out, or builder-only.
// - OffsetTests.test_box_offset_combinations: the builder modes; the replace cases are kept.
// - ProjectionTests.test_project_to_sketch2, test_multiple_results, test_no_target, the builder cases of
//   test_project_point and test_project_errors: builder mode. test_parallel_projection_axis: mocks Plane.intersect.
// - TestSweep.test_return_is_cleaned_inside_a_builder's builder half.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class OperationsGenericTests
{
    private static readonly Rectangle Plate = new(1, 2);

    // ---- test_algebra.py OperationsTests ----

    [Fact]
    public void Fillet3D()
    {
        var b = new Box(1, 2, 3);
        var c = Fillet(b, b.Edges(), radius: 0.2).Value;
        Check.AlmostEqual(6.0, b.Volume, 6);
        Check.AlmostEqual(5.804696, c.Volume, 4);
    }

    [Fact]
    public void Fillet2D()
    {
        var r = new Rectangle(1, 2);
        var c = Fillet(r, r.Vertices(), radius: 0.2).Value;
        Check.AlmostEqual(2.0, r.Area, 6);
        Check.AlmostEqual(1.965663, c.Area, 4);
    }

    [Fact]
    public void Chamfer3D()
    {
        var b = new Box(1, 2, 3);
        var c = Chamfer(b, b.Edges(), 0.2).Value;
        Check.AlmostEqual(6.0, b.Volume, 6);
        Check.AlmostEqual(5.56266, c.Volume, 4);
    }

    [Fact]
    public void Chamfer2D()
    {
        var r = new Rectangle(1, 2);
        var c = Chamfer(r, r.Vertices(), 0.2).Value;
        Check.AlmostEqual(2.0, r.Area, 6);
        Check.AlmostEqual(1.92, c.Area, 4);
    }

    [Fact]
    public void ExtrudeThenChamfer()
    {
        var s = new Circle(1);
        var p = Extrude(s, 1).Value;
        p = Chamfer(p, p.Edges().Where(GeometryKind.Circle), 0.3).Value;
        Assert.Equal(4, p.Edges().Where(GeometryKind.Circle).Count);
    }

    [Fact]
    public void ExtrudeBoth()
    {
        var p = Extrude(new Circle(1), 1, new ModelExtrudeOptions { BothDirections = true }).Value;
        Check.AlmostEqual(2, p.Bounds().Value.Size.Z, 4);
    }

    // ---- BoundingBoxTests ----

    [Fact]
    public void BoundingBoxToSketch()
    {
        var box = BoundingBox(new Circle(10).Faces()).Value;
        Check.Is<Compound>(box);
        Check.AlmostEqual(400, box.Area, 5);
        // The ears of mickey: the top corners of the box
        var ears = box.Vertices().OrderBy(Axis3D.YAxis)[..^2];
        Shape mickey = new Circle(10);
        foreach (var ear in ears)
            mickey = mickey + Placement.At(ear.Point) * new Circle(7);
        Check.AlmostEqual(586.1521145312807, mickey.Area, 5);
    }

    [Fact]
    public void BoundingBoxToPart()
    {
        var sphere = new Sphere(1);
        var box = BoundingBox(sphere.Solids()).Value;
        Check.Is<Compound>(box);
        Check.AlmostEqual(8, box.Volume, 5);
        // Vertices have no box
        Check.AlmostEqual(0, BoundingBox(sphere.Vertices()).Value.Volume, 5);
    }

    // ---- ChamferTests ----

    [Fact]
    public void PartChamfer()
    {
        var box = new Box(10, 10, 10);
        Assert.True(Chamfer(box, box.Edges(), 1).Value.Volume < 1000);
    }

    [Fact]
    public void PartChamferAsymLength()
    {
        var box = new Box(10, 10, 10);
        var test = Chamfer(box, box.Edges().ParallelTo(Axis3D.ZAxis), 1, Math.Sqrt(3)).Value;
        Check.AlmostEqual(1000 - 4 * 0.5 * 10 * Math.Sqrt(3), test.Volume, 5);
    }

    [Fact]
    public void PartChamferAsymAngle()
    {
        var box = new Box(10, 10, 10);
        var test = Chamfer(box, box.Edges().ParallelTo(Axis3D.ZAxis), 1, Angle.FromDegrees(60)).Value;
        Check.AlmostEqual(1000 - 4 * 0.5 * 10 * Math.Sqrt(3), test.Volume, 5);
    }

    [Fact]
    public void PartChamferAsymLengthReference()
    {
        var box = new Box(10, 10, 10);
        var face = box.Faces().OrderBy(Axis3D.ZAxis)[^1];
        var test = Chamfer(box, [face.Edges()[0]], 1, Math.Sqrt(3), face).Value;
        Check.AlmostEqual(1000 - 1 * 0.5 * 10 * Math.Sqrt(3), test.Volume, 5);
    }

    [Fact]
    public void PartChamferAsymAngleReference()
    {
        var box = new Box(10, 10, 10);
        var face = box.Faces().OrderBy(Axis3D.ZAxis)[^1];
        var test = Chamfer(box, [face.Edges()[0]], 1, Angle.FromDegrees(60), face).Value;
        Check.AlmostEqual(1000 - 1 * 0.5 * 10 * Math.Sqrt(3), test.Volume, 5);
    }

    [Fact]
    public void PartChamferRecordsHistory()
    {
        var box = new Box(10, 10, 10);
        var test = Chamfer(box, box.Edges(), 1).Value;
        Assert.NotNull(test.History);
    }

    [Fact]
    public void SketchChamfer()
    {
        var square = new Rectangle(10, 10);
        var test = Chamfer(square, square.Vertices(), 1).Value;
        Check.Is<Compound>(test);
        Check.AlmostEqual(100 - 4 * 0.5, test.Area, 5);

        var two = Placement.Translation(-10, 0) * new Rectangle(10, 10) + Placement.Translation(10, 0) * new Rectangle(10, 10);
        test = Chamfer(two, two.Vertices().Between(Axis3D.XAxis, minimum: 0, maximum: 20), 1).Value;
        Check.AlmostEqual(200 - 4 * 0.5, test.Area, 5);
    }

    [Fact]
    public void SketchChamferWithHole()
    {
        var square = new Rectangle(20, 20) - new Rectangle(5, 5);
        var test = Chamfer(square, square.Vertices().GroupBy(Axis3D.YAxis).Last(), 2).Value;
        var face = test.SingleFace();
        Assert.True(face.IsValid);
        Assert.Single(face.InnerWires());
        Check.AlmostEqual(375 - 2 * 2, face.Area, 5);
    }

    [Fact]
    public void SketchChamferAsymLength()
    {
        var square = new Rectangle(10, 10);
        var test = Chamfer(square, square.Vertices(), 1, Math.Sqrt(3)).Value;
        Check.AlmostEqual(100 - 4 * 0.5 * Math.Sqrt(3), test.Area, 5);
    }

    [Fact]
    public void SketchChamferAsymAngle()
    {
        var square = new Rectangle(10, 10);
        var test = Chamfer(square, square.Vertices(), 1, Angle.FromDegrees(60)).Value;
        Check.AlmostEqual(100 - 4 * 0.5 * Math.Sqrt(3), test.Area, 5);
    }

    [Fact]
    public void SketchChamferAsymAngleReference()
    {
        var rect = new Rectangle(10, 10);
        var edge = rect.Edges().OrderBy(Axis3D.YAxis)[0];
        var vertex = edge.Vertices()[0];
        var test = Chamfer(rect, [vertex], 1, Angle.FromDegrees(60), edge).Value;
        Check.AlmostEqual(100 - 0.5 * Math.Sqrt(3), test.Area, 5);
    }

    [Fact]
    public void SketchChamferAsymLengthReference()
    {
        var rect = new Rectangle(10, 10);
        var edge = rect.Edges().OrderBy(Axis3D.YAxis)[0];
        var vertex = edge.Vertices()[0];
        var test = Chamfer(rect, [vertex], 1, Math.Sqrt(3), edge).Value;
        Check.AlmostEqual(100 - 0.5 * Math.Sqrt(3), test.Area, 5);
        Check.AlmostEqual(9, test.Edges().OrderBy(Axis3D.YAxis)[0].Length);
    }

    private static Wire Corner() => ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0)], closed: false).Value;

    [Fact]
    public void WireChamfer()
    {
        var corner = Corner();
        var test = Chamfer(corner, corner.Vertices(), 1).Value;
        Check.Is<Wire>(test);
        Check.AlmostEqual(9 + 9 + Math.Sqrt(2), ((Wire)test).Length);
    }

    [Fact]
    public void WireChamferLength2()
    {
        var corner = Corner();
        var test = (Wire)Chamfer(corner, corner.Vertices(), 1, 2).Value;
        Check.AlmostEqual(9 + 8 + Math.Sqrt(1 + 2 * 2), test.Length);
    }

    [Fact]
    public void WireChamferLength2Edge()
    {
        var line = Corner();
        var edge = line.Edges().OrderBy(Axis3D.YAxis)[0];
        var test = Chamfer(line, line.Vertices(), 1, 2, edge).Value;
        Check.AlmostEqual(9, test.Edges().OrderBy(Axis3D.YAxis)[0].Length);
    }

    [Fact]
    public void ChamferErrors()
    {
        var box = new Box(1, 1, 1);
        // A solid's corners are chamfered since 0.14.0 (decision 81210), up to half an edge where both its ends are cut
        var corners = Chamfer(box, box.Vertices(), 1);
        Assert.Equal(ModelingDiagnostics.ChamferFailed, corners.Error!.Code);
        Assert.True(corners.Error.TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(0.5, most, 1e-9);

        var square = new Rectangle(1, 1);
        KerfAssert.Throws<ArgumentException>(() => Chamfer(square, square.Edges(), 1));

        var square10 = new Rectangle(10, 10);
        // A second distance and an angle together, or a reference face with one distance, can't be written since OPS-A (Q1)
        KerfAssert.Throws<ArgumentNullException>(() => Chamfer(square10, (IEnumerable<Edge>)null!, 1));

        KerfAssert.Throws<ArgumentException>(() => Chamfer(Corner(), [Corner().Edges()[0]], 1));
    }

    [Fact]
    public void AChamferTakesItsTarget()
    {
        // The form without a target, which found it from where the edges were selected, is gone (decision 2835): a lone edge
        // given with itself as the target isn't a 3D object, which is misuse
        var line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        KerfAssert.Throws<ArgumentException>(() => Chamfer(line, [line], 0.1));
    }

    [Fact]
    public void ChamferInvalidDimension()
    {
        // A parent compound of mixed dimension has no dimension to dispatch on
        var mixed = Compound.Create([new Box(1, 1, 1).SingleSolid(), ShapeFactory.Line(new Point3D(5, 0, 0), new Point3D(6, 0, 0)).Value]);
        // build123d raises "Invalid object dimension"; here it's a failure saying so, carrying the edge (Swarf's request 12)
        var r = Chamfer(mixed, [mixed.Edges()[0]], 0.1);
        Assert.Equal(ModelingDiagnostics.MixedDimensions, r.Error!.Code);
        Assert.Equal("Can't chamfer a shape that mixes 1 solid with 1 edge: a chamfer works on shapes of one dimension. Chamfer the solids on their own.", r.Error.Message);
        Assert.Single(r.Error.Shapes);
    }

    [Fact]
    public void SheetChamfer()
    {
        // A vertex on the free boundary of a planar face of a sheet
        var sheet = Shell.Create([ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value]);
        var vertex = sheet.Vertices()[0];
        var test = Chamfer(sheet, [vertex], 1).Value;
        Check.Is<Shell>(test);
        Check.AlmostEqual(100 - 0.5, test.Area, 5);
    }

    // ---- FilletTests ----

    [Fact]
    public void PartFillet()
    {
        var box = new Box(10, 10, 10);
        Assert.True(Fillet(box, box.Edges(), radius: 1).Value.Volume < 1000);
    }

    [Fact]
    public void SketchFillet()
    {
        var square = new Rectangle(10, 10);
        var test = Fillet(square, square.Vertices(), radius: 1).Value;
        Check.AlmostEqual(100 - 4 + Math.PI, test.Area, 5);

        var two = Placement.Translation(-10, 0) * new Rectangle(10, 10) + Placement.Translation(10, 0) * new Rectangle(10, 10);
        test = Fillet(two, two.Vertices().Between(Axis3D.XAxis, minimum: 0, maximum: 20), radius: 1).Value;
        Check.AlmostEqual(200 - 4 + Math.PI, test.Area, 5);
    }

    [Fact]
    public void SheetFillet()
    {
        var sheet = Shell.Create([ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value]);
        var test = Fillet(sheet, sheet.Vertices(), radius: 1).Value;
        Check.Is<Shell>(test);
        Check.AlmostEqual(100 - 4 + Math.PI, test.Area, 5);
    }

    [Fact]
    public void FilletErrors()
    {
        var box = new Box(1, 1, 1);
        KerfAssert.Throws<ArgumentException>(() => Fillet(box, box.Vertices(), radius: 1));
        var square = new Rectangle(1, 1);
        KerfAssert.Throws<ArgumentException>(() => Fillet(square, square.Edges(), radius: 1));
    }

    [Fact]
    public void FilletNoObjects()
    {
        KerfAssert.Throws<ArgumentNullException>(() => Fillet(new Rectangle(1, 1), (IEnumerable<Vertex>)null!, radius: 1));
    }

    [Fact]
    public void AFilletTakesItsTarget()
    {
        var line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        KerfAssert.Throws<ArgumentException>(() => Fillet(line, [line], radius: 0.1));
    }

    [Fact]
    public void Fillet1DRequiresVertices()
    {
        var line = ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(5, 0, 0), new Point3D(5, 5, 0)], closed: false).Value;
        var e = KerfAssert.Throws<ArgumentException>(() => Fillet(line, line.Edges(), radius: 1));
        Assert.Contains("takes only Vertices", e.Message);
    }

    [Fact]
    public void Fillet1D()
    {
        // The ends of an open wire are skipped
        var line = ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(5, 0, 0), new Point3D(5, 5, 0)], closed: false).Value;
        var test = (Wire)Fillet(line, line.Vertices(), radius: 1).Value;
        Check.AlmostEqual(4 + 4 + Math.PI / 2, test.Length, 5);
    }

    [Fact]
    public void FilletInvalidDimension()
    {
        var mixed = Compound.Create([new Box(1, 1, 1).SingleSolid(), ShapeFactory.Line(new Point3D(5, 0, 0), new Point3D(6, 0, 0)).Value]);
        var r = Fillet(mixed, [mixed.Edges()[0]], radius: 0.1);
        Assert.Equal(ModelingDiagnostics.MixedDimensions, r.Error!.Code);
        Assert.StartsWith("Can't fillet a shape that mixes 1 solid with 1 edge:", r.Error.Message, StringComparison.Ordinal);
    }

    // ---- MirrorTests ----

    [Fact]
    public void MirrorLine()
    {
        var edge = ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(2, 0, 0)).Value;
        var wire = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(5, 0, 0)), 1)).Value]).Value;
        var test = Mirror([edge, wire], Frame3D.YZ);
        Check.Is<Compound>(test);
        Assert.Empty(test.Edges().Between(Axis3D.XAxis, minimum: 0, maximum: 10));
        Assert.Equal(2, test.Edges().Between(Axis3D.XAxis, minimum: -10, maximum: 0).Count);
    }

    [Fact]
    public void MirrorSketch()
    {
        var edge = ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(2, 0, 0)).Value;
        var wire = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(5, 0, 0)), 1)).Value]).Value;
        var face = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(8, 0, 0))))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        var compound = Compound.Create(((IEnumerable<Face>)[ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(8, 8, 0))))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value, ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(8, -8, 0))))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value]).Select(shape => ((IShape)shape).AsShape()));
        var test = Mirror([edge, wire, face, compound], Frame3D.YZ);
        // Mixed dimensions: a plain compound, held by an assembly with no children
        Assert.Equal(typeof(Assembly), test.GetType());
        Check.Is<Compound>(test);
        Assert.Empty(test.Edges().Between(Axis3D.XAxis, minimum: 0, maximum: 10));
        Assert.Empty(test.Faces().Between(Axis3D.XAxis, minimum: 0, maximum: 10));
        Assert.Equal(3, test.Faces().Between(Axis3D.XAxis, minimum: -10, maximum: 0).Count);
    }

    [Fact]
    public void MirrorPart()
    {
        var cone = Primitives.Cone(2, 1, 2, Frame3D.At(new Point3D(5, 4, 0))).Value.Shape;
        var test = Mirror(cone, Frame3D.YZ);
        Check.Is<Compound>(test);
        Assert.Single(test.Solids().Between(Axis3D.XAxis, minimum: -10, maximum: 0));
    }

    [Fact]
    public void MirrorDefaultPlane()
    {
        var test = Mirror(Placement.Translation(0, 5) * new Rectangle(1, 1), Frame3D.XZ);
        Check.AlmostEqual(-5, test.Bounds().Value.Center.Y, 5);
    }

    [Fact]
    public void MirrorChangingObjectType()
    {
        // Using gp_GTrsf for the mirror operation may change the nature of the object
        double ringR = 9, ringT = 2, wheelR = 10, wheelT = 6;
        var side = new Trapezoid(wheelR, wheelT / 2, Angle.FromDegrees(90), Angle.FromDegrees(45), align: new Alignment(Align.Minimum, Align.Minimum))
                   - Placement.Translation(ringR, ringT / 2) * new Circle(ringT / 2)
                   - Placement.Translation(wheelR, ringT / 2) * new Rectangle(2, 2);
        var p = Revolve(Frame3D.XZ * side, Axis3D.ZAxis).Value;
        var mirrored = Mirror(p, Frame3D.XY);
        Assert.Equal(GeometryKind.Plane, mirrored.Faces().OrderBy(Axis3D.ZAxis)[0].GeometryKind);
    }

    [Fact]
    public void MirrorNoObjects()
    {
        var e = KerfAssert.Throws<ArgumentNullException>(() => Mirror((IEnumerable<Shape>)null!, Frame3D.XZ));
        Assert.Equal("shapes", e.ParamName);
    }

    // ---- OffsetTests ----

    [Fact]
    public void SingleLineOffset()
    {
        var test = Offset(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, 1).Value;
        Check.Is<Compound>(test);
        Check.AlmostEqual(2 + 2 * Math.PI, test.Wires()[0].Length, 5);
    }

    [Fact]
    public void SingleLineOffsetStaysInPlane()
    {
        // Issue #604
        var around = Offset(Frame3D.XZ * ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 10, 0)).Value, 1).Value;
        Check.AlmostEqual(0, around.Bounds().Value.Size.Y, 5);
    }

    [Fact]
    public void LineOffset()
    {
        var l1 = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var l2 = ShapeFactory.Line(l1.PositionAt(1), new Point3D(1, 1, 0)).Value;
        var test = FillOutline(Offset([l1, l2], 1).Value).Value;
        Check.AlmostEqual(Math.PI * 1.25 + 3, test.Area, 5);
    }

    [Fact]
    public void FaceOffset()
    {
        var test = Offset(new Rectangle(1, 1), 1, new ModelOffsetOptions { Join = JoinKind.Intersection }).Value;
        Assert.IsType<Sketch>(test);
        Check.AlmostEqual(9, test.Area, 5);
    }

    [Fact]
    public void FaceOffsetWithHoles()
    {
        var sk = new Rectangle(100, 100) - new GridPlacements(80, 80, 2, 2) * new Circle(5);
        var sk2 = Offset(sk, -5).Value;
        Assert.True(sk2.SingleFace().IsValid);
        Assert.True(sk2.Area < sk.Area);
        Assert.Equal(1, sk2.Count);
    }

    [Fact]
    public void BoxOffset()
    {
        var inner = Offset(new Box(10, 10, 10), -1, new ModelOffsetOptions { Join = JoinKind.Intersection }).Value;
        Assert.IsType<Part>(inner);
        Check.AlmostEqual(10 * 10 * 10 - (10 * 10 * 10 - 8 * 8 * 8), inner.Volume, 5);
        Check.AlmostEqual(2 * 2 * 2, Offset(new Box(4, 4, 4), -1, new ModelOffsetOptions { Join = JoinKind.Intersection }).Value.Volume, 5);
        Check.AlmostEqual(6 * 6 * 6, Offset(new Box(4, 4, 4), 1, new ModelOffsetOptions { Join = JoinKind.Intersection }).Value.Volume, 5);
    }

    [Fact]
    public void BoxOffsetWithOpening()
    {
        var box = new Box(10, 10, 10);
        var test = Offset(box, -1, new ModelOffsetOptions { Openings = [.. box.Faces().GroupBy(Axis3D.ZAxis).Last()], Join = JoinKind.Intersection }).Value;
        Check.AlmostEqual(10 * 10 * 10 - 8 * 8 * 9, test.Volume, 5);

        test = Offset(box, -1, new ModelOffsetOptions { Openings = [box.Faces().OrderBy(Axis3D.ZAxis)[^1]], Join = JoinKind.Intersection }).Value;
        Check.AlmostEqual(10 * 10 * 10 - 8 * 8 * 9, test.Volume, 5);
    }

    [Fact]
    public void OffsetCurve()
    {
        Shape s = Offset(new Bezier(new Point3D(0, 0, 0), new Point3D(1, 5, 0), new Point3D(0, 10, 0)).Edge, 1).Value;
        s = s - new Rectangle(100, 100, align: new Alignment(Align.Maximum, Align.Center));
        Check.Is<Compound>(s);
        var offset = Offset(s, 1).Value;
        Assert.False(offset.IsEmpty);
        Assert.True(offset.Edges().Count > 4);
    }

    [Fact]
    public void OffsetFaceWithInnerWire()
    {
        // The offset amount gives the inner wire zero length
        var b = new Rectangle(1, 1) - new RegularPolygon(0.25, 3);
        var test = Offset(b, 0.125).Value;
        Check.AlmostEqual(1 * 1 + 2 * 0.125 * 2 + Math.PI * 0.125 * 0.125, test.Area, 5);
        Assert.Empty(test.SingleFace().InnerWires());
    }

    [Fact]
    public void OffsetFaceWithMinLength()
    {
        var c = Offset(new Circle(0.5), 0.125, new ModelOffsetOptions { MinEdgeLength = 0.1 }).Value;
        Check.AlmostEqual(Math.PI * Math.Pow(0.5 + 0.125, 2), c.Area, 5);
    }

    [Fact]
    public void OffsetFaceWithMinLengthAndInner()
    {
        var c = new Circle(0.5) - new RegularPolygon(0.25, 3);
        var test = Offset(c, 0.125, new ModelOffsetOptions { MinEdgeLength = 0.1 }).Value;
        Check.AlmostEqual(Math.PI * Math.Pow(0.5 + 0.125, 2), test.Area, 5);
        Assert.Empty(test.SingleFace().InnerWires());
    }

    [Fact]
    public void OffsetABareSolid()
    {
        // A Solid rather than the Part a builder would hand back
        var hollowed = Offset(Primitives.Box(10, 10, 10).Value.Shape, -1, new ModelOffsetOptions { Openings = [] }).Value;
        Check.AlmostEqual(8 * 8 * 8, hollowed.Volume, 5);
    }

    [Fact]
    public void OffsetReturnsACurveForEdges()
    {
        var result = Offset(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value, 1, new ModelOffsetOptions { Side = Side.Left }).Value;
        Check.Is<Compound>(result);
        Assert.True(result.Edges().Count > 1);
    }

    [Fact]
    public void OffsetAlgebraWire()
    {
        Point3D[] pts =
        [
            new Point3D(11.421, 10.15, 0), new Point3D(11.421, 84.582, 0), new Point3D(19.213, 118.618, 0), new Point3D(17.543, 127.548, 0), new Point3D(-10.675, 127.548, 0), new Point3D(-10.675, 118.618, 0),
            new Point3D(-19.313, 118.618, 0),
        ];
        var line = new FilletPolyline(pts, radius: 3.177);
        Assert.Equal(11, line.Edges().Count);
        var oLine = Offset(line, 2).Value;
        Assert.Equal(24, oLine.Edges().Count);
    }

    [Fact]
    public void OffsetBadType()
    {
        KerfAssert.Throws<ArgumentException>(() => Offset(ShapeFactory.VertexAt(new Point3D(0, 0, 0)), 1));
    }

    [Fact]
    public void OffsetFailure()
    {
        var cup = Loft([new Circle(35), Placement.Translation(0, 0, 50) * new Circle(37.62)]).Value.Part;
        var topf = cup.Faces().OrderBy(Axis3D.ZAxis)[^1];
        // build123d's test expects the kernel's offset to fail here. The loft of two circles is a cone's frustum, which Kerf
        // recognises as a taper and shells exactly (decision 2918): the cone moved in by 2 along its normal, its radius
        // r(z) − 2·√(1 + k²) for the frustum's r(z) = 35 + k·z, from the floor at 2 to the open top
        var shelled = Offset(cup, -2, new ModelOffsetOptions { Openings = [topf] });
        Assert.True(shelled.IsSuccess, shelled.Error?.Message);
        var k = 2.62 / 50;
        double Cone(double r0, double r1, double h) => Math.PI * h * (r0 * r0 + r0 * r1 + r1 * r1) / 3;
        var inset = 2 * Math.Sqrt(1 + k * k);
        var expected = Cone(35, 37.62, 50) - Cone(35 + 2 * k - inset, 37.62 - inset, 48);
        Assert.Equal(expected, shelled.Value.Volume, 1e-6 * expected);
    }

    [Fact]
    public void FlippedFaces()
    {
        var box = new Box(10, 10, 10);
        foreach (var originalFace in box.Faces())
        {
            var offsetFace = Offset(originalFace, -3).Value.SingleFace();
            Check.TupleAlmostEqual(Check.Of(originalFace.NormalAt()), Check.Of(offsetFace.NormalAt()), 3);
        }
    }

    [Fact]
    public void OffsetNoObjects()
    {
        var e = KerfAssert.Throws<ArgumentNullException>(() => Offset((IEnumerable<Shape>)null!, 1));
        Assert.Equal("shapes", e.ParamName);
    }

    // ---- ProjectionTests ----

    [Fact]
    public void ProjectToSketch()
    {
        var outline = new Rectangle(10, 15);
        var profile = Fillet(outline, outline.Vertices().GroupBy(Axis3D.YAxis).Last(), 2).Value;
        var loaf = Extrude(Frame3D.YZ * profile, 15, new ModelExtrudeOptions { BothDirections = true }).Value;
        var refPoints = loaf.Vertices().GroupBy(Axis3D.XAxis).Last().GroupBy(Axis3D.ZAxis).First();
        var origin = ((refPoints[0].Point.ToVector() + refPoints[1].Point.ToVector()) / 2).ToPoint();
        var xDir = refPoints.OrderBy(Axis3D.YAxis)[^1].Point - refPoints.OrderBy(Axis3D.YAxis)[0].Point;
        var workplane = ProjectWorkplane(origin, xDir, new Vector3D(1, 0, 1), 30);
        var projection = Project(loaf.Faces().OrderBy(Axis3D.XAxis)[^1], workplane).Value;
        Check.Is<Compound>(projection);
        Check.AlmostEqual(104.85204601097809, projection.Area, 5);
        Assert.Equal(6, projection.Edges().Count);
    }

    [Fact]
    public void ProjectPoint()
    {
        Check.AlmostEqual(new Point3D(1, 2, 0), ProjectPoints(new Point3D(1, 2, 3), Frame3D.XY)[0], 5);
        Check.AlmostEqual(new Point3D(1, 3, 0), ProjectPoints(ShapeFactory.VertexAt(new Point3D(1, 2, 3)), Frame3D.XZ)[0], 5);
        Check.AlmostEqual(new Point3D(2, 3, 0), ProjectPoints(ShapeFactory.VertexAt(new Point3D(1, 2, 3)), Frame3D.YZ)[0], 5);
    }

    [Fact]
    public void ProjectFace()
    {
        var projection = Project(ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY.Offset(5)))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value, Frame3D.XY).Value;
        Check.Is<Compound>(projection);
        Check.AlmostEqual(1, projection.Area, 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), projection.Faces()[0].Center(), 5);
    }

    [Fact]
    public void ProjectEdgesKeepsOnlyFaces()
    {
        // As build123d's algebra mode, which keeps the faces of each projection: edges alone give none, which is a failure
        // saying so (decision 2840), where it was an empty Curve
        var projection = Project([ShapeFactory.Line(new Point3D(0, 1, 2), new Point3D(3, 4, 5)).Value, ShapeFactory.Line(new Point3D(-1, 2, 3), new Point3D(-4, 5, -6)).Value], Frame3D.XY);
        Assert.Equal(ModelingDiagnostics.NothingProjected, projection.Error!.Code);
    }

    [Fact]
    public void ProjectErrors()
    {
        KerfAssert.Throws<ArgumentNullException>(() => Project((IEnumerable<Shape>)null!, Frame3D.XY));
        KerfAssert.Throws<ArgumentException>(() => Project(ShapeFactory.VertexAt(new Point3D(1, 2, 3)), Frame3D.XY));
    }

    // ---- ScaleTests ----

    [Fact]
    public void ScaleLine()
    {
        var curve = Scale(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, 2);
        Check.Is<Compound>(curve);
        Check.AlmostEqual(2, curve.Edges().Sum(e => e.Length), 5);
    }

    [Fact]
    public void ScaleSketch()
    {
        var sketch = Scale(new Rectangle(1, 1).SingleFace(), 2);
        Check.Is<Compound>(sketch);
        Check.AlmostEqual(4, sketch.Area, 5);
        Check.AlmostEqual(4.0, Scale(new Rectangle(1, 1), by: 2).Area, 5);
    }

    [Fact]
    public void ScalePart()
    {
        var part = Scale(new Box(1, 1, 1), by: new Vector3D(2, 2, 2));
        Assert.IsType<Part>(part);
        Check.AlmostEqual(8.0, part.Volume, 5);
    }

    [Fact]
    public void ScaleAbout()
    {
        var box = new Box(1, 1, 1).Located(Placement.At(new Point3D(10, 0, 0)));
        Check.AlmostEqual(10, Scale(box, 2).Center().X, 5);
        Check.AlmostEqual(20, Scale(box, 2, center: new Point3D(0, 0, 0)).Center().X, 5);
    }

    [Fact]
    public void ScaleWrapping()
    {
        var skt = new Sketch().Add(new GridPlacements(10, 10, 2, 2) * new Rectangle(1, 1)).Value;
        var skt2 = Scale(skt, 2);   // unwrap is called here
        Assert.Equal(4, skt2.Count);
        Check.AlmostEqual(4 * 2 * 2, skt2.Area, 5);
    }

    [Fact]
    public void ScaleChangingGeometry()
    {
        Check.AlmostEqual(4, Scale(new Rectangle(1, 2), by: new Vector3D(2, 1, 0)).Area, 5);
    }

    [Fact]
    public void ScaleNoObjects()
    {
        KerfAssert.Throws<ArgumentNullException>(() => Scale((IEnumerable<Shape>)null!, 2));
    }

    // ---- SplitReturnTypeTests ----

    [Fact]
    public void SplitReturnsASketchForFaces()
    {
        var result = Split(new Rectangle(10, 10).SingleFace(), Frame3D.YZ, keep: Keep.Top).Value;
        Check.Is<Compound>(result);
        Check.AlmostEqual(50, result.Area, 5);
    }

    [Fact]
    public void SplitReturnsACurveForEdges()
    {
        var result = Split(ShapeFactory.Line(new Point3D(-5, 0, 0), new Point3D(5, 0, 0)).Value, Frame3D.YZ, keep: Keep.Top).Value;
        Check.Is<Compound>(result);
        Check.AlmostEqual(5, result.Edges().Sum(e => e.Length), 5);
    }

    [Fact]
    public void SplitReturnsAPartForSolids()
    {
        var result = Split(new Box(10, 10, 10).SingleSolid(), Frame3D.YZ, keep: Keep.Top).Value;
        Check.Is<Compound>(result);
        Check.AlmostEqual(500, result.Volume, 5);
    }

    [Fact]
    public void SplitKeepingBothHalves()
    {
        var result = Split(new Rectangle(10, 10).SingleFace(), Frame3D.YZ, keep: Keep.Both).Value;
        Check.Is<Compound>(result);
        Assert.Equal(2, result.Faces().Count);
        Check.AlmostEqual(100, result.Area, 5);
    }

    [Fact]
    public void SplitByFace()
    {
        var result = Split(new Box(10, 10, 10), ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, keep: Keep.Bottom).Value;
        Check.AlmostEqual(500, result.Volume, 5);
    }

    // ---- TestSweep ----

    [Fact]
    public void SweepReturnIsCleaned()
    {
        // Issue #451: a path of two collinear lines sweeps seams between the side faces; clean removes them
        var path = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 1)).Value, ShapeFactory.Line(new Point3D(0, 0, 1), new Point3D(0, 0, 2)).Value]).Value;
        var section = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Assert.Equal(6, Sweep(section, path).Value.Shape.Faces().Count);
        Assert.Equal(10, Sweep(section, path, new ModelSweepOptions { Clean = false }).Value.Shape.Faces().Count);
    }

    [Fact]
    public void SweepUp()
    {
        // An up direction holds the section's attitude to it instead of letting it follow the path's own turning. The
        // minimal-twist frame keeps the section square to the path, so it holds the section's area times the path's length;
        // the up direction keeps the tilt to the vertical the section has at the start, which this path's slope leaves
        // behind, so it holds less: 31.0693 against 31.3825 (kernel decision 3383). Closed: the section's area times the
        // integral of its normal (carried rigidly in the sweep's frames, 8192 of them) along the path, 31.0693211; fitted to
        // 1e-5 (decision 93201, placeholder) the sweep holds 31.069325, to 1e-4 it held 31.06866
        var path = new Spline([new Point3D(0, 0, 0), new Point3D(5, 3, 5), new Point3D(10, 0, 10)]).Edge;
        var section = Frame3D.At(new Point3D(0, 0, 0), zDirection: path.TangentAt(0)) * new Rectangle(2, 1);

        var following = Sweep(section, path).Value.Shape;
        var up = Sweep(section, path, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) }).Value.Shape;

        Check.AlmostEqual(2 * path.Length, following.Volume, 3);
        Assert.Equal(31.0693211, up.Volume, 1e-5);
        Assert.True(up.Volume < 2 * path.Length - 0.3);
        Assert.False(following.Vertices().Select(v => v.Center()).Zip(up.Vertices().Select(v => v.Center())).All(p => p.First.DistanceTo(p.Second) < 1e-3));
    }

    [Fact]
    public void SweepSingleSection()
    {
        var test = Sweep(new Rectangle(2, 2), ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10)).Value).Value.Shape;
        Assert.IsType<Part>(test);
        Check.AlmostEqual(40, test.Volume, 5);
    }

    [Fact]
    public void SweepMultiSection()
    {
        const int segmentCount = 6;
        var handlePath = ShapeFactory.FromEdgesInAnyOrder([new Spline([new SplinePoint(new Point3D(-10, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 0, 1))], Weight = 1.5 }, new Point3D(0, 0, 5), new SplinePoint(new Point3D(10, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 0, -1))], Weight = 1.5 }]).Edge]).Value;
        var sections = new List<Shape>();
        for (int i = 0; i <= segmentCount; i++)
        {
            var plane = Frame3D.At(handlePath.PositionAt(i / (double)segmentCount), zDirection: handlePath.TangentAt(i / (double)segmentCount));
            Shape section = i % segmentCount == 0
                ? new Circle(1)
                : Fillet(Plate, Plate.Vertices(), radius: 0.2).Value;
            sections.Add(plane * section);
        }
        var handle = Sweep(sections, handlePath, new ModelSweepOptions { Multisection = true }).Value.Shape;
        // 54.116 before kernel decision 2917, and 54.11 by native OCCT, both missing the sections between the ends: the
        // sweep now passes through them, blending between them by length along the path
        Check.AlmostEqual(53.786, handle.Volume, 2);
    }

    [Fact]
    public void SweepBinormal()
    {
        var path = new Spline([new SplinePoint(new Point3D(0, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 0, 1))] }, new SplinePoint(new Point3D(-12, 8, 10)) { Tangents = [new SplineTangent.Along(new Vector3D(-1, 0, 0))] }]).Edge;
        var binormal = ShapeFactory.Line(new Point3D(-5, 5, 0), new Point3D(-8, 10, 0)).Value;
        var swept = Sweep(new Rectangle(4, 6), path, new ModelSweepOptions { Frame = ModelSweepFrame.Rail(binormal) }).Value.Shape;

        var endFace = swept.Faces().Where(GeometryKind.Plane).OrderBy(Axis3D.XAxis)[0];
        var faceBinormalAxis = Axis3D.Through(endFace.Center(), binormal.PositionAt(1) - endFace.Center());
        var faceNormalAxis = Axis3D.Through(endFace.Center(), endFace.NormalAt());
        Assert.True(faceNormalAxis.IsNormal(faceBinormalAxis, Constants.AngularTolerance));
    }

    [Fact]
    public void SweepEdge()
    {
        var arc = new PolarLine(new Point3D(1, 0, 0), 2, Angle.FromDegrees(135));
        var arcPath = new PolarLine(arc.PositionAt(1), 10, Angle.FromDegrees(45));
        var swept = Sweep(arc, arcPath).Value.Shape;
        Assert.IsType<Sketch>(swept);
        Check.AlmostEqual(2 * 10, swept.Area, 5);
    }

    [Fact]
    public void SweepEdgeAlongWire()
    {
        var spine = ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 10, 0), new Point3D(10, 10, 0)], closed: false).Value;
        var sect = spine.PerpendicularLine(2, 0);
        var swept = Sweep(sect, spine, new ModelSweepOptions { Corners = SweepCorners.Mitered }).Value.Shape;
        Assert.True(swept.Area > 38);
    }

    [Fact]
    public void SweepNoPath()
    {
        KerfAssert.Throws<ArgumentNullException>(() => Sweep(new PolarLine(new Point3D(1, 0, 0), 2, Angle.FromDegrees(135)), (IShape1D)null!));
    }

    [Fact]
    public void SweepNoSections()
    {
        KerfAssert.Throws<ArgumentException>(() => Sweep([], new PolarLine(new Point3D(1, 0, 0), 2, Angle.FromDegrees(135))));
    }

    [Fact]
    public void SweepPathFromEdges()
    {
        double d = 8.5, h = 4.65, lip = 0.5;
        var slot = new Rectangle(d * 3, d);
        var sk = Fillet(slot, slot.Vertices().GroupBy(Axis3D.XAxis).First(), d / 2).Value;
        var p = Extrude(sk, 4.65).Value;
        var topEdges = p.Edges().GroupBy(Axis3D.ZAxis)[2].OrderBy(Axis3D.XAxis)[0..3].OrderBy(Axis3D.YAxis);
        var sk2 = Frame3D.ZY.Offset(-d * 3 / 2) * (Placement.Translation(h, -d / 2) * new Rectangle(2 * lip, 2 * lip));
        var result = p - Sweep(sk2, topEdges).Value.Shape;
        Assert.True(result.IsValid);
    }

    [Fact]
    public void EdgeSweepKeepsShell()
    {
        // Issue #777: the faces an edge sweeps out stay in their shell
        var swept = Sweep(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 10, 0)).Value, ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 0, 10)], closed: false).Value,
                          new ModelSweepOptions { Corners = SweepCorners.Mitered }).Value.Shape;
        Assert.IsType<Sketch>(swept);
        Assert.Equal(2, swept.Faces().Count);
        Check.AlmostEqual(200, swept.Area, 5);
        var shell = swept.SingleShell();
        Assert.True(shell.IsValid);
        Assert.Equal(2, shell.Faces().Count);
    }

    [Fact]
    public void SweepPathError()
    {
        var e1 = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var e2 = ShapeFactory.Line(new Point3D(2, 0, 0), new Point3D(3, 0, 0)).Value;
        var swept = Sweep(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 1, 0)).Value, new ShapeList<Edge>([e1, e2]));
        Assert.Equal(ModelingDiagnostics.PathNotJoined, swept.Error!.Code);
    }
}
