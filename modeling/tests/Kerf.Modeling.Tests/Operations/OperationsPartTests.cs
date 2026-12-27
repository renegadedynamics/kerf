// Ported from build123d tests/test_build_part.py, the operation tests rewritten in algebra form. Omitted:
// - TestAlign, TestBasePartObjectFirewall, TestBuildPart, TestBuildPartExceptions, TestCounterBoreHole,
//   TestCounterSinkHole, TestCylinder, TestHole, TestTorus, TestWedge, TestConvexPolyhedron: builder mode or objects,
//   not operations.
// - TestMakeBrakeFormed: make_brake_formed isn't ported (deprecated in favour of BuildSheet).
// - TestPartOperationDraft.test_draftangleerror_from_solid_draft, TestExtrude.test_extrude_until_invalid_sewn_shape,
//   test_extrude_until_invalid_split, TestLoft.test_loft_invalid_recovery, test_loft_recovery_remains_invalid,
//   TestProjectWorkplane.test_x_dir_perpendicular_to_projection_dir: mock OCP or build123d internals.
// - TestProjectWorkplane.test_invalid_context, TestRevolve's and TestSection's builder-default cases
//   (test_no_profiles in a builder, test_default_plane_from_context), TestSection.test_no_section_planes (an explicit
//   None): builder mode.
// - TestLoft.test_loft_with_two_holes, test_loft_with_inconsistent_holes: need Text (phase 7); the same checks are made
//   with faces holding two circular holes.
// The BuildLine/BuildSketch profiles of TestRevolve are made with the curve objects and FillOutline.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class OperationsPartTests
{
    // ---- TestPartOperationDraft ----

    private readonly Solid _box = new Box(10, 10, 10).SingleSolid();

    private ShapeList<Face> Sides => _box.Faces().NotParallelTo(Axis3D.ZAxis);

    private Frame3D NeutralPlane => Frame3D.Of(_box.Faces().OrderBy(Axis3D.ZAxis)[0]);

    [Fact]
    public void SuccessfulDraft()
    {
        var result = Draft(_box, Sides, NeutralPlane, Angle.FromDegrees(5)).Value;
        Assert.IsType<Part>(result);
        Assert.True(_box.Volume < result.Volume);
        Assert.NotNull(result.History);

        var box = new Box(10, 10, 10);
        var drafted = Draft(box, box.Faces().NotParallelTo(Axis3D.ZAxis), Frame3D.XY.Offset(-5), Angle.FromDegrees(5)).Value;
        Assert.True(drafted.Volume < 1000);
    }

    [Fact]
    public void DraftInvalidFaceType()
    {
        // build123d raises "Draft not supported on face(s) with geometry: TORUS", as Kerf did; a failure names the face (Swarf's
        // request 14)
        var torus = new Torus(5, 1).SingleSolid();
        var r = Draft(torus, [torus.Faces()[0]], NeutralPlane, Angle.FromDegrees(5));
        Assert.Equal(ModelingDiagnostics.DraftFailed, r.Error!.Code);
        Assert.Equal("The face to draft is a Torus: a draft takes planes, cylinders and cones only.", r.Error.Message);
        Assert.True(Assert.Single(r.Error.Shapes).IsSame(torus.Faces()[0]));
    }

    [Fact]
    public void DraftFacesFromMultipleSolids()
    {
        var box2 = new Box(5, 5, 5).SingleSolid();
        // build123d raises "same topological parent"; here a failure names the face that isn't the box's (Swarf's request 12)
        var r = Draft(_box, [Sides[0], box2.Faces()[0]], NeutralPlane, Angle.FromDegrees(5));
        Assert.Equal(ModelingDiagnostics.ForeignSelection, r.Error!.Code);
        Assert.StartsWith("1 of the 2 faces to draft isn't the shape's own", r.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void DraftFacesFromMultipleParts()
    {
        var box2 = new Box(5, 5, 5).SingleSolid();
        var part = new Part().Add(_box, Placement.Translation(10) * box2).Value;
        Face[] mixed = [part.Faces().OrderBy(Axis3D.XAxis)[0], part.Faces().OrderBy(Axis3D.XAxis)[^1]];
        // Two solids aren't one solid to draft: misuse
        KerfAssert.Throws<ArgumentException>(() => Draft(part, mixed, NeutralPlane, Angle.FromDegrees(5)));
    }

    [Fact]
    public void BadDraftFaces()
    {
        var drafted = Draft(_box, _box.Faces().OrderBy(Axis3D.ZAxis)[0], NeutralPlane, Angle.FromDegrees(10));
        Assert.Equal(ModelingDiagnostics.DraftFailed, drafted.Error!.Code);
        // The same failure from the faces' form
        Assert.Equal(ModelingDiagnostics.DraftFailed, Draft(_box, [_box.Faces().OrderBy(Axis3D.ZAxis)[0]], NeutralPlane, Angle.FromDegrees(10)).Error!.Code);
    }

    // ---- TestExtrude ----

    [Fact]
    public void ExtrudeWithFaceInput()
    {
        var test = Extrude(new Rectangle(5, 5).Faces(), 2.5, new ModelExtrudeOptions { BothDirections = true }).Value;
        Check.AlmostEqual(125, test.Volume, 5);
    }

    [Fact]
    public void ExtrudeBoth()
    {
        Check.AlmostEqual(125, Extrude(new Rectangle(5, 5), 2.5, new ModelExtrudeOptions { BothDirections = true }).Value.Volume, 5);
    }

    [Fact]
    public void ExtrudeTapered()
    {
        var test = Extrude(new Rectangle(2, 2), 1, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10) }).Value;
        Assert.True(test.Volume < 4);
        Assert.True(test.Volume > 0);
    }

    [Fact]
    public void ExtrudeUntil()
    {
        Shape box = new Box(10, 10, 10, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        var target = box - Scale(box, by: new Vector3D(0.8, 0.8, 0.8));
        var rib = Extrude(new Rectangle(1, 1), Until.Next, target).Value;
        Check.AlmostEqual(10 * 10 * 10 - 8 * 8 * 8 + 1 * 1 * 8, (target + rib).Volume, 5);
    }

    [Theory]
    [InlineData(Until.Next, 19)]
    [InlineData(Until.Last, 21)]
    public void ExtrudeUntilASurfaceClearOfTheOther(Until until, double height)
    {
        // A plate over the profile: its faces are apart along the extrusion, so bounds pick the surface
        var plate = Placement.Translation(0, 0, 20) * new Box(100, 100, 2);
        Check.AlmostEqual(10 * 10 * height, Extrude(new Rectangle(10, 10), until, plate).Value.Volume, 5);
    }

    [Theory]
    [InlineData(Until.Next, -1)]
    [InlineData(Until.Last, 1)]
    public void ExtrudeUntilASteepSurface(Until until, double side)
    {
        // A steep plate: its faces overlap in height over the profile, but each one's nearest vertex still settles it
        var plate = Placement.Translation(0, 0, 20) * (Placement.Rotation(y: Angle.FromDegrees(45)) * new Box(100, 100, 2));
        var height = 20 + side * Math.Sqrt(2);
        Check.AlmostEqual(10 * 10 * height, Extrude(new Rectangle(10, 10), until, plate).Value.Volume, 5);
    }

    [Theory]
    [InlineData(Until.Next, 20 - 7.0710678118654755)]
    [InlineData(Until.Last, 30)]
    public void ExtrudeUntilSurfacesTheBoundsCantSettle(Until until, double top)
    {
        // A thin hollow sphere: the outer lower cap's nearest vertex, at a corner of the profile, is farther than the box of
        // the inner cap, so only the exact distance can pick the surface
        Shape shell = Placement.Translation(0, 0, 20) * ((Shape)new Sphere(10) - new Sphere(9.5));
        var rib = Extrude(new Rectangle(10, 10), until, shell).Value;
        Assert.Equal(top, rib.Bounds().Value.Maximum.Z, 1e-5);
    }

    [Fact]
    public void ExtrudeUntil2()
    {
        var target = new Box(10, 5, 5) - Placement.Translation(2.5) * new Cylinder(0.5, 5);
        var pln = Frame3D.At(new Point3D(7, 0, 7), zDirection: new Vector3D(-1, 0, -1));
        var profile = (pln * new Circle(1)).SingleFace();
        var extrusion = Extrude(profile, Until.Next, target, new ModelExtrudeOptions { Direction = pln.ZDirection }).Value;
        Assert.True(extrusion.Bounds().Value.Minimum.Z < 2.5);
    }

    [Fact]
    public void ExtrudeUntil3()
    {
        var sketch = Frame3D.XZ * (new Rectangle(8, 8, align: Align.Minimum) - Placement.Translation(1, 1) * new Rectangle(7, 7, align: Align.Minimum));
        var p = Extrude(sketch, 2, new ModelExtrudeOptions { BothDirections = true }).Value;
        var profile = Frame3D.At(new Point3D(-2, 0, -2), new Vector3D(0, 1, 0), new Vector3D(1, 0, 1));
        var rib = Extrude(profile * new Rectangle(4, 1), Until.Next, p).Value;
        Check.AlmostEqual(72.313, (p + rib).Volume, 2);
    }

    [Fact]
    public void ExtrudeUntilFromAFaceOfTheTarget()
    {
        // A sketch drawn on a face of the target extrudes into it: LAST reaches the far side of the material, a cavity's
        // underside here. NEXT reaches the face the sketch lies in, which cuts nothing
        var section = new Rectangle(20, 10, align: new Alignment(Align.Center, Align.Minimum))
                      - Placement.Translation(0, 1) * new Circle(6, align: new Alignment(Align.Center, Align.Minimum));
        var body = Extrude(Frame3D.YZ.Offset(-10) * section, 20).Value;
        var cross = new RectangleRounded(10, 3, 1, rotation: Angle.FromDegrees(0)) + new RectangleRounded(10, 3, 1, rotation: Angle.FromDegrees(90));
        var rib = Extrude(cross, Until.Last, body).Value;
        Assert.True(rib.IsValid);
        Check.AlmostEqual(0, rib.Bounds().Value.Minimum.Z, 6);
        Check.AlmostEqual(7 - Math.Sqrt(36 - 25), rib.Bounds().Value.Maximum.Z, 4);
        Check.AlmostEqual(72.302, rib.Volume, 2);
        var failed = Extrude(cross, Until.Next, body);
        Assert.Equal(ModelingDiagnostics.ExtentNotReached, failed.Error!.Code);
        Assert.Contains("doesn't cut it", failed.Error.Message);
    }

    [Fact]
    public void ExtrudeUntilErrors()
    {
        // Away from the target: a failed result with its code, where it threw ArgumentException
        var missed = Extrude(new Rectangle(1, 1), Until.Next, Placement.Translation(0, 0, -10) * new Box(1, 1, 1), new ModelExtrudeOptions { Direction = new Vector3D(0, 0, 1) });
        Assert.Equal(ModelingDiagnostics.ExtentNotReached, missed.Error!.Code);
    }

    [Fact]
    public void ExtrudeFace()
    {
        var square = Frame3D.XZ * new Rectangle(10, 10, align: new Alignment(Align.Center, Align.Minimum));
        Check.AlmostEqual(10 * 10 * 10, Extrude(square, 10).Value.Volume, 5);
    }

    [Fact]
    public void ExtrudeNonPlanarFace()
    {
        var cyl = new Cylinder(1, 2);
        var npf = cyl.Split(Frame3D.XZ).Faces().WhereNot(GeometryKind.Plane)[0];
        var testSolid = Extrude(npf, 3, new ModelExtrudeOptions { Direction = new Vector3D(0, 1, 0) }).Value;
        Check.AlmostEqual(2 * 2 * 3, testSolid.Volume, 5);
    }

    [Fact]
    public void NonPlanarFaceWithoutDir()
    {
        var side = new Cylinder(1, 2).Faces().Where(GeometryKind.Cylinder)[0];
        // The geometry decides it: a failed result, not a thrown one (decision 3374)
        var extruded = Extrude(side, 0.5);
        Assert.False(extruded.IsSuccess);
        var error = extruded.Diagnostics.Single(d => d.IsError);
        Assert.Equal(ModelingDiagnostics.NotPlanar, error.Code);
        Assert.Contains("A direction is needed", error.Message);
    }

    [Fact]
    public void NoAmountOrUntil()
    {
        // An extrusion takes an amount or an Until and a target by its overload (unit 10M2); nothing to extrude is refused
        var e = KerfAssert.Throws<ArgumentNullException>(() => Extrude((ModelShape)null!, 1));
        Assert.Equal("profile", e.ParamName);   // the null object, refused as the argument it is
    }

    [Fact]
    public void UntilWithoutTarget()
    {
        var e = KerfAssert.Throws<ArgumentNullException>(() => Extrude(new Rectangle(1, 1).SingleFace(), Until.Next, (ModelShape)null!));
        Assert.Equal("model", e.ParamName);   // the null object; a kernel shape is never null
    }

    [Fact]
    public void UntilWithEmptyTarget()
    {
        var e = KerfAssert.Throws<ArgumentException>(() => Extrude(new Rectangle(1, 1), Until.Next, new Part()));
        Assert.Contains("The target to extrude up to is empty", e.Message);
    }

    // ---- TestLoft ----

    [Fact]
    public void LoftReturnIsCleaned()
    {
        // Issue #451: a section edge drawn as two collinear lines lofts into two coplanar faces that clean merges
        Shape[] sections =
        [
            ShapeFactory.FromWire(ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(2, 0, 0), new Point3D(2, 1, 0), new Point3D(0, 1, 0)], closed: true).Value).Value,
            Placement.Translation(0, 0, 1) * ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(1, 0.5, 0))))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value,
        ];
        // The loft (decision 3309) keeps a face for each pair of neighboring vertices, the collinear one's too, and merges
        // nothing after: 7 faces, where the old loft's clean merged the two coplanar ones into 6
        Assert.Equal(7, Loft(sections).Value.Part.Faces().Count);
    }

    [Fact]
    public void SimpleLoft()
    {
        const int sliceCount = 10;
        var sections = Enumerable.Range(0, sliceCount + 1).Select(i =>
            (Shape)ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10 * Math.Sin(i * Math.PI / sliceCount) + 5)).Value.Moved(Placement.At(new Point3D(0, 0, i * 3)))]).Value).Value);
        var test = Loft(sections).Value.Part;
        Assert.True(test.Volume < 225 * Math.PI * 30);
        Assert.True(test.Volume > 25 * Math.PI * 30);
        Assert.NotNull(test.History);
    }

    [Fact]
    public void LoftVertex()
    {
        Check.AlmostEqual(1, Loft([new Rectangle(1, 1), ShapeFactory.VertexAt(new Point3D(0, 0, 3))], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part.Volume, 5);
        Check.AlmostEqual(1, Loft([new Rectangle(1, 1).SingleFace(), ShapeFactory.VertexAt(new Point3D(0, 0, 3))], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part.Volume, 5);
    }

    [Fact]
    public void LoftVertices()
    {
        var test = Loft([ShapeFactory.VertexAt(new Point3D(0, 0, -3)), new Rectangle(1, 1), ShapeFactory.VertexAt(new Point3D(0, 0, 3))], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part;
        Check.AlmostEqual(2, test.Volume, 5);
    }

    [Fact]
    public void LoftInvalidVertex()
    {
        var lowerSection = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value - ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-8 * 0.5, 8 * 0.5), new Interval(-8 * 0.5, 8 * 0.5)), checkResult: true).Value;
        var upperSection = Placement.Translation(0, 0, 5) * lowerSection;
        KerfAssert.Throws<ArgumentException>(() => Loft([lowerSection, ShapeFactory.VertexAt(new Point3D(0, 0, 2.5)), upperSection]));
    }

    [Fact]
    public void LoftNoSections()
    {
        Assert.ThrowsAny<ArgumentException>(() => Loft([(ModelShape)null!]));
        KerfAssert.Throws<ArgumentException>(() => Loft(Array.Empty<Shape>()));
    }

    [Fact]
    public void LoftNothing()
    {
        // The loft refuses a null section, where the kernel's loft (0.11's Loft) built nothing from it
        KerfAssert.Throws<ArgumentException>(() => Loft([default(Face)]));
    }

    [Fact]
    public void LoftVertexMiddle()
    {
        KerfAssert.Throws<ArgumentException>(() => Loft([ShapeFactory.VertexAt(new Point3D(0, 0, -1)), ShapeFactory.VertexAt(new Point3D(0, 0, 2)), new Circle(1)]));
    }

    [Fact]
    public void LoftWithHole()
    {
        var lowerSection = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value - ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-8 * 0.5, 8 * 0.5), new Interval(-8 * 0.5, 8 * 0.5)), checkResult: true).Value;
        var upperSection = Placement.Translation(0, 0, 5) * lowerSection;
        Check.AlmostEqual(10 * 10 * 5 - 8 * 8 * 5, Loft([lowerSection, upperSection]).Value.Part.Volume, 5);
    }

    [Fact]
    public void LoftWithTwoHoles()
    {
        var lowerSection = new Rectangle(10, 10) - Placement.Translation(-2.5) * new Circle(1) - Placement.Translation(2.5) * new Circle(1.5);
        // The holes swap places in the order of the upper section's inner wires, which matching undoes
        var upperSection = Placement.Translation(0, 0, 5) * (new Rectangle(10, 10) - Placement.Translation(2.5) * new Circle(1.5) - Placement.Translation(-2.5) * new Circle(1));
        var test = Loft([lowerSection, upperSection]).Value.Part;
        Assert.True(test.IsValid);
        Check.AlmostEqual(5 * (100 - Math.PI * (1 + 1.5 * 1.5)), test.Volume, 3);
    }

    [Fact]
    public void LoftWithInconsistentHoles()
    {
        var lowerSection = new Rectangle(10, 10) - Placement.Translation(-2.5) * new Circle(1) - Placement.Translation(2.5) * new Circle(1.5);
        var upperSection = Placement.Translation(0, 0, 5) * ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        // build123d raises ValueError, as Kerf threw ArgumentException; a failure names the sections (Swarf's request 14)
        Assert.Equal(ConstructionDiagnostics.LoftSectionsDiffer, Loft([lowerSection, upperSection]).Error!.Code);
    }

    // ---- TestProjectWorkplane ----

    [Fact]
    public void ProjectWorkplaneBasic()
    {
        var workplane = ProjectWorkplane(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1), 10);
        Check.AlmostEqual(new Point3D(0, 0, 10), workplane.Origin, 5);
        Check.AlmostEqual(new Vector3D(1, 0, 0), workplane.XDirection, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), workplane.ZDirection, 5);
    }

    // ---- TestRevolve ----

    [Fact]
    public void RevolveReturnIsCleaned()
    {
        // Issue #451: a profile edge drawn as two collinear lines revolves into two faces that clean merges
        var profile = Placement.Translation(5, 0, 0) * ShapeFactory.FromWire(ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(2, 0, 0), new Point3D(2, 1, 0), new Point3D(0, 1, 0)], closed: true).Value).Value;
        Assert.Equal(4, Revolve(profile, Axis3D.YAxis).Value.Faces().Count);
        Assert.Equal(5, Revolve(profile, Axis3D.YAxis, options: new ModelRevolveOptions { Clean = false }).Value.Faces().Count);
    }

    [Fact]
    public void RevolveSize()
    {
        // The revolution matches revolution_arc's size and direction
        var ax = Axis3D.XAxis;
        var profile = new RegularPolygon(10, 4, align: new Alignment(Align.Center, Align.Minimum));
        var fullVolume = Revolve(profile, ax, Angle.FromDegrees(360)).Value.Volume;
        int[] positive = [30, 90, 150, 180, 200, 270, 359, 360];   // more than a turn is refused (decision 87601)
        var sizes = positive.Reverse().Select(x => -x).Concat(positive);
        foreach (var size in sizes)
        {
            var solid = Revolve(profile, axis: ax, angle: Angle.FromDegrees(size)).Value;

            // A rotation edge, and the start tangent normal to the profile
            // A whole turn, where the end comes round to the start, is the whole circle
            var circle = new Circle3D(Frame3D.YZ, 1);
            var edge = PyMod(size, 360) == 0 ? ShapeFactory.Circle(circle).Value : size > 0
                ? ShapeFactory.Arc(circle, Angle.FromDegrees(0), Angle.FromDegrees(PyMod(size, 360))).Value
                // Clockwise from 0: the arc from the end to 0, reversed (decision 3045)
                : ShapeFactory.Arc(circle, Angle.FromDegrees(PyMod(size, 360)), Angle.FromDegrees(0), counterclockwise: false).Value;
            var sign = edge.TangentAt(0).Z;

            var expected = PyMod(size, sign * 360);
            expected = expected == 0 ? sign * 360 : expected;
            var result = edge.Length / edge.Radius!.Value / Math.PI * 180 * sign;

            Check.AlmostEqual(fullVolume * Math.Abs(expected) / 360, solid.Volume, 5);
            Check.AlmostEqual(expected, result);
        }
    }

    private static double PyMod(double a, double b)
    {
        var r = a % b;
        return r != 0 && (r < 0) != (b < 0) ? r + b : r;
    }

    [Fact]
    public void SimpleRevolve()
    {
        var l1 = new Line(new Point3D(0, 0, 0), new Point3D(12, 0, 0));
        var l2 = new RadiusArc(l1.PositionAt(1), new Point3D(15, 20, 0), 50);
        var l3 = new Spline([new SplinePoint(l2.PositionAt(1)) { Tangents = [new SplineTangent.Along(l2.TangentAt(1))] }, new Point3D(22, 40, 0), new SplinePoint(new Point3D(20, 50, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(-0.75, 1, 0))] }]);
        var l4 = new RadiusArc(l3.PositionAt(1), l3.PositionAt(1) + new Vector3D(0, 5, 0), 5);
        var l5 = new Spline([new SplinePoint(l4.PositionAt(1)) { Tangents = [new SplineTangent.Along(l4.TangentAt(1))] }, l4.PositionAt(1) + new Vector3D(2.5, 2.5, 0), new SplinePoint(l4.PositionAt(1) + new Vector3D(0, 5, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(-1, 0, 0))] }]);
        var l6 = new Polyline(l5.PositionAt(1), l5.PositionAt(1) + new Vector3D(0, 1, 0), new Point3D(0, l5.PositionAt(1).Y + 1, 0), l1.PositionAt(0));
        var test = Revolve(FillOutline([l1, l2, l3, l4, l5, l6]).Value, axis: Axis3D.YAxis).Value;
        Assert.True(test.Volume < 22 * 22 * Math.PI * 50);
        Assert.True(test.Volume > 144 * Math.PI * 50);
    }

    [Fact]
    public void RevolveWithAxis()
    {
        var l1 = new Line(new Point3D(0, 0, 0), new Point3D(0, 12, 0));
        var l2 = new RadiusArc(l1.PositionAt(1), new Point3D(20, 10, 0), 50);
        var l3 = new Line(l2.PositionAt(1), new Point3D(20, 0, 0));
        var l4 = new Line(l3.PositionAt(1), l1.PositionAt(0));
        var test = Revolve(FillOutline([l1, l2, l3, l4]).Value, axis: Axis3D.XAxis).Value;
        Assert.True(test.Volume < 244 * Math.PI * 20);
        Assert.True(test.Volume > 100 * Math.PI * 20);
    }

    [Fact]
    public void RevolveNoProfiles()
    {
        var e = KerfAssert.Throws<ArgumentException>(() => Revolve(Array.Empty<Shape>(), Axis3D.ZAxis));
        Assert.Contains("No profiles provided", e.Message);
    }

    // ---- TestSection ----

    [Fact]
    public void SectionCircle()
    {
        Check.AlmostEqual(100 * Math.PI, Section(new Sphere(10)).Value.Area, 5);
        Check.AlmostEqual(100 * Math.PI, Section(new Sphere(10), Frame3D.XZ).Value.Area, 5);
    }

    [Fact]
    public void SectionHeight()
    {
        // A sphere's section 6 above its centre is a circle of radius 8
        Check.AlmostEqual(64 * Math.PI, Section(new Sphere(10), Frame3D.XY, height: 6).Value.Area, 5);
    }

    [Fact]
    public void SectionManyPlanes()
    {
        var sec = Section(new Sphere(10), [Frame3D.XY, Frame3D.YZ]).Value;
        Assert.Equal(2, sec.Faces().Count);
    }

    [Fact]
    public void SectionMovedObject()
    {
        var sec = Section(Placement.Translation(-100, 100) * new Sphere(10), Frame3D.XY).Value;
        Assert.Single(sec.Faces());
        Check.AlmostEqual(10, sec.SingleFace().SingleEdge().Radius!.Value, 5);
        Check.AlmostEqual(new Point3D(-100, 100, 0), sec.SingleFace().Center(), 5);
    }

    [Fact]
    public void SectionNoObject()
    {
        var e = Assert.ThrowsAny<ArgumentException>(() => Section((ModelShape)null!));
        Assert.Contains("Value cannot be null", e.Message);   // the null object; a kernel shape is never null
    }

    // ---- TestSplit ----

    [Fact]
    public void SplitSphere()
    {
        Check.AlmostEqual(2.0 / 3 * 1000 * Math.PI, Split(new Sphere(10), Frame3D.XZ, keep: Keep.Top).Value.Volume, 5);
        Assert.Equal(2, Split(new Sphere(10), Frame3D.XZ, keep: Keep.Both).Value.Solids().Count);
        Check.AlmostEqual(2.0 / 3 * 1000 * Math.PI, Split(new Sphere(10), plane: Frame3D.YZ, keep: Keep.Top).Value.Volume, 5);
    }

    [Fact]
    public void SplitWrappedObject()
    {
        var obj = new Box(1, 1, 1);
        var filleted = Fillet(obj, obj.Edges().GroupBy(Axis3D.ZAxis).Last(), 0.1).Value;
        var right = Split(filleted, plane: Frame3D.YZ, keep: Keep.Top).Value;
        Assert.True(right.Volume < filleted.Volume);
    }

    [Fact]
    public void SplitNoObjects()
    {
        var e = KerfAssert.Throws<ArgumentNullException>(() => Split((IEnumerable<Shape>)null!, Frame3D.XZ));
        Assert.Equal("shapes", e.ParamName);
    }

    // ---- TestThicken ----

    [Fact]
    public void ThickenFaces()
    {
        var part = Thicken(new RectangleRounded(10, 10, 1), 1).Value;
        Check.AlmostEqual(1, part.Bounds().Value.Maximum.Z, 5);

        var nonPlanar = new Sphere(1).Faces()[0];
        var outerSphere = Thicken(nonPlanar, 0.1).Value;
        Check.AlmostEqual(4.0 / 3 * Math.PI * (Math.Pow(1.1, 3) - 1), outerSphere.Volume, 5);
    }

    [Fact]
    public void ThickenSweptSurface()
    {
        var wire = (IShape1D)(new TangentRadiusArc(new Point3D(0, -2, 0), new Vector3D(-1, 0, 0), 1, Angle.FromDegrees(-180)) + new TangentRadiusArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), 2, Angle.FromDegrees(-90)));

        var surface = Sweep((wire.PlacementAt(0)) * new RadiusArc(new Point3D(0, 0, 0), new Point3D(0, -1, 0), 1), wire).Value.Shape;
        var part = Thicken(surface, 0.4).Value;
        Check.AlmostEqual(2.241583787221904, part.Volume, 5);

        part = Thicken(Sweep((wire.PlacementAt(0)) * new RadiusArc(new Point3D(0, 0, 0), new Point3D(0, -1, 0), 1), wire).Value.Shape, 0.4, new ModelThickenOptions { BothDirections = true }).Value;
        Check.AlmostEqual(4.711747154435256, part.Volume, 5);
    }

    [Fact]
    public void ThickenBoth()
    {
        var part = Thicken(ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value, 1, new ModelThickenOptions { BothDirections = true }).Value;
        Check.AlmostEqual(8, part.Volume, 5);
        Check.AlmostEqual(2, part.Bounds().Value.Size.Z, 5);
    }

    [Fact]
    public void ThickenNoAmount()
    {
        // The amount is required by the signature (unit 10M2); no faces to thicken is refused
        var e = KerfAssert.Throws<ArgumentNullException>(() => Thicken((IEnumerable<Face>)null!, 1));
        Assert.Equal("faces", e.ParamName);
    }

    [Fact]
    public void ThickenNoFace()
    {
        var e = KerfAssert.Throws<ArgumentNullException>(() => Thicken((ModelShape)null!, 1));
        Assert.Equal("sheet", e.ParamName);   // the null object, refused as the argument it is
    }
}
