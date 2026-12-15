using Kerf.Construction;
// Ported from build123d tests/test_direct_api/test_face.py.
// Omitted:
// - test_project_to_face_with_compound_boolean_result: patches an internal OCCT boolean (mock).
// - test_fillet_2d_mixed_profile_case, _regression, test_fillet_2d_holes_regression,
//   test_fillet_geom2dgcc_circ2d2tanrad_algorithm, TestFillet2DNoVertices: ported in Objects/Fillet2DTests.cs.
// - test_length_width_of_a_cylinder, _do_not_depend_on_orientation, test_length_follows_a_curved_trim: length and
//   width of a cylindrical face are not yet ported.
// - test_uv_face, test_wrap, test_wrap_across_the_seam, test_wrap_faces: uv_face and wrap are not yet ported.
// - test_make_gordon_surface, test_make_gordon_surface_input_types: make_gordon_surface is not yet ported.
// - test_import_stl: STL import/export is not ported.
// - test_constructor (Face(bob="fred")) and test_surface_from_curves_type_checks: argument-type checks the
//   compiler rules out; likewise the bad-argument calls normal_at(0), location_at(0), normal_at(center=...),
//   location_at(center=...) and make_surface(<a single Edge>).
// - The first of the two test_location_at methods: Python shadows it with the second, so it never runs (and it
//   fails there: the bottom face's orientation is (180, 0, 0), not (-180, 0, -180)).
// - TestAxesOfSysmmetrySplitNone, test_make_surface_rejects_an_invalid_result,
//   test_surface_from_points_reports_a_failed_approximation, test_sew_faces_reports_an_unexpected_result,
//   TestSurfaceHoles: monkey-patch or mock OCCT/build123d internals.
// - test_a_face_has_no_mass_or_volume: mass() is not yet ported; only the volume is checked.
// Translated: builder-made objects become direct-API shapes (Box, Cylinder, Cone, Sphere, Torus, Rectangle, Circle,
// Ellipse, Triangle, RegularPolygon, Polyline, Spline, TangentRadiusArc, PolarLocations, BuildSketch/make_face in
// test_make_holes and test_axes_of_symmetry, the RegularPolygon prism in test_geometry). test_axes_of_symmetry checks
// the number of axes only, as the Python's other two assertions are on generators and always pass.
// test_wire is SingleWire (the C# name of wire(); a method can't be named after the Wire type it uses).
// test_zero_offset_returns_a_copy doesn't check identity: shapes are immutable, so returning the same face is fine.
// test_is_convex_concave's BuildPart is the offset and fillet operations in algebra form.
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>Direct-API stand-ins for build123d's centred objects.</summary>
file static class Obj
{
    public static Solid Box(double l, double w, double h) => Primitives.Box(l, w, h, Frame3D.At(new Point3D(-l / 2, -w / 2, -h / 2))).Value.Shape;
    public static Solid Cylinder(double r, double h) => Primitives.Cylinder(r, h, Frame3D.At(new Point3D(0, 0, -h / 2))).Value.Shape;
    public static Solid Cone(double bottom, double top, double h) => Primitives.Cone(bottom, top, h, Frame3D.At(new Point3D(0, 0, -h / 2))).Value.Shape;
    public static Face Circle(double r) => ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, r)).Value]).Value).Value;
    public static Face Rectangle(double w, double h) => ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-w * 0.5, w * 0.5), new Interval(-h * 0.5, h * 0.5)), checkResult: true).Value;

    /// <summary>PolarLocations(radius, count): evenly spaced round a circle, each rotated to face outward.</summary>
    public static IEnumerable<Placement> PolarLocations(double radius, int count) =>
        Enumerable.Range(0, count).Select(i =>
        {
            var angle = i * 360.0 / count;
            var a = angle * Math.PI / 180;
            return Placement.At(new Point3D(radius * Math.Cos(a), radius * Math.Sin(a), 0), Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(angle));
        });
}

public class FaceTests
{
    private static readonly global::Kerf.Healing.FixOptions Unchecked = new() { CheckResult = false };

    // Face.Make with a surface, deleted (decision 3039): the face of the wires on the surface, fixed
    private static Face FacedOn(Face surface, Wire outer, IEnumerable<Wire>? holes = null)
    {
        surface.TryGetSurface(out var s);
        var face = ShapeFactory.FromSurface(s!, boundary: outer, holes: holes ?? [], checkResult: false).Value;
        return (Face)global::Kerf.Healing.HealingOperations.Fix(face, Unchecked).Value.Shape;
    }

    // Face.MakeSurface, deleted (decision 3039): the fill of the edges through the points, with the holes, fixed
    internal static Face Filled(IEnumerable<Edge> exterior, IEnumerable<Point3D>? surfacePoints = null, IEnumerable<Wire>? interiorWires = null)
    {
        var filled = Surfaces.Fill([.. exterior.Select(e => new FillConstraint(e, Continuity.C0))],
                                   FillOptions.Default with { Points = [.. surfacePoints ?? []], CheckResult = false }).Value.Shape;
        if (interiorWires is not null)
            filled = filled.WithHoles(interiorWires, checkResult: false).Value;
        return (Face)global::Kerf.Healing.HealingOperations.Fix(filled, Unchecked).Value.Shape;
    }

    // Face.MakeSurfacePatch, deleted (decision 3039): the fill of the edges, those with a face continuous with it (C1 as G1,
    // C2 as G2), through the points, fixed
    private static Face Patch(IEnumerable<(Edge Edge, Face Face, Continuity Continuity)>? edgeFaceConstraints = null,
                              IEnumerable<Edge>? edgeConstraints = null, IEnumerable<Point3D>? pointConstraints = null)
    {
        List<FillConstraint> boundaries =
        [
            .. (edgeFaceConstraints ?? []).Select(c => new FillConstraint(c.Edge, c.Continuity switch
            {
                Continuity.C0 => Continuity.C0,
                Continuity.C1 => Continuity.G1,
                _ => Continuity.G2,
            }) { AdjacentFace = c.Face }),
            .. (edgeConstraints ?? []).Select(e => new FillConstraint(e, Continuity.C0)),
        ];
        var filled = Surfaces.Fill(boundaries, FillOptions.Default with { Points = [.. pointConstraints ?? []], CheckResult = false }).Value.Shape;
        return (Face)global::Kerf.Healing.HealingOperations.Fix(filled, Unchecked).Value.Shape;
    }

    // Face.MakeSurfaceFromArrayOfPoints, deleted (decision 3039): the B-spline surface approximating the grid, as a face
    internal static Face Approximated(IReadOnlyList<IReadOnlyList<Point3D>> points, (double, double, double)? smoothing = null, int maxDegree = 3)
    {
        var options = smoothing is var (w1, w2, w3)
            ? new ApproximationOptions { Smoothing = (w1, w2, w3), MaxDegree = Math.Max(maxDegree, 6), Continuity = Continuity.C2, Tolerance = 1e-2 }
            : new ApproximationOptions { MinDegree = 1, MaxDegree = maxDegree, Continuity = Continuity.C2, Tolerance = 1e-2 };
        return ShapeFactory.FromSurface(BSplineSurface.Approximate(GridOf(points), options).Value, checkResult: true).Value;
    }

    // What the deleted factories refused as ModelingException (FaceFailed): a fill that fails, or a face, fixed, that isn't
    // valid (or is empty)
    private static bool Refused(Func<Face> make)
    {
        try
        {
            var face = make();
            return !face.IsValid || face.IsEmpty;
        }
        catch (InvalidOperationException)
        {
            return true;
        }
    }

    // Rows of values as a grid, each row as long as the first
    internal static Grid<T> GridOf<T>(IReadOnlyList<IReadOnlyList<T>> rows) =>
        new(rows.SelectMany(r => r).ToArray(), rows.Count, rows[0].Count);

    [Fact]
    public void MakeSurfaceFromCurves()
    {
        var bottomEdge = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(360), Angle.FromDegrees(90)).Value).Value;
        var topEdge = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.At(new Point3D(0, 0, 1)), 1), Angle.FromDegrees(360), Angle.FromDegrees(90)).Value).Value;
        var curved = (Face)Sweeps.Ruled(bottomEdge, topEdge).Value.Shape;
        Assert.True(curved.IsValid);
        Check.AlmostEqual(Math.PI / 2, curved.Area, 5);
        Check.AlmostEqual(new Vector3D(Math.Sqrt(2) / 2, Math.Sqrt(2) / 2, 0), curved.NormalAt(), 5);

        var bottomWire = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value;
        var topWire = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(0, 0, 1)), 1)).Value]).Value;
        var curvedShape = (Shape)Sweeps.Ruled(bottomWire, topWire).Value.Shape;
        Assert.True(curvedShape.IsValid);
        Check.AlmostEqual(2 * Math.PI, curvedShape.Area, 5);
    }

    [Fact]
    public void Center()
    {
        var testFace = ShapeFactory.FromWire(ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0), new Point3D(0, 0, 0)], closed: true).Value).Value;
        Check.AlmostEqual(new Point3D(2.0 / 3, 1.0 / 3, 0), testFace.Center(CenterOf.Mass)!.Value, 1);
        Check.AlmostEqual(new Point3D(0.5, 0.5, 0), testFace.Center(CenterOf.BoundingBox)!.Value, 5);
    }

    [Fact]
    public void FaceVolume() => Check.AlmostEqual(0, ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.Volume, 5);

    static double AreaOf(IEnumerable<Face> faces) => faces.Sum(f => f.Area);

    [Fact]
    public void SplitByPerimeter()
    {
        // Test 0 - extract a spherical cap from a Face
        var sphere = Primitives.Sphere(10).Value.Shape.Rotated(Axis3D.ZAxis, Angle.FromDegrees(90));
        var target0 = sphere.Faces()[0];
        var circle = Frame3D.YZ.Offset(15) * Obj.Circle(5);
        var circleProjected = circle.ProjectToShape(sphere, new Vector3D(-1, 0, 0))[0];
        var circleOuterwire = circleProjected.SingleEdge();
        var (inside0, outside0) = target0.SplitByPerimeter(circleOuterwire);
        Assert.True(AreaOf(inside0) < AreaOf(outside0));

        // Test 1 - extract ring of a sphere from a Face
        var ring = Placement.Translation(z: 15) * (Obj.Circle(5) - Obj.Circle(3)).SingleFace();
        var ringProjected = (Face)ring.ProjectToShape(sphere, new Vector3D(0, 0, -1))[0];
        var ringOuterwire = ringProjected.OuterWire().Value;
        var (inside1, outside1) = target0.SplitByPerimeter(ringOuterwire);
        Assert.True(AreaOf(inside1) < AreaOf(outside1));
        Assert.Equal(2, outside1.Count);

        // Test 2 - extract multiple faces from a Shell
        var target2 = Obj.Box(1, 10, 10).SingleShell();
        var square = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(12, 0, 0), zDirection: new Vector3D(1, 0, 0))))), (new Interval(-3 * 0.5, 3 * 0.5), new Interval(-3 * 0.5, 3 * 0.5)), checkResult: true).Value;
        var squareProjected = (Face)square.ProjectToShape(target2, new Vector3D(-1, 0, 0))[0];
        var outside2 = target2.SplitByPerimeter(squareProjected.OuterWire().Value, Keep.Outside);
        Check.Is<Shell>(outside2);
        var inside2 = target2.SplitByPerimeter(squareProjected.OuterWire().Value, Keep.Inside);
        Check.Is<Face>(inside2);

        // Test 3 - split a spherical face with a single edge crossing the seam
        sphere = Primitives.Sphere(10).Value.Shape;
        var target3 = sphere.SingleFace();
        circle = Frame3D.YZ.Offset(15) * Obj.Circle(5);
        var projectedWire = ShapeFactory.FromEdgesInAnyOrder(circle.ProjectToShape(sphere, new Vector3D(-1, 0, 0))[0].Edges().GroupBy(Axis3D.XAxis)[0]).Value;
        var perimeter = ShapeFactory.Circle(new Circle3D(Frame3D.At(projectedWire.Edges()[0].ArcCenter!.Value, zDirection: new Vector3D(1, 0, 0)), projectedWire.Edges()[0].Radius!.Value)).Value;

        Assert.True(target3.Seams[0].DistanceTo(perimeter) < 1e-5);
        var (inside3, outside3) = target3.SplitByPerimeter(perimeter);
        Assert.NotEmpty(inside3);
        Assert.NotEmpty(outside3);
        Assert.True(AreaOf(inside3) < AreaOf(outside3));
        Check.AlmostEqual(target3.Area, AreaOf(inside3) + AreaOf(outside3), 3);

        // Test 4 - invalid inputs
        KerfAssert.Throws<ArgumentException>(() => target2.SplitByPerimeter(ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value));
        KerfAssert.Throws<ArgumentException>(() => target2.SplitByPerimeter(ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value, Keep.Top));
    }

    [Fact]
    public void SplitByPerimeterStandaloneSphericalFaceWithoutSeamCrossing()
    {
        var sphere = Primitives.Sphere(10).Value.Shape.Rotated(Axis3D.ZAxis, Angle.FromDegrees(90));
        var sphericalFace = sphere.Faces()[0];
        var circle = Frame3D.YZ.Offset(15) * Obj.Circle(5);
        var perimeter = circle.ProjectToShape(sphere, new Vector3D(-1, 0, 0))[0].SingleEdge();

        Assert.True(sphericalFace.Seams[0].DistanceTo(perimeter) > 1);
        var (inside, outside) = sphericalFace.SplitByPerimeter(perimeter);

        Assert.NotEmpty(inside);
        Assert.NotEmpty(outside);
        Assert.True(AreaOf(inside) < AreaOf(outside));
        Check.AlmostEqual(sphericalFace.Area, AreaOf(inside) + AreaOf(outside), 5);
    }

    [Fact]
    public void Chamfer2D()
    {
        var testFace = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        testFace = testFace.Chamfer2DOrThrow(1, 2, testFace.Vertices());
        Check.AlmostEqual(100 - 4 * 0.5 * 1 * 2, testFace.Area);
    }

    [Fact]
    public void Chamfer2DReference()
    {
        var testFace = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var edge = testFace.Edges().OrderBy(Axis3D.YAxis)[0];
        var vertex = edge.Vertices().OrderBy(Axis3D.XAxis)[0];
        testFace = testFace.Chamfer2DOrThrow(1, 2, [vertex], edge);
        Check.AlmostEqual(100 - 0.5 * 1 * 2, testFace.Area);
        Check.AlmostEqual(9, testFace.Edges().OrderBy(Axis3D.YAxis)[0].Length);
        Check.AlmostEqual(8, testFace.Edges().OrderBy(Axis3D.XAxis)[0].Length);
    }

    [Fact]
    public void Chamfer2DReferenceInverted()
    {
        var testFace = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var edge = testFace.Edges().OrderBy(Axis3D.YAxis)[0];
        var vertex = edge.Vertices().OrderBy(Axis3D.XAxis)[0];
        testFace = testFace.Chamfer2DOrThrow(2, 1, [vertex], edge);
        Check.AlmostEqual(100 - 0.5 * 1 * 2, testFace.Area);
        Check.AlmostEqual(8, testFace.Edges().OrderBy(Axis3D.YAxis)[0].Length);
        Check.AlmostEqual(9, testFace.Edges().OrderBy(Axis3D.XAxis)[0].Length);
    }

    [Fact]
    public void Chamfer2DErrorChecking()
    {
        var testFace = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var edge = testFace.Edges().OrderBy(Axis3D.YAxis)[0];
        var vertex = edge.Vertices().OrderBy(Axis3D.XAxis)[0];
        var otherEdge = testFace.Edges().OrderBy(Axis3D.YAxis).Last();
        // the reference edge doesn't meet the corner: the caller's, said as such (decision 91061)
        var e = Assert.ThrowsAny<ArgumentException>(() => testFace.Chamfer2DOrThrow(1, 2, [vertex], otherEdge));
        Assert.Equal(Whose.Caller, Diagnostic.Whose(e));
        Assert.Equal("reference", e.ParamName);
    }

    static Face HoleFace() => (ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value - ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-5 * 0.5, 5 * 0.5), new Interval(-5 * 0.5, 5 * 0.5)), checkResult: true).Value).SingleFace();

    [Fact]
    public void Chamfer2DWithHole()
    {
        var holeFace = HoleFace();
        var corner = holeFace.Vertices().GroupBy(Axis3D.YAxis).Last().OrderBy(Axis3D.XAxis)[0];
        var chamfered = holeFace.Chamfer2DOrThrow(2, 2, [corner]);
        Assert.True(chamfered.IsValid);
        Assert.Single(chamfered.InnerWires());
        Check.AlmostEqual(375 - 2, chamfered.Area, 5);
    }

    [Fact]
    public void Chamfer2DHoleVertices()
    {
        var holeFace = HoleFace();
        var holeVertices = holeFace.InnerWires()[0].Vertices();
        var chamfered = holeFace.Chamfer2DOrThrow(1, 1, holeVertices);
        Assert.True(chamfered.IsValid);
        Assert.Single(chamfered.InnerWires());
        Check.AlmostEqual(375 + 4 * 0.5, chamfered.Area, 5);
    }

    [Fact]
    public void Chamfer2DNoVertices()
    {
        var face = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value;
        Check.Same(face, face.Chamfer2DOrThrow(2, 2, []));
    }

    [Fact]
    public void Chamfer2DReversedFaceKeepsNormal()
    {
        var holeFace = (Face)(-HoleFace());
        var corner = holeFace.Vertices().GroupBy(Axis3D.YAxis).Last().OrderBy(Axis3D.XAxis)[0];
        var chamfered = holeFace.Chamfer2DOrThrow(2, 2, [corner]);
        Check.AlmostEqual(holeFace.NormalAt(), chamfered.NormalAt(), 5);
        Check.AlmostEqual(375 - 2, chamfered.Area, 5);
    }

    [Fact]
    public void PlaneAsFace() => Check.AlmostEqual(new Vector3D(0, 0, 1), ShapeFactory.FromPlane(new Plane3D(new CoordinateSystem(Frame3D.XY))).Value.NormalAt(), 5);

    [Fact]
    public void LengthWidth()
    {
        var testFace = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XZ))), (new Interval(-8 * 0.5, 8 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        Check.AlmostEqual(8, testFace.Length!.Value, 5);
        Check.AlmostEqual(10, testFace.Width!.Value, 5);
    }

    [Fact]
    public void LengthIsNoneForOtherSurfaces()
    {
        var sphere = Primitives.Sphere(5).Value.Shape.Faces()[0];
        Assert.Null(sphere.Length);
        Assert.Null(sphere.Width);
    }

    [Fact]
    public void Geometry()
    {
        var box = Primitives.Box(1, 1, 2).Value.Shape;
        Assert.Equal(PolygonKind.Square, box.Faces().OrderBy(Axis3D.ZAxis).Last().PolygonKind);
        Assert.Equal(PolygonKind.Rectangle, box.Faces().OrderBy(Axis3D.YAxis).Last().PolygonKind);
        // RegularPolygon(1, 3) extruded by 1
        var triangle = Enumerable.Range(0, 3)
            .Select(i => new Point3D(Math.Cos(i * 2 * Math.PI / 3) - 0.25, Math.Sin(i * 2 * Math.PI / 3), 0));
        var prism = (Solid)Sweeps.Extrude(ShapeFactory.FromWire(ShapeFactory.Polygon([.. triangle], closed: true).Value).Value, new Vector3D(0, 0, 1)).Value.Shape;
        Assert.Equal(PolygonKind.Polygon, prism.Faces().OrderBy(Axis3D.ZAxis).Last().PolygonKind);
        // Not a planar polygon: a curved face, a planar face with an arc in its outline
        Assert.Null(new Cylinder(1, 2).Faces().Where(GeometryKind.Cylinder).Single().PolygonKind);
        Assert.Null(new Cylinder(1, 2).Faces().Where(GeometryKind.Plane).First().PolygonKind);
    }

    [Fact]
    public void IsPlanar()
    {
        Assert.True(ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.TryGetPlane(out _));
        Assert.False(Primitives.Cylinder(1, 1).Value.Shape.Faces().Where(GeometryKind.Cylinder)[0].TryGetPlane(out _));
        // Some of these faces have geom_type BSPLINE but are planar
        // Wire.MakeRect, deleted (decision 3039): the closed polygon of the corners
        static Wire Rect(double width, double height, Frame3D plane) =>
            ShapeFactory.Polygon([plane.FromLocalCoordinates(new Point3D(width / 2.0, height / 2.0, 0)), plane.FromLocalCoordinates(new Point3D(width / 2.0, height / -2.0, 0)),
                                  plane.FromLocalCoordinates(new Point3D(width / -2.0, height / -2.0, 0)), plane.FromLocalCoordinates(new Point3D(width / -2.0, height / 2.0, 0))], closed: true).Value;
        var mount = (Solid)Sweeps.Loft([.. ((IEnumerable<Wire>)[
            Rect(1 + 16 + 4, 20, Frame3D.At(new Point3D(10.5, 0, 0))),
            Placement.Translation(1, 0, 4) * Rect(16, 20, Frame3D.At(new Point3D(8, 0, 0))),
        ]).Select(shape => ((IShape)shape).AsShape())]).Value.Shape;
        Assert.All(mount.Faces(), f => Assert.True(f.TryGetPlane(out _)));
    }

    [Fact]
    public void Negate()
    {
        var square = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Check.AlmostEqual(new Vector3D(0, 0, 1), square.NormalAt(), 5);
        var flippedSquare = (Face)(-square);
        Check.AlmostEqual(new Vector3D(0, 0, -1), flippedSquare.NormalAt(), 5);

        // Ensure the topo_parent is cleared when a face is negated
        // (otherwise the original Rectangle would be the topo_parent)
        var flipped = (Face)(-Obj.Rectangle(34, 10));
        var leftEdge = flipped.Edges().OrderBy(Axis3D.XAxis)[0];
        // The edge's list knows the face it was selected from: the flipped one
        var parentFace = (Face)flipped.Edges().Origin!.AsShape();
        Check.Same(leftEdge, flipped.Edges().OrderBy(Axis3D.XAxis).First());
        Check.AlmostEqual(parentFace.NormalAt(), flipped.NormalAt(), 5);
    }

    [Fact]
    public void IsConvexConcave()
    {
        var box = new Box(20, 20, 5);
        var openBox = Ops.Offset(box, -2, new ModelOffsetOptions { Openings = [box.Faces().OrderBy(Axis3D.ZAxis)[^1]] }).Value;
        var filleted = Ops.Fillet(openBox, openBox.Edges(), 0.5).Value;

        var outsideFillets = filleted.Faces().Where(f => f.IsCircularConvex).ToShapeList();
        var insideFillets = filleted.Faces().Where(f => f.IsCircularConcave).ToShapeList();
        Assert.Equal(24, outsideFillets.Count);
        Assert.Equal(12, insideFillets.Count);
        // where the rim fillet blends into an inside corner fillet the patch curves both ways, so it is neither
        var blends = filleted.Faces().Where(Convexity.Saddle);
        Assert.Equal(4, blends.Count);
        Assert.All(blends, f => Assert.Equal(GeometryKind.Torus, f.GeometryKind));
    }

    [Fact]
    public void Offset()
    {
        var bbox = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value.Offset(5).Bounds().Value;
        Check.AlmostEqual(new Point3D(-1, -1, 5), bbox.Minimum, 5);
        Check.AlmostEqual(new Point3D(1, 1, 5), bbox.Maximum, 5);
    }

    [Fact]
    public void MakeFromWires()
    {
        var outer = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value]).Value;
        Wire[] inners =
        [
            ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value.Located(Placement.At(new Point3D(-2, 2, 0))),
            ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value.Located(Placement.At(new Point3D(2, 2, 0))),
        ];
        var happy = ShapeFactory.FromWires(outer, inners, planarOnly: true, fix: true).Value;
        Check.AlmostEqual(Math.PI * (Math.Pow(10, 2) - 2), happy.Area, 5);

        // An open outer wire, and wires in different planes: the factory refused them (ArgumentException, and
        // ModelingException NotPlanar); the kernel's face of them fails
        outer = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(360), Angle.FromDegrees(180)).Value).Value]).Value;
        Assert.ThrowsAny<InvalidOperationException>(() => ShapeFactory.FromWires(outer, inners, planarOnly: true, fix: true).Value);
        Assert.ThrowsAny<InvalidOperationException>(() => ShapeFactory.FromWires(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XZ, 10)).Value]).Value, inners, planarOnly: true, fix: true).Value);

        outer = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value]).Value;
        inners =
        [
            ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value.Located(Placement.At(new Point3D(-2, 2, 0))),
            ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromDegrees(360), Angle.FromDegrees(180)).Value).Value]).Value.Located(Placement.At(new Point3D(2, 2, 0))),
        ];
        Assert.ThrowsAny<InvalidOperationException>(() => ShapeFactory.FromWires(outer, inners, planarOnly: true, fix: true).Value);
    }

    [Fact]
    public void SewFaces()
    {
        var patches = (from x in Enumerable.Range(0, 2)
                       from y in Enumerable.Range(0, 2)
                       from z in Enumerable.Range(0, 3)
                       select ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(x, y, z))))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value).ToArray();
        new Random(1).Shuffle(patches);
        // Face.SewFaces, deleted (decision 3039): the faces sewn, then each shape at the first level as a group of faces
        var sewn = global::Kerf.Healing.HealingOperations.Sew(patches.Select(f => (Shape)f), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        var sheets = sewn.TopLevelShapes().Select(top => top.Faces()).ToList();
        Assert.Equal(3, sheets.Count);
        Assert.Equal(4, sheets[0].Count);
        Check.Is<Face>(sheets[0][0]);
    }

    static Point3D[][] WavePoints() =>
        [.. Enumerable.Range(0, 11).Select(y => Enumerable.Range(0, 11)
            .Select(x => new Point3D(x, y, Math.Cos(Math.PI * x / 10) + Math.Sin(Math.PI * y / 10))).ToArray())];

    [Fact]
    public void SurfaceFromArrayOfPoints()
    {
        var surface = Approximated(WavePoints());
        var bbox = surface.Bounds().Value;
        Check.AlmostEqual(new Point3D(0, 0, -1), bbox.Minimum, 3);
        Check.AlmostEqual(new Point3D(10, 10, 2), bbox.Maximum, 2);
    }

    [Fact]
    public void BezierSurface()
    {
        Point3D[][] Grid(int from, int to) =>
            [.. Enumerable.Range(from, to - from).Select(y => Enumerable.Range(from, to - from)
                .Select(x => new Point3D(x, y, x == 0 && y == 0 ? 2 : x == 0 || y == 0 ? 1 : 0)).ToArray())];
        var points = Grid(-1, 2);
        var surface = ShapeFactory.FromSurface(new BezierSurface(GridOf(points)), checkResult: true).Value;
        var bbox = surface.Bounds().Value;
        Check.AlmostEqual(new Point3D(-1, -1, 0), bbox.Minimum, 3);
        Check.AlmostEqual(new Point3D(1, 1, 1), bbox.Maximum, 1);
        Assert.True(bbox.Maximum.Z < 1.0 + 1.0e-6); // the true maximum, at the centre, is 1: OCCT's box fell short (#1604, decision 1777)

        double[][] weights =
        [.. Enumerable.Range(-1, 3).Select(y => Enumerable.Range(-1, 3).Select(x => x == 0 || y == 0 ? 2.0 : 1.0).ToArray())];
        surface = ShapeFactory.FromSurface(new BezierSurface(GridOf(points), GridOf(weights)), checkResult: true).Value;
        bbox = surface.Bounds().Value;
        Check.AlmostEqual(new Point3D(-1, -1, 0), bbox.Minimum, 3);
        Assert.True(bbox.Maximum.Z > 1.0);

        var tooManyPoints = Grid(-1, 27);
        // The factory's checks of the counts are the kernel surface's
        Assert.ThrowsAny<ArgumentException>(() => new BezierSurface(GridOf<Point3D>([[new Point3D(0, 0, 0)]])));
        Assert.ThrowsAny<ArgumentException>(() => new BezierSurface(GridOf(points), GridOf<double>([[1.0, 1.0], [1.0, 1.0]])));
        Assert.ThrowsAny<ArgumentException>(() => new BezierSurface(GridOf(tooManyPoints)));
    }

    [Fact]
    public void Thicken()
    {
        var surface = Approximated(WavePoints());
        var solid = Operations.Thicken(surface, 1).Value.Solids()[0];
        Check.AlmostEqual(101.59, solid.Volume, 2);

        var square = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var bbox = Operations.Thicken(square, 1, new ModelThickenOptions { NormalOverride = new Vector3D(0, 0, -1), Clean = false }).Value.Solids()[0].Bounds().Value;
        Check.AlmostEqual(new Point3D(-5, -5, -1), bbox.Minimum, 5);
        Check.AlmostEqual(new Point3D(5, 5, 0), bbox.Maximum, 5);
    }

    [Fact]
    public void FaceOnSurface()
    {
        // a band of a cylinder between two circles: the seam comes from the fix
        var wall = Primitives.Cylinder(2, 10).Value.Shape.Faces().Where(GeometryKind.Cylinder)[0];
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(7), 2)).Value]).Value;
        var bottom = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(3), 2)).Value]).Value;
        var band = FacedOn(wall, top, [bottom]);
        Assert.True(band.IsValid);
        Assert.Equal(GeometryKind.Cylinder, band.GeometryKind);
        Check.AlmostEqual(2 * Math.PI * 2 * 4, band.Area, 5);

        // a frustum of a cone, on a cone face of a different extent
        var cone = Primitives.Cone(4, 0, 4).Value.Shape.Faces().Where(GeometryKind.Cone)[0];
        var outer = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(1), 3)).Value]).Value;
        var inner = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(3), 1)).Value]).Value;
        var frustum = FacedOn(cone, outer, [inner]);
        Assert.True(frustum.IsValid);
        Assert.Equal(GeometryKind.Cone, frustum.GeometryKind);
        Check.AlmostEqual(Math.PI * (3 + 1) * Math.Sqrt(8), frustum.Area, 5);

        // a planar surface gives the planar face
        var square = Obj.Rectangle(4, 4).OuterWire().Value;
        var onPlane = FacedOn(ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value, square);
        Check.AlmostEqual(ShapeFactory.FromWire(square).Value.Area, onPlane.Area, 5);

        // the surface's placement is applied
        var shift = Placement.Translation(10, 0, 0);
        var shifted = FacedOn(wall.Moved(shift), top.Moved(shift), [bottom.Moved(shift)]);
        Check.AlmostEqual(10, shifted.Bounds().Value.Center.X, 5);
        Check.AlmostEqual(band.Area, shifted.Area, 5);

        // A wire off the surface: the factory refused it (ModelingException FaceFailed, the face not being valid); the face
        // of the wire isn't valid. Its refusals of an empty surface and of an open wire were its own checks (decision 3039)
        Assert.False(FacedOn(wall, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(7), 3)).Value]).Value).IsValid);
    }

    [Fact]
    public void WithHoles()
    {
        double radius = 10;
        var circumference = 2 * Math.PI * radius;
        var hexDiagonal = 4 * (circumference / 10) / 3;
        var cylinder = Primitives.Cylinder(radius, hexDiagonal * 5).Value.Shape;
        var cylinderWall = cylinder.Faces().WhereNot(GeometryKind.Plane)[0];
        // BuildSketch(Frame3D.XZ.offset(radius)) with Locations((0, hex_diagonal)): RegularPolygon(hex_diagonal * 0.4, 6)
        var r = hexDiagonal * 0.4;
        var hex = ShapeFactory.Polygon([.. Enumerable.Range(0, 6)
            .Select(i => new Point3D(r * Math.Cos(i * Math.PI / 3), hexDiagonal + r * Math.Sin(i * Math.PI / 3), 0))], closed: true).Value;
        var hexWireVertical = (Frame3D.XZ.Offset(radius) * ShapeFactory.FromWire(hex).Value).OuterWire().Value;

        var projectedWire = hexWireVertical.ProjectToShape(cylinder, center: new Point3D(0, 0, hexWireVertical.Center().Z))[0];
        var projectedWires =
            from i in Enumerable.Range(0, 5)
            from j in Enumerable.Range(0, 4 - i % 2)
            select projectedWire.Rotated(Axis3D.ZAxis, Angle.FromDegrees(-90 + i * 360.0 / 10)).Translated(new Vector3D(0, 0, (j + (i % 2) / 2.0) * hexDiagonal));
        // The projected wires have no curves on the wall, which the fix adds (as Face.MakeHoles, deleted, did)
        var cylinderWallsWithHoles = (Face)global::Kerf.Healing.HealingOperations.Fix(cylinderWall.WithHoles(projectedWires, checkResult: false).Value).Value.Shape;
        Assert.True(cylinderWallsWithHoles.IsValid);
        Assert.True(cylinderWallsWithHoles.Area < cylinderWall.Area);
    }

    [Fact]
    public void IsInside()
    {
        var square = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        Assert.True(square.IsInside(new Point3D(1, 1, 0)));
        Assert.False(square.IsInside(new Point3D(20, 1, 0)));
    }

    [Fact]
    public void IsCoplanar()
    {
        var square = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XZ))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Assert.True(square.IsCoplanar(Frame3D.XZ));
        Assert.True(((Face)(-square)).IsCoplanar(Frame3D.XZ));
        Assert.False(square.IsCoplanar(Frame3D.XY));
        var surface = Primitives.Sphere(1).Value.Shape.Faces()[0];
        Assert.False(surface.IsCoplanar(Frame3D.XY));
    }

    [Fact]
    public void CenterLocation()
    {
        var square = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XZ))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        var cl = square.CenterPlacement;
        Check.AlmostEqual(new Point3D(0, 0, 0), cl.Origin, 5);
        Check.AlmostEqual(Frame3D.XZ.ZDirection, cl.Frame.ZDirection, 5);
    }

    [Fact]
    public void PositionAt()
    {
        var square = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XZ.Offset(1)))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        Check.AlmostEqual(new Point3D(-0.5, -1.0, 0.5), square.PositionAt(0.25, 0.75), 5);
    }

    [Fact]
    public void ParamAtPoint()
    {
        // normalized parameters invert position_at, on a moved face too
        var cylinder = Obj.Cylinder(5, 10).Faces().Where(GeometryKind.Cylinder)[0];
        var torus = Primitives.Torus(10, 2).Value.Shape.SingleFace();
        var patch = Placement.Translation(1, 2, 3) * Placement.Rotation(Angle.FromDegrees(30), Angle.FromDegrees(40), Angle.FromDegrees(50)) * ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        foreach (var face in new[] { cylinder, torus, patch, Placement.Translation(1, 2, 3) * Placement.Rotation(Angle.FromDegrees(25)) * torus })
            foreach (var (u, v) in new[] { (0.1, 0.2), (0.5, 0.5), (0.9, 0.7) })
            {
                var uv = face.ParameterAtPoint(face.PositionAt(u, v));
                Check.AlmostEqual(u, uv.U, 6);
                Check.AlmostEqual(v, uv.V, 6);
            }

        // the kernel's own parameters: angle about the axis, distance along it
        var (ku, kv) = cylinder.ParameterAtPoint(cylinder.PositionAt(0.25, 0.5), false);
        Check.AlmostEqual(Math.PI / 2, ku, 6);
        Check.AlmostEqual(5, kv, 6);

        // a face across both seams of a torus: periodic parameters land in the face's own range, in u and in v
        var ax3 = new CoordinateSystem();
        var toroidal = new ToroidalSurface(ax3, 10, 2);
        var across = SurfaceFaces.Of(toroidal, -Math.PI / 2, Math.PI / 2, -Math.PI / 3, Math.PI / 3);
        foreach (var (u, v) in new[] { (0.1, 0.1), (0.9, 0.9), (0.1, 0.9) })
        {
            var uv = across.ParameterAtPoint(across.PositionAt(u, v));
            Check.AlmostEqual(u, uv.U, 6);
            Check.AlmostEqual(v, uv.V, 6);
        }

        // on the surface but beyond the face's boundary
        Check.AlmostEqual(1.5, patch.ParameterAtPoint(patch.PositionAt(1.5, 0.5)).U, 6);

        Assert.Contains("from the face's surface", KerfAssert.Throws<ArgumentException>(() => cylinder.ParameterAtPoint(new Point3D(0, 0, 5))).Message);
        Assert.Contains("empty face", Assert.Throws<InvalidOperationException>(() => default(Face).ParameterAtPoint(new Point3D(0, 0, 0))).Message);
    }

    [Fact]
    public void DerivativeAt()
    {
        // normalized derivatives are those of position_at, by central differences
        var cylinder = Obj.Cylinder(5, 10).Faces().Where(GeometryKind.Cylinder)[0];
        var torus = Placement.Translation(1, 2, 3) * Placement.Rotation(Angle.FromDegrees(25)) * Primitives.Torus(10, 2).Value.Shape.SingleFace();
        const double h = 1e-4;
        foreach (var face in new[] { cylinder, torus })
        {
            Point3D At(double du, double dv) => face.PositionAt(0.3 + du, 0.6 + dv);
            var expected = new Dictionary<(int, int), Vector3D>
            {
                [(1, 0)] = (At(h, 0) - At(-h, 0)) / (2 * h),
                [(0, 1)] = (At(0, h) - At(0, -h)) / (2 * h),
                [(2, 0)] = (At(h, 0).ToVector() - At(0, 0).ToVector() * 2 + At(-h, 0).ToVector()) / (h * h),
                [(0, 2)] = (At(0, h).ToVector() - At(0, 0).ToVector() * 2 + At(0, -h).ToVector()) / (h * h),
                [(1, 1)] = (At(h, h).ToVector() - At(h, -h).ToVector() - At(-h, h).ToVector() + At(-h, -h).ToVector()) / (4 * h * h),
            };
            foreach (var ((uOrder, vOrder), value) in expected)
                Check.AlmostEqual(value, face.DerivativeAt(0.3, 0.6, uOrder, vOrder), 3);
        }

        // the kernel's own: a radius per radian about the axis, 1 along it
        var (u, v) = cylinder.ParameterAtPoint(cylinder.PositionAt(0.25, 0.5), false);
        Check.AlmostEqual(new Vector3D(-5, 0, 0), cylinder.DerivativeAt(u, v, 1, 0, normalize: false), 6);
        Check.AlmostEqual(new Vector3D(0, 0, 1), cylinder.DerivativeAt(u, v, 0, 1, normalize: false), 6);

        Assert.Contains("orders", KerfAssert.Throws<ArgumentException>(() => cylinder.DerivativeAt(0.5, 0.5, 0, 0)).Message);
        Assert.Contains("orders", KerfAssert.Throws<ArgumentException>(() => cylinder.DerivativeAt(0.5, 0.5, -1, 2)).Message);
        Assert.Contains("empty face", Assert.Throws<InvalidOperationException>(() => default(Face).DerivativeAt(0.5, 0.5, 1, 0)).Message);
    }

    [Fact]
    public void MakeSurface()
    {
        Point3D[] corners = [.. from x in new[] { -50.5, 50.5 } from y in new[] { -24.5, 24.5 } select new Point3D(x, y, 0)];
        var netExterior = ShapeFactory.FromEdgesInAnyOrder([
            ShapeFactory.Line(corners[3], corners[1]).Value,
            ShapeFactory.Line(corners[1], corners[0]).Value,
            ShapeFactory.Line(corners[0], corners[2]).Value,
            new ThreePointArc(corners[2], ((corners[2].ToVector() + corners[3].ToVector()) / 2 - new Vector3D(0, 0, 3)).ToPoint(), corners[3]).Edge,
        ]).Value;
        var surface = Filled(netExterior.Edges(), surfacePoints: [new Point3D(0, 0, -5)]);
        var holeFlat = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value]).Value;
        var hole = holeFlat.ProjectToShape(surface, new Vector3D(0, 0, -1))[0];
        surface = Filled(netExterior.Edges(), surfacePoints: [new Point3D(0, 0, -5)], interiorWires: [hole]);
        Assert.True(surface.IsValid);
        Assert.Equal(GeometryKind.BSpline, surface.GeometryKind);
        var bbox = surface.Bounds().Value;
        // Kerf (decision 2977, then 90651): the filling surface's own lowest point lies inside the hole. Since the plate's
        // kernel is isotropic (decision 89005) that point is -5.0916 (OCCT's, build123d's, -5.12766, with the face's lowest
        // -5.11339); the box was the surface's over the face's range until decision 90651 proved the hole's critical points
        // out of the face. The face's lowest point is now its hole's rim: checked independently, the edges sampled 4,000
        // times (-5.0248428) and the surface sampled 601 × 601 over its range kept where IsInside (no lower than -5.02334).
        // The box reaches the edges' lowest and is never above the face's; the approximation leaves the face 8.1e-6 past
        // the wire in x (6e-6 before), within the edges' tolerance
        Assert.InRange(bbox.Minimum.X, -50.5 - 1e-5, -50.5);
        Assert.Equal(-24.5, bbox.Minimum.Y, 5);
        double lowest = (from i in Enumerable.Range(0, 401) from j in Enumerable.Range(0, 401) select surface.PositionAt(i / 400.0, j / 400.0).Z).Min();
        double rim = surface.Edges().SelectMany(e => Enumerable.Range(0, 4001).Select(i => e.PositionAt(i / 4000.0).Z)).Min();
        double faceLowest = (from i in Enumerable.Range(0, 201) from j in Enumerable.Range(0, 201)
                             let p = surface.PositionAt(i / 200.0, j / 200.0) where surface.IsInside(p, 1e-6) select p.Z).Min();
        Assert.InRange(bbox.Minimum.Z, rim - 1e-6, Math.Min(rim, faceLowest));
        Assert.InRange(bbox.Minimum.Z, -5.02485, -5.02484);
        Assert.True(bbox.Minimum.Z > lowest + 0.05, "the hole's low point is out of the box");
        // Kerf (decision 2747): the face is its filling surface as its pcurves trim it, which the approximation leaves up
        // to 3.5e-4 above the wire (and 6e-6 past it in x), within the edges' tolerance (3.9e-4); build123d's box reads
        // the wire's 3D curves alone, (50.5, 24.5, 0), and below, (-50.5, -24.5, -3) with no surface point. The corners on
        // the boundary are checked against the boundary itself, the surface sampled along the pcurves and the 3D curves
        BoundingBox boundary = Boundary(surface);
        AtTheBoundary(bbox.Maximum, boundary.Maximum, 1);

        // With no surface point
        surface = Filled(netExterior.Edges());
        bbox = surface.Bounds().Value;
        boundary = Boundary(surface);
        AtTheBoundary(bbox.Minimum, boundary.Minimum, -1);
        AtTheBoundary(bbox.Maximum, boundary.Maximum, 1);

        // Exterior Edge
        surface = Filled([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 50)).Value], surfacePoints: [new Point3D(0, 0, -5)]);
        bbox = surface.Bounds().Value;
        Check.AlmostEqual(new Point3D(-50, -50, -5), bbox.Minimum, 5);
        Check.AlmostEqual(new Point3D(50, 50, 0), bbox.Maximum, 5);
    }

    // A box's corner where the boundary's is, outwards (`outward` +1 for the upper corner, −1 for the lower): short by no
    // more than the sampling's rounding, over by no more than the 1e-7 a search's widening (Confusion) adds to a side
    private static void AtTheBoundary(Point3D corner, Point3D boundary, int outward)
    {
        foreach (var (c, b) in new[] { (corner.X, boundary.X), (corner.Y, boundary.Y), (corner.Z, boundary.Z) })
        {
            // 1.2e-7 since the plate's kernel is isotropic (decision 89005): its surface's corner is 1.14e-7 past the
            // boundary sampled, the rest the sampling's rounding
            Assert.InRange(outward * (c - b), -1e-9, 1.2e-7);
        }
    }

    // A face's boundary, as an independent reference for its box's corners there: the surface sampled densely along each
    // pcurve (4,001 points), and each edge's 3D curve alike
    private static BoundingBox Boundary(Face face)
    {
        var kernelFace = face.AsShape().AllFaces().Single();
        var surface = new Kerf.Engine.Topology.Adaptors.FaceSurfaceAdaptor(kernelFace);
        var points = new List<Point3D>();
        foreach (var edge in kernelFace.AllEdges())
        {
            var pcurve = Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(edge, kernelFace, out double f, out double l)!;
            var curve = new Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(edge);
            double cf = curve.FirstParameter(), cl = curve.LastParameter();
            for (int i = 0; i <= 4000; i++)
            {
                Point2D q = pcurve.Value(f + (l - f) * i / 4000);
                points.Add(surface.EvalD0(q.X, q.Y));
                points.Add(curve.EvalD0(cf + (cl - cf) * i / 4000));
            }
        }
        return BoundingBox.Of([.. points]);
    }

    [Fact]
    public void MakeSurfaceErrorChecking()
    {
        Assert.True(Refused(() => Filled([ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value])));
        Assert.True(Refused(() =>
            Filled([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 50)).Value], surfacePoints: [new Point3D(0, 0, -50), new Point3D(0, 0, 50)])));
        Assert.True(Refused(() =>
            Filled([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 50)).Value], interiorWires: [ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XZ, 5)).Value]).Value])));
    }

    [Fact]
    public void Sweep()
    {
        var edge = ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(2, 0, 0)).Value;
        var path = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value;
        // Face.Sweep, deleted (decision 3039): the edge swept along the path, not closed into a solid, its one face cleaned
        var swept = Sweeps.Sweep(ShapeFactory.FromEdgesInAnyOrder([edge]).Value, path, new SweepOptions { MakeSolid = false }).Value.Shape;
        var circleWithHole = swept.Faces().Single().Clean();
        Check.Is<Face>(circleWithHole);
        Check.AlmostEqual(Math.PI * (Math.Pow(2, 2) - 1), circleWithHole.Area, 5);
    }

    [Fact]
    public void MakeSurfacePatch()
    {
        var m1 = new Spline([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(10, 0, -10)]).Edge;
        var m2 = new Spline([new Point3D(0, 0, 0), new Point3D(0, 1, 0), new Point3D(0, 10, -10)]).Edge;
        var m3 = new Spline([m1.PositionAt(1), new Point3D(7, 7, -10), m2.PositionAt(1)]).Edge;

        var patch = Patch(edgeConstraints: [m1, m2, m3]);
        // 157.631 since the plate's kernel is isotropic (decision 89005; build123d's, OCCT's, is 157.186): the plate's energy
        // no longer depends on its frame, so the same edges turned about any axis fill to the same area
        Check.AlmostEqual(157.631, patch.Area, 3);
        foreach (var turn in new[] { new Vector3D(0, 0, 1), new Vector3D(1, 2, 3) })
        {
            var axis = new Axis3D(new Point3D(1, 2, 3), new Direction3D(turn.X, turn.Y, turn.Z));
            Check.AlmostEqual(patch.Area, Patch(edgeConstraints: [.. new[] { m1, m2, m3 }.Select(e => e.Rotated(axis, Angle.FromRadians(0.7)))]).Area, 3);
        }

        var f1 = (Face)Sweeps.Extrude(m1, new Vector3D(0, -1, 0)).Value.Shape;
        var f2 = (Face)Sweeps.Extrude(m2, new Vector3D(-1, 0, 0)).Value.Shape;
        var f3 = (Face)Sweeps.Extrude(m3, new Vector3D(0, 0, -1)).Value.Shape;

        // Asked tangent to the extruded faces (C1 as G1, C2 as G2), the fill misses them, and is refused with the angle
        // (decision 87001). Until then Fill returned each of these faces as a success, silently that far off tangent: the
        // three asked C1 152.670 in area (152.669 with the plate's isotropic kernel, decision 89005), 11.5° off; two asked
        // C1 and the third plain 151.485 (151.672 before the isotropic kernel), 5.6° off
        double Missed(IEnumerable<(Edge Edge, Face Face, Continuity Continuity)> faces, IEnumerable<Edge>? edges = null)
        {
            var fill = Surfaces.Fill([.. faces.Select(c => new FillConstraint(c.Edge, c.Continuity == Continuity.C1 ? Continuity.G1 : Continuity.G2) { AdjacentFace = c.Face }),
                                      .. (edges ?? []).Select(e => new FillConstraint(e, Continuity.C0))], FillOptions.Default with { CheckResult = false });
            Assert.False(fill.IsSuccess);
            var missed = fill.Diagnostics.First(d => d.IsError && d.Code == ConstructionDiagnostics.FillNotTangent);
            Assert.True(missed.TryGetValue("angle", out var angle));
            Assert.True(missed.TryGetValue("tolerance", out var tolerance));
            Assert.True(angle > tolerance, $"{angle} {tolerance}");
            return angle;
        }
        Assert.InRange(Missed([(m1, f1, Continuity.C1), (m2, f2, Continuity.C1), (m3, f3, Continuity.C1)]), 11, 12);
        double mixed = Missed([(m1, f1, Continuity.C1), (m2, f2, Continuity.C1)], [m3]);
        Assert.InRange(mixed, 5, 6.5);
        // The same, turned, misses alike: the plate's kernel is isotropic (decision 89005)
        var turnAxis = new Axis3D(new Point3D(1, 2, 3), new Direction3D(1, 2, 3));
        var turnAngle = Angle.FromRadians(0.7);
        Edge m1Turned = m1.Rotated(turnAxis, turnAngle), m2Turned = m2.Rotated(turnAxis, turnAngle);
        Vector3D Turned(Vector3D v) => v.Rotated(turnAxis, turnAngle);
        Assert.Equal(mixed, Missed([(m1Turned, (Face)Sweeps.Extrude(m1Turned, Turned(new Vector3D(0, -1, 0))).Value.Shape, Continuity.C1),
                                    (m2Turned, (Face)Sweeps.Extrude(m2Turned, Turned(new Vector3D(-1, 0, 0))).Value.Shape, Continuity.C1)],
                                   [m3.Rotated(turnAxis, turnAngle)]), 0.01);

        // Curvature continuity, which failed in OCCT's MakeFilling ("The continuity is not G0 G1 or G2"; Kerf.Kernel's
        // decision 1434), is built, and misses the faces further: by 89.5°
        Assert.InRange(Missed([(m1, f1, Continuity.C2), (m2, f2, Continuity.C2), (m3, f3, Continuity.C2)]), 89, 90);

        var point = patch.PositionAt(0.5, 0.5) + new Vector3D(0.5, 0.5, 0);
        var patch4 = -Patch(edgeConstraints: [m1, m2, m3], pointConstraints: [point]);
        // 165.1232 since the plate's kernel is isotropic (decision 89005; 164.6186 before), its point taken off the
        // first patch, itself moved; the patch passes through it
        Check.AlmostEqual(165.1232, patch4.Area, 3);
        Assert.True(patch4.DistanceTo(point) < 1e-3);
    }

    [Fact]
    public void MakeSurfacePatchErrorChecking()
    {
        Assert.True(Refused(() => Patch(edgeConstraints: [ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value])));
        Assert.ThrowsAny<ArgumentException>(() => Patch(edgeConstraints: []));   // nothing to fill: misuse
        Assert.True(Refused(() =>
            Patch(edgeConstraints: [ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 1, 0)).Value])));
    }

    static Face Frame() => (ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value - ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-0.5 * 0.5, 0.5 * 0.5), new Interval(-0.5 * 0.5, 0.5 * 0.5)), checkResult: true).Value).SingleFace();

    [Fact]
    public void OuterWire() => Check.AlmostEqual(4, Frame().OuterWire().Value.Length, 5);

    [Fact]
    public void SingleWire()
    {
        // a face with holes has more than one wire, so the singular accessor raises as it does on every other shape
        var face = Frame();
        var e = Assert.Throws<InvalidOperationException>(() => face.SingleWire());
        Assert.Contains("Expected exactly one wire, found 2", e.Message);
        Check.AlmostEqual(4, ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.SingleWire().Length, 5);
    }

    [Fact]
    public void NormalAt()
    {
        var face = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Check.AlmostEqual(new Vector3D(0, 0, 1), face.NormalAt(0, 0), 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), face.NormalAt(face.PositionAt(0, 0)), 5);
        face = Obj.Cylinder(1, 1).Faces().Where(GeometryKind.Cylinder)[0];
        Check.AlmostEqual(new Vector3D(1, 0, 0), face.NormalAt(0, 1), 5);
    }

    [Fact]
    public void LocationAt()
    {
        var face = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;

        // Default center (u=0, v=0)
        var loc = face.PlacementAt(0, 0);
        Check.AlmostEqual(new Point3D(-0.5, -0.5, 0), loc.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), Axis3D.Through(loc.Frame.Origin, loc.Frame.ZDirection).Direction, 5);

        // Using surface_point instead of u,v
        var point = face.PositionAt(0, 0);
        var loc2 = face.PlacementAt(point);
        Check.AlmostEqual(new Point3D(-0.5, -0.5, 0), loc2.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), Axis3D.Through(loc2.Frame.Origin, loc2.Frame.ZDirection).Direction, 5);

        // Curved surface: verify z-direction is outward normal
        face = Obj.Cylinder(1, 1).Faces().Where(GeometryKind.Cylinder)[0];
        var loc3 = face.PlacementAt(0, 1);
        Check.AlmostEqual(new Vector3D(1, 0, 0), Axis3D.Through(loc3.Frame.Origin, loc3.Frame.ZDirection).Direction, 5);

        // Curved surface: verify center
        var loc4 = face.PlacementAt();
        Check.AlmostEqual(new Point3D(-1, 0, 0), loc4.Origin, 5);
        Check.AlmostEqual(new Vector3D(-1, 0, 0), Axis3D.Through(loc4.Frame.Origin, loc4.Frame.ZDirection).Direction, 5);

        // Reversed face: z-direction must follow the orientation flag (#1007)
        var rect = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-34 * 0.5, 34 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var rectFlipped = (Face)(-rect);
        Check.AlmostEqual(new Vector3D(0, 0, 1), Axis3D.Through(rect.PlacementAt().Frame.Origin, rect.PlacementAt().Frame.ZDirection).Direction, 5);
        Check.AlmostEqual(new Vector3D(0, 0, -1), Axis3D.Through(rectFlipped.PlacementAt().Frame.Origin, rectFlipped.PlacementAt().Frame.ZDirection).Direction, 5);
    }

    [Fact]
    public void WithoutHoles()
    {
        // Planar test
        var frame = Frame();
        var filled = frame.WithoutHoles();
        Assert.Single(frame.InnerWires());
        Assert.Empty(filled.InnerWires());
        Check.AlmostEqual(0.75, frame.Area, 5);
        Check.AlmostEqual(1.0, filled.Area, 5);

        // Errors
        Assert.Throws<InvalidOperationException>(() => default(Face).WithoutHoles());

        // No holes
        var rect = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Check.Same(rect, rect.WithoutHoles());

        // Non-planar test
        var cylFace = (Obj.Cylinder(1, 3) - Placement.Rotation(Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)) * Obj.Cylinder(0.5, 3))
            .Faces().OrderBy(f => f.Area).ToShapeList().Last();
        filled = cylFace.WithoutHoles();
        Assert.Equal(2, cylFace.InnerWires().Count);
        Assert.Empty(filled.InnerWires());
        Assert.True(cylFace.Area < filled.Area);
        Check.AlmostEqual(filled.Area, cylFace.AreaWithoutHoles, 5);
    }

    [Fact]
    public void AreaWithoutHoles() => Check.AlmostEqual(0.0, default(Face).AreaWithoutHoles, 5);

    [Fact]
    public void AxesOfSymmetry()
    {
        // Empty shape
        Assert.Throws<InvalidOperationException>(() => default(Face).AxesOfSymmetry);

        // Non planar
        var cylinder = Primitives.Cylinder(1, 2).Value.Shape.Faces().Where(GeometryKind.Cylinder)[0];
        Assert.Empty(cylinder.AxesOfSymmetry);   // no answer for a curved face: empty, not a throw

        // Test a variety of shapes
        var rectMin = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(0.5, 1, 0))))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        var rectMinWithHole = (rectMin - Placement.Translation(0.5, 0.75) * Obj.Circle(0.2)).SingleFace();
        IEnumerable<Shape> Circles(Placement at) => Obj.PolarLocations(1, 3).Select(l => (Shape)(at * l * Obj.Circle(0.3)));
        (Face Face, int Axes)[] shapes =
        [
            (Obj.Rectangle(1, 1), 4),
            (rectMin, 2),
            (Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(10)) * Obj.Rectangle(1, 2), 2),
            (rectMinWithHole, 1),
            (rectMinWithHole.Rotated(Axis3D.ZAxis, Angle.FromDegrees(10)), 1),
            // Triangle(a=1, b=0.5, C=90)
            (ShapeFactory.FromWire(ShapeFactory.Polygon([new Point3D(-2.0 / 3, -1.0 / 6, 0), new Point3D(1.0 / 3, -1.0 / 6, 0), new Point3D(1.0 / 3, 1.0 / 3, 0)], closed: true).Value).Value, 0),
            ((Obj.Circle(2) - Placement.Translation(0.1) * Obj.Rectangle(0.5, 0.5)).SingleFace(), 1),
            ((Obj.Circle(2) - Placement.Translation(0.1, 0.1) * Obj.Rectangle(0.5, 0.5)).SingleFace(), 1),
            ((Obj.Circle(2) - Circles(Placement.Translation(0.1, 0.1))).SingleFace(), 0),
            ((Obj.Circle(2) - Circles(Placement.Translation(0.5))).SingleFace(), 1),
            ((Obj.Circle(2) - Circles(Placement.Identity)).SingleFace(), 3),
            // Ellipse(1, 2, rotation=10)
            (Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(10)) * ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(Ellipse3D.FromRadii(Frame3D.XY, 1, 2))).Value]).Value).Value, 2),
        ];
        for (int i = 0; i < shapes.Length; i++)
        {
            var (testFace, count) = shapes[i];
            Assert.True(count == testFace.AxesOfSymmetry.Count, $"shape {i}: expected {count} axes, got {testFace.AxesOfSymmetry.Count}");
        }

        // Fast abort code paths
        var s1 = new Spline([
            new Point3D(0.0293923441471, 1.9478225275438, 0),
            new Point3D(0.0293923441471, 1.2810839877038, 0),
            new Point3D(0, -0.0521774724562, 0),
            new Point3D(0.0293923441471, -1.3158620329962, 0),
            new Point3D(0.0293923441471, -1.9478180575162, 0),
        ]).Edge;
        var l1 = ShapeFactory.Line(s1.PositionAt(1), s1.PositionAt(0)).Value;
        // The spline overshoots the line, so the face isn't valid: the checked face is refused, and this path takes one anyway
        Assert.ThrowsAny<InvalidOperationException>(() => ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([s1, l1]).Value).Value);
        Assert.Empty(TopoUtil.MakeFaceFromWires(ShapeFactory.FromEdgesInAnyOrder([s1, l1]).Value, checkResult: false).AxesOfSymmetry);

        // BuildLine + make_face
        static Edge L(double x1, double y1, double x2, double y2) => ShapeFactory.Line(new Point3D(x1, y1, 0), new Point3D(x2, y2, 0)).Value;
        static Edge A(double x1, double y1, double x2, double y2, double x3, double y3) =>
            new ThreePointArc(new Point3D(x1, y1, 0), new Point3D(x2, y2, 0), new Point3D(x3, y3, 0)).Edge;
        Edge[] edges =
        [
            L(-13.186467340991, 2.3737403364651, -5.1864673409911, 2.3737403364651),
            L(-13.186467340991, 2.3737403364651, -13.186467340991, -2.4506956262169),
            A(-13.186467340991, -2.4506956262169, -13.479360559805, -3.1578024074034, -14.186467340991, -3.4506956262169),
            L(-17.186467340991, -3.4506956262169, -14.186467340991, -3.4506956262169),
            A(-17.186467340991, -3.4506956262169, -17.893574122178, -3.1578024074034, -18.186467340991, -2.4506956262169),
            L(-18.186467340991, 7.6644400497781, -18.186467340991, -2.4506956262169),
            L(-51.186467340991, 7.6644400497781, -18.186467340991, 7.6644400497781),
            L(-51.186467340991, 7.6644400497781, -51.186467340991, -5.5182296356389),
            L(-51.186467340991, -5.5182296356389, -33.186467340991, -5.5182296356389),
            L(-33.186467340991, -5.5182296356389, -33.186467340991, -5.3055423052429),
            L(-33.186467340991, -5.3055423052429, 53.813532659009, -5.3055423052429),
            L(53.813532659009, -5.3055423052429, 53.813532659009, -5.7806956262169),
            L(66.813532659009, -5.7806956262169, 53.813532659009, -5.7806956262169),
            L(66.813532659009, -2.7217530775369, 66.813532659009, -5.7806956262169),
            L(54.813532659009, -2.7217530775369, 66.813532659009, -2.7217530775369),
            L(54.813532659009, 7.6644400497781, 54.813532659009, -2.7217530775369),
            L(38.813532659009, 7.6644400497781, 54.813532659009, 7.6644400497781),
            L(38.813532659009, 7.6644400497781, 38.813532659009, -2.4506956262169),
            A(38.813532659009, -2.4506956262169, 38.520639440195, -3.1578024074034, 37.813532659009, -3.4506956262169),
            L(37.813532659009, -3.4506956262169, 34.813532659009, -3.4506956262169),
            A(34.813532659009, -3.4506956262169, 34.106425877822, -3.1578024074034, 33.813532659009, -2.4506956262169),
            L(33.813532659009, 2.3737403364651, 33.813532659009, -2.4506956262169),
            L(25.813532659009, 2.3737403364651, 33.813532659009, 2.3737403364651),
            L(25.813532659009, 2.3737403364651, 25.813532659009, -2.4506956262169),
            A(25.813532659009, -2.4506956262169, 25.520639440195, -3.1578024074034, 24.813532659009, -3.4506956262169),
            L(24.813532659009, -3.4506956262169, 21.813532659009, -3.4506956262169),
            A(21.813532659009, -3.4506956262169, 21.106425877822, -3.1578024074034, 20.813532659009, -2.4506956262169),
            L(20.813532659009, 2.3737403364651, 20.813532659009, -2.4506956262169),
            L(12.813532659009, 2.3737403364651, 20.813532659009, 2.3737403364651),
            L(12.813532659009, 2.3737403364651, 12.813532659009, -2.4506956262169),
            A(12.813532659009, -2.4506956262169, 12.520639440195, -3.1578024074034, 11.813532659009, -3.4506956262169),
            L(8.8135326590089, -3.4506956262169, 11.813532659009, -3.4506956262169),
            A(8.8135326590089, -3.4506956262169, 8.1064258778223, -3.1578024074034, 7.8135326590089, -2.4506956262169),
            L(7.8135326590089, 2.3737403364651, 7.8135326590089, -2.4506956262169),
            L(-0.1864673409911, 2.3737403364651, 7.8135326590089, 2.3737403364651),
            L(-0.1864673409911, 2.3737403364651, -0.1864673409911, -2.4506956262169),
            A(-0.1864673409911, -2.4506956262169, -0.4793605598046, -3.1578024074034, -1.1864673409911, -3.4506956262169),
            L(-4.1864673409911, -3.4506956262169, -1.1864673409911, -3.4506956262169),
            A(-4.1864673409911, -3.4506956262169, -4.8935741221777, -3.1578024074034, -5.1864673409911, -2.4506956262169),
            L(-5.1864673409911, 2.3737403364651, -5.1864673409911, -2.4506956262169),
        ];
        var outline = Assert.Single(Operations.ConnectEdges(edges).Value);
        Assert.Empty(ShapeFactory.FromWire(outline).Value.AxesOfSymmetry);
    }

    [Fact]
    public void RadiusProperty()
    {
        var c = Obj.Cylinder(1.5, 2).Faces().Where(GeometryKind.Cylinder)[0];
        var s = Primitives.Sphere(3).Value.Shape.Faces().Where(GeometryKind.Sphere)[0];
        var b = Obj.Box(1, 1, 1).Faces()[0];
        Check.AlmostEqual(1.5, c.Radius!.Value, 5);
        Check.AlmostEqual(3, s.Radius!.Value, 5);
        Assert.Null(b.Radius);
    }

    [Fact]
    public void AxisOfRotationProperty()
    {
        // CONE
        var cone = Primitives.Cone(2, 1, 2).Value.Shape.Faces().Where(GeometryKind.Cone)[0];
        Check.AlmostEqual(new Vector3D(0, 0, 1), cone.AxisOfRotation!.Value.Direction, 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), cone.AxisOfRotation!.Value.Origin, 5);

        // CYLINDER
        var cyl = (Placement.Rotation(Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)) * Obj.Cylinder(1.5, 2)).Faces().Where(GeometryKind.Cylinder)[0];
        Check.AlmostEqual(new Vector3D(0, -1, 0), cyl.AxisOfRotation!.Value.Direction, 5);
        Check.AlmostEqual(new Point3D(0, 1, 0), cyl.AxisOfRotation!.Value.Origin, 5);

        // REVOLUTION
        var r = (Face)Sweeps.Revolve(new Spline([new Point3D(0, 0, 0), new Point3D(1, 0, 0.5), new Point3D(1, 0, 2)]).Edge, Axis3D.ZAxis, Angle.FromDegrees(90), copyProfile: true).Value.Shape;
        Check.AlmostEqual(new Vector3D(0, 0, 1), r.AxisOfRotation!.Value.Direction, 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), r.AxisOfRotation!.Value.Origin, 5);

        // SPHERE
        var s = Primitives.Sphere(3).Value.Shape.Faces().Where(GeometryKind.Sphere)[0];
        Check.AlmostEqual(new Vector3D(0, 0, 1), s.AxisOfRotation!.Value.Direction, 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), s.AxisOfRotation!.Value.Origin, 5);

        // TORUS
        var t = (Placement.Rotation(Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)) * Primitives.Torus(4, 1).Value.Shape).Faces().Where(GeometryKind.Torus)[0];
        Check.AlmostEqual(new Vector3D(0, -1, 0), t.AxisOfRotation!.Value.Direction, 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), t.AxisOfRotation!.Value.Origin, 5);

        // Geom_RectangularTrimmedSurface
        var origin = new Point3D(0, 0, 0);
        var up = new Direction3D(0, 0, 1);
        var ax3 = new CoordinateSystem(origin, up);
        var cylSurf = new CylindricalSurface(ax3, 2.0);
        var trimSurf = new TrimmedSurface(cylSurf, 0.0, 1.0, 0.5, 1.5);
        var trimFace = SurfaceFaces.Of(trimSurf);
        Check.AlmostEqual(new Vector3D(0, 0, 1), trimFace.AxisOfRotation!.Value.Direction, 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), trimFace.AxisOfRotation!.Value.Origin, 5);
        Check.AlmostEqual(2.0, trimFace.Radius!.Value, 5);

        // Geom_OffsetSurface
        var cylOffSurf = new OffsetSurface(cylSurf, 0.5);
        var offFace = SurfaceFaces.Of(cylOffSurf);
        Check.AlmostEqual(new Vector3D(0, 0, 1), offFace.AxisOfRotation!.Value.Direction, 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), offFace.AxisOfRotation!.Value.Origin, 5);

        // Invalid
        Assert.Null(ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.AxisOfRotation);
    }

    [Fact]
    public void ConvexityBySurface()
    {
        Assert.All(Obj.Box(1, 1, 1).Faces(), f => Assert.Equal(Convexity.Smooth, f.Convexity));
        var boss = Obj.Cylinder(3, 5).Faces().Where(GeometryKind.Cylinder)[0];
        Assert.Equal(Convexity.Convex, boss.Convexity);
        var hole = (Obj.Box(10, 10, 5) - Obj.Cylinder(2, 10)).Faces().Where(GeometryKind.Cylinder)[0];
        Assert.Equal(Convexity.Concave, hole.Convexity);
        Assert.Equal(Convexity.Convex, Primitives.Sphere(5).Value.Shape.Faces()[0].Convexity);
        var cavity = (Obj.Box(20, 20, 20) - Primitives.Sphere(5).Value.Shape).Faces().Where(GeometryKind.Sphere)[0];
        Assert.Equal(Convexity.Concave, cavity.Convexity);
        // the inner half of a torus bends the other way to the outer half
        Assert.Equal(Convexity.Saddle, Primitives.Torus(10, 3).Value.Shape.Faces()[0].Convexity);
        Assert.Contains("empty face", Assert.Throws<InvalidOperationException>(() => default(Face).Convexity).Message);
    }

    [Fact]
    public void Radii()
    {
        var t = Primitives.Torus(5, 1).Value.Shape.SingleFace();
        var radii = t.Radii!.Value;
        Check.AlmostEqual(5, radii.Major, 5);
        Check.AlmostEqual(1, radii.Minor, 5);
        Assert.Null(Primitives.Sphere(1).Value.Shape.SingleFace().Radii);
    }

    [Fact]
    public void Revolve()
    {
        var l1 = ShapeFactory.Line(new Point3D(3, 0, 0), new Point3D(3, 2, 0)).Value;
        var revolved = (Face)Sweeps.Revolve(l1, Axis3D.YAxis, Angle.FromDegrees(360), copyProfile: true).Value.Shape;
        Check.Is<Face>(revolved);
        Check.AlmostEqual(2 * Math.PI * 3 * 2, revolved.Area, 5);

        // TangentRadiusArc(l1 @ 1, l1 % 1, 1, 90): a quarter circle about (2, 2) from (3, 2) to (2, 3)
        var l2 = new ThreePointArc(l1.PositionAt(1), new Point3D(2 + Math.Sqrt(0.5), 2 + Math.Sqrt(0.5), 0), new Point3D(2, 3, 0)).Edge;
        var w1 = ShapeFactory.FromEdgesInAnyOrder([l1, l2]).Value;
        var revolvedShell = (Shell)Sweeps.Revolve(w1, Axis3D.YAxis, Angle.FromDegrees(180), copyProfile: true).Value.Shape;
        Check.Is<Shell>(revolvedShell);
        Check.AlmostEqual(2, revolvedShell.Edges().OrderBy(Axis3D.YAxis).Last().Radius!.Value, 5);
    }

    [Fact]
    public void OpenWire()
    {
        var perimeter = ShapeFactory.FromEdgesInAnyOrder([
            ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value,
            ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value,
            ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(0, 1, 0)).Value,
        ]).Value;
        Assert.ThrowsAny<InvalidOperationException>(() => ShapeFactory.FromWire(perimeter).Value);
        Assert.ThrowsAny<InvalidOperationException>(() => ShapeFactory.FromWires(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 5)).Value]).Value, [perimeter], planarOnly: true, fix: true).Value);
    }

    [Fact]
    public void Seams()
    {
        Assert.Empty(ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.Seams);
        Assert.Single(Primitives.Sphere(1).Value.Shape.SingleFace().Seams);
        Assert.Equal(2, Primitives.Torus(4, 1).Value.Shape.SingleFace().Seams.Count);
    }
}

/// <summary>Mixin2D.offset moves each point along its own normal.</summary>
public class SurfaceOffsetTests
{
    static Face QuarterCylinder(double radius = 5.0) =>
        (Face)Sweeps.Extrude(ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, radius), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value, new Vector3D(0, 0, 10)).Value.Shape;

    [Fact]
    public void PlanarFaceTranslates()
    {
        // For a plane, offsetting is a translation, as it always was
        var face = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        foreach (var amount in new[] { 2.0, -2.0 })
        {
            var moved = face.Offset(amount);
            Check.Is<Face>(moved);
            Check.AlmostEqual(amount, moved.Center().Z, 6);
            Check.AlmostEqual(face.Area, moved.Area, 6);
        }
    }

    [Fact]
    public void CylindricalFaceChangesRadius()
    {
        // A translation would leave the radius alone
        var face = QuarterCylinder();
        var outward = face.Offset(-1);
        var inward = face.Offset(1);
        Check.AlmostEqual(6.0, outward.Radius!.Value, 6);
        Check.AlmostEqual(4.0, inward.Radius!.Value, 6);
        Check.AlmostEqual(face.Area * 6 / 5, outward.Area, 6);
        Check.AlmostEqual(face.Area * 4 / 5, inward.Area, 6);
    }

    [Fact]
    public void PositiveFollowsTheNormal()
    {
        // A sphere's normal points outward, so a positive offset grows it
        var sphere = Primitives.Sphere(5).Value.Shape.Faces()[0];
        Check.AlmostEqual(4 * Math.PI * 36, sphere.Offset(1).Area, 4);
        Check.AlmostEqual(4 * Math.PI * 16, sphere.Offset(-1).Area, 4);
    }

    [Fact]
    public void ShellStaysAShell()
    {
        var boxShell = Primitives.Box(10, 10, 10).Value.Shape.Shells()[0];
        var bigger = boxShell.Offset(0.5);
        Check.Is<Shell>(bigger);
        Assert.Equal(6, bigger.Faces().Count);
        Check.AlmostEqual(6 * 11 * 11, bigger.Area, 6);
    }

    [Fact]
    public void ZeroOffsetReturnsACopy()
    {
        var face = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var same = face.Offset(0);
        Check.Is<Face>(same);
        Check.AlmostEqual(face.Area, same.Area, 6);
    }

    [Fact]
    public void CollapseIsRejected()
    {
        // Offsetting a cylinder by its own radius leaves nothing
        var e = Assert.Throws<ModelingException>(() => QuarterCylinder().Offset(5.0));
        Assert.Contains("collapsed", e.Message);
    }

    [Fact]
    public void AttributesAreCarriedOver()
    {
        // A kernel face has no attributes; an object placed or offset keeps its own
        var plate = new Sketch(ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value).WithLabel("plate");
        Assert.Equal("plate", plate.Moved(Placement.At(new Point3D(1, 0, 0))).Label);
    }
}

/// <summary>Rejection paths of Face construction and surface building.</summary>
public class FaceValidationTests
{
    [Fact]
    public void ExtrudeRejectsAnEmptyObject() =>
        Assert.ThrowsAny<ArgumentException>(() => (Face)Sweeps.Extrude(default(Edge), new Vector3D(0, 0, 1)).Value.Shape);

    [Fact]
    public void SurfaceExteriorRejectsEmptyEdges() =>
        Assert.ThrowsAny<ArgumentException>(() => FaceTests.Filled([ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, default(Edge)]));

    [Fact]
    public void SurfaceInteriorRejectsAnEmptyWire()
    {
        var exterior = ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / 2.0, 0))], closed: true).Value;
        Assert.ThrowsAny<ArgumentException>(() => FaceTests.Filled(exterior.Edges(), interiorWires: [default(Wire)]));
    }

    [Fact]
    public void ProjectToAVertexIsUnsupported()
    {
        var face = ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        Assert.Contains("projection to a vertex",
                        KerfAssert.Throws<ArgumentException>(() => face.ProjectToShape(ShapeFactory.VertexAt(new Point3D(0, 0, 5)), new Vector3D(0, 0, -1))).Message);
    }
}

public class SortWiresByBuildOrderTests
{
    [Fact]
    public void OuterWireFirstThenHoles()
    {
        var outer = ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / 2.0, 0))], closed: true).Value;
        Wire[] holes = [ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(-2, 0, 0)), 1)).Value]).Value, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(2, 0, 0)), 1)).Value]).Value];
        var groups = TwoD.SortWiresByBuildOrder([outer, .. holes]);

        var group = Assert.Single(groups);
        Assert.Equal(3, group.Count);
        Check.AlmostEqual(40, group[0].Length, 5);
        foreach (var inner in group.Skip(1))
            Check.AlmostEqual(2 * Math.PI, inner.Length, 5);
    }

    [Fact]
    public void ASingleWireIsReturnedAsIs()
    {
        var outer = ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / 2.0, 0))], closed: true).Value;
        var group = Assert.Single(TwoD.SortWiresByBuildOrder([outer]));
        Check.Same(outer, Assert.Single(group));
    }
}

public class FacePropertiesTests
{
    [Theory]
    [InlineData(5, 0, 5)]
    [InlineData(5, 0, 10)]
    [InlineData(5, 2, 5)]
    public void SemiAngleOfACone(double bottom, double top, double height)
    {
        // The magnitude is atan(radius change / height); OCCT signs it against the cone's axis, so a narrowing cone
        // reads negative.
        var lateral = Obj.Cone(bottom, top, height).Faces().Where(GeometryKind.Cone)[0];
        var expected = Math.Atan((bottom - top) / height) * 180 / Math.PI;
        Check.AlmostEqual(expected, Math.Abs(lateral.SemiAngle!.Value.Degrees), 5);
    }

    [Fact]
    public void SemiAngleOfATrimmedCone()
    {
        // A cone that arrived as a trimmed surface is still a cone
        var lateral = Obj.Cone(5, 0, 5).Faces().Where(GeometryKind.Cone)[0];
        Assert.True(((Face)lateral).TryGetSurface(out var surface));
        var trimmed = new TrimmedSurface(surface, 0.0, 1.0, 0.0, 2.0);
        var face = SurfaceFaces.Of(trimmed);
        Assert.Equal(GeometryKind.Cone, face.GeometryKind);
        Check.AlmostEqual(45, Math.Abs(face.SemiAngle!.Value.Degrees), 5);
    }

    [Fact]
    public void SemiAngleOfOtherSurfaces()
    {
        Assert.Null(Obj.Rectangle(1, 1).SemiAngle?.Degrees);
        var cylinder = Obj.Cylinder(1, 2).Faces().Where(GeometryKind.Cylinder)[0];
        Assert.Null(cylinder.SemiAngle?.Degrees);
    }

    [Fact]
    public void AFaceHasNoMassOrVolume() => Assert.Equal(0.0, Obj.Rectangle(2, 3).Volume);
}

public class SurfaceFromArrayOfPointsTests
{
    static Point3D[][] Grid() =>
        [.. Enumerable.Range(0, 6).Select(y => Enumerable.Range(0, 6)
            .Select(x => new Point3D(x, y, Math.Sin(x / 3.0) * Math.Cos(y / 3.0))).ToArray())];

    [Theory]
    [InlineData(1.0, 1.0, 1.0)]
    [InlineData(1.0, 5.0, 10.0)]
    [InlineData(0.1, 1.0, 10.0)]
    public void VariationalSmoothing(double w1, double w2, double w3)
    {
        // Smoothing needs degree 6 for the C2 continuity OCCT asks of it; the default max_deg of 3 is raised to suit
        // rather than failing.
        var grid = Grid();
        var plain = FaceTests.Approximated(grid);
        var smoothed = FaceTests.Approximated(grid, smoothing: (w1, w2, w3));
        Check.AlmostEqual(plain.Area, smoothed.Area, 1);
    }

    [Fact]
    public void ExplicitMaxDegIsNotLowered()
    {
        var surface = FaceTests.Approximated(Grid(), smoothing: (1.0, 1.0, 1.0), maxDegree: 8);
        Assert.True(surface.Area > 0);
    }
}

public class ShellValidationTests
{
    [Fact]
    public void RejectsAnEmptyFace() =>
        Assert.ThrowsAny<ArgumentException>(() => Shell.Create([default(Face)]));

    [Fact]
    public void NegateRejectsAnEmptyFace() =>
        Assert.Contains("Invalid Shape", Assert.Throws<InvalidOperationException>(() => -default(Face)).Message);
}

/// <summary>A face on a surface, through the kernel's public API (<c>BRepBuilderAPI_MakeFace</c>).</summary>
internal static class SurfaceFaces
{
    public static Face Of(global::Kerf.Geometry.Surface surface) =>
        Face.FromSurface(surface).Value;

    public static Face Of(global::Kerf.Geometry.Surface surface, double u1, double u2, double v1, double v2) =>
        Face.FromSurface(surface, (new(u1, u2), new(v1, v2))).Value;
}
