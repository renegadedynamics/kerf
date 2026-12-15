// Ported from build123d tests/test_build_sketch.py, the operation tests rewritten in algebra form, with curve objects
// (Line, Polyline, CenterArc, ThreePointArc) made with the direct API. Omitted:
// - The builder and object tests (TestAlign, TestBaseSketchObjectFirewall, TestBuildSketch, TestBuildOnPlanes,
//   TestBuildSketchExceptions, TestBuildSketchObjects other than test_offset's first half, test_invalid_slots).
// - TestUpSideDown.test_flip_face's second half: insert into a builder.
// - test_make_face and test_make_hull's builder cases, test_trace's pending-edge case.
// - test_full_round's full_round(ShapeList): a type error the compiler rules out.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class OperationsSketchTests
{
    [Fact]
    public void FilletedFaceIsUpsideDown()
    {
        var f1 = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(1, 0, 0), new Point3D(1.5, 0.5, 0), new Point3D(1, 2, 0), new Point3D(3, 1, 0), new Point3D(2, 0, 0), new Point3D(1, 0, 0)], closed: true).Value).Value;
        var f = ((Sketch)Fillet(f1, f1.Vertices()[2..4], 0.2).Value - Placement.Translation(1.8, 1.2, 0) * new Rectangle(0.2, 0.4)
                 - Placement.Translation(2, 0.5, 0) * new Circle(0.2)).Faces()[0];
        Assert.True(f.NormalAt().Z < 0);   // Up-side-down, as the face it came from
    }

    [Fact]
    public void MakeHullFlipped()
    {
        var basePlan = new Circle(55.0 / 2) + Placement.Translation(0, 125) * new Circle(30.0 / 2);
        var baseHull = ConvexHull(basePlan.Edges()).Value;
        foreach (var face in baseHull.Faces())
            Assert.True(face.NormalAt().Z > 0);
    }

    [Fact]
    public void MakeFaceFlipped()
    {
        var wire = global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)], closed: true).Value;
        var sketch = FillOutline(wire.Edges()).Value;
        Assert.True(sketch.Faces()[0].NormalAt().Z > 0);
    }

    [Fact]
    public void OffsetSketchFace()
    {
        var test = Offset(new Circle(10).Faces()[0], 1).Value;
        Check.AlmostEqual(11, test.Edges()[0].Radius!.Value);
    }

    [Fact]
    public void MakeFaceErrors()
    {
        KerfAssert.Throws<ArgumentNullException>(() => FillOutline((IEnumerable<Shape>)null!));
        Assert.True(FillOutline(Array.Empty<Shape>()).Value.IsEmpty);
    }

    [Fact]
    public void MakeFaceAcceptsCurve()
    {
        double length = 80.0, width = 60.0;
        var lines = new Curve([
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(length, 0, 0)).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(length, 0, 0), new Point3D(length, width, 0)).Value,
            new ThreePointArc(new Point3D(length, width, 0), new Point3D(width, width * 1.5, 0), new Point3D(0.0, width, 0)).Edge,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(0.0, width, 0), new Point3D(0.0, 0.0, 0)).Value,
        ]);
        var sketch = FillOutline(lines).Value;
        Assert.IsType<Sketch>(sketch);
        Assert.Single(sketch.Faces());
    }

    [Fact]
    public void MakeHullOfEdges()
    {
        Edge[] edges =
        [
            global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value, global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(1, 1.5, 0)), 0.5)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(0.0, 2, 0), new Point3D(-1, 3.0, 0)).Value,
        ];
        Check.AlmostEqual(7.2582, ConvexHull(edges).Value.Area, 4);

        var circles = Placement.Translation(-10, 0) * new Circle(10) + Placement.Translation(10, 0) * new Circle(7);
        // Kerf's hull touches the circles exactly (decision 1997): the closed form is 577.88087346990; build123d's
        // samples gave 577.8808343
        Check.AlmostEqual(577.880873469899, ConvexHull(circles.Edges()).Value.Area, 9);

        KerfAssert.Throws<ArgumentNullException>(() => ConvexHull((IEnumerable<Edge>)null!));
        // A hull of a single straight edge bounds no face: a failure, not a throw
        Assert.True(ConvexHull(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value).IsFailure);
    }

    [Fact]
    public void TraceLines()
    {
        var test = Trace(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value, lineWidth: 1).Value;
        Assert.Single(test.Faces());
        Check.AlmostEqual(10, test.Area, 5);

        KerfAssert.Throws<ArgumentNullException>(() => Trace((IEnumerable<Shape>)null!));

        var line = global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(10, 10, 0), new Point3D(20, 10, 0)], closed: false).Value;
        Assert.Single(Trace(line, 4).Value.Faces());
    }

    [Fact]
    public void FullRoundEdges()
    {
        var trap = new Trapezoid(0.5, 1, Angle.FromDegrees(90 - 8));
        var test = FullRound(trap.Edges().OrderBy(Axis3D.YAxis)[^1], trap).Value;
        Assert.True(test.SingleFace().Area < trap.SingleFace().Area);

        // Geometry that takes no full round is a failure with a code, not a throw
        Assert.Equal(ModelingDiagnostics.NoSolution, FullRound(trap.Edges().OrderBy(Axis3D.XAxis)[^1], trap).Error!.Code);
        Assert.Equal(ModelingDiagnostics.NoSolution,
                     FullRound(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value).Error!.Code);

        // Edge.MakeSpline with scaled tangents, deleted (decision 3039): the kernel's interpolation, as the factory asked for it
        var l1 = global::Kerf.Construction.ShapeFactory.FromCurve(BSplineCurve3D.Interpolate([new Point3D(-1, 0, 0), new Point3D(1, 0, 0)],
            new InterpolationOptions { Tangents = [new Vector3D(0, -8, 0), new Vector3D(0, 8, 0)], ScaleTangents = true, Tolerance = 1e-6 }).Value).Value;
        var l2 = global::Kerf.Construction.ShapeFactory.Line(l1.PositionAt(0), l1.PositionAt(1)).Value;
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([l1, l2]).Value).Value;
        var twoEdges = FullRound(face.Edges()[0], face);
        Assert.Equal(ModelingDiagnostics.NoSolution, twoEdges.Error!.Code);
        Assert.Contains("this one has 1", twoEdges.Error.Message);
        Assert.True(twoEdges.Error.Shapes[0].IsSame(face.Edges()[0]));

        var positive = FullRound(trap.Edges().OrderBy(ShapeKey.Length)[0], trap).Value;
        var negative = FullRound(trap.Edges().OrderBy(ShapeKey.Length)[0], trap, invert: true).Value;
        Assert.True(negative.SingleFace().Area < positive.SingleFace().Area);
        // The exact circle's (FullRoundTests.A_rounded_trapezoids_area_is_exact works them out, decision 2749), where
        // build123d's, from scipy's Voronoi circle, are 0.35458548403442275 and 0.3052168041379631
        Check.AlmostEqual(0.3545851493189132, positive.Area, 12);
        Check.AlmostEqual(0.30477383181531514, negative.Area, 12);

        var rect = new Rectangle(34, 10);
        var convexRect = FullRound(rect.Edges().GroupBy(Axis3D.XAxis).First()[0], rect).Value;
        var concaveRect = FullRound(rect.Edges().GroupBy(Axis3D.XAxis).First()[0], rect, invert: true).Value;
        Assert.True(convexRect.Area < rect.Area);
        Assert.True(concaveRect.Area < convexRect.Area);
        // A semicircle of radius 5 added to or taken from the 29 × 10 left (build123d's 329.2704811215115 and
        // 251.36350580659322, from its Voronoi circle)
        Check.AlmostEqual(290 + 12.5 * Math.PI, convexRect.Area, 9);
        Check.AlmostEqual(290 - 12.5 * Math.PI, concaveRect.Area, 9);

        var tri = new Triangle(sideA: 10, sideB: 10, sideC: 10);
        var triRound = FullRound(tri.Edges().OrderBy(Axis3D.XAxis)[0], tri).Value;
        Assert.True(triRound.Area < tri.Area);
        // The incircle (r² = 25/3) touching the sides at their middles: the triangle of the far corner and the two middles,
        // and the circle's 240-degree segment beyond them (build123d's 31.887519392726578)
        Check.AlmostEqual(25 * Math.Sqrt(3) / 4 + 25.0 / 6 * (4 * Math.PI / 3 + Math.Sqrt(3) / 2), triRound.Area, 10);

        // Flipping the face
        var flipped = (Face)(-global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-34 * 0.5, 34 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value);
        var rounded = FullRound(flipped.Edges().GroupBy(Axis3D.XAxis).First()[0], flipped).Value.SingleFace();
        Assert.Equal(flipped.NormalAt(), rounded.NormalAt());
    }

    [Fact]
    public void VoronoiVerticesOfASquare()
    {
        // The four corners are cocircular: one Voronoi vertex, at the centre
        var vertices = Kerf.Modeling.Operations.VoronoiVertices([(0, 0), (1, 0), (1, 1), (0, 1)]);
        Assert.Single(vertices);
        Check.AlmostEqual(0.5, vertices[0].X);
        Check.AlmostEqual(0.5, vertices[0].Y);
    }
}
