// Ported from the fillet_2d tests of build123d: tests/test_direct_api/test_wire.py (TestWire, TestWireFilletHelpers,
// TestWireValidation), test_face.py, test_fillet_2d_regressions.py, the rounded rectangle of test_build_sketch.py,
// test_algebra.py's test_fillet_2d, and the filleted profiles of test_mixin1_d.py's test_offset_2d and test_solid.py's
// test_extrude_taper_draft_falls_back_to_loft. The fillet operation in a BuildSketch is written as Face.Fillet2D of
// each face with the vertices of it that are given, as fillet() does in Python, followed by the clean the builder does,
// and make_face as a face of the combined edges.
// Omitted:
// - TestWireFilletHelpers.test_analyze_wire_fillet_corner_vertex_not_degree_two,
//   test_fillet_wire_corner_failure_when_solver_fails, test_fillet_wire_corner_failure_when_closed_wire_becomes_open:
//   mocks.
// - test_extrude_taper_draft_falls_back_to_loft, test_offset_2d: only the filleted profiles are checked here (the
//   rest belongs to the Solid and Wire tests).

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class Fillet2DTests(Xunit.Abstractions.ITestOutputHelper output)
{
    /// <summary>
    /// build123d's fillet(vertices, radius) in a BuildSketch: each face filleted at those of the vertices on it, and the
    /// sketch cleaned as the builder does when it replaces its sketch with the result.
    /// </summary>
    private static Sketch Fillet(Shape sketch, IEnumerable<Vertex> vertices, double radius)
    {
        var list = vertices.ToList();
        return new Sketch(sketch.Faces().Select(f =>
        {
            var onFace = list.Where(v => f.Vertices().Contains(v)).ToList();
            return (Shape)(onFace.Count > 0 ? f.Fillet2DOrThrow(radius, onFace) : f);
        })).Clean();
    }

    /// <summary>build123d's make_face of the edges.</summary>
    private static Face MakeFace(params Shape[] curves) => global::Kerf.Construction.ShapeFactory.FromWire(Operations.ConnectEdges(curves.SelectMany(c => c.Edges())).Value[0]).Value;

    // ---- test_wire.py ----

    [Fact]
    public void WireFillet2D()
    {
        var square = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value;
        var squaroid = square.Fillet2DOrThrow(0.1, square.Vertices());
        Check.AlmostEqual(4 * (1 - 2 * 0.1) + 2 * Math.PI * 0.1, squaroid.Length, 5);

        var straightWire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(2, 0, 0)).Value]).Value;
        var straightVertex = straightWire.Vertices().OrderByDistanceTo(new Point3D(1, 0, 0))[0];
        var unmodifiedWire = straightWire.Fillet2DOrThrow(0.1, [straightVertex]);
        Check.AlmostEqual(straightWire.Length, unmodifiedWire.Length, 5);
        Assert.Equal(2, unmodifiedWire.Edges().Count);

        Assert.Throws<InvalidOperationException>(() => default(Wire).Fillet2DOrThrow(0.1, square.Vertices()));
    }

    [Fact]
    public void FilletNonPlanar()
    {
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(0, 0, 1)).Value]).Value;
        // The geometry decides it: a refusal (decision 3374)
        var e = Assert.Throws<ModelingException>(() => wire.Fillet2DOrThrow(0.1, [wire.Vertices()[1]]));
        Assert.Equal(ModelingDiagnostics.NotPlanar, e.Error.Code);
        Assert.Equal("The wire doesn't lie in a plane, and a 2D fillet rounds corners only within one.", e.Error.Message);
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(e));
    }

    [Fact]
    public void BadVertex()
    {
        var rect = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value.SingleWire();
        KerfAssert.Throws<ArgumentException>(() => rect.Fillet2DOrThrow(0.2, [global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0))]));
    }

    [Fact]
    public void FilletNonPlaneXY()
    {
        var wireLoc = (Placement.FromFrame(Frame3D.XZ) * Placement.Translation(1, 2) * new Rectangle(2, 2)).SingleWire();
        var filletedLoc = wireLoc.Fillet2DOrThrow(0.2, wireLoc.Vertices());
        Assert.Equal(4, filletedLoc.Edges().Where(GeometryKind.Circle).Count);

        var wireFace = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XZ))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value.SingleWire();
        var filletedFace = wireFace.Fillet2DOrThrow(0.2, wireFace.Vertices());
        Assert.Equal(4, filletedFace.Edges().Where(GeometryKind.Circle).Count);
    }

    [Fact]
    public void Fillet2DVertexNotOnWire()
    {
        var wire = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / 2.0, 0))], closed: true).Value;
        var e = KerfAssert.Throws<ArgumentException>(() => wire.Fillet2DOrThrow(1, [global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(100, 100, 0))]));
        Assert.Equal("There is no vertex of the wire at (100, 100, 0), so there's no corner there to fillet.", e.Message);
    }

    [Fact]
    public void AnalyzeWireFilletCornerMissingVertex()
    {
        var e = KerfAssert.Throws<ArgumentException>(() => WireFillet.Analyze(global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value, global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(10, 10, 0))));
        Assert.Equal("The vertex at (10, 10, 0) isn't one of the wire's, so there's no corner there to fillet.", e.Message);
    }

    [Fact]
    public void SolveWireFilletCornerNoSolution()
    {
        var wire = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value;
        var corner = WireFillet.Analyze(wire, wire.Vertices()[0]);
        Assert.Null(WireFillet.Solve(corner, 10, out _));
    }

    [Fact]
    public void WireFilletCornerIsTangentContinuousStraightWire()
    {
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 0, 0), new Point3D(2, 0, 0)).Value]).Value;
        var corner = WireFillet.Analyze(wire, wire.Vertices().OrderByDistanceTo(new Point3D(1, 0, 0))[0]);
        Assert.True(WireFillet.IsTangentContinuous(corner));
    }

    [Fact]
    public void WireFilletCornerIsNotTangentContinuousOnRoundedCutTips()
    {
        Shape sketch = new RectangleRounded(20, 10, 2);
        sketch -= sketch.Edges().Where(GeometryKind.Circle).Select(e => (Shape)(Placement.At(e.ArcCenter!.Value) * new Circle(2)));
        var wire = sketch.SingleWire();
        foreach (Point3D point in new Point3D[] { new Point3D(-10, -3, 0), new Point3D(-10, 3, 0), new Point3D(-8, 5, 0) })
        {
            var corner = WireFillet.Analyze(wire, wire.Vertices().OrderByDistanceTo(point)[0]);
            Assert.False(WireFillet.IsTangentContinuous(corner));
        }
    }

    // ---- test_face.py ----

    [Fact]
    public void Fillet2DMixedProfileCase()
    {
        var sketch = new Sketch() + new Rectangle(10, 20) + new Ellipse(20, 5);
        var vertex = sketch.Vertices().GroupBy(Axis3D.XAxis)[0].OrderBy(Axis3D.YAxis)[0];
        var filleted = sketch.Faces()[0].Fillet2DOrThrow(1.0, [vertex]);
        Assert.True(filleted.IsValid);
        Assert.True(filleted.Area > 0);
        Assert.True(filleted.Edges().Where(GeometryKind.Circle).Count >= 1);
    }

    [Fact]
    public void Fillet2DMixedProfileRegression()
    {
        var sketch = new Sketch() + new Rectangle(10, 20) + new Ellipse(20, 5);
        var vertex = sketch.Vertices().GroupBy(Axis3D.XAxis)[1].OrderBy(Axis3D.YAxis)[1];
        var filleted = sketch.Faces()[0].Fillet2DOrThrow(1.0, [vertex]);
        Assert.True(filleted.IsValid);
        Assert.True(filleted.Area > 0);
        Assert.True(filleted.Edges().Where(GeometryKind.Circle).Count >= 1);
    }

    [Fact]
    public void Fillet2DHolesRegression()
    {
        // Ellipse(x_radius=74 / 2, y_radius=54 / 2) with GridLocations(49, 32, 2, 2) of Circle(12 / 2) subtracted
        Placement[] grid = [Placement.Translation(-24.5, -16), Placement.Translation(-24.5, 16), Placement.Translation(24.5, -16), Placement.Translation(24.5, 16)];
        var sketch = new Ellipse(74 / 2.0, 54 / 2.0) - grid.Select(l => (Shape)(l * new Circle(12 / 2.0)));
        var vertex = sketch.Vertices().OrderByDistanceTo(new Point3D(30, 20, 0))[0];
        var original = sketch.SingleFace();
        var filleted = original.Fillet2DOrThrow(2.0, [vertex]);
        Assert.True(filleted.IsValid);
        Assert.True(filleted.Area > 0);
        Assert.True(filleted.Area < original.Area);
    }

    [Fact]
    public void FilletGeom2dGccCirc2d2TanRadAlgorithm()
    {
        var r = new Rectangle(6, 6) - Placement.Translation(1, 1) * new Circle(2) - Placement.Translation(3, 3) * new Rectangle(4, 4);
        var filleted = r.SingleFace().Fillet2DOrThrow(0.2, r.Vertices());
        Assert.Equal(6, filleted.Edges().Where(GeometryKind.Circle).Count);
    }

    [Fact]
    public void Fillet2DNoVerticesReturnsSelf()
    {
        var face = new Rectangle(10, 10).SingleFace();
        Check.Same(face, face.Fillet2DOrThrow(1, []));
    }

    // ---- test_build_sketch.py, test_algebra.py ----

    [Fact]
    public void RectangleRounded()
    {
        var r = new RectangleRounded(20, 10, 1);
        Assert.Equal(20, r.Width);
        Assert.Equal(10, r.Height);
        Assert.Equal(0, r.Rotation.Degrees);
        Assert.Equal(1, r.Radius);
        Assert.Equal(new Alignment(Align.Center, Align.Center), r.Align);
        Check.AlmostEqual(20 * 10 - 4 * 1 + Math.PI * 1, r.Area, 5);
        Check.Near(new Vector3D(0, 0, 1), r.Faces()[0].NormalAt());

        // Round ends at half the side, and refused past it (decision 87607)
        Check.AlmostEqual(10 * 10 + Math.PI * 25, new RectangleRounded(20, 10, 5).Area, 5);
        Check.AlmostEqual(10 * 10 + Math.PI * 25, new RectangleRounded(10, 20, 5).Area, 5);
        Assert.Throws<ModelingException>(() => new RectangleRounded(20, 10, 5.001));
    }

    [Fact]
    public void AlgebraFillet2D()
    {
        var r = new Rectangle(1, 2);
        var c = Fillet(r, r.Vertices(), 0.2);
        Check.AlmostEqual(2.0, r.Area, 6);
        Check.AlmostEqual(1.965663, c.Area, 4);
    }

    // ---- the filleted profiles of test_mixin1_d.py and test_solid.py ----

    [Fact]
    public void OffsetBaseWire()
    {
        var baseWire = global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0)], closed: false).Value;
        var corner = baseWire.Vertices().GroupBy(Axis3D.YAxis)[0].OrderBy(Axis3D.XAxis)[^1];
        baseWire = baseWire.Fillet2DOrThrow(0.4, [corner]);
        Assert.Equal(3, baseWire.Edges().Count);
        Assert.Single(baseWire.Edges().Where(GeometryKind.Circle));
        var offsetWire = (Wire)baseWire.Offset2D(0.1, side: Side.Left);
        Assert.True(offsetWire.IsClosed);
        Assert.Equal(6, offsetWire.Edges().Where(GeometryKind.Line).Count);
        Assert.Equal(2, offsetWire.Edges().Where(GeometryKind.Circle).Count);
    }

    [Fact]
    public void CrossRecess()
    {
        // A cross with rounded inner corners, as cut for a Phillips recess
        var cross = (new Rectangle(5.3, 5.3 / 6) + new Rectangle(5.3 / 6, 5.3)).SingleFace();
        var inner = new ShapeList<Vertex>(cross.Vertices()).OrderByDistanceTo(new Point3D(0, 0, 0)).Take(4);
        var recess = cross.Fillet2DOrThrow(5.3 / 3, inner);
        Assert.True(recess.IsValid);
        Assert.Equal(4, recess.Edges().Where(GeometryKind.Circle).Count);
    }

    // ---- test_fillet_2d_regressions.py ----

    private const double Radius = 5;   // fillet radius
    private const double EdgeRadius = 5.001;   // arc/spline/ellipse 'radius'

    /// <summary>The two-arc profile of the regression tests, with the top edge made by <paramref name="top"/>.</summary>
    private static Face Profile(Func<TangentRadiusArc, TangentRadiusArc, Edge> top)
    {
        var ln1 = new TangentRadiusArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), 20, Angle.FromDegrees(90));
        var ln2 = new TangentRadiusArc(new Point3D(0, 10, 0), new Vector3D(1, 0, 0), 10, Angle.FromDegrees(90));
        return MakeFace(ln1, ln2, top(ln1, ln2), new Line(ln1.PositionAt(0), ln2.PositionAt(0)));
    }

    private static Face LineProfile() => Profile((ln1, ln2) => new Line(ln1.PositionAt(1), ln2.PositionAt(1)));

    [Fact]
    public void FilletLineFullEdgeConsumed()
    {
        // A fillet consuming a whole line between two circular arcs (a ChFi2d_FilletAlgo failure made an open wire)
        foreach (var allVerts in new[] { false, true })
        {
            var sk = LineProfile();
            var vrts = allVerts ? sk.Vertices() : sk.Vertices().OrderBy(Axis3D.YAxis).TakeLast(2);
            Assert.Equal(4, Fillet(sk, vrts, Radius).Edges().Count);
        }
    }

    [Fact]
    public void FilletLineAllEdgesConsumed()
    {
        // All the edges of the sketch consumed ("Face can only be created with closed wires")
        var cr1 = new CenterArc(new Point3D(14.142135623730951, 14.999999999999996, 0.0), Radius, Angle.FromDegrees(0), Angle.FromDegrees(360));
        var cn1 = new ConstrainedLines(cr1.SingleEdge(), new Point3D(0, 20, 0), selector: lines => [lines[1]]).SingleEdge();
        var cut = Frame3D.At(cn1.PositionAt(0), cn1.TangentAt(1)) * new Rectangle(20, 20, align: new Alignment(Align.Center, Align.Minimum));
        var sk = LineProfile() - cut;
        Assert.Single(Fillet(sk, sk.Vertices(), Radius).Edges());
    }

    [Fact]
    public void FilletArcCutoutAllEdgesConsumed()
    {
        foreach (var allVerts in new[] { false, true })
        {
            var ln1 = new TangentRadiusArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), 20, Angle.FromDegrees(90));
            var ln2 = new TangentRadiusArc(new Point3D(0, 10, 0), new Vector3D(1, 0, 0), 10, Angle.FromDegrees(90));
            var ln3 = new RadiusArc(ln1.PositionAt(1), ln2.PositionAt(1), EdgeRadius);
            var profile = MakeFace(ln1, ln2, ln3, new Line(ln1.PositionAt(0), ln2.PositionAt(0)));
            var arc3tan = new ConstrainedArcs(ln1, ln2, ln3, sagitta: Sagitta.Both, selector: arcs => [arcs.OrderBy(Axis3D.YAxis)[0]]);
            var circle = new ConstrainedArcs(arc3tan.SingleEdge(), center: ln1.PositionAt(0));
            var sk = profile - MakeFace(circle);
            var vrts = allVerts ? sk.Vertices() : sk.Vertices().OrderBy(Axis3D.YAxis).TakeLast(2);
            Assert.Equal(allVerts ? 1 : 4, Fillet(sk, vrts, Radius).Edges().Count);
        }
    }

    [Fact]
    public void FilletSplineFullEdgeConsumed()
    {
        // A fillet consuming a whole spline between two circular arcs
        var sk = Profile((ln1, ln2) =>
        {
            var cln3 = new RadiusArc(ln1.PositionAt(1), ln2.PositionAt(1), EdgeRadius);
            return new Spline(cln3.PositionAt(0), cln3.PositionAt(0.5), cln3.PositionAt(1));
        });
        Assert.Equal(4, Fillet(sk, sk.Vertices(), Radius).Edges().Count);
    }

    [Fact]
    public void FilletEllipseCutout()
    {
        // An ellipse cutout once left a short dangling edge and an open wire
        var sk = LineProfile() - Placement.Translation(15, 20) * new Ellipse(10, 5);
        var vrts = sk.Vertices().OrderBy(Axis3D.YAxis).TakeLast(2);
        Assert.Equal(4, Fillet(sk, vrts, Radius).Edges().Count);
    }

    // ---- the record, as Python build123d keeps it ----

    /// <summary>
    /// For each vertex then edge of <paramref name="original"/>: how many shapes it was modified into and generated, and
    /// whether it was removed; and for each vertex then edge of the result, whether it is new.
    /// </summary>
    private static string Record(Shape original, Shape result)
    {
        var h = result.History!;
        var inputs = original.Vertices().AsShapes().Concat(original.Edges().AsShapes()).Select(s =>
            $"{h.Modified(s).Length}{h.Generated(s).Length}{(h.IsRemoved(s) ? 1 : 0)}");
        var news = result.Vertices().AsShapes().Concat(result.Edges().AsShapes()).Select(s => h.IsNew(s) ? "1" : "0");
        return $"{string.Join(" ", inputs)} new {string.Concat(news)}";
    }

    [Fact]
    public void FilletRecord()
    {
        using var log = HistoryLog.Open();
        // The filleted vertex is removed and made the arc and its ends (which count as new), the edges beside it are modified and the rest untouched
        var w = global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(3, 0, 0), new Point3D(4, 2, 0), new Point3D(1, 5, 0), new Point3D(-1, 2, 0)], closed: true).Value;
        Assert.Equal("100 031 100 100 100 100 100 100 100 100 new 011000010000", Record(w, w.Fillet2DOrThrow(0.7, [w.Vertices()[1]])));
        Assert.Equal("031 031 031 031 031 100 100 100 100 100 new 11111111110101010101", Record(w, w.Fillet2DOrThrow(0.7, w.Vertices())));

        // A whole edge consumed: it is removed
        var ln1 = new TangentRadiusArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), 20, Angle.FromDegrees(90));
        var ln2 = new TangentRadiusArc(new Point3D(0, 10, 0), new Vector3D(1, 0, 0), 10, Angle.FromDegrees(90));
        var w2 = Operations.ConnectEdges([ln1, ln2, new Line(ln1.PositionAt(1), ln2.PositionAt(1)), new Line(ln1.PositionAt(0), ln2.PositionAt(0))]).Value[0];
        Assert.Equal("100 031 031 100 100 001 100 100 new 0111001100", Record(w2, w2.Fillet2DOrThrow(5, w2.Vertices().OrderBy(Axis3D.YAxis).TakeLast(2))));

        // A face's: as its wire's, the sides trimmed aren't new, now that the face's record starts from the face (it started
        // from nothing, and called them new)
        var face = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-3 * 0.5, 3 * 0.5)), checkResult: true).Value;
        Assert.Equal("031 031 031 031 100 100 100 100 new 1111111101010101", Record(face, face.Fillet2DOrThrow(0.5, face.Vertices())));

        // The record of a single corner keeps what the vertex generated as well as its removal
        var vertex = w.Vertices()[1];
        var corner = WireFillet.FilletCorner(w, vertex, 0.7).History!;
        Assert.Equal(3, corner.Generated(vertex).Length);
        Assert.True(corner.IsRemoved(vertex));

        // The one corner of a closed curve, whichever way it runs: as a corner between two edges, and the curve modified
        foreach (var edge in new[] { ClosedEdge("drop"), (Edge)ClosedEdge("drop").Reversed() })
        {
            var closed = WireOf(edge);
            Assert.Equal("031 100 new 1101", Record(closed, closed.Fillet2DOrThrow(0.4, closed.Vertices())));
        }
    }

    // ---- Kerf: a failure says what was asked, why it can't be done, and where (K-39) ----

    // The words of a shape's own text and OCCT's statuses, which reached the messages ("The corner at VERTEX REVERSED")
    private static void InPlainWords(string message)
    {
        foreach (var occt in new[] { "VERTEX", "WIRE", "REVERSED", "FORWARD" })
            Assert.DoesNotContain(occt, message, StringComparison.Ordinal);
    }

    [Fact]
    public void ACornerTooTightSaysWhereItIsInTheWiresOwnPlace()
    {
        // A square standing in y = 3: the wire is filleted moved onto the XY plane, and the corner is named where it is
        var wire = new Polyline([new Point3D(0, 3, 0), new Point3D(10, 3, 0), new Point3D(10, 3, 10), new Point3D(0, 3, 10)], close: true).SingleWire();
        var corner = wire.Vertices().OrderByDistanceTo(new Point3D(10, 3, 0))[0];
        var e = Assert.Throws<ModelingException>(() => wire.Fillet2DOrThrow(50, [corner]));
        Assert.Equal(ModelingDiagnostics.FilletFailed, e.Error.Code);
        Assert.Equal("The corner at (10, 3, 0) can't be filleted with a radius of 50: no arc of that radius touches both of its edges within their "
                     + "lengths, so the radius is too large for them (a fillet already made at an edge's other end leaves less of it).", e.Error.Message);
    }

    [Fact]
    public void FilletingASketchsCornersTooLargeFailsInPlainWords()
    {
        // Swarf's report: 6 on each corner of a 10 square needs 12 of each side, and the message named the corner
        // "VERTEX REVERSED"
        var sketch = new Sketch() + new Rectangle(10, 10);
        var filleted = Operations.Fillet(sketch, sketch.Vertices(), 6);
        Assert.True(filleted.IsFailure);
        Assert.Equal(ModelingDiagnostics.FilletFailed, filleted.Error!.Code);
        Assert.Matches(@"^The corner at \(-?5, -?5, 0\) can't be filleted with a radius of 6: no arc of that radius touches both of its edges", filleted.Error.Message);
        Assert.All(filleted.Diagnostics, d => InPlainWords(d.Message));
    }

    [Fact]
    public void AnOpenWiresEndIsNoCornerToFillet()
    {
        var wire = new Polyline(new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0)).SingleWire();
        var end = wire.Vertices().OrderByDistanceTo(new Point3D(0, 0, 0))[0];
        var e = Assert.Throws<ModelingException>(() => wire.Fillet2DOrThrow(0.1, [end]));
        Assert.Equal(ModelingDiagnostics.FilletFailed, e.Error.Code);
        Assert.Equal("The vertex at (0, 0, 0) is an end of the open wire, not a corner between two of its edges, so it can't be filleted.", e.Error.Message);
    }

    // ---- Kerf: a closed edge's seam is no corner, and a radius too small says what builds (K-39, round 2) ----

    [Fact]
    public void ACircleIsLeftAsItIsAtItsSeam()
    {
        // A closed edge meets only itself at its seam: it was refused as "an end of the open wire"
        var circle = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 5)).Value]).Value;
        var filleted = circle.Fillet2DOrThrow(1, [circle.Vertices()[0]]);
        Assert.Single(filleted.Edges());
        Check.AlmostEqual(circle.Length, filleted.Length, 9);

        var disc = (new Sketch() + new Circle(5)).Faces()[0];
        Check.AlmostEqual(disc.Area, disc.Fillet2DOrThrow(1, disc.Vertices()).Area, 9);
    }

    [Fact]
    public void ASketchWithARoundHoleHasItsCornersFilleted()
    {
        // Swarf's "round corners" gives every vertex of the sketch, the hole's seam among them: the whole operation failed
        var sketch = new Sketch() + new Rectangle(20, 20) - new Circle(3);
        var filleted = Operations.Fillet(sketch, sketch.Vertices(), 1);
        Assert.True(filleted.IsSuccess, filleted.IsSuccess ? "" : filleted.Error!.Message);
        var face = Assert.Single(filleted.Value.Faces());
        var arcs = face.Edges().Where(GeometryKind.Circle).ToList();
        Assert.Equal(4, arcs.Count(e => Math.Abs(e.Radius!.Value - 1) < 1e-9));
        var hole = Assert.Single(arcs, e => Math.Abs(e.Radius!.Value - 3) < 1e-9);
        Check.AlmostEqual(2 * Math.PI * 3, hole.Length, 9);
        Check.AlmostEqual(400 - 4 * (1 - Math.PI / 4) - Math.PI * 9, face.Area, 9);
    }

    // ---- the one corner of a single closed edge (decision 84506, issue 157) ----

    // Closed B-splines that turn a corner where they start: a drop, a leaf, a spline through points, and a heart, whose corner
    // is an inside one (rounding it adds to the face)
    private static Edge ClosedEdge(string which) => which switch
    {
        "drop" => BSpline(new(0, 0, 0), new(20, 9, 0), new(20, -9, 0), new(0, 0, 0)),
        "leaf" => BSpline(new(1, 2, 0), new(14, 16, 0), new(30, 4, 0), new(9, -5, 0), new(1, 2, 0)),
        "heart" => BSpline(new(0, 0, 0), new(-6, 10, 0), new(20, 20, 0), new(26, 0, 0), new(20, -20, 0), new(-6, -10, 0), new(0, 0, 0)),
        "tilted" => (Edge)ClosedEdge("drop").Moved(Placement.Translation(new Vector3D(3, -8, 5)) * Placement.Rotation(Angle.FromDegrees(35), Angle.FromDegrees(-20), Angle.FromDegrees(80))),
        "through points" => new Spline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(5, 8, 0), new Point3D(0, 0, 0)]).Edge,
        _ => throw new ArgumentException(which),
    };

    private static Edge BSpline(params Point3D[] poles)
    {
        int n = poles.Length - 1;
        return global::Kerf.Construction.ShapeFactory.FromCurve(new BSplineCurve3D([.. poles], [0.0, 1], [n + 1, n + 1], n, false, default)).Value;
    }

    private static Wire WireOf(params Edge[] edges) => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(edges).Value;

    private static Face FaceOf(Wire wire) => global::Kerf.Construction.ShapeFactory.FromWire(wire, planarOnly: true).Value;

    [Theory]
    [InlineData("drop", 0.4)]
    [InlineData("drop", 1.5)]
    [InlineData("leaf", 0.4)]
    [InlineData("leaf", 2)]
    [InlineData("heart", 1)]
    [InlineData("tilted", 0.4)]
    [InlineData("through points", 1)]
    public void AClosedCurvesOneCornerIsRoundedAsTheSameCurveCutInTwoIs(string which, double radius)
    {
        // It was refused: "a 2D fillet rounds a corner between two edges, and this one has only the one"
        var closed = ClosedEdge(which);
        foreach (var edge in new[] { closed, (Edge)closed.Reversed() })
        {
            var whole = WireOf(edge);
            var at = Assert.Single(whole.Vertices()).Point;
            var halves = WireOf(closed.Trim(0, 0.37), closed.Trim(0.37, 1));
            var expected = FaceOf(halves.Fillet2DOrThrow(radius, [halves.Vertices().OrderByDistanceTo(at)[0]]));

            var filleted = whole.Fillet2DOrThrow(radius, whole.Vertices());
            Assert.True(filleted.IsClosed);
            var face = FaceOf(filleted);
            Assert.True(face.IsValid);
            Check.AlmostEqual(expected.Area, face.Area, 6);
            Assert.True(which == "heart" ? face.Area > FaceOf(whole).Area : face.Area < FaceOf(whole).Area);
            // The curve trimmed, still one edge on the same curve, and the arc, tangent to it at both its ends
            Assert.Equal(2, filleted.Edges().Count);
            var arc = Assert.Single(filleted.Edges().Where(GeometryKind.Circle));
            var rest = Assert.Single(filleted.Edges(), e => !e.IsSame(arc));
            Check.AlmostEqual(radius, arc.Radius!.Value, 9);
            Assert.Equal(closed.GeometryKind, rest.GeometryKind);
            foreach (var end in new[] { 0.0, 1 })
            {
                var p = arc.PositionAt(end);
                double near = rest.PositionAt(0).DistanceTo(p) < rest.PositionAt(1).DistanceTo(p) ? 0 : 1;
                Assert.True(rest.PositionAt(near).DistanceTo(p) < 1e-6);
                Assert.True(arc.TangentAt(end).Cross(rest.TangentAt(near)).Magnitude < 1e-5);
            }
            Assert.InRange(LeastRunOn(filleted, radius), 1 - 1e-9, 1 + 1e-9);   // a cosine, which rounding may take past 1

            // As a sketch's face, and through the operation
            var sketch = new Sketch(new[] { (Shape)FaceOf(whole) });
            var operation = Operations.Fillet(sketch, sketch.Vertices(), radius);
            Assert.True(operation.IsSuccess, operation.IsSuccess ? "" : operation.Error!.Message);
            Check.AlmostEqual(expected.Area, operation.Value.Area, 6);
        }
    }

    // How far the fillet's arc runs on from the edges beside it: the least, at its two ends, of the signed dot product of the ways
    // along them. 1 is smooth; -1 is an arc running backwards, a cusp, whose tangent is the edge's as a line all the same
    private static double LeastRunOn(Wire wire, double radius)
    {
        // Each edge's ends, with the way going in from there
        var ends = new List<(Edge Edge, Point3D At, Vector3D In)>();
        foreach (var edge in wire.Edges())
        {
            Assert.True(edge.TryGetCurve(out var curve, out var range));
            ends.Add((edge, curve.Evaluate(range.Minimum), curve.Derivatives(range.Minimum, 1).FirstDerivative.Normalized()));
            ends.Add((edge, curve.Evaluate(range.Maximum), -curve.Derivatives(range.Maximum, 1).FirstDerivative.Normalized()));
        }
        var arc = Assert.Single(wire.Edges(), e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.Radius!.Value - radius) < 1e-9 * radius);
        return ends.Where(e => e.Edge.IsSame(arc)).Min(a =>
        {
            var met = ends.Where(e => !e.Edge.IsSame(arc)).MinBy(e => e.At.DistanceTo(a.At));
            Assert.InRange(met.At.DistanceTo(a.At), 0, 2e-7);
            return -a.In.Dot(met.In);
        });
    }

    // Review 1 of lane ASR: the arc nearest the corner touched both sides and ran backwards along them, two cusps in place of
    // the corner, valid and without a word: areas 33.1455, 33.2397 and 0.77 were given for the first three
    [Theory]
    [InlineData(new[] { 0, 0, -1.08, 1.43, 18.12, 10.40, -9.08, 12.88, 0, 0 }, 0.05)]
    [InlineData(new[] { 0, 0, -1.08, 1.43, 18.12, 10.40, -9.08, 12.88, 0, 0 }, 0.1)]
    [InlineData(new[] { 0, 0, -1.08, 1.43, 18.12, 10.40, -9.08, 12.88, 0, 0 }, 0.2)]
    public void AFilletsArcRunsOnFromBothEdgesOrIsRefused(double[] poles, double radius)
    {
        var closed = BSpline([.. poles.Chunk(2).Select(p => new Point3D(p[0], p[1], 0))]);
        foreach (var wire in new[] { WireOf(closed), WireOf(closed.Trim(0, 0.5), closed.Trim(0.5, 1)) })
        {
            var corner = wire.Vertices().OrderByDistanceTo(new Point3D(0, 0, 0))[0];
            var filleted = wire.Fillet2DOrThrow(radius, [corner]);
            Assert.InRange(LeastRunOn(filleted, radius), 1 - 1e-9, 1 + 1e-9);   // a cosine, which rounding may take past 1
            // The arc in the corner's place: less than half a turn
            var arc = Assert.Single(filleted.Edges().Where(GeometryKind.Circle));
            Check.AlmostEqual(radius switch { 0.05 => 132.858, 0.1 => 123.154, _ => 114.884 }, arc.Length / radius * 180 / Math.PI, 3);
        }
    }

    // The second look at lane ASR: of the arcs that run on, the nearest was taken though it went more than half round (the first
    // two, areas 1,086 and 370, and the third, all but a circle), or though what it cut away reached inside its circle. Judged here
    // from the curve given: how much of it is left at each end, and that none of the rest is inside the circle
    [Theory]
    [InlineData(new[] { 0, 0, 17.14, -2.12, 19.61, -17.10, -17.07, 0.02, 0, 0 }, 18.6, false)]
    [InlineData(new[] { 0, 0, -0.18, -7.3, 19.02, 6.86, -3.75, -11.31, -11.7, -9.78, 0, 0 }, 10.896, false)]
    [InlineData(new[] { 0, 0, -8.59, 14.52, -18.29, 8.66, -12.87, 19.42, -4.12, 16.01, 0, 0 }, 1.85, false)]
    [InlineData(new[] { 0, 0, 8.84, -5.69, -17.17, -11.38, 19.89, -8.47, 7.49, 17.96, 0, 0 }, 4.248594083410411, true)]
    [InlineData(new[] { 0, 0, -4.33, -17.46, 14.04, 11.01, 18.76, 18.25, 0, 0 }, 4.153464219910308, true)]
    [InlineData(new[] { 0, 0, 13.63, -2.36, 9.59, 6.56, -11.13, -19.89, -8.13, 0.44, 14.76, 17.47, 0, 0 }, 3.5697087086016617, true)]
    [InlineData(new[] { 0, 0, -16.99, -10.1, -6.24, -5.75, -14.26, 15.68, 0, 0 }, 3.779342127030921, true)]
    public void AFilletsArcFitsInItsCornerOrIsRefused(double[] poles, double radius, bool builds)
    {
        var closed = BSpline([.. poles.Chunk(2).Select(p => new Point3D(p[0], p[1], 0))]);
        Assert.True(closed.TryGetCurve(out var curve, out _));
        foreach (var wire in new[] { WireOf(closed), WireOf(closed.Trim(0, 0.5), closed.Trim(0.5, 1)) })
        {
            var corner = wire.Vertices().OrderByDistanceTo(new Point3D(0, 0, 0))[0];
            if (!builds)
            {
                var e = Assert.Throws<ModelingException>(() => wire.Fillet2DOrThrow(radius, [corner]));
                output.WriteLine(e.Error.Message);
                Assert.Equal(ModelingDiagnostics.FilletFailed, e.Error.Code);
                Assert.Contains("none found fits in the corner: the nearest would go", e.Error.Message, StringComparison.Ordinal);
                continue;
            }
            var filleted = wire.Fillet2DOrThrow(radius, [corner]);
            Assert.InRange(LeastRunOn(filleted, radius), 1 - 1e-9, 1 + 1e-9);   // a cosine, which rounding may take past 1
            var arc = Assert.Single(filleted.Edges().Where(GeometryKind.Circle));
            output.WriteLine($"{arc.Length / radius * 180 / Math.PI} degrees");
            Assert.InRange(arc.Length / radius, 0, Math.PI);
            Assert.True(arc.TryGetCurve(out var round, out _));
            var centre = ((CircleCurve3D)(round is TrimmedCurve3D t ? t.BasisCurve : round)).Circle.Frame.Origin;
            // What it cuts away: from the corner along the curve to the arc's end nearest each way
            var ends = new[] { 0.0, 1 }.Select(u => arc.PositionAt(u)).ToList();
            double from = Enumerable.Range(0, 100001).Select(i => i / 100000.0).First(u => ends.Any(p => p.DistanceTo(curve.Evaluate(u)) < 1e-2));
            double to = Enumerable.Range(0, 100001).Select(i => 1 - i / 100000.0).First(u => ends.Any(p => p.DistanceTo(curve.Evaluate(u)) < 1e-2));
            output.WriteLine($"cut to {from} and from {to}");
            Assert.True(from < to);
            foreach (double u in Enumerable.Range(0, 5001).Select(i => i / 5000.0).Where(u => u < from || u > to))
                Assert.True(curve.Evaluate(u).DistanceTo(centre) >= radius - 1e-6, $"{u} is inside");
        }
    }

    // One that goes no more than half round with nothing it cuts away inside it stays as it was, though another would cut less away:
    // this cuts off 95% of one half, and an arc that trims 3% of each fits too (a question for the owner, decision 84508)
    [Fact]
    public void ANearestArcThatFitsStaysThoughAnotherCutsLessAway()
    {
        var closed = BSpline(new(0, 0, 0), new(11.52, -1.17, 0), new(-8.02, 16.32, 0), new(3.04, 7.31, 0), new(-3.85, -18.07, 0), new(0, 0, 0));
        var filleted = WireOf(closed.Trim(0, 0.5), closed.Trim(0.5, 1)).Fillet2DOrThrow(1.3439300786334862, WireOf(closed).Vertices());
        Check.AlmostEqual(92.33, filleted.Edges().Where(GeometryKind.Circle)[0].Length / 1.3439300786334862 * 180 / Math.PI, 2);
    }

    // Two arcs that meet in a point and run level at their other ends, as a pointed arch: a radius of half its width is half a turn
    [Theory]
    [InlineData(9.999)]
    [InlineData(10)]
    public void AnArcOfHalfATurnFitsBetweenParallelSides(double radius)
    {
        var (a, b, top) = (new Point3D(-10, 0, 0), new Point3D(10, 0, 0), new Point3D(0, Math.Sqrt(300), 0));
        Edge Side(Point3D from, double centre, Point3D to) =>
            new ThreePointArc(from, new Point3D(centre + (from.X - centre) * Math.Cos(Math.PI / 6), 10, 0), to).Edges()[0];
        var arch = WireOf(Side(a, 10, top), Side(b, -10, top), global::Kerf.Construction.ShapeFactory.Line(a, b).Value);
        var filleted = arch.Fillet2DOrThrow(radius, [arch.Vertices().OrderByDistanceTo(top)[0]]);
        var arc = Assert.Single(filleted.Edges(), e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.Radius!.Value - radius) < 1e-9);
        Assert.InRange(arc.Length / radius, Math.PI - 0.05, Math.PI + 1e-9);
    }

    // Review 1 of lane ASR: these threw a fault as an exception, not a refusal: a radius that uses half the curve up, a corner a
    // ten-thousandth of a degree from straight, and a needle
    [Theory]
    [InlineData(new[] { 0, 0, -8.59, 14.52, -18.29, 8.66, -12.87, 19.42, -4.12, 16.01, 0, 0 }, 1.85)]
    [InlineData(new[] { 0, 0, 10, 8.726646259973862e-06, 14, 16, -14, 16, -10, 8.726646259973862e-06, 0, 0 }, 0.01)]
    [InlineData(new[] { 0, 0, 20, 0.0017, 20, -0.0017, 0, 0 }, 1e-5)]
    public void ARadiusTheHalvesDontComeBackFromIsAResultNotAFault(double[] poles, double radius)
    {
        var closed = BSpline([.. poles.Chunk(2).Select(p => new Point3D(p[0], p[1], 0))]);
        foreach (var wire in new[] { WireOf(closed), WireOf(closed.Trim(0, 0.5), closed.Trim(0.5, 1)) })
        {
            var curve = new Curve(new[] { (Shape)wire });
            var made = Operations.Fillet(curve, curve.Vertices().OrderByDistanceTo(new Point3D(0, 0, 0)).Take(1), radius);
            output.WriteLine(made.IsSuccess ? $"built, length {made.Value.Length}" : made.Error!.Message);
            if (made.IsSuccess)
                Assert.InRange(LeastRunOn(WireOf([.. made.Value.Edges()]), radius), 1 - 1e-6, 1);
            else
                Assert.Equal(ModelingDiagnostics.FilletFailed, made.Error!.Code);
        }
    }

    [Fact]
    public void AHoleOfOneClosedCurveHasItsCornerRoundedAndThePlatesOwnCornersToo()
    {
        var hole = ClosedEdge("drop");
        var plate = FaceOf(WireOf([.. new Rectangle(80, 60).Edges()]));
        var holed = (Sketch)(new Sketch(new[] { (Shape)plate }) - new Sketch(new[] { (Shape)FaceOf(WireOf(hole)) }));
        Assert.Equal(5, holed.Vertices().Count);
        var filleted = Operations.Fillet(holed, holed.Vertices(), 0.4).Value;
        var alone = FaceOf(WireOf(hole).Fillet2DOrThrow(0.4, WireOf(hole).Vertices()));
        Check.AlmostEqual(80 * 60 - 4 * 0.16 * (1 - Math.PI / 4) - alone.Area, filleted.Area, 6);
        Assert.Equal(5, filleted.Edges().Where(GeometryKind.Circle).Count());
    }

    [Theory]
    [InlineData(20)]
    [InlineData(1e-12)]
    public void ARadiusTheClosedCurvesCornerCantTakeIsRefusedAndSaysWhatWasTried(double radius)
    {
        var whole = WireOf(ClosedEdge("drop"));
        var e = Assert.Throws<ModelingException>(() => whole.Fillet2DOrThrow(radius, whole.Vertices()));
        output.WriteLine(e.Error.Message);
        Assert.Equal(ModelingDiagnostics.FilletFailed, e.Error.Code);
        Assert.EndsWith("The outline is one closed edge, rounded as two edges that meet at the middle of its length.", e.Error.Message);
    }

    [Fact]
    public void WhatTheClosedCurveBecameCanBeAskedOfTheFillet()
    {
        var curve = new Curve(new[] { (Shape)WireOf(ClosedEdge("drop")) });
        var filleted = Operations.Fillet(curve, curve.Vertices(), 0.4).Value;
        var arc = Assert.Single(filleted.Edges().Where(GeometryKind.Circle));
        Assert.Equal(2, filleted.Edges().Count);
        var history = filleted.History!;
        Assert.True(Assert.Single(history.Modified(curve.Edges()[0])).IsSame(filleted.Edges().Single(e => !e.IsSame(arc))));
        Assert.True(history.IsRemoved(curve.Vertices()[0]));   // as a corner between two edges is
    }

    [Fact]
    public void ARadiusTooSmallSaysWhatWasShownToBuild()
    {
        // It failed with construction.wire-not-connected, "wire failed: An edge isn't connected to the rest of the wire",
        // blaming the wire. On a square's corner 1e-6 doesn't build and 2e-6 does
        var square = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], close: true).SingleWire();
        var corner = square.Vertices().OrderByDistanceTo(new Point3D(10, 0, 0))[0];
        // (at 1e-12 it said 4.71E-12, the length of the three-quarter arc, which turns back along both edges)
        var e = Assert.Throws<ModelingException>(() => square.Fillet2DOrThrow(1e-12, [corner]));
        Assert.Equal(ModelingDiagnostics.FilletFailed, e.Error.Code);
        Assert.Equal("The corner at (10, 0, 0) can't be filleted with a radius of 1E-12: its arc would be 1.57E-12 long, shorter than the tolerance of "
                     + "1E-06. The radius is too small for this corner: a radius of 2E-06 was shown to build there.", e.Error.Message);
        e = Assert.Throws<ModelingException>(() => square.Fillet2DOrThrow(1e-6, [corner]));
        Assert.Equal("The corner at (10, 0, 0) can't be filleted with a radius of 1E-06: its ends fall within the tolerance of 1E-06 of another vertex, "
                     + "so its pieces don't join. The radius is too small for this corner: a radius of 2E-06 was shown to build there.", e.Error.Message);
        Assert.Equal(5, square.Fillet2DOrThrow(2e-6, [corner]).Edges().Count);

        // Where the first radius tried, the tolerance itself, builds, it is named as it is (round 2 printed it as 0)
        var right = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(0, 10, 0)], close: true).SingleWire();
        var tip = right.Vertices().OrderByDistanceTo(new Point3D(0, 0, 0))[0];
        foreach (var radius in new[] { 1e-9, 3e-7 })
        {
            var small = Assert.Throws<ModelingException>(() => right.Fillet2DOrThrow(radius, [tip]));
            Assert.EndsWith("The radius is too small for this corner: a radius of 1E-06 was shown to build there.", small.Error.Message);
        }
        Assert.Equal(4, right.Fillet2DOrThrow(1e-6, [tip]).Edges().Count);

        // At 15 degrees 5e-6 builds too; it was refused, and 1e-5 named, while the arc was picked by nearness alone
        var t = 15 * Math.PI / 180;
        var wedge = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10 * Math.Cos(t), 10 * Math.Sin(t), 0)], close: true).SingleWire();
        var sharp = wedge.Vertices().OrderByDistanceTo(new Point3D(0, 0, 0))[0];
        var narrow = Assert.Throws<ModelingException>(() => wedge.Fillet2DOrThrow(1e-7, [sharp]));
        Assert.EndsWith("The radius is too small for this corner: a radius of 1E-06 was shown to build there.", narrow.Error.Message);
        foreach (double radius in new[] { 1e-6, 5e-6, 1e-5 })
        {
            var built = wedge.Fillet2DOrThrow(radius, [sharp]);
            Assert.Equal(4, built.Edges().Count);
            Assert.InRange(LeastRunOn(built, radius), 1 - 1e-6, 1);
        }
    }

    [Fact]
    public void AFilletThatAllButUsesAnEdgeUpSaysSoAndNamesTheEdge()
    {
        // Round 4: none of these is a radius too small. 9.9999995 at a 10 square's corner built, leaving two edges 5e-7 long
        // under the layer's 1e-6; the others said "so small", or that the closed wire would be left open
        var square = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], close: true).SingleWire();
        var corner = square.Vertices().OrderByDistanceTo(new Point3D(10, 0, 0))[0];
        var e = Assert.Throws<ModelingException>(() => square.Fillet2DOrThrow(9.9999995, [corner]));
        Assert.Equal(ModelingDiagnostics.FilletFailed, e.Error.Code);
        Assert.Equal("The corner at (10, 0, 0) can't be filleted with a radius of 9.9999995: it would leave only 5E-07 of the edge from (0, 0, 0) to (10, 0, 0), "
                     + "shorter than the tolerance of 1E-06, as the radius all but uses that edge up. A radius that uses the edge up exactly, or leaves more of it, "
                     + "may build.", e.Error.Message);
        Assert.Equal(3, square.Fillet2DOrThrow(10, [corner]).Edges().Count);

        var open = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0)]).SingleWire();
        e = Assert.Throws<ModelingException>(() => open.Fillet2DOrThrow(9.9999995, [open.Vertices().OrderByDistanceTo(new Point3D(10, 0, 0))[0]]));
        Assert.Contains("it would leave only 5E-07 of the edge from (0, 0, 0) to (10, 0, 0)", e.Error.Message);

        var rectangle = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 2, 0), new Point3D(0, 2, 0)], close: true).SingleWire();
        e = Assert.Throws<ModelingException>(() => rectangle.Fillet2DOrThrow(0.9999999, rectangle.Vertices().Where(v => v.X > 5)));
        Assert.Equal("The corner at (10, 2, 0) can't be filleted with a radius of 0.9999999: an end of its arc falls 2E-07 short of the vertex at (10, 1, 0), "
                     + "within the tolerance of 1E-06, so the edge from (10, 1, 0) to (10, 2, 0) is all but used up and the pieces don't join. A radius that "
                     + "uses the edge up exactly, or leaves more of it, may build.", e.Error.Message);

        // At every corner of a 10 square, 5 meets the next fillet at each side's middle and builds; a ten-millionth either side doesn't
        var centred = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / 2.0, 0))], closed: true).Value;
        Assert.Equal(4, centred.Fillet2DOrThrow(5, centred.Vertices()).Edges().Count);
        e = Assert.Throws<ModelingException>(() => centred.Fillet2DOrThrow(4.9999999, centred.Vertices()));
        Assert.Equal(ModelingDiagnostics.FilletFailed, e.Error.Code);
        Assert.Contains("is all but used up and the pieces don't join", e.Error.Message);
        Assert.DoesNotContain("too small", e.Error.Message);
        // and past it, said as past it (round 5)
        e = Assert.Throws<ModelingException>(() => centred.Fillet2DOrThrow(5.0000001, centred.Vertices()));
        Assert.Contains("past the far end of the edge from", e.Error.Message);
        Assert.DoesNotContain("all but", e.Error.Message);
    }

    [Fact]
    public void EverySmallRadiusBuildsOrNamesOneThatDoes()
    {
        // Kernel decision 2884, round 3: from 1e-12 to 1e-4 at corners from 2 to 178 degrees and a reflex one, a wire fillet
        // either builds, its arc at least the tolerance long, or fails naming a radius that then builds, or saying that
        // no larger radius tried built
        var wrong = new List<string>();
        var table = new System.Text.StringBuilder("| angle | built from | refused, naming a radius | refused, naming none |\n|---|---|---|---|\n");
        var corners = new List<(string Angle, Wire Wire)>();
        foreach (var deg in new[] { 2.0, 5, 15, 30, 45, 60, 90, 135, 170, 178 })
        {
            var t = deg * Math.PI / 180;
            corners.Add((deg.ToString(System.Globalization.CultureInfo.InvariantCulture),
                         new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10 * Math.Cos(t), 10 * Math.Sin(t), 0)], close: true).SingleWire()));
        }
        corners.Add(("233 (reflex)", new Polyline([new Point3D(0, 0, 0), new Point3D(10, -5, 0), new Point3D(10, 10, 0), new Point3D(-10, 10, 0), new Point3D(-10, -5, 0)], close: true).SingleWire()));
        var named = new System.Text.RegularExpressions.Regex(@"The radius is too small for this corner: a radius of ([0-9.E+-]+) was shown to build there\.$");
        foreach (var (angle, wire) in corners)
        {
            var tip = wire.Vertices().OrderByDistanceTo(new Point3D(0, 0, 0))[0];
            double? builtFrom = null;
            int naming = 0, none = 0;
            foreach (var radius in new[] { 1e-12, 1e-11, 1e-10, 1e-9, 1e-8, 1e-7, 3e-7, 1e-6, 3e-6, 1e-5, 3e-5, 1e-4 })
            {
                try
                {
                    var made = wire.Fillet2DOrThrow(radius, [tip]);
                    if (!made.IsValid || made.Edges().Any(e => e.Length < Constants.Tolerance))
                        wrong.Add($"{angle} {radius}: built wrong");
                    builtFrom ??= radius;
                }
                catch (ModelingException e)
                {
                    if (named.Match(e.Error.Message) is { Success: true } m)
                    {
                        naming++;
                        var shown = double.Parse(m.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
                        try
                        {
                            wire.Fillet2DOrThrow(shown, [tip]);
                        }
                        catch (ModelingException again)
                        {
                            wrong.Add($"{angle} {radius}: named {shown}, which fails: {again.Error.Message}");
                        }
                    }
                    else if (e.Error.Message.EndsWith("no larger radius tried built there.", StringComparison.Ordinal))
                        none++;
                    else
                        wrong.Add($"{angle} {radius}: {e.Error.Message}");
                }
            }
            table.Append(System.Globalization.CultureInfo.InvariantCulture, $"| {angle} | {builtFrom?.ToString("G3", System.Globalization.CultureInfo.InvariantCulture) ?? "none"} | {naming} | {none} |\n");
        }
        output.WriteLine(table.ToString());
        foreach (var w in wrong)
            output.WriteLine(w);
        if (Environment.GetEnvironmentVariable("KERF_SWEEP_TABLE") is { Length: > 0 } path)
            File.WriteAllText(path + ".modeling.md", table + "\n" + string.Join("\n", wrong));
        Assert.Empty(wrong);
    }

    [Fact]
    public void ARadiusPastAnEdgesEndSaysItOverrunsTheEdge()
    {
        // Round 5: 10.0000001 at a 10 square's corner was said to fall "1E-07 from the vertex … all but used up"; all four
        // corners at 5.0000005 reach the message of a closed wire left open, which round 4 thought unreached
        var square = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], close: true).SingleWire();
        var corner = square.Vertices().OrderByDistanceTo(new Point3D(10, 0, 0))[0];
        var e = Assert.Throws<ModelingException>(() => square.Fillet2DOrThrow(10.0000001, [corner]));
        Assert.Equal(ModelingDiagnostics.FilletFailed, e.Error.Code);
        Assert.Contains("its arc would end 1", e.Error.Message);
        Assert.Contains("past the far end of the edge from", e.Error.Message);
        Assert.DoesNotContain("all but", e.Error.Message);

        var all = Assert.Throws<ModelingException>(() => square.Fillet2DOrThrow(5.0000005, square.Vertices()));
        Assert.Contains("past the far end of the edge from", all.Error.Message);
        Assert.Contains("and the closed wire would be left open", all.Error.Message);
        Assert.DoesNotContain("too small", all.Error.Message);
    }

    [Fact]
    public void ARadiusThatAllButUsesAnEdgeUpBuildsRightOrSaysSoInPlainWords()
    {
        // Round 4: radii a hundred-millionth, a ten-millionth and a millionth short of using an edge up, and exactly, at one
        // corner and at all, of closed and open wires and a rectangle with a short side: each builds with every edge at least
        // the tolerance and a valid wire, or fails never calling the radius too small unless it names one that builds
        var square = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], close: true).SingleWire();
        var open = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)]).SingleWire();
        var rectangle = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 2, 0), new Point3D(0, 2, 0)], close: true).SingleWire();
        Vertex At(Wire w, double x, double y) => w.Vertices().OrderByDistanceTo(new Point3D(x, y, 0))[0];
        var cases = new (string Name, Wire Wire, Vertex[] Corners, double Uses)[]
        {
            ("closed square, one corner", square, [At(square, 10, 0)], 10),
            ("closed square, all corners", square, [.. square.Vertices()], 5),
            ("open square, one corner", open, [At(open, 10, 0)], 10),
            ("open square, both corners", open, [At(open, 10, 0), At(open, 10, 10)], 5),
            ("rectangle, a short side's corners", rectangle, [At(rectangle, 10, 0), At(rectangle, 10, 2)], 1),
            ("rectangle, all corners", rectangle, [.. rectangle.Vertices()], 1),
            ("rectangle, one corner, its short side", rectangle, [At(rectangle, 10, 0)], 2),
        };
        var named = new System.Text.RegularExpressions.Regex(@"a radius of ([0-9.E+-]+) was shown to build there\.$");
        var wrong = new List<string>();
        var table = new System.Text.StringBuilder("| case | 1 − 1e-8 | 1 − 1e-7 | 1 − 1e-6 | exactly | 1 + 1e-8 | 1 + 1e-7 |\n|---|---|---|---|---|---|---|\n");
        foreach (var (name, wire, corners, uses) in cases)
        {
            var row = new List<string>();
            foreach (var radius in new[] { uses * (1 - 1e-8), uses * (1 - 1e-7), uses * (1 - 1e-6), uses, uses * (1 + 1e-8), uses * (1 + 1e-7) })
            {
                try
                {
                    var made = wire.Fillet2DOrThrow(radius, corners);
                    if (!made.IsValid || made.Edges().Any(e => e.Length < Constants.Tolerance))
                        wrong.Add($"{name} {radius}: built wrong");
                    row.Add("builds");
                }
                catch (ModelingException e)
                {
                    var message = e.Error.Message;
                    row.Add(message.Contains("all but use", StringComparison.Ordinal) ? "all but used up"
                            : message.Contains("too small", StringComparison.Ordinal) ? "too small"
                            : message.Contains("too large", StringComparison.Ordinal) ? "too large" : "other");
                    if (message.Contains("too small", StringComparison.Ordinal))
                    {
                        if (named.Match(message) is not { Success: true } m)
                            wrong.Add($"{name} {radius}: too small, naming nothing: {message}");
                        else
                            try { wire.Fillet2DOrThrow(double.Parse(m.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture), corners); }
                            catch (ModelingException again) { wrong.Add($"{name} {radius}: named {m.Groups[1].Value}, which fails: {again.Error.Message}"); }
                    }
                    if (radius > uses && message.Contains("all but", StringComparison.Ordinal))
                        wrong.Add($"{name} {radius}: past the edge, said to all but use it up: {message}");
                    if (message.Contains("past the far end", StringComparison.Ordinal))
                        row[^1] = "overruns";
                    if (row[^1] == "other")
                        output.WriteLine($"{name} {radius}: {message}");
                }
            }
            table.Append($"| {name} | {string.Join(" | ", row)} |\n");
        }
        output.WriteLine(table.ToString());
        foreach (var w in wrong)
            output.WriteLine(w);
        if (Environment.GetEnvironmentVariable("KERF_SWEEP_TABLE") is { Length: > 0 } path)
            File.WriteAllText(path + ".modeling-near.md", table + "\n" + string.Join("\n", wrong));
        Assert.Empty(wrong);
    }

    [Fact]
    public void AFaultInAKernelStepReachesAResultCallerWithItsDetails()
    {
        // Kernel decision 2884, round 8: a fault (a bug in the port) in a kernel step of the wire fillet is said to be one,
        // and its own diagnostic follows the plain one in what a Result caller (Operations.Fillet, Swarf) gets; an OCCT
        // failure is said plainly, without its words, and nothing more
        var fault = Diagnostic.Error(new DiagnosticCode("kerf.engine-fault"), "System.NullReferenceException: Object reference not set to an instance of an object.");
        var faulted = WireFillet.KernelStepFailed("The corner at (10, 0, 0) can't be filleted with a radius of 1", Failures.Failed([fault]));
        var result = Failures.Try<int>(() => throw faulted);
        Assert.True(result.IsFailure);
        Assert.Equal(ModelingDiagnostics.FilletFailed, result.Error!.Code);
        Assert.Equal("The corner at (10, 0, 0) can't be filleted with a radius of 1: a step of the fillet failed through a fault in the kernel (a bug); its "
                     + "details follow.", result.Error.Message);
        Assert.Contains(result.Diagnostics, d => d.Code == fault.Code && d.Message == fault.Message);

        var notDone = Diagnostic.Error(new DiagnosticCode("engine.not-done"), "split failed: the algorithm couldn't complete: command not done");
        var plain = Failures.Try<int>(() => throw WireFillet.KernelStepFailed("The corner at (10, 0, 0) can't be filleted with a radius of 1",
                                                                              Failures.Failed([notDone])));
        Assert.Equal("The corner at (10, 0, 0) can't be filleted with a radius of 1: the kernel failed in a step of the fillet without saying why.",
                     plain.Error!.Message);
        Assert.DoesNotContain(plain.Diagnostics, d => d.Message.Contains("not done", StringComparison.Ordinal));
    }

    [Fact]
    public void AFaultMetTryingALargerRadiusFollowsTheAskedRadiussOwnFailure()
    {
        // Kernel decision 2884, round 9: the asked radius's own failure first, then the notice of what was being tried and
        // where, then the fault's own entries
        var fault = Diagnostic.Error(new DiagnosticCode("kerf.engine-fault"), "System.NullReferenceException: a bug planted by the test");
        var failed = WireFillet.Composed("The corner at (10, 0, 0) can't be filleted with a radius of 1E-06: its ends fall within the tolerance of 1E-06 "
                                         + "of another vertex, so its pieces don't join.", "trying a larger radius (2E-06)", "(10, 0, 0)", [fault], null);
        var result = Failures.Try<int>(() => throw failed);
        Assert.Equal(3, result.Diagnostics.Length);
        Assert.Equal(ModelingDiagnostics.FilletFailed, result.Diagnostics[0].Code);
        Assert.StartsWith("The corner at (10, 0, 0) can't be filleted with a radius of 1E-06: its ends", result.Diagnostics[0].Message);
        Assert.Equal("While trying a larger radius (2E-06) at the corner at (10, 0, 0), the kernel met a fault (a bug); its details follow.",
                     result.Diagnostics[1].Message);
        Assert.Equal(fault.Message, result.Diagnostics[2].Message);
        // The notice has its own code, so a caller counting faults counts this one once (round 10)
        Assert.Equal(ModelingDiagnostics.FilletInterrupted, result.Diagnostics[1].Code);
        Assert.Single(result.Diagnostics, d => d.Code.Value == "kerf.engine-fault");
        // A bug the kernel met and said (kerf.engine-fault) is the fillet's fault to report; a bare exception of a bug's kind,
        // which the layer no longer turns into a failure since unit ERR (decision 3034), goes on as it was thrown, loud
        Assert.True(WireFillet.IsPortBug(failed));
        Assert.False(WireFillet.IsPortBug(new NullReferenceException()));
        Assert.False(WireFillet.IsPortBug(new ArgumentOutOfRangeException("index")));
        Assert.False(WireFillet.IsOcctFailure(new NullReferenceException()));
        Assert.Equal("kerf.engine-fault", Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(new ArgumentOutOfRangeException("index")).Code.Value);
    }
}
