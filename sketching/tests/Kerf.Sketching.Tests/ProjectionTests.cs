using Kerf.Modeling;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Points and edges projected from a solid onto a sketch's plane, as fixed reference geometry (unit 19D3): "sketch on
/// this face, lined up with that edge".
/// </summary>
public class ProjectionTests
{
    /// <summary>A 40 × 30 × 10 plate from the origin, with a hole of radius 4 through it at (20, 15).</summary>
    internal static Shape Plate() =>
        global::Kerf.Booleans.BooleanOperations.Cut([global::Kerf.Construction.Primitives.Box(40, 30, 10).Value.Shape], [global::Kerf.Construction.Primitives.Cylinder(4, 10, Frame3D.XY.WithOrigin(new Point3D(20, 15, 0))).Value.Shape]).Value.Shape;

    /// <summary>The plate's face whose normal is <paramref name="normal"/>.</summary>
    internal static Face FaceTowards(Shape solid, Vector3D normal) =>
        solid.Faces().Single(f => f.TryGetPlane(out _) && Frame3D.Of(f).ZDirection.Dot(normal.ToDirection()) > 0.999);

    // The plate's circular edge at height z
    private static Edge Rim(Shape solid, double z) =>
        solid.Edges().Single(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.ArcCenter!.Value.Z - z) < 1e-9);

    // The plate's straight edge from a to b (either way)
    private static Edge StraightEdge(Shape solid, Point3D a, Point3D b) =>
        solid.Edges().Single(e => e.GeometryKind == GeometryKind.Line
                                  && ((Close(e.StartPoint(), a) && Close(e.EndPoint(), b)) || (Close(e.StartPoint(), b) && Close(e.EndPoint(), a))));

    private static bool Close(Point3D p, Point3D q) => (p - q).Magnitude < 1e-9;

    // ---- What is projected ----

    [Fact]
    public void A_holes_circle_from_below_projects_onto_the_top_face_as_a_fixed_circle()
    {
        var plate = Plate();
        var top = FaceTowards(plate, new Vector3D(0, 0, 1));
        var sketch = ConstrainedSketch.OnFace(top).Project("hole", Rim(plate, 0));

        // The top face's plane: at its center of mass, (20, 15, 10), its normal +z
        Assert.Equal(10, sketch.Frame.Origin.Z, 12);
        Assert.Equal(1, sketch.Frame.ZDirection.Z, 12);
        var hole = Assert.IsType<SketchCircle>(sketch.Entity("hole"));
        Assert.True(hole.IsReference);
        Assert.Equal(4, hole.Radius);
        var center = sketch.Frame.FromLocalCoordinates(new Point3D(hole.Center.X, hole.Center.Y, 0));
        Assert.True(Close(center, new Point3D(20, 15, 10)), $"the center is at {center}");

        // On a plane whose numbers are exact, so is the projection
        var exact = new ConstrainedSketch(Frame3D.XY.Offset(10)).Project("hole", Rim(plate, 0));
        var circle = (SketchCircle)exact.Entity("hole");
        Assert.Equal((20.0, 15.0, 4.0), (circle.Center.X, circle.Center.Y, circle.Radius));

        // Nothing to solve: it is fixed, no freedoms, and it stays to the bit
        var solution = Solved(exact);
        Assert.Equal(0, solution.DegreesOfFreedom);
        Assert.Same(circle, solution.Entity("hole"));
        Assert.Empty(solution.Edges());
        Assert.Single(solution.Edges(includeReferences: true));
    }

    [Fact]
    public void A_straight_edge_projects_as_a_line_from_its_start_to_its_end_and_a_vertex_as_a_point()
    {
        var plate = Plate();
        var front = StraightEdge(plate, new Point3D(0, 0, 0), new Point3D(40, 0, 0));
        var sketch = new ConstrainedSketch(Frame3D.XY.Offset(10))
            .Project("front", front)
            .Project("corner", plate.Vertices().Single(v => Close(v.Point, new Point3D(40, 30, 0))))
            .Project("p", new Point3D(1.5, -2.25, 99));
        var line = Assert.IsType<SketchLine>(sketch.Entity("front"));
        var ends = new[] { line.Start, line.End }.OrderBy(p => p.X).ToArray();
        Assert.Equal([new Point2D(0, 0), new Point2D(40, 0)], ends);
        Assert.Equal(new Point2D(40, 30), ((SketchPoint)sketch.Entity("corner")).Position);
        Assert.Equal(new Point2D(1.5, -2.25), ((SketchPoint)sketch.Entity("p")).Position);
        Assert.True(sketch.Entities.All(e => e.IsReference));

        // An arc from a face whose normal is opposite the sketch's still runs counter-clockwise, seen from the sketch
        var quarter = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY.WithOrigin(new Point3D(1, 2, -3)), 5), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        var arc = (SketchArc)new ConstrainedSketch(Frame3D.XY).Project("a", quarter).Entity("a");
        Assert.Equal(90, arc.SweepAngle.Degrees, 12);
        var flipped = (SketchArc)new ConstrainedSketch(Frame3D.Bottom).Project("a", quarter).Entity("a");
        Assert.Equal(90, flipped.SweepAngle.Degrees, 12);
        Assert.Equal(new Point2D(1, -2), flipped.Center);
    }

    // ---- Constraints refer to it ----

    [Fact]
    public void A_line_coincident_with_a_projected_vertex_starts_there_and_the_vertex_stays()
    {
        var plate = Plate();
        var sketch = new ConstrainedSketch(Frame3D.XY.Offset(10))
            .Project("corner", plate.Vertices().Single(v => Close(v.Point, new Point3D(40, 30, 10))))
            .Line("l", new(38.5, 31), new(29, 33))
            .Coincident("c", "l.start", "corner")
            .Horizontal("h", "l").Length("len", "l", 12);
        var solution = Solved(sketch);
        At(solution, "l.start", 40, 30, 1e-12);
        At(solution, "l.end", 28, 30, 1e-12);
        Assert.Equal(new Point2D(40, 30), solution.Position("corner"));
        Assert.Equal(0, solution.DegreesOfFreedom);
        Assert.Empty(solution.Diagnostics);
    }

    [Fact]
    public void A_distance_from_a_projected_edge_holds_and_the_edge_stays()
    {
        var plate = Plate();
        var front = StraightEdge(plate, new Point3D(0, 0, 10), new Point3D(40, 0, 10));
        var left = StraightEdge(plate, new Point3D(0, 0, 10), new Point3D(0, 30, 10));
        var sketch = new ConstrainedSketch(Frame3D.XY.Offset(10)).Project("front", front).Project("left", left)
            .Point("p", new(7, 4))
            .Distance("dy", "p", "front", 6).Distance("dx", "p", "left", 9);
        var solution = Solved(sketch);
        At(solution, "p", 9, 6, 1e-12);
        Assert.Same(sketch.Entity("front"), solution.Entity("front"));
        Assert.Equal(0, solution.DegreesOfFreedom);
    }

    [Fact]
    public void A_circle_tangent_to_two_projected_edges_sits_in_their_corner()
    {
        // A circle of radius 5 in the corner of the plate's top face, tangent to its front and left edges
        var plate = Plate();
        var sketch = new ConstrainedSketch(Frame3D.XY.Offset(10))
            .Project("front", StraightEdge(plate, new Point3D(0, 0, 10), new Point3D(40, 0, 10)))
            .Project("left", StraightEdge(plate, new Point3D(0, 0, 10), new Point3D(0, 30, 10)))
            .Circle("c", new(6, 4), 3)
            .Tangent("t1", "front", "c").Tangent("t2", "left", "c").Radius("r", "c", 5);
        var solution = Solved(sketch);
        At(solution, "c.center", 5, 5, 1e-12);
        Assert.Equal(0, solution.DegreesOfFreedom);
    }

    // ---- What degenerates, and what can't be projected ----

    [Fact]
    public void An_edge_seen_end_on_is_a_point_and_the_solve_says_so()
    {
        var plate = Plate();
        var upright = StraightEdge(plate, new Point3D(40, 30, 0), new Point3D(40, 30, 10));
        var sketch = new ConstrainedSketch(Frame3D.XY).Project("post", upright)
            .Line("l", new(41, 29), new(50, 29)).Coincident("c", "l.start", "post");
        var point = Assert.IsType<SketchPoint>(sketch.Entity("post"));
        Assert.Equal(new Point2D(40, 30), point.Position);
        Assert.True(point.IsReference);

        var result = sketch.Solve();
        Assert.True(result.IsSuccess);
        var warning = Assert.Single(result.Value.Diagnostics, i => i.Code == SketchingDiagnostics.ProjectionDegenerate);
        Assert.Equal(["post"], warning.Ids.ToArray());
        Assert.Equal("Projected geometry degenerated: 'post', a straight edge seen end-on, is a point.", warning.Message);
        Assert.Contains(result.Diagnostics, d => d.Code == SketchingDiagnostics.ProjectionDegenerate && d.Severity == Severity.Warning);
        At(result.Value, "l.start", 40, 30, 1e-12);

        // Referred to as a line, it is refused: it is a point
        KerfAssert.Throws<ArgumentException>(() => sketch.Horizontal("h", "post"));
    }

    [Fact]
    public void A_circle_seen_edge_on_is_the_line_it_covers()
    {
        var plate = Plate();

        // From the front (XZ, normal -y): the hole's bottom rim is the line from x = 16 to x = 24 at z = 0
        var sketch = new ConstrainedSketch(Frame3D.XZ).Project("rim", Rim(plate, 0));
        var line = Assert.IsType<SketchLine>(sketch.Entity("rim"));
        Assert.Equal((16.0, 24.0), (Math.Min(line.Start.X, line.End.X), Math.Max(line.Start.X, line.End.X)));
        Assert.Equal((0.0, 0.0), (line.Start.Y, line.End.Y));
        var warning = Assert.Single(Solved(sketch).Diagnostics);
        Assert.Equal(SketchingDiagnostics.ProjectionDegenerate, warning.Code);
        Assert.Contains("'rim', a circle seen edge-on, is the line it covers", warning.Message);

        // A half circle on the far side covers the whole width; a quarter from its start only half
        var half = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY.WithOrigin(new Point3D(20, 15, 0)), 4), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        var cover = (SketchLine)new ConstrainedSketch(Frame3D.XZ).Project("h", half).Entity("h");
        Assert.Equal((16.0, 24.0), (Math.Min(cover.Start.X, cover.End.X), Math.Max(cover.Start.X, cover.End.X)), new Tolerance());
        var quarter = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY.WithOrigin(new Point3D(20, 15, 0)), 4), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        var part = (SketchLine)new ConstrainedSketch(Frame3D.XZ).Project("q", quarter).Entity("q");
        Assert.Equal((20.0, 24.0), (Math.Min(part.Start.X, part.End.X), Math.Max(part.Start.X, part.End.X)), new Tolerance());
    }

    private sealed class Tolerance : IEqualityComparer<(double, double)>
    {
        public bool Equals((double, double) a, (double, double) b) => Math.Abs(a.Item1 - b.Item1) < 1e-12 && Math.Abs(a.Item2 - b.Item2) < 1e-12;

        public int GetHashCode((double, double) obj) => 0;
    }

    [Fact]
    public void A_spline_is_refused_loudly_and_a_circle_tilted_by_less_than_the_tolerance_is_a_circle()
    {
        var spline = new Spline([new Point3D(0, 0, 0), new Point3D(5, 3, 0), new Point3D(10, 0, 0)]).Edge;
        var e = KerfAssert.Throws<ArgumentException>(() => new ConstrainedSketch(Frame3D.XY).Project("s", spline));
        Assert.StartsWith("'s' can't be projected: the edge is a B-spline, which Kerf.Sketching can't hold yet", e.Message);

        // A circle tilted by less than the tolerance allows is a circle
        double tiny = 1e-5;   // r·(1 − cos θ) ≈ 5·θ²/2 ≈ 2.5e-10 mm
        var almost = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, -tiny, 1)), 5)).Value;
        Assert.IsType<SketchCircle>(new ConstrainedSketch(Frame3D.XY).Project("a", almost).Entity("a"));
    }

    // ---- At an angle: ellipses (19D1's, met in the merge; decision 2627) ----

    // A plane through (1, 2, 3) whose x axis is the world's and whose normal is tilted from z by 'degrees' about x
    private static Frame3D Tilted(double degrees, double flip = 1)
    {
        double t = degrees * Math.PI / 180;
        return Frame3D.At(new Point3D(1, 2, 3), new Vector3D(1, 0, 0), new Vector3D(0, -Math.Sin(t) * flip, Math.Cos(t) * flip));
    }

    // Every point of the edge, projected onto the sketch's plane, on the sketch's ellipse: X²/a² + Y²/b² = 1 along its axes
    private static void OnProjection(ConstrainedSketch sketch, string id, Edge edge, double tolerance)
    {
        var e = sketch.Entity(id);
        var (c, m, b) = e switch
        {
            SketchEllipse el => (el.Center, el.MajorAxisEnd, el.MinorRadius),
            SketchEllipseArc ea => (ea.Center, ea.MajorAxisEnd, ea.MinorRadius),
            _ => throw new InvalidOperationException(id + " isn't elliptical"),
        };
        double mx = m.X - c.X, my = m.Y - c.Y, a = Math.Sqrt(mx * mx + my * my);
        var curve = edge.ToCurve();
        for (int i = 0; i <= 64; i++)
        {
            var q = sketch.Frame.ToLocalCoordinates(curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * i / 64));
            double dx = q.X - c.X, dy = q.Y - c.Y;
            double x = (dx * mx + dy * my) / a, y = (mx * dy - my * dx) / a;
            Near(1, x * x / (a * a) + y * y / (b * b), tolerance);
        }
    }

    [Fact]
    public void A_circle_of_radius_5_tilted_60_degrees_projects_to_an_ellipse_of_semi_axes_5_and_2_5()
    {
        // The circle's plane meets the sketch's along x, so its diameter along x keeps its length, 5 each side; across, it is
        // foreshortened by cos 60° to 2.5. Its face is π·5·2.5 = 39.270 mm²
        var circle = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Tilted(60), 5)).Value;
        var sketch = new ConstrainedSketch(Frame3D.XY).Project("t", circle);
        var ellipse = Assert.IsType<SketchEllipse>(sketch.Entity("t"));
        Assert.True(ellipse.IsReference);
        Assert.Equal(new Point2D(1, 2), ellipse.Center);
        At(Solved(sketch), "t.major", 6, 2, 1e-12);
        Near(5, ellipse.MajorRadius, 1e-12);
        Near(2.5, ellipse.MinorRadius, 1e-12);
        OnProjection(sketch, "t", circle, 1e-12);

        var solution = Solved(sketch);
        Assert.Equal(0, solution.DegreesOfFreedom);
        Assert.Same(ellipse, solution.Entity("t"));
        Assert.Empty(solution.Edges());
        var face = Operations.FillOutline([(Shape)Assert.Single(solution.Edges(includeReferences: true)).Edge]).Value;
        Near(Math.PI * 5 * 2.5, face.Area, 1e-9);

        // At 45°, 5/√2 across
        var at45 = (SketchEllipse)new ConstrainedSketch(Frame3D.XY).Project("u", global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Tilted(45), 5)).Value).Entity("u");
        Near(5 / Math.Sqrt(2), at45.MinorRadius, 1e-12);
        Near(5, at45.MajorRadius, 1e-12);
    }

    [Fact]
    public void An_arc_at_an_angle_projects_to_an_elliptical_arc_counter_clockwise_seen_from_the_plane()
    {
        // A quarter of the tilted circle, from its x axis (1 + 5, 2, 3) to its y axis, (0, cos 60°, sin 60°)·5 from the
        // center: seen from above, (6, 2) to (1, 4.5), a quarter of the ellipse counter-clockwise
        var quarter = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Tilted(60), 5), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        var sketch = new ConstrainedSketch(Frame3D.XY).Project("q", quarter);
        var arc = Assert.IsType<SketchEllipseArc>(sketch.Entity("q"));
        Near(6, arc.Start.X, 1e-12);
        Near(2, arc.Start.Y, 1e-12);
        Near(1, arc.End.X, 1e-12);
        Near(4.5, arc.End.Y, 1e-12);
        Near(2.5, arc.MinorRadius, 1e-12);
        OnProjection(sketch, "q", quarter, 1e-12);

        // Its normal turned away from the sketch's, the same quarter runs the other way round: from (1, −0.5) to (6, 2)
        var turned = (SketchEllipseArc)new ConstrainedSketch(Frame3D.XY).Project("r", global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Tilted(60, flip: -1), 5), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value).Entity("r");
        Near(1, turned.Start.X, 1e-12);
        Near(-0.5, turned.Start.Y, 1e-12);
        Near(6, turned.End.X, 1e-12);
        Near(2, turned.End.Y, 1e-12);

        // A point on it within its ends, at x = 4: on the ellipse, (4 − 1)²/25 + (y − 2)²/6.25 = 1, y = 2 + 2.5·0.8
        var placed = Solved(sketch.Point("p", new(4.2, 3.9)).On("on", "p", "q", withinEnds: true).HorizontalDistance("h", "q.center", "p", 3));
        At(placed, "p", 4, 4, 1e-9);
        Assert.Equal(0, placed.DegreesOfFreedom);
    }

    [Fact]
    public void An_ellipse_edge_projects_as_itself_parallel_and_to_another_ellipse_at_an_angle()
    {
        // Parallel, above the plane: itself, to the bit
        var flat = (SketchEllipse)new ConstrainedSketch(Frame3D.XY).Project("f", global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY.Offset(4), 6, 3))).Value).Entity("f");
        Assert.Equal((0.0, 0.0, 6.0, 0.0, 3.0), (flat.Center.X, flat.Center.Y, flat.MajorAxisEnd.X, flat.MajorAxisEnd.Y, flat.MinorRadius));

        // Tilted 60° about its major axis: its minor radius foreshortened, 3·cos 60° = 1.5
        var aboutMajor = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Tilted(60), 6, 3))).Value;
        var sketch = new ConstrainedSketch(Frame3D.XY).Project("m", aboutMajor);
        var m = (SketchEllipse)sketch.Entity("m");
        Near(6, m.MajorRadius, 1e-12);
        Near(1.5, m.MinorRadius, 1e-12);
        OnProjection(sketch, "m", aboutMajor, 1e-12);

        // Tilted 60° about its minor axis: its major radius foreshortened to 6·cos 60° = 3, as long as its minor, a circle
        var aboutMinor = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.At(new Point3D(1, 2, 3), new Vector3D(0.5, 0, -Math.Sqrt(3) / 2), new Vector3D(Math.Sqrt(3) / 2, 0, 0.5)), 6, 3))).Value;
        sketch = new ConstrainedSketch(Frame3D.XY).Project("n", aboutMinor);
        var n = (SketchEllipse)sketch.Entity("n");
        Near(3, n.MajorRadius, 1e-12);
        Near(3, n.MinorRadius, 1e-12);
        OnProjection(sketch, "n", aboutMinor, 1e-12);

        // Tilted about an oblique axis: whichever axes it projects to, every point of it is on them, and its area is
        // π·6·3·cos θ, θ its tilt
        var normal = new Vector3D(1, 2, 4);
        var oblique = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.At(new Point3D(1, 2, 3), new Vector3D(4, 0, -1), normal), 6, 3))).Value;
        sketch = new ConstrainedSketch(Frame3D.XY).Project("o", oblique);
        var o = (SketchEllipse)sketch.Entity("o");
        OnProjection(sketch, "o", oblique, 1e-12);
        Near(Math.PI * 6 * 3 * 4 / Math.Sqrt(21), Math.PI * o.MajorRadius * o.MinorRadius, 1e-9);
        Assert.True(o.MinorRadius <= o.MajorRadius);

        // An arc of it, counter-clockwise seen from above as its normal is upward
        var arc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Ellipse3D(Frame3D.At(new Point3D(1, 2, 3), new Vector3D(4, 0, -1), normal), 6, 3), Angle.FromDegrees(30), Angle.FromDegrees(160)).Value).Value;
        sketch = new ConstrainedSketch(Frame3D.XY).Project("oa", arc);
        var oa = Assert.IsType<SketchEllipseArc>(sketch.Entity("oa"));
        OnProjection(sketch, "oa", arc, 1e-12);
        var curve = arc.ToCurve();
        var start = sketch.Frame.ToLocalCoordinates(curve.Evaluate(curve.Range.Minimum));
        Near(start.X, oa.Start.X, 1e-12);
        Near(start.Y, oa.Start.Y, 1e-12);
        Assert.Equal(0, Solved(sketch).DegreesOfFreedom);
    }

    [Fact]
    public void An_ellipse_seen_edge_on_is_the_line_it_covers()
    {
        // In the plane y = 0, seen from above: the line from x = −6 to 6 (its major axis along x)
        var upright = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XZ, 6, 3))).Value;
        var sketch = new ConstrainedSketch(Frame3D.XY).Project("u", upright);
        var line = Assert.IsType<SketchLine>(sketch.Entity("u"));
        Assert.Equal((-6.0, 6.0), (Math.Min(line.Start.X, line.End.X), Math.Max(line.Start.X, line.End.X)), new Tolerance());
        Near(0, line.Start.Y, 1e-12);
        var warning = Assert.Single(Solved(sketch).Diagnostics);
        Assert.Equal(SketchingDiagnostics.ProjectionDegenerate, warning.Code);
        Assert.Contains("'u', an ellipse seen edge-on, is the line it covers", warning.Message);

        // Its axis along z, seen from above: x = ±√(6²·cos²φ + 3²·sin²φ) at the widest, for its major axis turned φ from x
        // in its plane; turned 90°, its minor radius, 3, each side
        var turned = global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.At(new Point3D(0, 0, 0), new Vector3D(0, 0, 1), new Vector3D(0, -1, 0)), 6, 3))).Value;
        var across = (SketchLine)new ConstrainedSketch(Frame3D.XY).Project("t", turned).Entity("t");
        Assert.Equal((-3.0, 3.0), (Math.Min(across.Start.X, across.End.X), Math.Max(across.Start.X, across.End.X)), new Tolerance());

        // A quarter of the first, from its major axis's end (6, 0, 0) to its minor's (0, 0, 3): x from 0 to 6
        var quarter = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Ellipse3D(Frame3D.XZ, 6, 3), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value;
        var part = (SketchLine)new ConstrainedSketch(Frame3D.XY).Project("q", quarter).Entity("q");
        Assert.Equal((0.0, 6.0), (Math.Min(part.Start.X, part.End.X), Math.Max(part.Start.X, part.End.X)), new Tolerance());
        Assert.Contains("an elliptical arc seen edge-on", Assert.Single(Solved(new ConstrainedSketch(Frame3D.XY).Project("q", quarter)).Diagnostics).Message);
    }

    [Fact]
    public void A_constraint_that_would_move_a_projected_ellipse_conflicts_and_a_point_on_it_keeps_one_freedom()
    {
        var sketch = new ConstrainedSketch(Frame3D.XY).Project("t", global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Tilted(60), 5)).Value);
        var free = Solved(sketch.Point("p", new(4, 4)).On("on", "p", "t"));
        Assert.Equal(1, free.DegreesOfFreedom);
        Assert.Equal("p", Assert.Single(free.FreeEntities).Id);

        var r = sketch.MinorRadius("b", "t", 3).Solve();
        Assert.Equal(SketchingDiagnostics.Conflicting, r.Error!.Code);
        Assert.True(r.TryGetInvalid(out var s));
        Assert.Equal(["b", "t"], s.Diagnostics[^1].Ids.ToArray());
        KerfAssert.Throws<ArgumentException>(() => sketch.WithMinorRadius("t", 3));
    }

    // ---- It doesn't move ----

    [Fact]
    public void A_constraint_that_would_move_projected_geometry_conflicts_with_it_as_with_a_fix()
    {
        var plate = Plate();
        var sketch = new ConstrainedSketch(Frame3D.XY.Offset(10))
            .Project("front", StraightEdge(plate, new Point3D(0, 0, 10), new Point3D(40, 0, 10)))
            .Project("corner", plate.Vertices().Single(v => Close(v.Point, new Point3D(40, 30, 10))));

        // The corner is 30 from the front edge, not 25
        var result = sketch.Distance("d", "corner", "front", 25).Solve();
        Assert.False(result.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, result.Error!.Code);
        Assert.True(result.TryGetInvalid(out var reached));
        var issue = reached.Diagnostics[^1];
        Assert.Equal(["d", "corner", "front"], issue.Ids.ToArray());
        Assert.Equal("The constraint 'd' conflicts with the projected geometry 'corner' and 'front', which doesn't move: they can't all hold. "
                     + "Where the projected geometry stays, 'd' is 5 mm from holding and can't be brought nearer; remove or change 'd'.", issue.Message);
        Assert.Equal(new Point2D(40, 30), reached.Position("corner"));

        // As a fix would: the same with the geometry drawn and fixed names the fixes
        var drawn = new ConstrainedSketch(Frame3D.XY.Offset(10)).Line("front", new(0, 0), new(40, 0)).Point("corner", new(40, 30))
            .Fix("f1", "front").Fix("f2", "corner").Distance("d", "corner", "front", 25).Solve();
        Assert.Equal(SketchingDiagnostics.Conflicting, drawn.Error!.Code);

        // A projected line made horizontal when it isn't
        var slanted = new ConstrainedSketch(Frame3D.XY).Project("s", global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 5), new Point3D(10, 3, 5)).Value)
            .Horizontal("h", "s").Solve();
        Assert.Equal(SketchingDiagnostics.Conflicting, slanted.Error!.Code);
        Assert.True(slanted.TryGetInvalid(out var s));
        Assert.Equal(["h", "s"], s.Diagnostics[^1].Ids.ToArray());
    }

    [Fact]
    public void Projected_geometry_can_be_fixed_redundantly_but_not_redrawn_and_a_drag_leaves_it()
    {
        var sketch = new ConstrainedSketch(Frame3D.XY).Project("p", new Point3D(3, 4, 5)).Project("c", global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value)
            .Line("l", new(3, 4), new(9, 5)).Coincident("k", "l.start", "p");
        KerfAssert.Throws<ArgumentException>(() => sketch.WithPoint("p", new(1, 1)));
        KerfAssert.Throws<ArgumentException>(() => sketch.WithRadius("c", 3));

        var fixedToo = sketch.Fix("f", "p").Solve();
        Assert.True(fixedToo.IsSuccess);
        var redundant = Assert.Single(fixedToo.Value.Diagnostics, i => i.Code == SketchingDiagnostics.Redundant);
        Assert.Equal("f", redundant.Ids[0]);
        var level = new ConstrainedSketch(Frame3D.XY).Project("e", global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 1, 0), new Point3D(5, 1, 0)).Value).Horizontal("h", "e").Solve();
        Assert.True(level.IsSuccess);
        Assert.Equal(["h", "e"], Assert.Single(level.Value.Diagnostics).Ids.ToArray());

        var frame = Solved(sketch).Sketch.Solve(new SketchSolveOptions { Drags = [new SketchDrag("p", new Point2D(10, 10))] });
        Assert.True(frame.IsSuccess);
        Assert.Equal(new Point2D(3, 4), frame.Value.Position("p"));

        // The free line: its end's two coordinates
        Assert.Equal(2, Solved(sketch).DegreesOfFreedom);
        Assert.Equal(["l"], Solved(sketch).FreeEntities.Select(f => f.Id));
    }

    // ---- End to end ----

    [Fact]
    public void A_sketch_on_the_plates_top_constrained_to_its_edges_extrudes_and_fuses_onto_it()
    {
        var plate = Plate();
        var top = FaceTowards(plate, new Vector3D(0, 0, 1));

        // The top face's boundary projected (its four sides and the hole's rim), then a ring about the hole and a 10 × 5
        // tab in the corner at (40, 30), each held by the projected edges alone
        var onTop = ConstrainedSketch.OnFace(top).ProjectEdges("top", top.Edges());
        Assert.Equal(5, onTop.Entities.Length);
        string hole = onTop.Entities.Single(e => e is SketchCircle).Id;
        string[] sides = [.. onTop.Entities.Where(e => e is SketchLine).Select(e => e.Id)];
        var local = (Point3D p) => onTop.Frame.ToLocalCoordinates(p);
        string Side(Point3D a, Point3D b) => sides.Single(id =>
        {
            var l = (SketchLine)onTop.Entity(id);
            var (pa, pb) = (local(a), local(b));
            return Close2D(l.Start, pa) && Close2D(l.End, pb) || Close2D(l.Start, pb) && Close2D(l.End, pa);
        });
        string back = Side(new Point3D(0, 30, 10), new Point3D(40, 30, 10));
        string right = Side(new Point3D(40, 0, 10), new Point3D(40, 30, 10));
        var corner = local(new Point3D(40, 30, 10));
        var c = new Point2D(corner.X, corner.Y);

        var sketch = onTop
            .Circle("outer", new(1, 1), 7).Circle("inner", new(0.5, 0), 3)
            .Concentric("k1", "outer", hole).Concentric("k2", "inner", hole).Equal("e", "inner", hole).Diameter("d", "outer", 16)
            .Line("a", new(c.X - 9, c.Y - 1), new(c.X - 1, c.Y - 1)).Line("b", new(c.X - 1, c.Y - 1), new(c.X - 1, c.Y - 4))
            .Line("cc", new(c.X - 1, c.Y - 4), new(c.X - 9, c.Y - 4)).Line("dd", new(c.X - 9, c.Y - 4), new(c.X - 9, c.Y - 1))
            .Coincident("j1", "a.end", "b.start").Coincident("j2", "b.end", "cc.start")
            .Coincident("j3", "cc.end", "dd.start").Coincident("j4", "dd.end", "a.start")
            .Collinear("on1", "a", back).Collinear("on2", "b", right).Parallel("p1", "cc", back).Parallel("p2", "dd", right)
            .Length("w", "a", 10).Length("h", "b", 5);
        var solution = Solved(sketch);
        Assert.Equal(0, solution.DegreesOfFreedom);
        At(solution, "a.end", c.X, c.Y, 1e-9);
        At(solution, "cc.start", c.X, c.Y - 5, 1e-9);

        // The profile leaves the projected edges out
        Assert.Equal(["outer", "inner", "a", "b", "cc", "dd"], solution.Edges().Select(e => e.Id));
        var regions = FindRegions(solution.Edges().Select(e => (Shape)e.Edge), solution.Frame).Value;
        double[] areas = [.. regions.Faces().Select(f => f.Area).Order()];
        Near(50, areas[0], 1e-9);
        Near(16 * Math.PI, areas[1], 1e-9);
        Near(48 * Math.PI, areas[2], 1e-9);

        // The ring and the tab, 5 high, on the plate: 12000 − 160π (the hole) + 240π + 250
        var ring = regions.Faces().Single(f => Math.Abs(f.Area - 48 * Math.PI) < 1e-6);
        var tab = regions.Faces().Single(f => Math.Abs(f.Area - 50) < 1e-6);
        var bosses = Extrude([ring, tab], 5).Value;
        var whole = global::Kerf.Booleans.BooleanOperations.Fuse([plate], [bosses]).Value.Shape;
        Near(12250 + 80 * Math.PI, whole.Volume, 1e-6);
        Assert.Single(whole.Solids());
        Near(15, whole.Bounds().Value.Maximum.Z, 1e-9);
    }

    private static bool Close2D(Point2D p, Point3D q) => Math.Abs(p.X - q.X) < 1e-9 && Math.Abs(p.Y - q.Y) < 1e-9;

    // ---- With splines (19D2's, met in the merge) ----

    [Fact]
    public void A_spline_made_reference_stays_where_it_is_drawn_and_a_point_on_it_keeps_its_one_freedom()
    {
        // The cubic of SplineTests' Greville points, x(t) = 15t: as reference geometry it is held as a Fix would hold it,
        // so a point On it has one freedom, it comes back as drawn (the same object), and Edges() leaves it out
        Point2D[] greville = [new(0, 0), new(5, 10), new(15, -5), new(25, 8), new(30, 0)];
        var drawn = new ConstrainedSketch().Spline("s", greville);
        var sketch = drawn.Reference("s").Point("p", new(15, 4)).On("on", "p", "s");
        var s = Solved(sketch);
        Assert.Equal(1, s.DegreesOfFreedom);
        Assert.Equal("p", Assert.Single(s.FreeEntities).Id);
        Assert.Same(sketch.Entity("s"), s.Entity("s"));
        var p = s.Position("p");
        Near(((SketchSpline)s.Entity("s")).Evaluate(p.X / 15).Y, p.Y, 1e-9);
        Assert.DoesNotContain(s.Edges(), e => e.Id == "s");
        Assert.Contains(s.Edges(includeReferences: true), e => e.Id == "s");
    }

    [Fact]
    public void A_constraint_that_would_move_a_reference_splines_control_point_conflicts_with_it()
    {
        Point2D[] greville = [new(0, 0), new(5, 10), new(15, -5), new(25, 8), new(30, 0)];
        var sketch = new ConstrainedSketch().Spline("s", greville).Reference("s")
            .Point("q", new(0, 3)).Fix("fq", "q").Coincident("c", "s.start", "q");
        var r = sketch.Solve();
        Assert.False(r.IsSuccess);
        Assert.Equal(SketchingDiagnostics.Conflicting, r.Error!.Code);
    }
}
