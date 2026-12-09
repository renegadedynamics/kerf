// Kernel decision 2949: a face is the part of its surface its pcurves bound, but its boundary is measured as its edges'
// curves, which an edge's tolerance lets lie off its pcurves' points. Decision 2751's floor on the allowance counted solids
// only, so a face or shell with tolerant edges could be proved further than it is (the review of K-30: an M8 flank against
// an annular sector whose edges' curves were its pcurves turned by ε, 5.33e-6 with an allowance of 1e-7 where the truth is
// 0). Each case here is built with edges whose curves lie off their pcurves by a known gap, against a reference worked out
// from the pcurves' region alone: the allowance covers the truth, or the result warns.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Engine.Classification;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Measurement;
using Kerf.Modeling;

public class TolerantBoundaryDistanceTests
{
    // An M8 flank of one turn: ruled between a helix of radius 3.2 at z 0 and one of radius 4 at z 0.4, pitch 1.25
    private static Shape Flank() =>
        (Face)global::Kerf.Construction.Sweeps.Ruled(new Helix(1.25, 1.25, 3.2, new Point3D(0, 0, 0)).Edge, new Helix(1.25, 1.25, 4, new Point3D(0, 0, 0.4)).Edge).Value.Shape;

    // The review's sector: radii 3.6 to 3.8 on a plane through (0, 0, 0.9), square to the axis or tilted about X, over an
    // angle of 0.3 starting just before where the flank crosses the plane at radius 3.6. Its pcurves bound that region; its
    // edges' curves are the pcurves' turned by ε about the axis, away from the flank's arc, so the arc crosses a sliver of
    // the region that the curves leave out
    private static (Face Face, PlaneSurface Plane, Func<double, double> ArcAngle) Sector(double eps, double tilt)
    {
        const double h = 0.9, r1 = 3.6, r2 = 3.8, eta = 2e-5;
        double c = 1.25 / (2 * Math.PI);
        Point3D q = new Helix(1.25, 1.25, 3.2, new Point3D(0, 0, 0)).Edge.PositionAt(0.25);
        double sigma = Math.Atan2(q.Y, q.X) > 0 ? 1 : -1;
        // The flank's arc on z = h: the profile parameter s = (r − 3.2) / 0.8 at height 0.4 s + c θ
        Func<double, double> arc = r => sigma * (h - 0.4 * (r - 3.2) / 0.8) / c;
        double a1 = arc(r1) - sigma * eta, a2 = a1 + sigma * 0.3;
        if (a1 > a2)
        {
            (a1, a2) = (a2, a1);
        }

        double delta = sigma * eps, tol = 4 * r2 * eps;
        var builder = new BrepBuilder();
        var normal = new Direction3D(0, -Math.Sin(tilt), Math.Cos(tilt));
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, h), normal, new Direction3D(1, 0, 0)));
        Point3D At(double r, double angle) => plane.Value(r * Math.Cos(angle), r * Math.Sin(angle));
        Vertex V(Point3D p)
        {
            var v = new Vertex();
            builder.MakeVertex(ref v, p, 1.5 * tol);
            return v;
        }

        Vertex v11 = V(At(r1, a1 + delta)), v21 = V(At(r2, a1 + delta)), v22 = V(At(r2, a2 + delta)), v12 = V(At(r1, a2 + delta));
        var face = new Face();
        builder.MakeFace(ref face, plane, 1e-7);
        Edge Make(Curve3D c3, Curve2D c2, double t0, double t1, Vertex va, Vertex vb)
        {
            var e = new Edge();
            builder.MakeEdge(ref e, c3, tol);
            builder.Add(e, va.Oriented(Orientation.Forward));
            builder.Add(e, vb.Oriented(Orientation.Reversed));
            builder.Range(e, t0, t1);
            builder.UpdateEdge(e, c2, face, tol);
            return e;
        }

        Curve3D Radial3(double angle) => new LineCurve3D(new Point3D(0, 0, h), new Direction3D(plane.Value(Math.Cos(angle), Math.Sin(angle)) - new Point3D(0, 0, h)));
        Curve2D Radial2(double angle) => new LineCurve2D(new Point2D(0, 0), new Direction2D(Math.Cos(angle), Math.Sin(angle)));
        Curve3D Circle3(double r) => new CircleCurve3D(new Frame3D(new Point3D(0, 0, h), normal, new Direction3D(1, 0, 0)), r);
        Curve2D Circle2(double r) => new CircleCurve2D(new Frame2D(new Point2D(0, 0), new Direction2D(Math.Cos(-delta), Math.Sin(-delta)),
                                                                   new Direction2D(-Math.Sin(-delta), Math.Cos(-delta))), r);

        Edge inner = Make(Circle3(r1), Circle2(r1), a1 + delta, a2 + delta, v11, v12);
        Edge outer = Make(Circle3(r2), Circle2(r2), a1 + delta, a2 + delta, v21, v22);
        Edge first = Make(Radial3(a1 + delta), Radial2(a1), r1, r2, v11, v21);
        Edge second = Make(Radial3(a2 + delta), Radial2(a2), r1, r2, v12, v22);
        var wire = new Wire();
        builder.MakeWire(ref wire);
        builder.Add(wire, first);
        builder.Add(wire, outer);
        builder.Add(wire, second.Reversed());
        builder.Add(wire, inner.Reversed());
        wire.Closed(true);
        builder.Add(face, wire);
        return (face, plane, arc);
    }

    // The truth is no more than any point of the sector's region from the flank: points of the plane at the flank's arc's
    // angle just past the inner radius, classified in the region by its pcurves
    private static double TruthAtMost(Face face, PlaneSurface plane, Func<double, double> arc, Shape flank)
    {
        double most = double.PositiveInfinity;
        for (int i = 1; i <= 8; i++)
        {
            double r = 3.6 + i * 2e-6, angle = arc(r);
            double u = r * Math.Cos(angle), v = r * Math.Sin(angle);
            var classifier = new FaceClassifier();
            classifier.Perform(face, new Point2D(u, v), 1e-9);
            if (classifier.State() == Containment.In)
            {
                most = Math.Min(most, MeasureOperations.Distance(global::Kerf.Construction.ShapeFactory.VertexAt(plane.Value(u, v)), flank).Value.Value);
            }
        }

        return most;
    }

    [Theory]
    [InlineData(1e-5, 0.0)]
    [InlineData(3e-5, 0.0)]
    [InlineData(5e-5, 0.0)]
    [InlineData(1e-4, 0.0)]
    [InlineData(1e-5, 1e-6)]
    [InlineData(3e-5, 1e-6)]
    [InlineData(5e-5, 1e-6)]
    [InlineData(1e-4, 1e-6)]
    public void A_flank_crossing_a_sliver_of_a_tolerant_sector_is_never_proved_further_than_it_is(double eps, double tilt)
    {
        // Square to the axis the pair is the screw's (a plane turned about the axis, by its edges); tilted by 1e-6 it is the
        // general search's. Before decision 2949: 1.8e-6 at ε 3e-5, 5.33e-6 at 5e-5 and 1.4e-5 at 1e-4, each with 1e-7, and tilted
        // 3.0e-6, 6.5e-6 and 1.5e-5 where the truth is at most 1.2e-6
        Shape flank = Flank();
        var (face, plane, arc) = Sector(eps, tilt);
        double truth = TruthAtMost(face, plane, arc, flank);
        Assert.True(truth < 2e-6, $"the reference found no point of the region on the flank's arc ({truth})");

        Result<DistanceResult> measured = MeasureOperations.Distance(flank, (Shape)face);
        Assert.True(measured.IsSuccess);
        DistanceResult d = measured.Value;
        Assert.True(measured.Diagnostics.Length > 0 || d.Value - d.Uncertainty <= truth + 1e-9,
                    $"ε {eps}, tilt {tilt}: {d.Value:E3} with an allowance of {d.Uncertainty:E3}, unwarned, where the truth is at most {truth:E3}");
    }

    // A rectangle w by h on the plane through o along x and y, bounded by its pcurves; each side's curve is its pcurve's
    // moved into the region by its own gap (bottom, right, top, left), so the curves lie inside the region the pcurves bound
    // and its edges' tolerances, half as much again as their gaps, say how far apart the two are. Its corners are the
    // pcurves', within their tolerance of the curves' ends
    private static Face Rectangle(Point3D o, Vector3D x, Vector3D y, double w, double h, double[] inward, double? stated = null)
    {
        var builder = new BrepBuilder();
        var plane = new PlaneSurface(new CoordinateSystem(o, new Direction3D(x.Cross(y)), new Direction3D(x)));
        var face = new Face();
        builder.MakeFace(ref face, plane, 1e-7);
        double Tol(double gap) => stated ?? Math.Max(1e-7, 1.5 * gap);
        Point2D[] corners = [new(0, 0), new(w, 0), new(w, h), new(0, h)];
        Direction2D[] along = [new(1, 0), new(0, 1), new(-1, 0), new(0, -1)];
        Vector2D[] into = [new(0, 1), new(-1, 0), new(0, -1), new(1, 0)];
        double[] lengths = [w, h, w, h];
        var vertices = new Vertex[4];
        for (int i = 0; i < 4; i++)
        {
            vertices[i] = new Vertex();
            builder.MakeVertex(ref vertices[i], plane.Value(corners[i].X, corners[i].Y), Tol(Math.Max(inward[i], inward[(i + 3) % 4])));
        }

        var wire = new Wire();
        builder.MakeWire(ref wire);
        for (int i = 0; i < 4; i++)
        {
            Point2D moved = corners[i].Translated(into[i] * inward[i]);
            Point3D start = plane.Value(moved.X, moved.Y), next = plane.Value(moved.X + along[i].X, moved.Y + along[i].Y);
            var e = new Edge();
            builder.MakeEdge(ref e, new LineCurve3D(start, new Direction3D(new Vector3D(start, next))), Tol(inward[i]));
            builder.Add(e, vertices[i].Oriented(Orientation.Forward));
            builder.Add(e, vertices[(i + 1) % 4].Oriented(Orientation.Reversed));
            builder.Range(e, 0, lengths[i]);
            builder.UpdateEdge(e, new LineCurve2D(corners[i], along[i]), face, Tol(inward[i]));
            builder.Add(wire, e);
        }

        wire.Closed(true);
        builder.Add(face, wire);
        return face;
    }

    // The plate: the unit square on z = 0, its side at x = 1 off its pcurve by the gap
    private static Face Plate(double gap, int side = 1, double? stated = null)
    {
        var inward = new double[4];
        inward[side] = gap;
        return Rectangle(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0), 1, 1, inward, stated);
    }

    public static TheoryData<string, double> Kinds()
    {
        var data = new TheoryData<string, double>();
        foreach (string kind in new[] { "face-face", "face-edge", "vertex-face", "shell-solid", "compound-solid", "tolerant faces" })
        {
            foreach (double gap in new[] { 1e-6, 1e-5, 1e-4 })
            {
                data.Add(kind, gap);
            }
        }

        return data;
    }

    [Theory]
    [MemberData(nameof(Kinds))]
    public void A_tolerant_boundary_is_never_proved_further_than_it_is(string kind, double gap)
    {
        // Each other shape is 0.002 beyond the plate's side x = 1, nearest it at y 0.25 to 0.75, far from its corners, so
        // the truth, from the region the pcurves bound, is 0.002; the side's curve, at 1 − gap, is 0.002 + gap away
        const double apart = 0.002;
        Face plate = Plate(gap);
        var builder = new BrepBuilder();
        var shell = new Shell();
        builder.MakeShell(ref shell);
        builder.Add(shell, plate);
        Shape box = global::Kerf.Construction.Primitives.Box(1, 0.5, 1).Value.Shape.Moved(Placement.At(new Point3D(1 + apart, 0.25, -0.5)));
        Shape wall = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(1 + apart, 0.5, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))))), (new Interval(-0.5 * 0.5, 0.5 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        (Shape a, Shape b) = kind switch
        {
            "face-face" => ((Shape)plate, wall),
            "face-edge" => (plate, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1 + apart, 0.5, -0.5), new Point3D(1 + apart, 0.5, 0.5)).Value),
            "vertex-face" => (global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1 + apart, 0.5, 0)), plate),
            "shell-solid" => (shell, box),
            "compound-solid" => (Compound.Create([(Shape)plate, global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(-5, 0, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value]), box),
            // A wall at x = 1.002 standing on the plate's plane, its own lower side, on z = 0, off its pcurve upwards by
            // the gap: the nearest pair is between the two sides the pcurves bound, 0.002 apart, and the curves are further
            // by both gaps
            _ => (plate, Rectangle(new Point3D(1 + apart, 0.25, 0), new Vector3D(0, 1, 0), new Vector3D(0, 0, 1), 0.5, 1, [gap, 0, 0, 0])),
        };

        foreach ((Shape x, Shape y) in new[] { (a, b), (b, a) })
        {
            Result<DistanceResult> measured = MeasureOperations.Distance(x, y);
            Assert.True(measured.IsSuccess);
            DistanceResult d = measured.Value;
            // The curves lie inside the region, so a pair found is never nearer than the truth; and the proof never
            // claims more than the truth unless the result says so
            Assert.True(d.Value >= apart - 1e-12, $"{kind}: {d.Value} is nearer than the truth");
            Assert.True(measured.Diagnostics.Length > 0 || d.Value - d.Uncertainty <= apart + 1e-12,
                        $"{kind}, gap {gap}: {d.Value:E6} with an allowance of {d.Uncertainty:E3}, unwarned, where the truth is {apart}");
        }
    }

    [Fact]
    public void An_edge_far_from_the_nearest_pair_doesnt_widen_its_allowance()
    {
        // The plate's side at x = 0 is off its pcurve by 1e-4, but 1 from the wall: the wall's distance, 0.002 from the exact
        // side at x = 1 in closed form, keeps its allowance
        Face plate = Plate(1e-4, side: 3);
        Shape wall = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(1.002, 0.5, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))))), (new Interval(-0.5 * 0.5, 0.5 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Result<DistanceResult> measured = MeasureOperations.Distance((Shape)plate, wall);
        Assert.Empty(measured.Diagnostics);
        Assert.Equal(0.002, measured.Value.Value, 12);
        Assert.InRange(measured.Value.Uncertainty, 0, 1e-6);
    }

    [Fact]
    public void A_solid_s_sloppy_edge_far_from_the_nearest_pair_doesnt_widen_its_allowance()
    {
        // Two cubes 0.0015 apart, one of them with an edge on its far side whose tolerance is 1e-3. Decision 2751 took the
        // solids' largest tolerance wherever the value was within twice it: 2e-3, more than the gap. A vertex of the other
        // cube can be on the solid within that edge's tolerance only near it, and none is
        Shape near = global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape;
        // The kernel's own box, not yet frozen, so that its edge's tolerance can be raised
        Shape far = new Kerf.Engine.Construction.Api.MakeBox(new Point3D(10.0015, 0, 0), 10, 10, 10).InternalSolid();
        Edge sloppy = far.Edges().First(e => e.PositionAt(0).X > 15 && e.PositionAt(1).X > 15);
        new BrepBuilder().UpdateEdge(sloppy, 1e-3);
        Assert.Equal(1e-3, Tool.Tolerance(sloppy));
        Result<DistanceResult> measured = MeasureOperations.Distance(near, far);
        Assert.Empty(measured.Diagnostics);
        Assert.Equal(0.0015, measured.Value.Value, 12);
        Assert.InRange(measured.Value.Uncertainty, 0, 1e-6);
    }

    // The gap between an edge's curve and its pcurve's points on the face, sampled densely (a measurement, not a proof)
    private static double Sampled(Edge edge, Face face)
    {
        Curve2D pc = Tool.CurveOnSurface(edge, face, out double f, out double l)!;
        Curve3D c3 = Tool.Curve(edge, out Placement cl, out _, out _)!;
        Surface s = Tool.Surface(face, out Placement sl)!;
        double most = 0;
        for (int k = 0; k <= 20000; k++)
        {
            double t = f + (l - f) * k / 20000.0;
            Point2D uv = pc.Value(t);
            most = Math.Max(most, c3.Value(t).Transformed(cl.Transform).DistanceTo(s.Value(uv.X, uv.Y).Transformed(sl.Transform)));
        }

        return most;
    }

    private static Kerf.Engine.NCollection_Array1<T> Array<T>(params T[] items)
    {
        var a = new Kerf.Engine.NCollection_Array1<T>(1, items.Length);
        for (int i = 0; i < items.Length; i++)
        {
            a[i + 1] = items[i];
        }

        return a;
    }

    // The review of decision 2949: the unit square on z = 0, its bottom edge of tolerance 1e-4 with a kink of 5e-5 at its
    // middle, in its pcurve (bulging out of the face) or its 3D curve (into it), each a degree-1 B-spline with a knot at 0.5,
    // the other straight. A degree-1 B-spline has no second derivative inside a span but a kink at a knot, so the gap's
    // proof must sample there; it gave 1e-13, sampling only the ends
    private static (Face Face, Edge Bottom) Kinked(bool kinkIn3D)
    {
        const double g = 5e-5, tol = 1e-4;
        var builder = new BrepBuilder();
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)));
        Vertex V(Point3D p)
        {
            var v = new Vertex();
            builder.MakeVertex(ref v, p, tol);
            return v;
        }

        Vertex v00 = V(new Point3D(0, 0, 0)), v10 = V(new Point3D(1, 0, 0)), v11 = V(new Point3D(1, 1, 0)), v01 = V(new Point3D(0, 1, 0));
        var face = new Face();
        builder.MakeFace(ref face, plane, 1e-7);
        Edge Make(Curve3D c3, Curve2D c2, double t0, double t1, Vertex va, Vertex vb, double et)
        {
            var e = new Edge();
            builder.MakeEdge(ref e, c3, et);
            builder.Add(e, va.Oriented(Orientation.Forward));
            builder.Add(e, vb.Oriented(Orientation.Reversed));
            builder.Range(e, t0, t1);
            builder.UpdateEdge(e, c2, face, et);
            return e;
        }

        var knots = Array(0.0, 0.5, 1.0);
        var mults = Array(2, 1, 2);
        Curve3D c3 = kinkIn3D
            ? new BSplineCurve3D(Array(new Point3D(0, 0, 0), new Point3D(0.5, g, 0), new Point3D(1, 0, 0)), knots, mults, 1)
            : new BSplineCurve3D(Array(new Point3D(0, 0, 0), new Point3D(1, 0, 0)), Array(0.0, 1.0), Array(2, 2), 1);
        Curve2D c2 = kinkIn3D
            ? new BSplineCurve2D(Array(new Point2D(0, 0), new Point2D(1, 0)), Array(0.0, 1.0), Array(2, 2), 1)
            : new BSplineCurve2D(Array(new Point2D(0, 0), new Point2D(0.5, -g), new Point2D(1, 0)), knots, mults, 1);
        Edge bottom = Make(c3, c2, 0, 1, v00, v10, tol);
        Edge Line(Point3D a, Point3D b, Vertex va, Vertex vb) =>
            Make(new LineCurve3D(a, new Direction3D(b - a)), new LineCurve2D(new Point2D(a.X, a.Y), new Direction2D(b.X - a.X, b.Y - a.Y)), 0, a.DistanceTo(b), va, vb, 1e-7);
        var wire = new Wire();
        builder.MakeWire(ref wire);
        builder.Add(wire, bottom);
        builder.Add(wire, Line(new Point3D(1, 0, 0), new Point3D(1, 1, 0), v10, v11));
        builder.Add(wire, Line(new Point3D(1, 1, 0), new Point3D(0, 1, 0), v11, v01));
        builder.Add(wire, Line(new Point3D(0, 1, 0), new Point3D(0, 0, 0), v01, v00));
        wire.Closed(true);
        builder.Add(face, wire);
        return (face, bottom);
    }

    [Theory]
    [InlineData(false, 2e-4)]
    [InlineData(false, 1e-3)]
    [InlineData(true, 2e-4)]
    [InlineData(true, 1e-3)]
    public void A_kink_at_a_degree_1_knot_is_in_the_gap(bool kinkIn3D, double below)
    {
        var (face, bottom) = Kinked(kinkIn3D);
        double sampled = Sampled(bottom, face);
        Assert.True(EdgeGaps.Band(bottom, face) >= sampled - 1e-15, $"the band {EdgeGaps.Band(bottom, face)} is less than the gap sampled, {sampled}");
        // A point and a plate below the edge's middle, where the face's own boundary is at y = −5e-5 (the pcurve's kink)
        // or 0: the truth is no more than 'below', and the value 5e-5 more (before: an allowance of 2.5e-7, unwarned)
        double boundary = kinkIn3D ? 0 : -5e-5;
        Shape point = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0.5, boundary - below, 0));
        Shape plate = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0.2, boundary - below, -0.1), new Point3D(0.8, boundary - below, -0.1),
                                                  new Point3D(0.8, boundary - below, 0.1), new Point3D(0.2, boundary - below, 0.1)], closed: true).Value).Value;
        foreach (Shape other in new[] { point, plate })
        {
            foreach ((Shape x, Shape y) in new[] { (other, (Shape)face), ((Shape)face, other) })
            {
                Result<DistanceResult> measured = MeasureOperations.Distance(x, y);
                DistanceResult d = measured.Value;
                Assert.True(measured.Diagnostics.Length > 0 || d.Value - d.Uncertainty <= below + 1e-12,
                            $"{d.Value:E4} with an allowance of {d.Uncertainty:E3}, unwarned, where the truth is at most {below}");
            }
        }
    }

    [Fact]
    public void A_crease_of_a_ruled_surface_through_three_sections_is_in_the_gap()
    {
        // A B-spline surface of degree 1 both ways, ruled through three sections (z 0, 1 and 2, the middle one 0.5 aside), so
        // creased along its middle knot, where its second derivative is a kink; an edge whose pcurve crosses the crease and
        // whose curve is the chord between its ends' points. Taking S_vv as nothing, the proof gave the gap at the ends
        var poles = new Kerf.Engine.NCollection_Array2<Point3D>(1, 2, 1, 3);
        for (int i = 1; i <= 2; i++)
        {
            poles[i, 1] = new Point3D(i - 1, 0, 0);
            poles[i, 2] = new Point3D(i - 1, 0.5, 1);
            poles[i, 3] = new Point3D(i - 1, 0, 2);
        }

        var surface = new BSplineSurface(poles, Array(0.0, 1.0), Array(0.0, 0.5, 1.0), Array(2, 2), Array(2, 1, 2), 1, 1);
        var builder = new BrepBuilder();
        var face = new Face();
        builder.MakeFace(ref face, surface, 1e-7);
        Point2D from = new(0.2, 0.1), to = new(0.8, 0.9);
        Point3D a = surface.Value(from.X, from.Y), b = surface.Value(to.X, to.Y);
        // Both curves degree-1 B-splines over 0 to 1, so they share their parameter; the edge's tolerance, 0.5, covers the
        // gap (0.4 at the crease), which can only be bounded by splitting where the pcurve crosses it: none is given, and the
        // band is the tolerance
        var edge = new Edge();
        builder.MakeEdge(ref edge, new BSplineCurve3D(Array(a, b), Array(0.0, 1.0), Array(2, 2), 1), 0.5);
        builder.Range(edge, 0, 1);
        builder.UpdateEdge(edge, new BSplineCurve2D(Array(from, to), Array(0.0, 1.0), Array(2, 2), 1), face, 0.5);
        double sampled = Sampled(edge, face);
        Assert.True(sampled > 1e-3, $"the construction's gap is {sampled}");
        Assert.True(EdgeGaps.Band(edge, face) >= sampled - 1e-15, $"the band {EdgeGaps.Band(edge, face)} is less than the gap sampled, {sampled}");
    }

    [Theory]
    [InlineData(5, 3e-4, 3e-4)]
    [InlineData(5, 6e-4, 1e-4)]
    [InlineData(5, 9e-4, 1e-5)]
    public void A_vertex_inside_a_solid_by_less_than_a_near_edge_s_tolerance_is_covered(double x, double y, double z)
    {
        // The review of decision 2949's tightened margin, its sound side: a box whose edge along x (y = z = 0) has tolerance
        // 1e-3, and a vertex inside it by less, near that edge, which the classifier takes for on the boundary: the truth is
        // 0, and the allowance covers the value either way round
        Shape box = new Kerf.Engine.Construction.Api.MakeBox(new Point3D(0, 0, 0), 10, 10, 10).InternalSolid();
        Edge sloppy = box.Edges().First(e => Math.Abs(e.PositionAt(0).Y) < 1e-9 && Math.Abs(e.PositionAt(0).Z) < 1e-9
                                             && Math.Abs(e.PositionAt(1).Y) < 1e-9 && Math.Abs(e.PositionAt(1).Z) < 1e-9);
        new BrepBuilder().UpdateEdge(sloppy, 1e-3);
        Shape point = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(x, y, z));
        foreach ((Shape p, Shape q) in new[] { (box, point), (point, box) })
        {
            Result<DistanceResult> measured = MeasureOperations.Distance(p, q);
            DistanceResult d = measured.Value;
            Assert.True(d.IsInside || measured.Diagnostics.Length > 0 || d.Value - d.Uncertainty <= 1e-12,
                        $"{d.Value:E3} with an allowance of {d.Uncertainty:E3}, unwarned, where the truth is 0");
        }
    }

    [Theory]
    [InlineData(3e-7)]
    [InlineData(1e-5)]
    public void An_edge_whose_tolerance_understates_its_gap_is_taken_at_its_gap(double gap)
    {
        // The review of decision 2949: a Boolean's section edge can say 1e-7 and be 3.98e-6 off its pcurves. Here the
        // plate's side at x = 1 is off its pcurve by the gap but says 1e-7, so its box isn't enlarged to hold the face's
        // boundary either; the wall 0.002 beyond it. Counting an edge at the model's tolerance as nothing, the allowance was
        // 1e-7 for a value 0.002 + gap
        Face plate = Plate(gap, stated: 1e-7);
        Shape wall = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(1.002, 0.5, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))))), (new Interval(-0.5 * 0.5, 0.5 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        foreach ((Shape x, Shape y) in new[] { ((Shape)plate, wall), (wall, (Shape)plate) })
        {
            Result<DistanceResult> measured = MeasureOperations.Distance(x, y);
            DistanceResult d = measured.Value;
            Assert.True(measured.Diagnostics.Length > 0 || d.Value - d.Uncertainty <= 0.002 + 1e-12,
                        $"{d.Value:E6} with an allowance of {d.Uncertainty:E3}, unwarned, where the truth is 0.002");
        }
    }

    [Fact]
    public void An_edge_s_proved_gap_is_kept_while_its_shape_lives_and_goes_with_it()
    {
        // Decision 2949: an edge's gap is proved once and kept for every later measurement of the same shapes (Swarf
        // measures the same parts at every change), but the cache mustn't keep a shape alive. Measured, then let go: the
        // edge's geometry is collected, so nothing the cache holds reaches it
        WeakReference held = MeasuredAndLetGo();
        for (int i = 0; i < 3 && held.IsAlive; i++)
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
        }

        Assert.False(held.IsAlive, "the edge's geometry is still reachable after its shape was let go");
    }

    // Kept out of line, so that nothing of the shapes stays on the test's own stack
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static WeakReference MeasuredAndLetGo()
    {
        Face plate = Plate(1e-5);
        Shape wall = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(1.002, 0.5, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))))), (new Interval(-0.5 * 0.5, 0.5 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Edge side = ((Shape)plate).Edges().Single(e => Math.Abs(e.PositionAt(0.5).X - (1 - 1e-5)) < 1e-9);
        Assert.False(EdgeGaps.Keeps(side));
        Assert.True(MeasureOperations.Distance((Shape)plate, wall).IsSuccess);
        Assert.True(EdgeGaps.Keeps(side), "the edge's gap wasn't kept for the next measurement");
        return new WeakReference(side.TShape());
    }

    // The unit square on z = 0 whose side at x = 1 is straight in 3D but bulges out in its pcurve, to x = 1 + bulge at its
    // middle (a degree-2 B-spline), its tolerance saying 1e-7. A plane face without a mesh has its box from its edges'
    // curves, so its own region stands out of its box by the bulge
    private static Face Bulging(double bulge)
    {
        var builder = new BrepBuilder();
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)));
        Vertex V(Point3D p)
        {
            var v = new Vertex();
            builder.MakeVertex(ref v, p, 1e-7);
            return v;
        }

        Vertex v00 = V(new Point3D(0, 0, 0)), v10 = V(new Point3D(1, 0, 0)), v11 = V(new Point3D(1, 1, 0)), v01 = V(new Point3D(0, 1, 0));
        var face = new Face();
        builder.MakeFace(ref face, plane, 1e-7);
        Edge Make(Curve3D c3, Curve2D c2, double t0, double t1, Vertex va, Vertex vb)
        {
            var e = new Edge();
            builder.MakeEdge(ref e, c3, 1e-7);
            builder.Add(e, va.Oriented(Orientation.Forward));
            builder.Add(e, vb.Oriented(Orientation.Reversed));
            builder.Range(e, t0, t1);
            builder.UpdateEdge(e, c2, face, 1e-7);
            return e;
        }

        Edge Line(Point3D a, Point3D b, Vertex va, Vertex vb) =>
            Make(new LineCurve3D(a, new Direction3D(b - a)), new LineCurve2D(new Point2D(a.X, a.Y), new Direction2D(b.X - a.X, b.Y - a.Y)), 0, a.DistanceTo(b), va, vb);
        // x = 1 + 4 bulge t (1 − t) in the pcurve, y = t in both
        Edge side = Make(new BSplineCurve3D(Array(new Point3D(1, 0, 0), new Point3D(1, 1, 0)), Array(0.0, 1.0), Array(2, 2), 1),
                         new BSplineCurve2D(Array(new Point2D(1, 0), new Point2D(1 + 2 * bulge, 0.5), new Point2D(1, 1)), Array(0.0, 1.0), Array(3, 3), 2),
                         0, 1, v10, v11);
        var wire = new Wire();
        builder.MakeWire(ref wire);
        builder.Add(wire, Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0), v00, v10));
        builder.Add(wire, side);
        builder.Add(wire, Line(new Point3D(1, 1, 0), new Point3D(0, 1, 0), v11, v01));
        builder.Add(wire, Line(new Point3D(0, 1, 0), new Point3D(0, 0, 0), v01, v00));
        wire.Closed(true);
        builder.Add(face, wire);
        return face;
    }

    [Fact]
    public void A_face_standing_out_of_its_box_is_measured_and_its_gap_counted()
    {
        // The re-review of decision 2949: the plate's region reaches x = 1 + 1e-5, its box only x = 1. The other shape is a
        // wall at x = 1.002, which the region's tip is 0.002 − 1e-5 from, and a vertex 0.002 − 5e-6 above the plate's
        // middle: nearer than the plate's box is to the wall, so without the faces' boxes' margin the plate and the wall
        // were set aside by their boxes, their pair never measured and its gap never counted: the distance the vertex's,
        // 0.001995 with 1e-7
        const double bulge = 1e-5, apart = 0.002;
        Face plate = Bulging(bulge);
        Shape wall = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(1 + apart, 0.5, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))))), (new Interval(-0.5 * 0.5, 0.5 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        Shape other = Compound.Create([wall, (Shape)global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0.5, 0.5, apart - bulge / 2))]);
        double truth = apart - bulge;
        foreach ((Shape x, Shape y) in new[] { ((Shape)plate, other), (other, (Shape)plate) })
        {
            Result<DistanceResult> measured = MeasureOperations.Distance(x, y);
            DistanceResult d = measured.Value;
            Assert.True(measured.Diagnostics.Length > 0 || d.Value - d.Uncertainty <= truth + 1e-12,
                        $"{d.Value:E6} with an allowance of {d.Uncertainty:E3}, unwarned, where the truth is at most {truth}");
        }
    }

    [Fact]
    public void An_extrusion_s_edge_running_past_its_basis_curve_is_not_proved()
    {
        // The re-review of decision 2949: an extrusion's bounds are its basis curve's over the curve's own range, and a
        // pcurve whose u runs past it reaches the surface extrapolated, where they hold nothing: no proof, the tolerance
        var basis = new BSplineCurve3D(Array(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)), Array(0.0, 1.0), Array(3, 3), 2);
        var surface = new ExtrusionSurface(basis, new Direction3D(0, 0, 1));
        var builder = new BrepBuilder();
        var face = new Face();
        builder.MakeFace(ref face, surface, 1e-7);
        Point2D from = new(0.5, 0), to = new(1.5, 1);
        var edge = new Edge();
        builder.MakeEdge(ref edge, new BSplineCurve3D(Array(surface.Value(from.X, from.Y), surface.Value(to.X, to.Y)), Array(0.0, 1.0), Array(2, 2), 1), 0.5);
        builder.Range(edge, 0, 1);
        builder.UpdateEdge(edge, new BSplineCurve2D(Array(from, to), Array(0.0, 1.0), Array(2, 2), 1), face, 0.5);
        Assert.Equal(0.5, EdgeGaps.Band(edge, face));
    }
}
