// Kernel decision 11601: a face is the part of its surface its pcurves bound, but its boundary is measured as its edges'
// curves, which an edge's tolerance lets lie off its pcurves' points. Decision 11402's floor on the allowance counted solids
// only, so a face or shell with tolerant edges could be proved further than it is (the review of K-30: an M8 flank against
// an annular sector whose edges' curves were its pcurves turned by ε, 5.33e-6 with an allowance of 1e-7 where the truth is
// 0). Each case here is built with edges whose curves lie off their pcurves by a known gap, against a reference worked out
// from the pcurves' region alone: the allowance covers the truth, or the result warns.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Engine.Classification;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Measurement;
using Kerf.Modeling;

public class TolerantBoundaryDistanceTests
{
    // An M8 flank of one turn: ruled between a helix of radius 3.2 at z 0 and one of radius 4 at z 0.4, pitch 1.25
    private static Shape Flank() =>
        Face.MakeSurfaceFromCurves(Edge.MakeHelix(1.25, 1.25, 3.2, new Point3D(0, 0, 0)), Edge.MakeHelix(1.25, 1.25, 4, new Point3D(0, 0, 0.4)));

    // The review's sector: radii 3.6 to 3.8 on a plane through (0, 0, 0.9), square to the axis or tilted about X, over an
    // angle of 0.3 starting just before where the flank crosses the plane at radius 3.6. Its pcurves bound that region; its
    // edges' curves are the pcurves' turned by ε about the axis, away from the flank's arc, so the arc crosses a sliver of
    // the region that the curves leave out
    private static (Face Face, PlaneSurface Plane, Func<double, double> ArcAngle) Sector(double eps, double tilt)
    {
        const double h = 0.9, r1 = 3.6, r2 = 3.8, eta = 2e-5;
        double c = 1.25 / (2 * Math.PI);
        Point3D q = Edge.MakeHelix(1.25, 1.25, 3.2, new Point3D(0, 0, 0)).PositionAt(0.25);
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
                most = Math.Min(most, MeasureOperations.Distance(Vertex.Make(plane.Value(u, v)), flank).Value.Value);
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
        // general search's. Before decision 11601: 1.8e-6 at ε 3e-5, 5.33e-6 at 5e-5 and 1.4e-5 at 1e-4, each with 1e-7, and tilted
        // 3.0e-6, 6.5e-6 and 1.5e-5 where the truth is at most 1.2e-6
        Shape flank = Flank();
        var (face, plane, arc) = Sector(eps, tilt);
        double truth = TruthAtMost(face, plane, arc, flank);
        Assert.True(truth < 2e-6, $"the reference found no point of the region on the flank's arc ({truth})");

        Result<DistanceResult> measured = MeasureOperations.Distance(flank, (Shape)face);
        Assert.True(measured.IsSuccess);
        DistanceResult d = measured.Value;
        Assert.True(measured.Diagnostics.Length > 0 || d.Value - d.Allowance <= truth + 1e-9,
                    $"ε {eps}, tilt {tilt}: {d.Value:E3} with an allowance of {d.Allowance:E3}, unwarned, where the truth is at most {truth:E3}");
    }

    // A rectangle w by h on the plane through o along x and y, bounded by its pcurves; each side's curve is its pcurve's
    // moved into the region by its own gap (bottom, right, top, left), so the curves lie inside the region the pcurves bound
    // and its edges' tolerances, half as much again as their gaps, say how far apart the two are. Its corners are the
    // pcurves', within their tolerance of the curves' ends
    private static Face Rectangle(Point3D o, Vector3D x, Vector3D y, double w, double h, double[] inward)
    {
        var builder = new BrepBuilder();
        var plane = new PlaneSurface(new CoordinateSystem(o, new Direction3D(x.Crossed(y)), new Direction3D(x)));
        var face = new Face();
        builder.MakeFace(ref face, plane, 1e-7);
        double Tol(double gap) => Math.Max(1e-7, 1.5 * gap);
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
    private static Face Plate(double gap, int side = 1)
    {
        var inward = new double[4];
        inward[side] = gap;
        return Rectangle(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0), 1, 1, inward);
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
        Shape box = Solid.MakeBox(1, 0.5, 1).Moved(new Location(new Point3D(1 + apart, 0.25, -0.5)));
        Shape wall = Face.MakeRect(0.5, 1, new Plane(new Point3D(1 + apart, 0.5, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0)));
        (Shape a, Shape b) = kind switch
        {
            "face-face" => ((Shape)plate, wall),
            "face-edge" => (plate, Edge.MakeLine(new Point3D(1 + apart, 0.5, -0.5), new Point3D(1 + apart, 0.5, 0.5))),
            "vertex-face" => (Vertex.Make(new Point3D(1 + apart, 0.5, 0)), plate),
            "shell-solid" => (shell, box),
            "compound-solid" => (Compound.Make([(Shape)plate, Face.MakeRect(1, 1, new Plane(new Point3D(-5, 0, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0)))]), box),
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
            Assert.True(measured.Diagnostics.Length > 0 || d.Value - d.Allowance <= apart + 1e-12,
                        $"{kind}, gap {gap}: {d.Value:E6} with an allowance of {d.Allowance:E3}, unwarned, where the truth is {apart}");
        }
    }

    [Fact]
    public void An_edge_far_from_the_nearest_pair_doesnt_widen_its_allowance()
    {
        // The plate's side at x = 0 is off its pcurve by 1e-4, but 1 from the wall: the wall's distance, 0.002 from the exact
        // side at x = 1 in closed form, keeps its allowance
        Face plate = Plate(1e-4, side: 3);
        Shape wall = Face.MakeRect(0.5, 1, new Plane(new Point3D(1.002, 0.5, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0)));
        Result<DistanceResult> measured = MeasureOperations.Distance((Shape)plate, wall);
        Assert.Empty(measured.Diagnostics);
        Assert.Equal(0.002, measured.Value.Value, 12);
        Assert.InRange(measured.Value.Allowance, 0, 1e-6);
    }

    [Fact]
    public void A_solid_s_sloppy_edge_far_from_the_nearest_pair_doesnt_widen_its_allowance()
    {
        // Two cubes 0.0015 apart, one of them with an edge on its far side whose tolerance is 1e-3. Decision 11402 took the
        // solids' largest tolerance wherever the value was within twice it: 2e-3, more than the gap. A vertex of the other
        // cube can be on the solid within that edge's tolerance only near it, and none is
        Shape near = Solid.MakeBox(10, 10, 10);
        // The kernel's own box, not yet frozen, so that its edge's tolerance can be raised
        Shape far = new Kerf.Engine.Construction.Api.MakeBox(new Point3D(10.0015, 0, 0), 10, 10, 10).InternalSolid();
        Edge sloppy = far.Edges().First(e => e.PositionAt(0).X > 15 && e.PositionAt(1).X > 15);
        new BrepBuilder().UpdateEdge(sloppy, 1e-3);
        Assert.Equal(1e-3, Tool.Tolerance(sloppy));
        Result<DistanceResult> measured = MeasureOperations.Distance(near, far);
        Assert.Empty(measured.Diagnostics);
        Assert.Equal(0.0015, measured.Value.Value, 12);
        Assert.InRange(measured.Value.Allowance, 0, 1e-6);
    }
}
