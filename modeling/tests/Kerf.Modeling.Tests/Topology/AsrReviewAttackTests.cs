// ASR review attacks (reviewer's scratch): each test asserts the honest outcome; a failure is a finding.
using Kerf.Construction;
using Kerf.Measurement;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

public class AsrReviewAttackTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Part Drilled() => new Box(20, 20, 10).Subtract(new Cylinder(4, 30)).Value;

    private static Patch Saddle()
    {
        IShape[] loop =
        [
            new Line(P(0, 0, 0), P(10, 0, 0)),
            new ThreePointArc(P(10, 0, 0), P(10, 5, 2), P(10, 10, 0)),
            new Line(P(10, 10, 0), P(0, 10, 0)),
            new ThreePointArc(P(0, 10, 0), P(0, 5, -2), P(0, 0, 0)),
        ];
        return Patch.Make(loop).Value;
    }

    private static ModelShape Imported(ModelShape shape)
    {
        using var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportBrep(shape, stream).IsSuccess);
        stream.Position = 0;
        return Importers.ImportBrep(stream).Value;
    }

    private void Say(string what, ShapeAssurance a) =>
        output.WriteLine($"{what}: {a} step {a.StepClass} verified {a.IsVerified}; faces {string.Join(", ", a.Faces)}; edges {a.Edges.Length}");

    // A1: a uniform scale keeps the class, and the face figure's number: it should scale with the shape
    [Fact]
    public void A1_scaled_patch_face_figure_scales()
    {
        var patch = Saddle();
        var scaled = (ModelShape)patch.Scaled(1000);
        Say("patch", patch.Assurance);
        Say("scaled", scaled.Assurance);
        var v = scaled.Verify();
        Say("scaled verified", v.Value);
        output.WriteLine(string.Join("; ", v.Diagnostics));
        double before = patch.Assurance.Faces[0].Deviation.Value;
        double after = scaled.Assurance.Faces.Length > 0 ? scaled.Assurance.Faces[0].Deviation.Value : double.NaN;
        output.WriteLine($"face deviation before {before:G6} after scale x1000 {after:G6}");
        Assert.True(after >= before * 999, $"stated face figure {after:G6} after a x1000 scale; before {before:G6}");
    }

    // A2: Verify's cache carried onto a scaled copy (ThroughStep/AsBaseKind copy _verified)
    [Fact]
    public void A2_verify_cache_not_carried_through_scale()
    {
        var drilled = Drilled();
        var v = drilled.Verify().Value;
        var scaled = drilled.Scaled(1000);
        var w = scaled.Verify().Value;
        output.WriteLine($"same object: {ReferenceEquals(v, w)}; tol before {v.Edges.Max(e => e.Tolerance):G6} after {w.Edges.Max(e => e.Tolerance):G6}");
        output.WriteLine($"edge[0] same TShape as scaled's: {scaled.Edges().Any(e => e.IsSame(v.Edges[0].Edge))}");
        Assert.NotSame(v, w);
    }

    // A3: a Boolean of curves has no faces: Verify audits nothing, and must not read Proved
    [Fact]
    public void A3_curve_boolean_verify_not_proved_on_nothing()
    {
        var line = new Line(P(-10, 0.3, 0.2), P(10, 0.3, 0.2));
        var cut = line.Subtract(new Sphere(3)).Value;
        Say("cut", cut.Assurance);
        var v = cut.Verify();
        Say("cut verified", v.Value);
        output.WriteLine(string.Join("; ", v.Diagnostics));
        Assert.NotEqual(AssuranceClass.Proved, v.Value.Class);
    }

    // A4: an import of curves only: nothing audited, must not read Proved
    [Fact]
    public void A4_imported_wire_verify_not_proved_on_nothing()
    {
        var spline = new Bezier(P(0, 0, 0), P(3, 5, 1), P(7, -2, 2), P(10, 0, 0));
        var imported = Imported(spline);
        Say("import", imported.Assurance);
        var v = imported.Verify();
        Say("import verified", v.Value);
        Assert.NotEqual(AssuranceClass.Proved, v.Value.Class);
    }

    // A5: Moved by a placement that scales
    [Fact]
    public void A5_moved_by_scaling_placement()
    {
        var patch = Saddle();
        ModelShape moved;
        try
        {
            moved = patch.Moved(Placement.FromTransform(Transform3D.Scale(P(0, 0, 0), 1000)));
        }
        catch (Exception e)
        {
            output.WriteLine($"refused: {e.GetType().Name}: {e.Message}");
            return;
        }
        Say("moved x1000", moved.Assurance);
        output.WriteLine($"bbox {moved.Bounds().Value}; valid {moved.IsValid}");
        var v = moved.Verify();
        Say("verified", v.Value);
        output.WriteLine(string.Join("; ", v.Diagnostics));
        Assert.True(moved.Assurance.Class == AssuranceClass.Unverified || moved.Assurance.Faces[0].Deviation.Value > 1e-3,
                    "a scaling placement kept the class and the unscaled figure");
    }

    // A6: transforms and conversions that approximate or rebuild must not keep Exact
    [Fact]
    public void A6_approximating_operations_read_unverified()
    {
        var rect = new Rectangle(10, 6);
        var tapered = Extrude(rect, 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10) }).Value;
        Say("tapered", tapered.Assurance);
        Assert.NotEqual(AssuranceClass.Exact, tapered.Assurance.Class);
        var circle = new Circle(4);
        var taperedCircle = Extrude(circle, 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value;
        Say("tapered circle", taperedCircle.Assurance);
        Assert.NotEqual(AssuranceClass.Exact, taperedCircle.Assurance.Class);
        var box = new Cylinder(3, 5);
        var stretched = box.Scaled(new Vector3D(1, 2, 3));
        Say("stretched", stretched.Assurance);
        Assert.Equal(AssuranceClass.Unverified, stretched.Assurance.Class);
        var splines = box.ToSplines();
        Say("splines", splines.Assurance);
        Assert.Equal(AssuranceClass.Unverified, splines.Assurance.Class);
        var both = Extrude(new Circle(3), 5, new ModelExtrudeOptions { BothDirections = true, Clean = false }).Value;
        Say("both unclean", both.Assurance);
        var mirrored = box.Mirrored(Frame3D.XY);
        Say("mirrored", mirrored.Assurance);
        var cleaned = Drilled().Clean();
        Say("cleaned", cleaned.Assurance);
    }

    // A7: Require and results it can't judge
    [Fact]
    public void A7_require_on_unjudged_results()
    {
        var box = new Box(10, 10, 10);
        using (AssuranceOptions.Use(new AssuranceOptions { Require = AssuranceClass.Exact }))
        {
            var wires = ConnectEdges(box.Edges().Take(4));
            output.WriteLine($"ConnectEdges under Require=Exact: success {wires.IsSuccess}");
            var made = new Patch([new Line(P(0, 0, 0), P(4, 0, 0)), new Line(P(4, 0, 0), P(0, 3, 1)), new Line(P(0, 3, 1), P(0, 0, 0))]);
            output.WriteLine($"bare Patch ctor under Require=Exact: {made.Assurance}");
        }
    }

    // A8: Require scope across Parallel.ForEach and threads: each worker judged, no leak past disposal
    [Fact]
    public async Task A8_require_scope_threads()
    {
        var box = new Box(10, 10, 10);
        int refused = 0;
        using (AssuranceOptions.Use(new AssuranceOptions { Require = AssuranceClass.Measured }))
        {
            Parallel.For(0, 8, i =>
            {
                var r = Fillet(box, box.Edges().Take(1), 0.5 + 0.1 * i);
                if (!r.IsSuccess)
                    Interlocked.Increment(ref refused);
            });
        }
        Assert.Equal(8, refused);
        Assert.True(await Task.Run(() => Fillet(box, box.Edges().Take(1), 1).IsSuccess));
    }

    // A9: Verify of a Boolean whose top edges include degenerate and seam edges: every face use counted
    [Fact]
    public void A9_seams_and_degenerates_counted()
    {
        var part = new Sphere(5).Subtract(new Cylinder(1, 30)).Value;
        var v = part.Verify().Value;
        int edges = part.Edges().Count();
        int all = part.Shape.SubShapes<Edge>().Count();
        output.WriteLine($"{v}; audited {v.Edges.Length}; non-degenerate {edges}; all incl. degenerate {all}");
        Assert.Equal(edges, v.Edges.Length);
    }
}

public class AsrReviewAttackTests2(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // B1: a patch with a real boundary deviation, scaled: the stated figure stays, Verify can't re-measure it
    [Fact]
    public void B1_scaled_patch_with_real_deviation()
    {
        IShape[] loop =
        [
            new Bezier(P(0, 0, 0), P(3, 0, 1), P(7, 0, -1), P(10, 0, 0)),
            new Bezier(P(10, 0, 0), P(10, 3, 2), P(10, 7, 0.5), P(10, 10, 0)),
            new Bezier(P(10, 10, 0), P(7, 10, -1.5), P(3, 10, 1), P(0, 10, 0)),
            new Bezier(P(0, 10, 0), P(0, 7, 2), P(0, 3, -1), P(0, 0, 0)),
        ];
        var made = Patch.Make(loop, new PatchOptions { Tolerance = 0.01, MaxDegree = 3, MaxSegments = 2 });
        output.WriteLine(string.Join("; ", made.Diagnostics));
        var patch = made.Value;
        var a = patch.Assurance;
        output.WriteLine($"patch {a}; {string.Join(", ", a.Faces)}; tol {string.Join(", ", a.Tolerances)}");
        foreach (var k in new[] { 1000.0, 1e-3 })
        {
            var scaled = (ModelShape)patch.Scaled(k);
            var v = scaled.Verify();
            output.WriteLine($"x{k:G3}: as made {scaled.Assurance}; {string.Join(", ", scaled.Assurance.Faces)}; verified {v.Value}; {string.Join(", ", v.Value.Faces)}; diag {string.Join("; ", v.Diagnostics)}");
        }
        double dev = a.Faces[0].Deviation.Value;
        var big = (ModelShape)patch.Scaled(1000);
        Assert.True(big.Assurance.Faces[0].Deviation.Value >= 999 * dev, $"x1000 copy states {big.Assurance.Faces[0].Deviation.Value:G6}, true ~{1000 * dev:G6}");
    }

    // B3: an STL import (triangles, no surfaces): Verify audits no edge, must not read Proved
    [Fact]
    public void B3_stl_import_verify()
    {
        using var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportStl(new Sphere(5), stream).IsSuccess);
        stream.Position = 0;
        var mesh = Importers.ImportStl(stream).Value;
        var v = mesh.Verify();
        output.WriteLine($"stl as made {mesh.Assurance}; verified {v.Value}; edges audited {v.Value.Edges.Length}; {string.Join("; ", v.Diagnostics)}");
        Assert.NotEqual(AssuranceClass.Proved, v.Value.Class);
    }

    // B4: a vertex moved 0.5 mm off its edges' ends (tolerance 1e-7 kept): edges and their faces untouched, so every edge
    // proves; vertices aren't audited. Does Verify say Proved?
    [Fact]
    public void B4_vertex_off_its_edges_verify()
    {
        using var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportBrep(new Box(20, 20, 10), stream).IsSuccess);
        string text = System.Text.Encoding.ASCII.GetString(stream.ToArray()).Replace("\r\n", "\n");
        int ve = text.IndexOf("\nVe\n", StringComparison.Ordinal);
        Assert.True(ve > 0);
        int tolEnd = text.IndexOf('\n', ve + 4);
        int ptEnd = text.IndexOf('\n', tolEnd + 1);
        string tolLine = text[(ve + 4)..tolEnd], point = text[(tolEnd + 1)..ptEnd];
        var xyz = point.Split(' ', StringSplitOptions.RemoveEmptyEntries).Select(v => double.Parse(v, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
        string moved = string.Join(" ", new[] { xyz[0] + 0.5, xyz[1], xyz[2] }.Select(v => v.ToString("R", System.Globalization.CultureInfo.InvariantCulture)));
        output.WriteLine($"vertex tol {tolLine}; point {point} -> {moved}");
        text = text[..(tolEnd + 1)] + moved + text[ptEnd..];
        var read = Importers.ImportBrep(new MemoryStream(System.Text.Encoding.ASCII.GetBytes(text)));
        output.WriteLine($"import: {read.IsSuccess}; {string.Join("; ", read.Diagnostics)}");
        var part = read.Value;
        output.WriteLine($"valid {part.IsValid}; max vertex tol {part.Vertices().Max(v => v.Tolerance):G6}");
        var v = part.Verify();
        output.WriteLine($"verified {v.Value}; edges {v.Value.Edges.Length}; {string.Join("; ", v.Diagnostics)}");
        Assert.NotEqual(AssuranceClass.Proved, v.Value.Class);
    }

    // B2: a Boolean with fitted edges, verified, then scaled: does the kernel scale tolerances, and is the cached verdict still true?
    [Fact]
    public void B2_verified_then_scaled()
    {
        foreach (double k in new[] { 1000.0, 1e-3 })
        {
            var crossed = new Cylinder(5, 40).Add(new Cylinder(3, 40).Rotated(Axis3D.XAxis, Angle.FromDegrees(90))).Value;
            var fresh = new Cylinder(5, 40).Add(new Cylinder(3, 40).Rotated(Axis3D.XAxis, Angle.FromDegrees(90))).Value;
            var v = crossed.Verify().Value;
            var s = crossed.Scaled(k);
            var sf = fresh.Scaled(k);
            var vf = sf.Verify();
            double tolBefore = crossed.Edges().Max(e => e.Tolerance), tolAfter = s.Edges().Max(e => e.Tolerance);
            output.WriteLine($"x{k:G3}: tol {tolBefore:G6} -> {tolAfter:G6}; cached on copy: {ReferenceEquals(v, s.Verify().Value)} {s.Verify().Value.Class}; fresh audit of the same scaled geometry: {vf.Value.Class}; {string.Join("; ", vf.Diagnostics)}");
            output.WriteLine($"   cached max distance {v.Edges.Max(e => e.Distance.Value):G6}; fresh max {vf.Value.Edges.Max(e => e.Distance.Value):G6}");
            Assert.Equal(vf.Value.Class, s.Verify().Value.Class);
        }
    }
}

public class AsrReviewAttackTests3(Xunit.Abstractions.ITestOutputHelper output)
{

    private static double D(Point3D a, Point3D b) => Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y) + (a.Z - b.Z) * (a.Z - b.Z));

    private static List<(Edge Edge, List<Face> Faces)> EdgesAndFaces(Shape shape)
    {
        var byEdge = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        var order = new List<Edge>();
        foreach (Face face in shape.SubShapes<Face>())
            foreach (Edge edge in face.SubShapes<Edge>())
            {
                if (!byEdge.TryGetValue(edge, out var list))
                {
                    byEdge[edge] = list = [];
                    order.Add(edge);
                }

                if (!list.Any(f => f.IsSame(face)))
                    list.Add(face);
            }

        return [.. order.Select(e => (e, byEdge[e]))];
    }

    // Brute force: 40000 even parameters of the edge; |C(t) - S(p(t))| largest, and at that t the distance from S(p(t)) to the
    // 3D curve's nearest point (parametrisation-free: a dense search over the 3D curve then a local refine)
    private static (double SameParam, double Geometric, double At) Brute(Edge edge, Face face)
    {
        Kerf.Geometry.Curve3D curve = Kerf.Engine.Topology.Brep.Tool.Curve(edge, out double first, out double last)!;
        Kerf.Geometry.Surface surface = Kerf.Engine.Topology.Brep.Tool.Surface(face)!;
        double worst = 0, at = first;
        bool closed = Kerf.Engine.Topology.Brep.Tool.IsClosed(edge, face);
        double worstGeo = 0;
        for (int side = 0; side < (closed ? 2 : 1); side++)
        {
            Kerf.Geometry.Curve2D pc = Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(side == 0 ? edge : edge.Reversed(), face, out _, out _)!;
            const int n = 40000;
            double sideWorst = 0, sideAt = first;
            for (int i = 0; i <= n; i++)
            {
                double t = first + (last - first) * i / n;
                var uv = pc.Evaluate(t);
                double d = D(curve.Evaluate(t), surface.Evaluate(uv.X, uv.Y));
                if (d > sideWorst)
                {
                    sideWorst = d;
                    sideAt = t;
                }
            }

            var q = pc.Evaluate(sideAt);
            Point3D s = surface.Evaluate(q.X, q.Y);
            double best = double.MaxValue, bestT = first;
            const int m = 40000;
            for (int i = 0; i <= m; i++)
            {
                double t = first + (last - first) * i / m;
                double d = D(curve.Evaluate(t), s);
                if (d < best)
                {
                    best = d;
                    bestT = t;
                }
            }

            double h = (last - first) / m;
            for (int k = 0; k < 60; k++)
            {
                double a = Math.Max(first, bestT - h), b = Math.Min(last, bestT + h);
                double da = D(curve.Evaluate(a), s), db = D(curve.Evaluate(b), s);
                if (da < best) { best = da; bestT = a; }
                if (db < best) { best = db; bestT = b; }
                h /= 2;
            }

            if (sideWorst > worst)
            {
                worst = sideWorst;
                at = sideAt;
                worstGeo = best;
            }
        }

        return (worst, worstGeo, at);
    }

    private void Check(string name, Shape shape, int top)
    {
        var lying = new List<(EdgeFigure Fig, List<Face> Faces)>();
        foreach (var (edge, faces) in EdgesAndFaces(shape))
        {
            if (EdgeFigures.Of(edge, faces).Value is { IsUnderstated: true } fig)
                lying.Add((fig, faces));
        }

        output.WriteLine($"{name}: {lying.Count} understated");
        foreach (var (fig, faces) in lying.OrderByDescending(l => l.Fig.Distance.Value / l.Fig.Tolerance).Take(top)
                                          .Concat(lying.OrderBy(l => l.Fig.Distance.Value / l.Fig.Tolerance).Take(2)))
        {
            var curve = Kerf.Engine.Topology.Brep.Tool.Curve(fig.Edge, out _, out _)!;
            var worst = faces.Select(f => (f, b: Brute(fig.Edge, f))).MaxBy(x => x.b.SameParam);
            output.WriteLine($"  {fig.Distance.Value:R} vs tol {fig.Tolerance:R} {fig.Reason}; {fig.Distance} tol {fig.Tolerance:G6} ({curve.GetType().Name} on {Kerf.Engine.Topology.Brep.Tool.Surface(worst.f)!.GetType().Name}, {faces.Count} faces): "
                             + $"brute same-param {worst.b.SameParam:R}; gap to 3D curve there {worst.b.Geometric:G6}");
            if (!(worst.b.SameParam > fig.Tolerance)) output.WriteLine("   NOT CONFIRMED by brute force");
        }
    }

    [Fact]
    public void C1_modeling_near_tangent_fuse_confirmed()
    {
        var a = new Cylinder(5, 40);
        var b = new Cylinder(3, 40).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Moved(Placement.Translation(new Vector3D(2 + 1e-6, 0, 0)));
        var fused = a.Add(b).Value;
        Check("modeling near-tangent", fused.Shape, 4);
    }
}
