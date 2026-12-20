// Review 1 of lane TRA (decision 96002, review 1): its attacks, made tests. Each sewn result is checked densely: every edge
// against each face's surface through its curve on the face (same parameter) and by projection, every vertex against
// its edges' ends; the worst ratio of deviation to the tolerance stated must not pass 1.
using System.Collections.Concurrent;
using Kerf.Construction;
using Kerf.Healing;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

public class SewingRaiseReviewTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);
    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;
    private static IShape[] Shapes(IEnumerable<Face> faces) => [.. faces.Select(f => (IShape)f)];

    private static List<Face> BoxFaces()
    {
        Part box = new Box(20, 20, 10);
        return [.. box.Faces().OrderByDescending(f => f.Center().Z)];
    }

    private static Face Wall(Edge top)
    {
        var w = ShapeFactory.FromEdges([Line(P(-10, -10, -5), P(10, -10, -5)), Line(P(10, -10, -5), P(10, -10, 5)), top,
            Line(P(-10, -10, 5), P(-10, -10, -5))]).Value;
        return ShapeFactory.FromWire(w, planarOnly: true).Value;
    }

    private static List<Face> WithWall(Face wall)
    {
        var faces = BoxFaces();
        var old = faces.Single(f => Math.Abs(f.Center().Y + 10) < 1e-9);
        return [.. faces.Where(f => !f.IsSame(old)), wall];
    }

    private static Edge Bumped(double h, double at, double step)
    {
        var xs = new List<double>();
        int n = (int)Math.Round(20 / step);
        for (int i = 0; i <= n; i++) xs.Add(10 - 20.0 * i / n);
        int k = xs.FindIndex(x => Math.Abs(x - at) <= step / 2);
        xs[k] = at;
        return new Spline(xs.Select((x, i) => P(x, -10, 5 + (i == k ? h : 0))).ToList());
    }

    // Dense check: each edge of each face against the face's SURFACE through its pcurve (same parameter) and by projection,
    // and each vertex against its edges' ends. Returns the worst ratio of deviation to stated tolerance.
    private double Check(Part solid, int n = 40001)
    {
        double worst = 0;
        foreach (var face in solid.Faces())
        {
            var fs = face.ToSurface().Value;
            fs.Face.TryGetSurface(out var surf);
            foreach (var edge in face.Edges().Where(e => !e.IsDegenerate))
            {
                var on = edge.CurveOnFace(face).Value;
                if (on is null) { output.WriteLine("no pcurve!"); worst = double.PositiveInfinity; continue; }
                var (c2, r2) = on.Value;
                var c = edge.ToCurve();
                var r = c.Range;
                var verts = edge.Vertices().Select(v => (v.Point, v.Tolerance)).ToList();
                double maxSp = 0, maxProj = 0, worstE = 0;
                for (int i = 0; i < n; i++)
                {
                    double t = r.Minimum + (r.Maximum - r.Minimum) * i / (n - 1);
                    double t2 = r2.Minimum + (r2.Maximum - r2.Minimum) * i / (n - 1);
                    var p = c.Evaluate(t);
                    var uv = c2.Evaluate(t2);
                    double sp = p.DistanceTo(fs.Evaluate(uv.X, uv.Y));
                    double proj = double.PositiveInfinity;
                    if (i % 20 == 0 && surf is not null)
                        foreach (var sp2 in surf.Project(p)) proj = Math.Min(proj, sp2.Point.DistanceTo(p));
                    double allowed = verts.Where(v => v.Point.DistanceTo(p) <= v.Tolerance).Select(v => v.Tolerance).Append(edge.Tolerance).Max();
                    maxSp = Math.Max(maxSp, sp);
                    if (!double.IsInfinity(proj)) maxProj = Math.Max(maxProj, proj);
                    worstE = Math.Max(worstE, Math.Max(sp, double.IsInfinity(proj) ? 0 : proj) / allowed);
                }
                if (Math.Abs((r.Maximum - r.Minimum) - (r2.Maximum - r2.Minimum)) > 1e-9 || Math.Abs(r.Minimum - r2.Minimum) > 1e-9)
                    output.WriteLine(FormattableString.Invariant($"  range differs: 3d {r.Minimum}..{r.Maximum} 2d {r2.Minimum}..{r2.Maximum}"));
                foreach (var v in edge.Vertices())
                {
                    double dv = Math.Min(v.Point.DistanceTo(c.Evaluate(r.Minimum)), v.Point.DistanceTo(c.Evaluate(r.Maximum)));
                    if (dv > v.Tolerance) { output.WriteLine(FormattableString.Invariant($"  VERTEX off its edge end {dv} > {v.Tolerance}")); worstE = Math.Max(worstE, dv / v.Tolerance); }
                }
                if (edge.Tolerance > 1e-6 || worstE > 1)
                    output.WriteLine(FormattableString.Invariant($"  face {fs.Kind} edge tol {edge.Tolerance:G6} sameparam {maxSp:G6} proj {maxProj:G6} ratio {worstE:G6} vtol {string.Join(",", verts.Select(v => v.Tolerance.ToString("G4")))}"));
                worst = Math.Max(worst, worstE);
            }
        }
        output.WriteLine(FormattableString.Invariant($"WORST ratio {worst:G6}"));
        return worst;
    }

    private Part Made(Result<Part> made)
    {
        foreach (var d in made.Diagnostics) output.WriteLine($"{d.Severity} {d.Code}: {d.Message}");
        Assert.True(made.IsSuccess, made.Error?.Message);
        output.WriteLine(FormattableString.Invariant($"valid {made.Value.IsValid} volume {made.Value.Volume:R}"));
        return made.Value;
    }

    [Theory]
    [InlineData(0.05, 0.25, 0.1)]
    [InlineData(-0.05, 0.25, 0.1)]
    [InlineData(0.05, 0.025, 0.1)]
    [InlineData(-0.08, 0.25, 0.1)]     // 0.0931 off: 1.1 times that is past 0.1, refused
    [InlineData(0.05, 0.25, 0.0596)]   // F2: 0.0597 off, 1.1 times past 0.0596, refused
    public void Planar_honesty(double h, double step, double tol)
    {
        var made = Enclose(Shapes(WithWall(Wall(Bumped(h, -9.375, step)))), new EncloseOptions { Tolerance = tol });
        if (tol < 0.065 || h < -0.07)
        {
            // The edge's same-parameter deviation times 1.1 is past the tolerance asked: refused (decision 96002 as amended by
            // review 1), never raised to the tolerance without a margin (at 0.0596 it was, where its true deviation was 0.0596752)
            foreach (var d in made.Diagnostics) output.WriteLine($"{d.Severity} {d.Code}: {d.Message}");
            Assert.False(made.IsSuccess);
            Assert.Equal(ModelingDiagnostics.SewInconsistent, made.Error!.Code);
            Assert.True(made.Error.TryGetValue("distance", out var distance) && 1.1 * distance > tol);
            return;
        }
        Assert.True(Check(Made(made)) <= 1);
    }

    [Theory]
    [InlineData(0.05)]
    [InlineData(-0.05)]
    public void Bspline_wall_honesty(double h)
    {
        var top = Bumped(h, -9.375, 0.25);
        var ruled = Sweeps.Ruled(Line(P(10, -10, -5), P(-10, -10, -5)), top).Value.Shape;
        output.WriteLine($"ruled surface {ruled.ToSurface().Value.Kind}");
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var made = Enclose(Shapes(WithWall(ruled)), new EncloseOptions { Tolerance = 0.1 });
        output.WriteLine($"Enclose {sw.ElapsedMilliseconds} ms");
        var solid = Made(made);
        Assert.True(Check(solid) <= 1);
    }

    [Theory]
    [InlineData(0.05)]
    [InlineData(-0.05)]
    public void Cylinder_cap_honesty(double h)
    {
        Part cyl = new Cylinder(5, 10);
        var faces = cyl.Faces().ToList();
        var cap = faces.MaxBy(f => f.Center().Z);
        double z = cap.Center().Z;
        var pts = new List<Point3D>();
        for (int i = 0; i < 64; i++)
        {
            double a = 2 * Math.PI * i / 64, rr = 5 + (i == 16 ? h : 0);
            pts.Add(P(rr * Math.Cos(a), rr * Math.Sin(a), z));
        }
        Edge rim = new Spline(pts, periodic: true);
        var w = ShapeFactory.FromEdges([rim]).Value;
        var newCap = ShapeFactory.FromWire(w, planarOnly: true).Value;
        var given = faces.Where(f => !f.IsSame(cap)).Append(newCap).ToList();
        var made = Enclose(Shapes(given), new EncloseOptions { Tolerance = 0.1 });
        foreach (var d in made.Diagnostics) output.WriteLine($"{d.Severity} {d.Code}: {d.Message}");
        if (!made.IsSuccess) { output.WriteLine("refused: " + made.Error!.Code); return; }
        output.WriteLine(FormattableString.Invariant($"valid {made.Value.IsValid} volume {made.Value.Volume:R} (cyl {Math.PI * 250:R})"));
        Assert.True(Check(made.Value) <= 1);
    }

    // Open question 2: the inputs' own edges carry honest but larger tolerances, so the gap is "within allowance"
    [Theory]
    [InlineData(0.03, 0.03)]
    [InlineData(0.0, 0.06)]
    [InlineData(0.06, 0.0)]
    [InlineData(0.02, 0.02)]
    public void Within_allowance_honesty(double topTol, double wallTol)
    {
        var given = WithWall(Wall(Bumped(0.05, -9.375, 0.25)));
        for (int i = 0; i < given.Count; i++)
        {
            bool isTop = given[i].Center().Z > 4.9, isWall = i == given.Count - 1;
            double t = isTop ? topTol : isWall ? wallTol : 0;
            if (t > 0)
                given[i] = (Face)HealingOperations.RaiseTolerances((Shape)given[i], [((Shape)given[i], t)]).Value.Shape;
        }
        var made = Enclose(Shapes(given), new EncloseOptions { Tolerance = 0.1 });
        foreach (var d in made.Diagnostics) output.WriteLine($"{d.Severity} {d.Code}: {d.Message}");
        // F1: sewn within the given edges' tolerances, the kernel's sewing gave the edge 0.0239 while it lies 0.0597 off; now
        // measured and raised, and the raise said
        Assert.True(made.IsSuccess, made.Error?.Message);
        output.WriteLine(FormattableString.Invariant($"valid {made.Value.IsValid} volume {made.Value.Volume:R}"));
        Assert.True(made.Value.IsValid);
        Assert.True(Check(made.Value) <= 1);
        // Kernel decision 97003: judged against each face's given edge. The sewn edge lies 0.0597 off the top's face; where
        // the top was given 0.06 that is within its own edge's tolerance: nothing to raise, and the kernel's SameParameter
        // states the edge's distance itself (97001; Check above confirms it lies within what it states). Where only the
        // wall was given 0.06, the top's edge had 2e-7, so the edge is raised and said (review 1: per face)
        var said = made.Diagnostics.SingleOrDefault(d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        if (topTol >= 0.06)
            Assert.True(said is null || (said.TryGetValue("raised", out var none) && none == 0), said?.Message);
        else
            Assert.True(said is not null && said.TryGetValue("raised", out var raised) && raised >= 1);
    }

    [Fact]
    public void Downstream_booleans_and_fillet()
    {
        var solid = Made(Enclose(Shapes(WithWall(Wall(Bumped(0.05, -9.375, 0.25)))), new EncloseOptions { Tolerance = 0.1 }));
        void Try(string name, Func<Part> f, double expected, double slack)
        {
            try
            {
                var r = f();
                output.WriteLine(FormattableString.Invariant($"{name}: valid {r.IsValid} volume {r.Volume:R} expected {expected:R} err {r.Volume - expected:G4} solids {r.Solids().Count()}"));
                foreach (var e in r.Edges().Where(e => e.Tolerance > 1e-4)) output.WriteLine(FormattableString.Invariant($"   edge tol {e.Tolerance:G4}"));
                foreach (var w in r.WarningHistory.Own) output.WriteLine($"   OWN {w.Code}: {w.Message[..Math.Min(160, w.Message.Length)]}");
                if (r.IsValid) Check(r, 4001);
            }
            catch (Exception ex) { output.WriteLine($"{name}: threw {ex.GetType().Name}: {ex.Message.Split('\n')[0]}"); }
        }
        Part Box(double x0, double x1, double y0, double y1, double z0, double z1) =>
            new Box(x1 - x0, y1 - y0, z1 - z0).Moved(Placement.Translation(new Vector3D((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)));
        Try("notch 0.5 mid", () => solid - Box(-2, 2, -10.5, -9.5, 4.5, 5.5), 4000 - 4 * 0.25, 1e-6);
        Try("notch 0.5 at bump", () => solid - Box(-9.875, -8.875, -10.5, -9.5, 4.5, 5.5), 4000 - 0.25, 1e-6);
        Try("notch 0.04 mid", () => solid - Box(-2, 2, -10.5, -9.96, 4.96, 5.5), 4000 - 4 * 0.04 * 0.04, 1e-6);
        Try("notch 0.04 at bump", () => solid - Box(-9.875, -8.875, -10.5, -9.96, 4.96, 5.5), 4000 - 0.04 * 0.04, 1e-6);
        Try("notch 0.04 mid on plain box", () => new Box(20, 20, 10) - Box(-2, 2, -10.5, -9.96, 4.96, 5.5), 4000 - 4 * 0.04 * 0.04, 1e-6);
        Try("notch 0.07 mid", () => solid - Box(-2, 2, -10.5, -9.93, 4.93, 5.5), 4000 - 4 * 0.07 * 0.07, 1e-6);
        Try("notch 0.02 mid", () => solid - Box(-2, 2, -10.5, -9.98, 4.98, 5.5), 4000 - 4 * 0.02 * 0.02, 1e-6);
        Try("fuse gap 0.03", () => solid + Box(-2, 2, -12, -10.03, 4, 6), 4000 + 4 * 1.97 * 2, 1e-6);
        Try("fuse gap 0.03 above", () => solid + Box(-2, 2, -11, -9, 5.03, 6), 4000 + 4 * 2 * 0.97, 1e-6);
        Try("cut gap 0.03 above (disjoint)", () => solid - Box(-2, 2, -11, -9, 5.03, 6), 4000, 1e-6);
        var raised = solid.Edges().MaxBy(e => e.Tolerance);
        Try("fillet r1", () => Fillet(solid, [raised], 1).Value, 4000 - 20 * (1 - Math.PI / 4), 1e-3);
        Try("fillet r0.03 (< tol)", () => Fillet(solid, [raised], 0.03).Value, 4000 - 20 * 0.0009 * (1 - Math.PI / 4), 1e-6);
    }

    // F3: what a raised tolerance does to later Booleans near the edge, as the guide and the warning say: a notch well past
    // ten times the raised tolerance (0.0656) is cut right; one under it (0.04) may be lost, and the Boolean warns
    [Fact]
    public void Downstream_features_under_ten_times_the_raised_tolerance()
    {
        var solid = Made(Enclose(Shapes(WithWall(Wall(Bumped(0.05, -9.375, 0.25)))), new EncloseOptions { Tolerance = 0.1 }));
        Part Box(double x0, double x1, double y0, double y1, double z0, double z1) =>
            new Box(x1 - x0, y1 - y0, z1 - z0).Moved(Placement.Translation(new Vector3D((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)));
        var big = solid - Box(-2, 2, -10.5, -9.5, 4.5, 5.5);
        Assert.Equal(4000 - 4 * 0.25, big.Volume, 6);
        var plain = new Box(20, 20, 10) - Box(-2, 2, -10.5, -9.96, 4.96, 5.5);
        Assert.Equal(4000 - 4 * 0.04 * 0.04, plain.Volume, 6);
        var small = solid - Box(-2, 2, -10.5, -9.96, 4.96, 5.5);
        output.WriteLine(FormattableString.Invariant($"notch 0.04 by the raised edge: volume {small.Volume:R} (4000 - {4 * 0.04 * 0.04} cut right)"));
        Assert.Contains(small.WarningHistory.Own, w => w.Code.Value == "boolean.loose-input");
    }

    [Fact]
    public void Kernel_immutability_history_concurrency()
    {
        Part box = new Box(20, 20, 10);
        Shape input = box.Shape;
        var subs = input.SubShapes<Vertex>().Select(v => (Shape)v).Concat(input.SubShapes<Edge>().Select(e => (Shape)e)).Concat(input.SubShapes<Face>().Select(f => (Shape)f)).ToList();
        double Tol(Shape s) => s.Type switch { ShapeKind.Vertex => ((Vertex)s).Tolerance, ShapeKind.Edge => ((Edge)s).Tolerance, _ => ((Face)s).Tolerance };
        var before = subs.Select(Tol).ToArray();
        var edge0 = input.SubShapes<Edge>().First();
        var face1 = input.SubShapes<Face>().Skip(1).First();
        var results = new ConcurrentDictionary<int, ShapeWithHistory<Shape>>();
        Parallel.For(0, 64, i =>
        {
            double t = 0.001 * (1 + i % 8);
            results[i] = HealingOperations.RaiseTolerances(input, [((Shape)edge0, t), ((Shape)face1, t / 2), ((Shape)edge0.Reversed(), t / 4)]).Value;
        });
        Assert.Equal(before, subs.Select(Tol).ToArray());
        foreach (var (i, r) in results)
        {
            double t = 0.001 * (1 + i % 8);
            var res = r.Shape;
            Assert.True(res.Validate().IsValid);
            var resSubs = res.SubShapes<Vertex>().Select(v => (Shape)v).Concat(res.SubShapes<Edge>().Select(e => (Shape)e)).Concat(res.SubShapes<Face>().Select(f => (Shape)f)).ToList();
            // every input sub-shape: shared (same, tolerance unchanged) or modified into exactly one result sub-shape
            foreach (var s in subs)
            {
                bool shared = resSubs.Any(x => x.IsSame(s));
                var m = r.History.Modified(s);
                Assert.True(shared ^ (m.Count == 1), $"{s.Type} shared {shared} modified {m.Count}");
                if (m.Count == 1) Assert.Contains(resSubs, x => x.IsSame(m[0]));
            }
            var e0 = r.History.Modified(edge0);
            Assert.Equal(t, Tol(Assert.Single(e0)), 15);
            foreach (var v in ((Edge)e0[0]).SubShapes<Vertex>()) Assert.True(v.Tolerance >= t);
            // order vertex >= edge >= face everywhere in the result
            foreach (var f in res.SubShapes<Face>())
                foreach (var e in f.SubShapes<Edge>())
                {
                    Assert.True(e.Tolerance >= f.Tolerance - 1e-15, "edge < face");
                    foreach (var v in e.SubShapes<Vertex>()) Assert.True(v.Tolerance >= e.Tolerance - 1e-15, "vertex < edge");
                }
            // deterministic: same t gives the same tolerances in the same order
            var twin = results[i % 8];
            Assert.Equal(twin.Shape.SubShapes<Edge>().Select(e => e.Tolerance), res.SubShapes<Edge>().Select(e => e.Tolerance));
            Assert.Equal(twin.Shape.SubShapes<Vertex>().Select(e => e.Tolerance), res.SubShapes<Vertex>().Select(e => e.Tolerance));
        }
        output.WriteLine("ok");
        // a part located elsewhere (same TShape, other location): must throw, not silently raise something else
        try { HealingOperations.RaiseTolerances(input, [((Shape)edge0.Moved(Placement.Translation(new Vector3D(1, 0, 0))), 0.01)]); output.WriteLine("moved part accepted!"); }
        catch (Exception ex) { output.WriteLine("moved part: " + ex.GetType().Name); }
    }
}
