// Review 2 of lane SEW (decisions 3620, 3621): its probes, made tests. Gaps on edges of many spans are measured in every
// span (none past a cap) and fast; the tolerance hint is given only where a tolerance could close the opening.
using Kerf.Construction;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

public class SewingReview2Tests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);
    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;
    private static double V(Diagnostic d, string name) => d.TryGetValue(name, out var value) ? value : double.NaN;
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

    private void Say<T>(string what, Result<T> made)
    {
        output.WriteLine($"{what}: {(made.IsSuccess ? "made" : "failed")}");
        foreach (var d in made.Diagnostics)
            output.WriteLine($"  {d.Severity} {d.Code}: {d.Message} gap={V(d, "gap")}");
    }

    // A spline from x = 10 to -10 at y = -10, z = 5, through points every `step`, with a bump of h at `at`
    private static Edge Bumped(double h, double at, double step, double ripple = 0)
    {
        var xs = new List<double>();
        int n = (int)Math.Round(20 / step);
        for (int i = 0; i <= n; i++) xs.Add(10 - 20.0 * i / n);
        int k = xs.FindIndex(x => Math.Abs(x - at) <= step / 2);
        xs[k] = at;
        var pts = xs.Select((x, i) => P(x, -10, 5 + (i == k ? h : ripple * Math.Sin(i * 1.7)) * (i == 0 || i == n ? 0 : 1))).ToList();
        return new Spline(pts);
    }

    // A: a bump in the spans past the 2,000-sample cap
    [Theory]
    [InlineData(0.025, 0.0)]
    [InlineData(0.025, 0.002)]
    [InlineData(0.25, 0.002)]
    public void Rev2_bump_past_the_sample_cap(double step, double ripple)
    {
        var bumped = Bumped(0.05, -9.375, step, ripple);
        double truth = Kerf.Modeling.Sewing.Samples(bumped, 200001).Max(p => Math.Abs(p.Z - 5));
        output.WriteLine(FormattableString.Invariant($"step {step} ripple {ripple}: true {truth:R}"));
        var given = WithWall(Wall(bumped));
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var made = Enclose(Shapes(given), new EncloseOptions { Tolerance = 0.1 });
        output.WriteLine($"{sw.ElapsedMilliseconds} ms");
        Say("enclose 0.1", made);
        // The sewing keeps the bumped spline as the edge, and it lies up to the bump off the top's plane, past the tolerance
        // it states: decision 3619's refusal (case b), the gap and the distance stated in full. Where the sewing keeps
        // the straight edge instead, the warning, its gap in full
        var said = made.Diagnostics.FirstOrDefault(d => d.Code == ModelingDiagnostics.SewInconsistent || d.Code == ModelingDiagnostics.SewToleranceRaised);
        Assert.NotNull(said);
        Assert.True(V(said!, "gap") >= truth * 0.999, $"stated {V(said!, "gap")} below the true {truth}");
        Assert.True(V(said!, "gap") <= truth * 1.001, $"stated {V(said!, "gap")} past the true {truth}");
        // Since lane TRA the kept spline's tolerance is raised to state how far it lies (decision 3713), not refused
        Assert.Equal(ModelingDiagnostics.SewToleranceRaised, said!.Code);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(0, V(said, "capped"));
        Assert.True(V(said, "raised") == 0 || V(said, "distance") >= truth * 0.999);
        // Never hang Swarf: an edge of 800 spans was 8 s (Release) for this Enclose; a loose bound for Debug and a loaded machine
        Assert.True(sw.ElapsedMilliseconds < 20_000, $"{sw.ElapsedMilliseconds} ms");
    }

    // B: a lone missing face, its gap and the hint
    [Fact]
    public void Rev2_lone_missing_face_hint()
    {
        var faces = BoxFaces();
        var made = Enclose(Shapes(faces.Skip(1)));
        Say("no top", made);
        var gap = V(made.Diagnostics.First(d => d.Code == ModelingDiagnostics.EncloseOpening), "gap");
        var again = Enclose(Shapes(faces.Skip(1)), new EncloseOptions { Tolerance = gap * 1.05 });
        Say($"no top at {gap * 1.05}", again);
        Part cyl = new Cylinder(5, 10);
        var cf = cyl.Faces().Where(f => f.Center().Z < 4.9).ToList();
        var c = Enclose(Shapes(cf));
        Say("cylinder no top", c);
        // A missing face is no seam: its gap is about half its width, and a tolerance past it was refused again, so no
        // tolerance is offered, only the face or a patch
        Assert.Equal(10, gap, 1e-9);
        Assert.False(again.IsSuccess);
        Assert.DoesNotContain("EncloseOptions.Tolerance", made.Error!.Message);
        Assert.Contains("Add the faces missing", made.Error.Message);
        // A lone round hole: one closed edge, no gap
        Assert.True(double.IsNaN(V(c.Diagnostics.First(d => d.Code == ModelingDiagnostics.EncloseOpening), "gap")));
    }

    // C: EdgeIndex against brute force, mixed sizes, points inside and outside
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void Rev2_edge_index_matches_brute_force(int seed)
    {
        var rnd = new Random(seed);
        Point3D R(double s) => P((rnd.NextDouble() - 0.5) * s, (rnd.NextDouble() - 0.5) * s, (rnd.NextDouble() - 0.5) * s);
        var edges = new List<Edge>();
        for (int i = 0; i < 300; i++) { var a = R(100); edges.Add(Line(a, a + (R(0.01) - P(0, 0, 0)))); }   // tiny
        for (int i = 0; i < 5; i++) edges.Add(Line(R(100), R(100)));                                         // long
        for (int i = 0; i < 20; i++)
        {
            var c = R(100);
            edges.Add(ShapeFactory.Circle(new Circle3D(Frame3D.At(c, new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), rnd.NextDouble() * 30 + 0.001)).Value);
        }
        edges.Add(Line(P(-5000, 0, 0), P(5000, 0, 0)));   // huge
        var index = new Kerf.Modeling.SewingGaps.EdgeIndex(edges);
        int bad = 0;
        double worst = 0;
        for (int q = 0; q < 3000; q++)
        {
            var p = q % 3 == 0 ? R(400) : R(110);
            int skip = rnd.Next(edges.Count);
            double got = index.Nearest(p, k => k == skip);
            double want = Enumerable.Range(0, edges.Count).Where(k => k != skip).Min(k => Kerf.Modeling.SewingGaps.DistanceTo(edges[k], p));
            if (Math.Abs(got - want) > 1e-9 * Math.Max(1, want)) { bad++; worst = Math.Max(worst, got - want); }
        }
        output.WriteLine($"seed {seed}: {bad} wrong, worst over by {worst}");
        Assert.Equal(0, bad);
    }

    // D: a curved face moved off its neighbors, sewn: consistent check, validity, volume
    [Fact]
    public void Rev2_fillet_face_moved_then_sewn()
    {
        Part box = new Box(20, 20, 20);
        var rounded = Fillet(box, box.Edges(), 6).Value;
        var faces = rounded.Faces().ToList();
        double exact = rounded.Volume;
        int i = faces.FindIndex(f => f.GeometryKind == GeometryKind.Cylinder);
        var c = faces[i].Center();
        var dir = new Vector3D(c.X, c.Y, c.Z);
        faces[i] = faces[i].Moved(Placement.Translation(dir / dir.Magnitude * 0.01));
        var made = Enclose(Shapes(faces), new EncloseOptions { Tolerance = 0.05 });
        Say("fillet moved 0.01", made);
        if (made.IsSuccess)
        {
            output.WriteLine(FormattableString.Invariant($"volume {made.Value.Volume:R} exact {exact:R} valid {made.Value.IsValid}"));
            double worst = 0;
            foreach (var e in made.Value.Edges())
                foreach (var f in made.Value.Faces().Where(f => f.Edges().Any(x => x.IsSame(e))))
                    foreach (var p in Kerf.Modeling.Sewing.Samples(e, 101))
                    {
                        // What the edge may be off its face there: its tolerance, or near a vertex (within the vertex's
                        // tolerance) the vertex's, as the kernel's validity check reads them
                        double allowed = e.Vertices().Where(v => v.Point.DistanceTo(p) <= v.Tolerance).Select(v => v.Tolerance).Append(e.Tolerance).Max();
                        double x = Kerf.Modeling.SewingGaps.DistanceTo(f, p) - allowed;
                        if (x > 1e-6) output.WriteLine(FormattableString.Invariant($"  edge {e.GeometryKind} tol {e.Tolerance:G3} centre {e.Center()} face {f.GeometryKind}: off {x + e.Tolerance:G4} at {p}; vertex tols {string.Join(",", e.Vertices().Select(v => v.Tolerance.ToString("G3")))}"));
                        worst = Math.Max(worst, x);
                    }
            output.WriteLine(FormattableString.Invariant($"worst edge-to-face excess over tolerance {worst:G3}"));
            Assert.True(worst <= 1e-9);
        }
    }

    [TimingTheory]
    [Trait("Category", "Timing")]
    [InlineData(30)]
    public void Rev2_openings_cost(int n)
    {
        var faces = new List<Face>();
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                double x = i, y = j, e = 0.01;
                faces.Add(ShapeFactory.FromWire(ShapeFactory.Polygon([P(x + e, y + e, 0), P(x + 1 - e, y + e, 0), P(x + 1 - e, y + 1 - e, 0), P(x + e, y + 1 - e, 0)], closed: true).Value, planarOnly: true).Value);
            }
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var open = Openings(Shapes(faces));
        output.WriteLine($"{n * n} faces: Openings {sw.ElapsedMilliseconds} ms");
        sw.Restart();
        var enc = Enclose(Shapes(faces));
        output.WriteLine($"Enclose refused {sw.ElapsedMilliseconds} ms, {enc.Error?.Message.Length} chars");
        sw.Restart();
        var sewn = Sew(Shapes(faces), new SheetOptions { Tolerance = 0.05 });
        output.WriteLine($"Sew 0.05 {sw.ElapsedMilliseconds} ms ok {sewn.IsSuccess}");
    }
}
