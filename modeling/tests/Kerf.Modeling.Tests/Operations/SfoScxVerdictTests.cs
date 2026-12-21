namespace Kerf.Modeling.Tests;
using Kerf.Modeling;

// Lane SCX: verdicts of the kernel loft through circles along a helix and along two crossing strands, at scales and places,
// with the measured depth (the deepest signed distance of the face's samples from another stretch of it, each foot refined)
public class ScxVerdictTests
{
    private const string Dir = @"C:\Users\jpdca\AppData\Local\Temp\claude\e68f87fa447475fa\3b97f818-dc64-452e-b730-a7c0b672d5da\scratchpad\sfo";
    private static string Tag => Environment.GetEnvironmentVariable("SCX_TAG") ?? "head";
    private static bool Measuring => Environment.GetEnvironmentVariable("SCX_MEASURE") == "1";
    private static void Log(string file, string line) => System.IO.File.AppendAllText(System.IO.Path.Combine(Dir, $"scx-{file}-{Tag}.txt"), line + "\n");

    private static global::Kerf.Topology.Shape Ring(Placement at, double r)
    {
        Frame3D f = at * Frame3D.XY;
        return global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(f, r)).Value]).Value;
    }

    internal static (string Verdict, long Ms, Solid? Unchecked) Run(IReadOnlyList<global::Kerf.Topology.Shape> sections, bool ruled)
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var lofted = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = ruled });
        long ms = sw.ElapsedMilliseconds;
        string v = lofted.IsSuccess ? $"builds (valid {((Solid)lofted.Value.Shape).IsValid})" : "refused " + lofted.Error!.Message[..Math.Min(70, lofted.Error.Message.Length)];
        Solid? raw = null;
        if (Measuring)
        {
            var u = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = ruled, CheckResult = false });
            if (u.IsSuccess) raw = (Solid)u.Value.Shape;
        }
        return (v, ms, raw);
    }

    // The deepest signed distance of the largest face's samples from another stretch of it (more than an eighth of the face
    // along apart), the foot refined by pattern search, signed along the face's normal there; negative reaches in
    internal static double Depth(Solid solid, double scale) => Depth(solid, scale, out _);

    internal static double Depth(Solid solid, double scale, out Point3D where)
    {
        where = default;
        // the side faces in their order along the loft (not the planar caps), each sampled along and around
        var faces = solid.Faces().Where(f => !(f.GeometryKind == GeometryKind.Plane)).ToList();
        int nf = faces.Count, per = Math.Max(40, 4000 / nf), na = per * nf, nr = 720;
        var alongU = faces.Select(face => face.PositionAt(0, 0.5).DistanceTo(face.PositionAt(1, 0.5)) > face.PositionAt(0.5, 0).DistanceTo(face.PositionAt(0.5, 1))).ToArray();
        Point3D P(int f, double al, double ar) => alongU[f] ? faces[f].PositionAt(al, ar) : faces[f].PositionAt(ar, al);
        Vector3D N(int f, double al, double ar) => alongU[f] ? faces[f].NormalAt(al, ar) : faces[f].NormalAt(ar, al);
        // global along index i: face i / per, along (i % per) / per; the last sample of each face at 1 is the next's 0
        (int F, double Al) At(int i) => i >= na ? (nf - 1, 1.0) : (i / per, (double)(i % per) / per);
        var pts = new Point3D[na + 1, nr];
        for (int i = 0; i <= na; i++) { var (f, al) = At(i); for (int j = 0; j < nr; j++) pts[i, j] = P(f, al, (double)j / nr); }
        var hash = new Dictionary<(long, long, long), List<(int, int)>>();
        double cell = 0.05 * scale;
        (long, long, long) K(Point3D p) => ((long)Math.Floor(p.X / cell), (long)Math.Floor(p.Y / cell), (long)Math.Floor(p.Z / cell));
        for (int i = 0; i <= na; i++) for (int j = 0; j < nr; j++) { var k = K(pts[i, j]); if (!hash.TryGetValue(k, out var l)) hash[k] = l = []; l.Add((i, j)); }
        double worst = double.MaxValue;
        for (int i = na / 50; i <= na - na / 50; i++) for (int j = 0; j < nr; j++)
        {
            var p = pts[i, j]; var (x, y, z) = K(p);
            double best = double.MaxValue; (int, int) bj = (-1, -1);
            for (long a = x - 1; a <= x + 1; a++) for (long b = y - 1; b <= y + 1; b++) for (long c = z - 1; c <= z + 1; c++)
                if (hash.TryGetValue((a, b, c), out var l)) foreach (var (qi, qj) in l) { if (Math.Abs(qi - i) < na / 8) continue; double d = pts[qi, qj].DistanceTo(p); if (d < best) { best = d; bj = (qi, qj); } }
            if (bj.Item1 < 0) continue;
            var (fq, al) = At(bj.Item1);
            double ar = (double)bj.Item2 / nr, h = 1.0 / per, hr = 1.0 / nr, dist = best;
            for (int it = 0; it < 200 && h > 1e-13; it++)
            {
                bool moved = false;
                foreach (var (da, dr) in new[] { (h, 0.0), (-h, 0.0), (0.0, hr), (0.0, -hr), (h, hr), (-h, -hr), (h, -hr), (-h, hr) })
                {
                    double a2 = al + da, r2 = ar + dr; r2 -= Math.Floor(r2);
                    int f2 = fq;
                    if (a2 < 0) { if (f2 == 0) a2 = 0; else { f2--; a2 += 1; } }
                    if (a2 > 1) { if (f2 == nf - 1) a2 = 1; else { f2++; a2 -= 1; } }
                    double d = P(f2, a2, r2).DistanceTo(p); if (d < dist) { dist = d; al = a2; ar = r2; fq = f2; moved = true; }
                }
                if (!moved) { h *= 0.5; hr *= 0.5; }
            }
            double signed = new Vector3D(P(fq, al, ar), p).Dot(N(fq, al, ar));
            if (signed < worst) { worst = signed; where = p; }
        }
        return worst;
    }

    private static void One(string file, string name, IReadOnlyList<global::Kerf.Topology.Shape> sections, bool ruled, double scale)
    {
        var (v, ms, raw) = Run(sections, ruled);
        string depth = raw is null ? "" : FormattableString.Invariant($" measured {Depth(raw.Value, scale) / scale:G4}");
        Log(file, FormattableString.Invariant($"{name}: {v} | {ms}ms{depth}"));
    }

    public static IEnumerable<object[]> Places() =>
        from far in new[] { 0.0, 1e4, 1e6 } from diag in new[] { false, true } from s in new[] { 1e-3, 1.0, 1e3 } select new object[] { far, diag, s };

    [Theory]
    [MemberData(nameof(Places))]
    public void HelixAt(double far, bool diag, double s)
    {
        if (far > 0 && s != 1.0) return;
        if (far == 0 && diag) return;
        var c = diag ? new Point3D(far, -far, far) : new Point3D(far, 0, 0);
        var helix = new Helix(5 * s, 20 * s, 8 * s, c);
        foreach (double r in new[] { 2.4885, 2.49, 2.5, 2.4877, 2.48762, 2.48758, 2.4872 })
            One("helix", FormattableString.Invariant($"33 far {far} diag {diag} x{s} r {r}"), [.. Enumerable.Range(0, 33).Select(k => Ring(helix.PlacementAt(k / 32.0), r * s))], false, s);
    }

    [Theory]
    [InlineData(33, 2.48758, 1e6, false)]
    public void Measure(int n, double r, double far, bool ruled)
    {
        var helix = new Helix(5, 20, 8, new Point3D(far, -far, far));
        var sections = Enumerable.Range(0, n).Select(k => Ring(helix.PlacementAt(k / (n - 1.0)), r)).ToList();
        var u = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = ruled, CheckResult = false });
        double d = Depth((Solid)u.Value.Shape, 1, out Point3D where);
        Log("measure", FormattableString.Invariant($"{n} r {r} far {far} diag ruled {ruled}: measured {d:G4} at {where}"));
    }

    // The crossing strands of the review (ScxProbeTests.Cross), measured: kind circle or spline, k the plan slope, depth past
    // the strands' gap
    [Theory]
    [InlineData("circle", 1.0, 1e-5)]
    [InlineData("circle", 0.27, 1e-5)]
    [InlineData("circle", 0.27, -1e-3)]
    [InlineData("spline", 0.27, -1e-3)]
    [InlineData("spline", 1.0, 1e-2)]
    [InlineData("spline", 1.0, 1e-3)]
    [InlineData("square45", 1.0, 1e-2)]
    public void MeasureCross(string kind, double k, double depth)
    {
        var path = ScxProbeTests.CrossPath(k, 0.6, 1, 0);
        double d = ScxProbeTests.Gap(path);
        double r = (d + depth) / 2;
        var sections = Enumerable.Range(0, 65).Select(i => ScxProbeTests.Sec(path.PlacementAt(i / 64.0), kind, r)).ToList();
        var u = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { CheckResult = false });
        double m = Depth((Solid)u.Value.Shape, 1, out Point3D where);
        Log("measure", FormattableString.Invariant($"cross {kind} k {k} depth {depth}: measured {m:G4} at {where}"));
    }

    // Any loft along Helix(5, 20, 8) about the origin: every side face sampled; a sample's stretch is its turn about the axis
    // (unwrapped by its height); the deepest signed distance of a sample from a face's surface more than half a turn away
    internal static double DepthHelix(Solid solid, out Point3D where)
    {
        where = default;
        var faces = solid.Faces().Where(f => !(f.GeometryKind == GeometryKind.Plane)).ToList();
        int nf = faces.Count, na = 4000, nr = Math.Max(24, 720 / nf);
        _ = (Func<Point3D, double>)Turn; double Turn(Point3D p) { double th = Math.Atan2(p.Y, p.X) / (2 * Math.PI); return th + Math.Round(p.Z / 5 - th); }
        var pts = new List<(Point3D P, int F, double A, double R, double T)>();
        // Review 1 (F3): a sample's stretch is its face's own parameter along the helix (four turns over it), not the turn of
        // the point about the axis: a polygon's corner and the next face of the same stretch sat half a turn apart by the
        // point's turn, so corners were measured against their own stretch
        foreach (var (face, f) in faces.Select((x, i) => (x, i)))
        {
            bool alongFirst = face.PositionAt(0, 0.5).DistanceTo(face.PositionAt(1, 0.5)) > face.PositionAt(0.5, 0).DistanceTo(face.PositionAt(0.5, 1));
            for (int i = 0; i <= na; i++) for (int j = 0; j <= nr; j++)
            {
                double t = (double)i / na, w = (double)j / nr;
                double a = alongFirst ? t : w, r = alongFirst ? w : t;
                var p = face.PositionAt(a, r);
                pts.Add((p, f, a, r, 4 * t));
            }
        }
        var hash = new Dictionary<(long, long, long), List<int>>();
        double cell = 0.05;
        (long, long, long) K(Point3D p) => ((long)Math.Floor(p.X / cell), (long)Math.Floor(p.Y / cell), (long)Math.Floor(p.Z / cell));
        for (int k = 0; k < pts.Count; k++) { var key = K(pts[k].P); if (!hash.TryGetValue(key, out var l)) hash[key] = l = []; l.Add(k); }
        double worst = double.MaxValue;
        for (int k = 0; k < pts.Count; k++)
        {
            var (p, _, _, _, tp) = pts[k];
            if (tp < 0.05 || tp > 3.95) continue;
            var (x, y, z) = K(p);
            // per face, the nearest far sample; refined on each; the signed distance from the nearest face, and at a corner
            // (feet of two faces equally near) the greatest of theirs: inside only if inside them all
            var bestOn = new double[nf]; var bjOn = new int[nf];
            Array.Fill(bestOn, double.MaxValue); Array.Fill(bjOn, -1);
            for (long a = x - 1; a <= x + 1; a++) for (long b = y - 1; b <= y + 1; b++) for (long c = z - 1; c <= z + 1; c++)
                if (hash.TryGetValue((a, b, c), out var l)) foreach (int q in l) { if (Math.Abs(pts[q].T - tp) < 0.5) continue; double d = pts[q].P.DistanceTo(p); int fq = pts[q].F; if (d < bestOn[fq]) { bestOn[fq] = d; bjOn[fq] = q; } }
            var feet = new List<(double Dist, double Signed)>();
            for (int fq = 0; fq < nf; fq++)
            {
                int bj = bjOn[fq];
                if (bj < 0) continue;
                var face = faces[fq];
                double al = pts[bj].A, ar = pts[bj].R, h = 1.0 / nr, hr = 1.0 / nr, dist = bestOn[fq];
                for (int it = 0; it < 200 && h > 1e-13; it++)
                {
                    bool moved = false;
                    foreach (var (da, dr) in new[] { (h, 0.0), (-h, 0.0), (0.0, hr), (0.0, -hr), (h, hr), (-h, -hr), (h, -hr), (-h, hr) })
                    {
                        double a2 = Math.Clamp(al + da, 0, 1), r2 = Math.Clamp(ar + dr, 0, 1);
                        double d = face.PositionAt(a2, r2).DistanceTo(p); if (d < dist) { dist = d; al = a2; ar = r2; moved = true; }
                    }
                    if (!moved) { h *= 0.5; hr *= 0.5; }
                }
                feet.Add((dist, new Vector3D(face.PositionAt(al, ar), p).Dot(face.NormalAt(al, ar))));
            }
            if (feet.Count == 0) continue;
            double dmin = feet.Min(f => f.Dist);
            double signed = feet.Where(f => f.Dist <= dmin + 1e-6).Max(f => f.Signed);
            if (signed < worst) { worst = signed; where = p; }
        }
        return worst;
    }

    [Theory]
    [InlineData("square", 2.7)]
    [InlineData("square", 2.55)]
    [InlineData("square", 2.5)]
    [InlineData("hexagon", 2.5)]
    [InlineData("hexagon", 2.55)]
    public void MeasurePoly(string kind, double r)
    {
        var helix = new Helix(5, 20, 8);
        int n = kind == "circle" ? 64 : 32;
        var sections = Enumerable.Range(0, n + 1).Select(k => ScxProbeTests.Sec(helix.PlacementAt((double)k / n), kind, r)).ToList();
        var u = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { CheckResult = false });
        double m = DepthHelix((Solid)u.Value.Shape, out Point3D where);
        Log("measure", FormattableString.Invariant($"poly {kind} n {n} r {r}: measured {m:G4} at {where}"));
    }

    // At the strands' crossing only: both strands' stretches within 0.02 of the crossing sampled finely (along 2e-5 of the
    // face, 3600 around), each sample's nearest on the other stretch refined; the deepest signed distance
    [Theory]
    [InlineData("circle", 1.0, -1e-5)]
    [InlineData("circle", 0.27, -3e-6)]
    [InlineData("circle", 0.27, -1e-5)]
    [InlineData("circle", 0.04, -3e-6)]
    public void MeasureCrossLocal(string kind, double k, double depth)
    {
        var path = ScxProbeTests.CrossPath(k, 0.6, 1, 0);
        double d = ScxProbeTests.Gap(path);
        double r = (d + depth) / 2;
        var sections = Enumerable.Range(0, 65).Select(i => ScxProbeTests.Sec(path.PlacementAt(i / 64.0), kind, r)).ToList();
        var u = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { CheckResult = false });
        var face = ((Solid)u.Value.Shape).Faces().Where(f => !(f.GeometryKind == GeometryKind.Plane)).OrderByDescending(f => f.Area).First();
        bool alongU = face.PositionAt(0, 0.5).DistanceTo(face.PositionAt(1, 0.5)) > face.PositionAt(0.5, 0).DistanceTo(face.PositionAt(0.5, 1));
        Point3D P(double al, double ar) => alongU ? face.PositionAt(al, ar) : face.PositionAt(ar, al);
        Vector3D N(double al, double ar) => alongU ? face.NormalAt(al, ar) : face.NormalAt(ar, al);
        // the two stretches through the crossing: along parameters whose section centre passes nearest the origin
        var centres = Enumerable.Range(0, 20001).Select(i => (A: i / 20000.0, C: P(i / 20000.0, 0).DistanceTo(P(i / 20000.0, 0.5)) * 0 + 0)).ToList();
        double Dist(double al) { Point3D c = new((P(al, 0).X + P(al, 0.5).X) / 2, (P(al, 0).Y + P(al, 0.5).Y) / 2, (P(al, 0).Z + P(al, 0.5).Z) / 2); return Math.Sqrt(c.X * c.X + c.Y * c.Y); }
        var lows = Enumerable.Range(0, 2001).Select(i => i / 2000.0).Where(a => Dist(a) < 0.3).ToList();
        double a1 = lows.Where(a => a < 0.5).OrderBy(Dist).First(), a2 = lows.Where(a => a > 0.5).OrderBy(Dist).First();
        int na = 1000, nr = 3600;
        double w = 0.02 / 110;
        Point3D[,] Grid(double a0) { var g = new Point3D[na + 1, nr]; for (int i = 0; i <= na; i++) for (int j = 0; j < nr; j++) g[i, j] = P(a0 - w + 2 * w * i / na, (double)j / nr); return g; }
        var g1 = Grid(a1); var g2 = Grid(a2);
        var hash = new Dictionary<(long, long, long), List<(int, int)>>();
        double cell = 0.002;
        (long, long, long) K(Point3D p) => ((long)Math.Floor(p.X / cell), (long)Math.Floor(p.Y / cell), (long)Math.Floor(p.Z / cell));
        for (int i = 0; i <= na; i++) for (int j = 0; j < nr; j++) { var key = K(g2[i, j]); if (!hash.TryGetValue(key, out var l)) hash[key] = l = []; l.Add((i, j)); }
        double worst = double.MaxValue; Point3D where = default;
        for (int i = 0; i <= na; i++) for (int j = 0; j < nr; j++)
        {
            var p = g1[i, j]; var (x, y, z) = K(p);
            double best = double.MaxValue; (int, int) bj = (-1, -1);
            for (long a = x - 1; a <= x + 1; a++) for (long b = y - 1; b <= y + 1; b++) for (long c = z - 1; c <= z + 1; c++)
                if (hash.TryGetValue((a, b, c), out var l)) foreach (var (qi, qj) in l) { double dd = g2[qi, qj].DistanceTo(p); if (dd < best) { best = dd; bj = (qi, qj); } }
            if (bj.Item1 < 0 || best > 0.003) continue;
            double al = a2 - w + 2 * w * bj.Item1 / na, ar = (double)bj.Item2 / nr, h = 2 * w / na, hr = 1.0 / nr, dist = best;
            for (int it = 0; it < 200 && h > 1e-15; it++)
            {
                bool moved = false;
                foreach (var (da, dr) in new[] { (h, 0.0), (-h, 0.0), (0.0, hr), (0.0, -hr), (h, hr), (-h, -hr), (h, -hr), (-h, hr) })
                {
                    double aa = al + da, rr = ar + dr; rr -= Math.Floor(rr);
                    double dd = P(aa, rr).DistanceTo(p); if (dd < dist) { dist = dd; al = aa; ar = rr; moved = true; }
                }
                if (!moved) { h *= 0.5; hr *= 0.5; }
            }
            double signed = new Vector3D(P(al, ar), p).Dot(N(al, ar));
            if (signed < worst) { worst = signed; where = p; }
        }
        Log("measure", FormattableString.Invariant($"crosslocal {kind} k {k} depth {depth}: measured {worst:G4} at {where} (stretches at {a1:F4}, {a2:F4})"));
    }

    [Fact]
    public void CrossNearMisses()
    {
        foreach (double k in new[] { 1.0, 0.27, 0.1, 0.04 })
        foreach (double depth in new[] { -1e-4, -1e-5, -3e-6 })
        {
            var path = ScxProbeTests.CrossPath(k, 0.6, 1, 0);
            double d = ScxProbeTests.Gap(path);
            var (v, ms, _) = Run([.. Enumerable.Range(0, 65).Select(i => ScxProbeTests.Sec(path.PlacementAt(i / 64.0), "circle", (d + depth) / 2))], false);
            Log("nearmiss", FormattableString.Invariant($"cross circle k {k} depth {depth}: {v} | {ms}ms"));
        }
    }

    [Fact]
    public void Helix65()
    {
        var helix = new Helix(5, 20, 8);
        foreach (bool ruled in new[] { false, true })
        foreach (double r in new[] { 2.4885, 2.49, 2.5, 2.4872 })
            One("h65", FormattableString.Invariant($"65 ruled {ruled} r {r}"), [.. Enumerable.Range(0, 65).Select(k => Ring(helix.PlacementAt(k / 64.0), r))], ruled, 1);
    }
}
