using static Kerf.Modeling.Operations;
namespace Kerf.Modeling.Tests;
using Kerf.Modeling;

// Reviewer of lane SCX: verdicts against an independent measure. The measure is vertical (along a chosen axis) ray
// overlap: for two bodies stacked along the axis (a helix's coil k and k+1; a lower and an upper strand), the most the top
// of the lower reaches above the bottom of the upper on one vertical line. Its sign is exact (two solids meet iff some
// vertical line passes through both); its size is the penetration along the axis (about the 3D depth where the common
// normal is near the axis).
public class ScxRevProbeTests
{
    private const string Dir = @"C:\Users\jpdca\AppData\Local\Temp\claude\e68f87fa447475fa\3b97f818-dc64-452e-b730-a7c0b672d5da\scratchpad\sfo";
    private static string Tag => Environment.GetEnvironmentVariable("SCXREV_TAG") ?? "head";
    private static readonly object Gate = new();
    private static void Log(string file, string line)
    {
        lock (Gate) System.IO.File.AppendAllText(System.IO.Path.Combine(Dir, $"scxrev-{file}-{Tag}.txt"), line + "\n");
    }

    private static string Clip(string s) => s.Length > 110 ? s[..110] : s;

    // ---------- the measure ----------
    private sealed class Patch
    {
        public required global::Kerf.Topology.Face Face;
        public required global::Kerf.Geometry.Surface Surface;
        public double U0, U1, V0, V1;
        public bool AlongU;
        public Point3D P(double a, double r) // a: along 0..1, r: around 0..1
        {
            double u = AlongU ? a : r, v = AlongU ? r : a;
            return Surface.Value(U0 + u * (U1 - U0), V0 + v * (V1 - V0));
        }
    }

    private static List<Patch> Patches(Solid solid)
    {
        var list = new List<Patch>();
        foreach (var face in solid.Faces())
        {
            if (face.GeometryKind == GeometryKind.Plane) continue;
            var (us, vs) = face.UVBounds().ValueOrFailure();
            face.TryGetSurface(out var surface);
            var p = new Patch { Face = face, Surface = surface!, U0 = us.Minimum, U1 = us.Maximum, V0 = vs.Minimum, V1 = vs.Maximum };
            Point3D Raw(double u, double v) => surface!.Value(p.U0 + u * (p.U1 - p.U0), p.V0 + v * (p.V1 - p.V0));
            p.AlongU = Raw(0, 0.5).DistanceTo(Raw(1, 0.5)) + Raw(0, 0.3).DistanceTo(Raw(1, 0.3)) > Raw(0.5, 0).DistanceTo(Raw(0.5, 1)) + Raw(0.3, 0).DistanceTo(Raw(0.3, 1));
            list.Add(p);
        }
        return list;
    }

    // A frame: origin, axis w (up), u and v square to it
    private readonly record struct Frame(Point3D O, Vector3D U, Vector3D V, Vector3D W)
    {
        public (double X, double Y, double Z) L(Point3D p) { var d = new Vector3D(O, p); return (d.Dot(U), d.Dot(V), d.Dot(W)); }
        public static Frame Of(Point3D o, Vector3D w)
        {
            w = w.Normalized();
            var a = Math.Abs(w.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
            var u = a.Cross(w).Normalized();
            return new Frame(o, u, w.Cross(u), w);
        }
    }

    // classify: from local (x, y, z) and along (0..1), the body and the half (+1 top, -1 bottom, 0 skip)
    private delegate (double Body, int Half) Classify(double x, double y, double z, double along);

    // The most the top of body b reaches above the bottom of body b+1 on one vertical line (any b); negative: the least gap.
    // na x nr samples each patch, the best 40 refined by pattern search
    private static (double Overlap, Point3D At) Vertical(Solid solid, Frame f, Classify classify, double spacing, int na, int nr)
    {
        var patches = Patches(solid);
        var tops = new List<(int P, double A, double R, double B, double X, double Y, double Z)>();
        var bottoms = new Dictionary<(long, long), List<(int P, double A, double R, double X, double Y, double B)>>();
        for (int pi = 0; pi < patches.Count; pi++)
            for (int i = 0; i <= na; i++)
                for (int j = 0; j < (patches.Count == 1 ? nr : nr + 1); j++)
                {
                    double a = (double)i / na, r = patches.Count == 1 ? (j + 0.5) / nr : (double)j / nr;
                    var (x, y, z) = f.L(patches[pi].P(a, r));
                    var (b, h) = classify(x, y, z, a);
                    if (h > 0) tops.Add((pi, a, r, b, x, y, z));
                    else if (h < 0)
                    {
                        var key = ((long)Math.Floor(x / spacing), (long)Math.Floor(y / spacing));
                        if (!bottoms.TryGetValue(key, out var l)) bottoms[key] = l = [];
                        l.Add((pi, a, r, x, y, b));
                    }
                }

        // the bottom of body b at (x, y): Newton from the nearest bottom sample
        bool wrap = patches.Count == 1;
        double? Bottom(double b, double x, double y)
        {
            long kx = (long)Math.Floor(x / spacing), ky = (long)Math.Floor(y / spacing);
            // the nearest bottom sample on each patch, each tried
            var nearest = new Dictionary<int, (double D, double A, double R)>();
            for (long dx = -1; dx <= 1; dx++)
                for (long dy = -1; dy <= 1; dy++)
                    if (bottoms.TryGetValue((kx + dx, ky + dy), out var l))
                        foreach (var s in l)
                        {
                            if (Math.Abs(s.B - b) > 0.25) continue;
                            double d = (s.X - x) * (s.X - x) + (s.Y - y) * (s.Y - y);
                            if (!nearest.TryGetValue(s.P, out var cur) || d < cur.D) nearest[s.P] = (d, s.A, s.R);
                        }
            double? found = null;
            foreach (var (pi, (_, a0, r0)) in nearest)
            {
                var pt = patches[pi];
                double ca = a0, cr = r0;
                bool ok = true;
                for (int it = 0; it < 40; it++)
                {
                    var (px, py, pz) = f.L(pt.P(ca, cr));
                    double fx = px - x, fy = py - y;
                    double h = 1e-7;
                    var (ax, ay, _) = f.L(pt.P(ca + h, cr)); var (rx, ry, _) = f.L(pt.P(ca, cr + h));
                    double j11 = (ax - px) / h, j21 = (ay - py) / h, j12 = (rx - px) / h, j22 = (ry - py) / h;
                    double det = j11 * j22 - j12 * j21;
                    if (!(Math.Abs(det) > 0)) { ok = false; break; }
                    double sa = (j22 * fx - j12 * fy) / det, sr = (j11 * fy - j21 * fx) / det;
                    ca -= sa; cr -= sr;
                    if (wrap) { if (cr < 0) cr += 1; if (cr > 1) cr -= 1; }
                    if (ca < 0 || ca > 1 || cr < 0 || cr > 1) { ok = false; break; }
                    if (Math.Abs(sa) < 1e-14 && Math.Abs(sr) < 1e-14) break;
                }
                if (!ok) continue;
                var (qx, qy, qz) = f.L(pt.P(ca, cr));
                if (Math.Abs(qx - x) + Math.Abs(qy - y) > 1e-6 * spacing) continue;
                if (Math.Abs(classify(qx, qy, qz, ca).Body - b) > 0.25) continue;
                // the lowest crossing of the upper body's bottom on this line
                if (found is null || qz < found) found = qz;
            }
            return found;
        }

        double Over(int pi, double a, double r, double b, out Point3D at)
        {
            at = patches[pi].P(a, r);
            var (x, y, z) = f.L(at);
            return Bottom(b + 1, x, y) is { } zb ? z - zb : double.NegativeInfinity;
        }

        // coarse: against the nearest bottom sample's height (no Newton), the best 400 then exactly
        var coarse = new List<(double O, int P, double A, double R, double B)>();
        foreach (var t in tops)
        {
            long kx = (long)Math.Floor(t.X / spacing), ky = (long)Math.Floor(t.Y / spacing);
            double bd = double.MaxValue; int bp = -1; double ba = 0, br = 0;
            for (long dx = -1; dx <= 1; dx++)
                for (long dy = -1; dy <= 1; dy++)
                    if (bottoms.TryGetValue((kx + dx, ky + dy), out var l))
                        foreach (var q in l) { if (Math.Abs(q.B - t.B - 1) > 0.25) continue; double d = (q.X - t.X) * (q.X - t.X) + (q.Y - t.Y) * (q.Y - t.Y); if (d < bd) { bd = d; bp = q.P; ba = q.A; br = q.R; } }
            if (bp < 0) continue;
            var (_, _, zq) = f.L(patches[bp].P(ba, br));
            coarse.Add((t.Z - zq + 0 * Math.Sqrt(bd), t.P, t.A, t.R, t.B));
        }
        var scored = new List<(double O, int P, double A, double R, double B)>();
        foreach (var t in coarse)
        {
            if (Over(t.P, t.A, t.R, t.B, out _) is var o && double.IsFinite(o)) scored.Add((o, t.P, t.A, t.R, t.B));
        }
        if (scored.Count == 0) return (double.NaN, default);
        double bestO = double.NegativeInfinity; Point3D bestAt = default;
        foreach (var c in scored.OrderByDescending(s => s.O).Take(40))
        {
            double a = c.A, r = c.R, o = c.O, step = 1.0 / na;
            double sr = 1.0 / nr;
            for (int it = 0; it < 80; it++)
            {
                bool moved = false;
                foreach (var (da, dr) in new[] { (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1) })
                {
                    double na2 = Math.Clamp(a + da * step, 0, 1), nr2 = r + dr * sr;
                    if (wrap) { if (nr2 < 0) nr2 += 1; if (nr2 > 1) nr2 -= 1; } else nr2 = Math.Clamp(nr2, 0, 1);
                    double v = Over(c.P, na2, nr2, c.B, out _);
                    if (v > o) { o = v; a = na2; r = nr2; moved = true; }
                }
                if (!moved) { step *= 0.5; sr *= 0.5; if (step < 1e-12) break; }
            }
            if (o > bestO) { bestO = o; Over(c.P, a, r, c.B, out bestAt); }
        }
        return (bestO, bestAt);
    }

    private static double FaceTol(Solid solid) => solid.Faces().Max(f => global::Kerf.Engine.Topology.Brep.Tool.Tolerance(f));

    // ---------- helix ----------
    private static Kerf.Topology.Shape Ring(Placement at, double r)
    {
        Frame3D fr = at * Frame3D.XY;
        return global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(fr, r)).Value]).Value;
    }

    internal static Kerf.Topology.Shape Polygon(Placement at, int sides, double r, double turn = 0)
    {
        var wire = new Polyline(Enumerable.Range(0, sides).Select(k => new Point3D(r * Math.Cos(turn + 2 * Math.PI * k / sides), r * Math.Sin(turn + 2 * Math.PI * k / sides), 0)), close: true);
        return ((IShape)(at * wire)).AsShape();
    }

    private static Kerf.Topology.Shape Sec(Placement at, string kind, double r) => kind switch
    {
        "circle" => Ring(at, r),
        "square" => Polygon(at, 4, r),
        "square45" => Polygon(at, 4, r, Math.PI / 4),
        "hexagon" => Polygon(at, 6, r),
        _ => throw new ArgumentException(kind),
    };

    private static (string Verdict, long Ms, Solid? Raw) KLoft(IReadOnlyList<Kerf.Topology.Shape> sections, bool ruled, bool measure)
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        string v;
        try
        {
            var lofted = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = ruled });
            v = lofted.IsSuccess ? $"builds valid {((Solid)lofted.Value.Shape).IsValid}" : "REFUSED " + Clip(lofted.Error!.Message);
        }
        catch (Exception e) { v = "THROW " + e.GetType().Name + " " + Clip(e.Message); }
        long ms = sw.ElapsedMilliseconds;
        Solid? raw = null;
        if (measure)
        {
            var u = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = ruled, CheckResult = false });
            if (u.IsSuccess) raw = (Solid)u.Value.Shape;
        }
        return (v, ms, raw);
    }

    private static Classify HelixClassify(double pitch, double turns, double startAngle)
        => (x, y, z, along) =>
        {
            double th = Math.Atan2(y, x) - startAngle;
            th = ((th % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
            double s = th / (2 * Math.PI);
            double tau = turns * along;
            int k = (int)Math.Round(tau - s);
            double zc = pitch * (s + k);
            return (s + k, z > zc ? 1 : -1);
        };

    private static (double, Point3D) HelixMeasure(Solid raw, double scale, Point3D centre, Vector3D axis, IShape1D helix, double turns = 4, int na = 2400, int nr = 240)
    {
        var f = Frame.Of(centre, axis);
        var (sx, sy, _) = f.L(helix.PositionAt(0));
        return Vertical(raw, f, HelixClassify(5 * scale, turns, Math.Atan2(sy, sx)), 0.08 * scale, na, nr);
    }

    // 33 or n circles along Helix(5, 20, 8): verdicts at scales and places, measured where asked
    [Theory]
    [InlineData("circle", 33, false)]
    [InlineData("circle", 65, false)]
    [InlineData("circle", 65, true)]
    public void Helix(string kind, int n, bool ruled)
    {
        var radii = new[] { 2.4872, 2.48758, 2.48762, 2.4877, 2.4885, 2.49, 2.5 };
        var places = new (string Name, double S, Point3D C, Vector3D Axis)[]
        {
            ("x1", 1, new(0, 0, 0), new(0, 0, 1)),
            ("x1e-3", 1e-3, new(0, 0, 0), new(0, 0, 1)),
            ("x1e3", 1e3, new(0, 0, 0), new(0, 0, 1)),
            ("1e4ax", 1, new(1e4, 0, 0), new(0, 0, 1)),
            ("1e4diag", 1, new(1e4, -1e4, 1e4), new(0, 0, 1)),
            ("1e6ax", 1, new(1e6, 0, 0), new(0, 0, 1)),
            ("1e6diag", 1, new(1e6, -1e6, 1e6), new(0, 0, 1)),
            ("tilt", 1, new(0, 0, 0), new(1, 1, 1)),
            ("tilt1e6", 1, new(1e6, 1e6, -1e6), new(1, -2, 1)),
            ("x1e3far", 1e3, new(1e6, -1e6, 1e6), new(0, 0, 1)),
        };
        foreach (var (name, s, c, axis) in places)
            foreach (double r in radii)
            {
                if (n == 65 && name != "x1" && name != "1e6diag" && name != "x1e3") continue;
                var helix = new Helix(5 * s, 20 * s, 8 * s, c, axis);
                var secs = Enumerable.Range(0, n).Select(k => Sec(helix.PlacementAt(k / (n - 1.0)), kind, r * s)).ToList();
                bool measure = Environment.GetEnvironmentVariable("SCXREV_MEASURE") == "1";
                var (v, ms, raw) = KLoft(secs, ruled, measure && !ruled);
                string m = "";
                if (raw is not null)
                {
                    var (o, at) = HelixMeasure(raw.Value, s, c, axis, helix);
                    m = FormattableString.Invariant($" | overlap/scale {o / s:E3} facetol/scale {FaceTol(raw.Value) / s:E2}");
                }
                Log("helix", FormattableString.Invariant($"{kind} n{n} ruled {ruled} {name} r {r}: {v}{m} | {ms}ms"));
            }
    }

    // Spread's cap of 97: helices of 8 and 16 turns (2880°, 5760° along), 8 and 16 sections a turn
    [Theory]
    [InlineData(40, 8)]
    [InlineData(40, 16)]
    [InlineData(80, 8)]
    public void LongHelix(double height, int perTurn)
    {
        foreach (double r in new[] { 2.4872, 2.4885, 2.49, 2.5 })
            foreach (var (name, c) in new[] { ("x1", new Point3D(0, 0, 0)), ("1e6diag", new Point3D(1e6, -1e6, 1e6)) })
            {
                var helix = new Helix(5, height, 8, c);
                int n = (int)(height / 5) * perTurn + 1;
                var secs = Enumerable.Range(0, n).Select(k => Ring(helix.PlacementAt(k / (n - 1.0)), r)).ToList();
                bool measure = Environment.GetEnvironmentVariable("SCXREV_MEASURE") == "1";
                var (v, ms, raw) = KLoft(secs, false, measure);
                string m = "";
                if (raw is not null)
                {
                    var (o, _) = HelixMeasure(raw.Value, 1, c, new Vector3D(0, 0, 1), helix, height / 5);
                    m = FormattableString.Invariant($" | overlap {o:E3}");
                }
                Log("longhelix", FormattableString.Invariant($"h {height} perTurn {perTurn} n {n} {name} r {r}: {v}{m} | {ms}ms"));
            }
    }

    // Polygons along the helix: verdicts and the measure (corner-aware by construction: the surfaces themselves)
    [Fact]
    public void HelixPolygons()
    {
        foreach (string kind in new[] { "square", "square45", "hexagon" })
            foreach (double r in new[] { 2.5, 2.55, 2.6, 2.62, 2.65 })
                foreach (var (name, s, c) in new[] { ("x1", 1.0, new Point3D(0, 0, 0)), ("x1e3", 1e3, new Point3D(0, 0, 0)), ("1e6diag", 1.0, new Point3D(1e6, -1e6, 1e6)) })
                {
                    var helix = new Helix(5 * s, 20 * s, 8 * s, c);
                    var secs = Enumerable.Range(0, 33).Select(k => Sec(helix.PlacementAt(k / 32.0), kind, r * s)).ToList();
                    var (v, ms, raw) = KLoft(secs, false, name == "x1");
                    string m = "";
                    if (raw is not null)
                    {
                        var (o, _) = HelixMeasure(raw.Value, s, c, new Vector3D(0, 0, 1), helix, 4, 1200, 60);
                        m = FormattableString.Invariant($" | overlap {o / s:E3}");
                    }
                    Log("poly", FormattableString.Invariant($"{kind} {name} r {r}: {v}{m} | {ms}ms"));
                }
    }

    // Polygon corners: squares and hexagons turned in their plane, so a corner points at the next coil at some turn
    [Fact]
    public void Corners()
    {
        var helix = new Helix(5, 20, 8);
        foreach (var (sides, radii) in new[] { (4, new[] { 2.56, 2.6, 2.62, 2.64 }), (6, new[] { 2.5, 2.52, 2.54 }) })
            foreach (int t in new[] { 0, 3, 6 })
            {
                double turn = t * (sides == 4 ? 7.5 : 10) * Math.PI / 180;
                foreach (double r in radii)
                {
                    var secs = Enumerable.Range(0, 33).Select(k => Polygon(helix.PlacementAt(k / 32.0), sides, r, turn)).ToList();
                    var (v, ms, raw) = KLoft(secs, false, true);
                    string m = raw is null ? "" : FormattableString.Invariant($" | overlap {HelixMeasure(raw.Value, 1, new Point3D(0, 0, 0), new Vector3D(0, 0, 1), helix, 4, 1200, 60).Item1:E3}");
                    Log("corners", FormattableString.Invariant($"sides {sides} turn {t * (sides == 4 ? 7.5 : 10)} r {r}: {Clip(v)}{m} | {ms}ms"));
                }
            }
    }

    // ---------- strands ----------
    private static IShape1D Cross(double k, double D, double s, Point3D o)
    {
        Point3D P(double x, double y, double z) => new(s * x + o.X, s * y + o.Y, s * z + o.Z);
        return new Spline([P(-15, -15 * k, D / 2), P(-7.5, -7.5 * k, D / 2), P(0, 0, D / 2), P(7.5, 7.5 * k, D / 2), P(15, 15 * k, D / 2),
            P(24, 8, D / 4), P(28, 0, 0), P(24, -8, -D / 4),
            P(15, -15 * k, -D / 2), P(7.5, -7.5 * k, -D / 2), P(0, 0, -D / 2), P(-7.5, 7.5 * k, -D / 2), P(-15, 15 * k, -D / 2)]);
    }

    // Body 1: the upper strand (first part of the path), body 0 the lower; within 2.5 of the crossing in plan
    private static Classify StrandClassify(double s) => (x, y, z, along) =>
    {
        if (Math.Abs(x) > 2.5 * s || Math.Abs(y) > 2.5 * s) return (0, 0);
        if (along < 0.5) return (1, z < 0.3 * s ? -1 : 0);
        return (0, z > -0.3 * s ? 1 : 0);
    };

    private static double StrandMeasure(Solid raw, double s, Point3D o, double D)
    {
        var f = new Frame(o, new Vector3D(1, 0, 0), new Vector3D(0, 1, 0), new Vector3D(0, 0, 1));
        return Vertical(raw, f, StrandClassify(s), 0.02 * s, 6000, 360).Overlap / s;
    }

    // The strands' closest approach (centrelines), dense then refined
    private static double StrandGap(IShape1D path)
    {
        int n = 4000;
        var pts = Enumerable.Range(0, n + 1).Select(i => path.PositionAt((double)i / n)).ToArray();
        double best = double.MaxValue; int bi = 0, bj = 0;
        for (int i = 0; i <= n; i++)
            for (int j = i + n / 4; j <= n; j++) { double d = pts[i].DistanceTo(pts[j]); if (d < best) { best = d; bi = i; bj = j; } }
        double a = (double)bi / n, b = (double)bj / n, h = 1.0 / n;
        for (int it = 0; it < 80; it++)
        {
            h *= 0.7;
            foreach (var (da, db) in new[] { (h, 0.0), (-h, 0.0), (0.0, h), (0.0, -h), (h, h), (-h, -h), (h, -h), (-h, h) })
            {
                double na = Math.Clamp(a + da, 0, 1), nb = Math.Clamp(b + db, 0, 1);
                double d = path.PositionAt(na).DistanceTo(path.PositionAt(nb));
                if (d < best) { best = d; a = na; b = nb; }
            }
        }
        return best;
    }

    [Theory]
    [InlineData("x1")]
    [InlineData("x1e-3")]
    [InlineData("x1e3")]
    [InlineData("1e4diag")]
    [InlineData("1e6ax")]
    [InlineData("1e6diag")]
    public void Strands(string place)
    {
        var (s, o) = place switch
        {
            "x1" => (1.0, new Point3D(0, 0, 0)),
            "x1e-3" => (1e-3, new Point3D(0, 0, 0)),
            "x1e3" => (1e3, new Point3D(0, 0, 0)),
            "1e4diag" => (1.0, new Point3D(1e4, -1e4, 1e4)),
            "1e6ax" => (1.0, new Point3D(1e6, 0, 0)),
            _ => (1.0, new Point3D(1e6, -1e6, 1e6)),
        };
        bool measure = Environment.GetEnvironmentVariable("SCXREV_MEASURE") == "1";
        foreach (double k in new[] { 1.0, 0.27, 0.04 })
        {
            var path = Cross(k, 0.6, s, o);
            double gap = StrandGap(path);
            foreach (double depth in new[] { -1e-4, -1e-5, -3e-6, 3e-6, 1e-5, 1e-4, 1e-3 })
            {
                double r = (gap + depth * s) / 2;
                var secs = Enumerable.Range(0, 65).Select(i => Ring(path.PlacementAt(i / 64.0), r)).ToList();
                var (v, ms, raw) = KLoft(secs, false, measure && (place == "x1" || place == "1e6diag" || place == "x1e3"));
                string m = raw is null ? "" : FormattableString.Invariant($" | overlap/scale {StrandMeasure(raw.Value, s, o, 0.6):E3}");
                Log("strands", FormattableString.Invariant($"{place} k {k} depth {depth}: {v}{m} | {ms}ms"));
            }
        }
    }

    // ---------- false refusals ----------
    private static string Verdict(Func<Result<ShapeWithHistory<Kerf.Topology.Shape>>> run, out long ms)
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        string line;
        try
        {
            var r = run();
            line = r.IsSuccess ? FormattableString.Invariant($"builds valid {r.Value.Shape.IsValid} vol {r.Value.Shape.Volume:G9}") : "REFUSED " + Clip(r.Error!.Message);
        }
        catch (Exception e) { line = "THROW " + e.GetType().Name + " " + Clip(e.Message); }
        ms = sw.ElapsedMilliseconds;
        return line;
    }

    private static Kerf.Topology.Shape Vertex(Point3D p) => ((IShape)global::Kerf.Construction.ShapeFactory.VertexAt(p)).AsShape();

    [Fact]
    public void Clear()
    {
        var cases = new List<(string, Func<Result<ShapeWithHistory<Kerf.Topology.Shape>>>)>();
        foreach (var (name, s, o) in new[] { ("x1", 1.0, new Point3D(0, 0, 0)), ("x1e-3", 1e-3, new Point3D(0, 0, 0)), ("x1e3", 1e3, new Point3D(0, 0, 0)), ("1e6diag", 1.0, new Point3D(1e6, -1e6, 1e6)) })
        {
            Point3D P(double x, double y, double z) => new(s * x + o.X, s * y + o.Y, s * z + o.Z);
            Placement At(double x, double y, double z) => Placement.Translation(s * x + o.X, s * y + o.Y, s * z + o.Z);
            // a nose cone: circles shrinking to a point (a pole on the face)
            cases.Add(($"cone-to-point {name}", () => global::Kerf.Construction.Sweeps.Loft([Ring(At(0, 0, 0), 3 * s), Ring(At(0, 0, 2), 2.8 * s), Ring(At(0, 0, 4), 2 * s), Ring(At(0, 0, 5), 1 * s), Vertex(P(0, 0, 5.5))])));
            // a bulb: point, circles, point (two poles)
            cases.Add(($"bulb {name}", () => global::Kerf.Construction.Sweeps.Loft([Vertex(P(0, 0, -1)), Ring(At(0, 0, 0), 2 * s), Ring(At(0, 0, 3), 3 * s), Ring(At(0, 0, 6), 1 * s), Vertex(P(0, 0, 7))])));
            // a sphere-like loft of many circles between two points
            cases.Add(($"sphere {name}", () => global::Kerf.Construction.Sweeps.Loft([Vertex(P(0, 0, -5)), .. Enumerable.Range(1, 15).Select(i => { double z = -5 + 10.0 * i / 16; return Ring(At(0, 0, z), s * Math.Sqrt(25 - z * z)); }), Vertex(P(0, 0, 5))])));
            // the helix at r 2.48 (clear by 1.4e-2) and 2.4872; a pinched hourglass
            cases.Add(($"hourglass {name}", () => global::Kerf.Construction.Sweeps.Loft([Ring(At(0, 0, 0), 3 * s), Ring(At(0, 0, 2), 0.01 * s), Ring(At(0, 0, 4), 3 * s)])));
            // ruled twist of squares (a twisted prism)
            cases.Add(($"twist {name}", () => global::Kerf.Construction.Sweeps.Loft([.. Enumerable.Range(0, 9).Select(i => Polygon(At(0, 0, i), 4, 2 * s, i * Math.PI / 16))], new global::Kerf.Construction.LoftOptions { Ruled = false })));
        }

        foreach (var (name, run) in cases)
        {
            string v = Verdict(run, out long ms);
            Log("clear", $"{name}: {v} | {ms}ms");
        }
    }

    // Two legs of one loft side by side (a hairpin with a wide loop), the tubes 'gap' apart (measured across y)
    [Fact]
    public void Hairpin()
    {
        string? only = Environment.GetEnvironmentVariable("SFO_CASE");
        foreach (var (name, s, o) in new[] { ("x1", 1.0, new Point3D(0, 0, 0)), ("x1e-3", 1e-3, new Point3D(0, 0, 0)), ("x1e3", 1e3, new Point3D(0, 0, 0)), ("1e6diag", 1.0, new Point3D(1e6, -1e6, 1e6)), ("x1e3far", 1e3, new Point3D(1e6, -1e6, 1e6)), ("1e4ax", 1.0, new Point3D(1e4, 0, 0)), ("x30", 30.0, new Point3D(0, 0, 0)) })
            foreach (double clear in new[] { 1e-3, 1e-4, 3e-5, 1e-5, -1e-5, -1e-4, -1e-3, -1e-2 })
            {
                if (only is not null && only != FormattableString.Invariant($"{name},{clear}")) continue;
                Point3D P(double x, double y, double z) => new(s * x + o.X, s * y + o.Y, s * z + o.Z);
                var path = new Spline([P(-10, -1, 0), P(-5, -1, 0), P(0, -1, 0), P(6, -5, 0), P(10, 0, 0), P(6, 5, 0), P(0, 1, 0), P(-5, 1, 0), P(-10, 1, 0)]);
                // the legs' least distance over x in [-9, -1]
                double gap = double.MaxValue;
                var a = Enumerable.Range(0, 4001).Select(i => path.PositionAt(i / 4000.0)).ToArray();
                var lo = a.Where(p => (p.X - o.X) / s < -1 && (p.X - o.X) / s > -9 && (p.Y - o.Y) < 0).ToArray();
                var hi = a.Where(p => (p.X - o.X) / s < -1 && (p.X - o.X) / s > -9 && (p.Y - o.Y) > 0).ToArray();
                foreach (var p in lo) foreach (var q in hi) gap = Math.Min(gap, p.DistanceTo(q));
                double r = gap / 2 - clear * s / 2;
                var secs = Enumerable.Range(0, 49).Select(i => Ring(path.PlacementAt(i / 48.0), r)).ToList();
                var (v, ms, raw) = KLoft(secs, false, true);
                string m = "";
                if (raw is not null)
                {
                    var f = Frame.Of(o, new Vector3D(0, 1, 0)); // local (z, x, y)
                    Classify c = (x, y, z, along) =>
                    {
                        if (y > -1.5 * s || y < -8.5 * s) return (0, 0);
                        if (along < 0.35) return (0, z > -1.0 * s ? 1 : 0);
                        if (along > 0.65) return (1, z < 1.0 * s ? -1 : 0);
                        return (0, 0);
                    };
                    m = FormattableString.Invariant($" | overlap/scale {Vertical(raw.Value, f, c, 0.05 * s, 3000, 360).Overlap / s:E3} facetol/scale {FaceTol(raw.Value) / s:E2}");
                }
                Log("hairpin", FormattableString.Invariant($"{name} clear {clear}: {v}{m} | {ms}ms"));
            }
    }

    // SFO: the hairpin with its rings turned about the path, so the seam is off the contact line by 'turn' degrees
    [Theory]
    [InlineData("x1")]
    [InlineData("x1e3")]
    [InlineData("1e6diag")]
    [InlineData("x1e-3")]
    public void HairpinTurned(string place)
    {
        var (s, o) = place switch { "x1" => (1.0, new Point3D(0, 0, 0)), "x1e3" => (1e3, new Point3D(0, 0, 0)), "x1e-3" => (1e-3, new Point3D(0, 0, 0)), _ => (1.0, new Point3D(1e6, -1e6, 1e6)) };
        string? only = Environment.GetEnvironmentVariable("SFO_CASE");
        foreach (double turn in new[] { 0.0, 0.01, 1.0, 7.5, 15.0, 30.0, 37.0, 90.0, 180.0, 359.0 })
            foreach (bool ruled in new[] { false, true })
            foreach (double clear in new[] { 1e-3, 1e-4, 7e-5, 5.5e-5, 4.5e-5, 3e-5, 1e-5, -1e-4, -1e-2 })
            {
                if (ruled && turn != 0.0 && turn != 37.0) continue;
                if (only is not null && only != FormattableString.Invariant($"{place},{turn},{ruled},{clear}")) continue;
                Point3D P(double x, double y, double z) => new(s * x + o.X, s * y + o.Y, s * z + o.Z);
                var path = new Spline([P(-10, -1, 0), P(-5, -1, 0), P(0, -1, 0), P(6, -5, 0), P(10, 0, 0), P(6, 5, 0), P(0, 1, 0), P(-5, 1, 0), P(-10, 1, 0)]);
                double gap = double.MaxValue;
                var a = Enumerable.Range(0, 4001).Select(i => path.PositionAt(i / 4000.0)).ToArray();
                var lo = a.Where(p => (p.X - o.X) / s < -1 && (p.X - o.X) / s > -9 && (p.Y - o.Y) < 0).ToArray();
                var hi = a.Where(p => (p.X - o.X) / s < -1 && (p.X - o.X) / s > -9 && (p.Y - o.Y) > 0).ToArray();
                foreach (var p in lo) foreach (var q in hi) gap = Math.Min(gap, p.DistanceTo(q));
                double r = gap / 2 - clear * s / 2;
                var secs = Enumerable.Range(0, 49).Select(i => Ring(path.PlacementAt(i / 48.0) * Placement.Rotation(z: Angle.FromDegrees(turn)), r)).ToList();
                var (v, ms, raw) = KLoft(secs, ruled, true);
                string m = "";
                if (raw is not null)
                {
                    var f = Frame.Of(o, new Vector3D(0, 1, 0)); // local (z, x, y)
                    Classify c = (x, y, z, along) =>
                    {
                        if (y > -1.5 * s || y < -8.5 * s) return (0, 0);
                        if (along < 0.35) return (0, z > -1.0 * s ? 1 : 0);
                        if (along > 0.65) return (1, z < 1.0 * s ? -1 : 0);
                        return (0, 0);
                    };
                    m = FormattableString.Invariant($" | overlap/scale {Vertical(raw.Value, f, c, 0.05 * s, 3000, 360).Overlap / s:E3} facetol/scale {FaceTol(raw.Value) / s:E2}");
                }
                Log("hairpinturned", FormattableString.Invariant($"{place} turn {turn} ruled {ruled} clear {clear}: {v}{m} | {ms}ms"));
            }
    }

    // Springs: a circle swept along a helix, clear of the next coil by a little (Modeling Sweep), at scales and places
    [Fact]
    public void Springs()
    {
        foreach (var (name, s, c) in new[] { ("x1", 1.0, new Point3D(0, 0, 0)), ("x1e-3", 1e-3, new Point3D(0, 0, 0)), ("x1e3", 1e3, new Point3D(0, 0, 0)), ("1e6diag", 1.0, new Point3D(1e6, -1e6, 1e6)) })
            foreach (double r in new[] { 2.3, 2.45, 2.48, 2.4872, 2.4885, 2.49, 2.5 })
            {
                var helix = new Helix(5 * s, 20 * s, 8 * s, c);
                string v;
                var sw = System.Diagnostics.Stopwatch.StartNew();
                try
                {
                    var swept = Sweep(helix.PlacementAt(0) * new Circle(r * s), helix);
                    v = swept.IsSuccess ? FormattableString.Invariant($"builds valid {swept.Value.Shape.IsValid}") : "REFUSED " + Clip(swept.Error!.Message);
                }
                catch (Exception e) { v = "THROW " + e.GetType().Name + " " + Clip(e.Message); }
                Log("springs", FormattableString.Invariant($"{name} r {r}: {v} | {sw.ElapsedMilliseconds}ms"));
            }
    }
}
