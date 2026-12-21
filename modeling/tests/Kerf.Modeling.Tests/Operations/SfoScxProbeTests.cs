using static Kerf.Modeling.Operations;
namespace Kerf.Modeling.Tests;
using Kerf.Modeling;

// Review 2 of lane SWX: base (SurfaceFolds from 39866c30e) against head de7c13f7f, case by case
public class ScxProbeTests
{
    private const string Dir = @"C:\Users\jpdca\AppData\Local\Temp\claude\e68f87fa447475fa\3b97f818-dc64-452e-b730-a7c0b672d5da\scratchpad\sfo";
    private static string Tag => Environment.GetEnvironmentVariable("SCX_TAG") ?? "head";
    private static void Log(string file, string line) => System.IO.File.AppendAllText(System.IO.Path.Combine(Dir, $"scx-{file}-{Tag}.txt"), line + "\n");

    private static string Clip(string s) => s.Length > 150 ? s[..150] : s;

    private static string Verdict(Func<(bool Ok, double Volume, bool Valid, string Error)> run, out long ms)
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        string line;
        try
        {
            var (ok, vol, valid, error) = run();
            line = ok ? FormattableString.Invariant($"ok {vol:R} valid {valid}") : Clip(error);
        }
        catch (Exception e) { line = "THROW " + e.GetType().Name + " " + Clip(e.Message); }
        ms = sw.ElapsedMilliseconds;
        return line;
    }

    private static (bool, double, bool, string) KLoft(IEnumerable<Kerf.Topology.Shape> sections, bool ruled = false)
    {
        var lofted = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = ruled });
        if (!lofted.IsSuccess) return (false, 0, false, lofted.Error!.Code.Value + " " + lofted.Error.Message);
        var s = (Solid)lofted.Value.Shape;
        return (true, s.Volume, s.IsValid, "");
    }

    private static (bool, double, bool, string) Swp(Sketch section, IShape1D path, double? tol)
    {
        var swept = Sweep(section, path, new ModelSweepOptions { Tolerance = tol });
        if (!swept.IsSuccess) return (false, 0, false, swept.Error!.Code.Value + " " + swept.Error.Message);
        return (true, swept.Value.Shape.Volume, swept.Value.Shape.IsValid, "");
    }

    // A closed wire in the section plane: kind circle / square (corners at r, one corner toward +x) / square45 / hexagon / spline (wobbly)
    private static Kerf.Topology.Shape Section(Placement at, string kind, double r)
    {
        if (kind == "spline")
        {
            var sp = new Spline(Enumerable.Range(0, 9).Select(k => { double a = 2 * Math.PI * k / 9; double rr = r * (1 + 0.04 * Math.Cos(3 * a)); return new Point3D(rr * Math.Cos(a), rr * Math.Sin(a), 0); }), periodic: true);
            return global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(((IShape)(at * sp)).AsShape().Edges()).Value;
        }
        BaseWireObject wire = kind switch
        {
            "square" => new Polyline(Enumerable.Range(0, 4).Select(k => new Point3D(r * Math.Cos(k * Math.PI / 2), r * Math.Sin(k * Math.PI / 2), 0)), close: true),
            "square45" => new Polyline(Enumerable.Range(0, 4).Select(k => new Point3D(r * Math.Cos(k * Math.PI / 2 + Math.PI / 4), r * Math.Sin(k * Math.PI / 2 + Math.PI / 4), 0)), close: true),
            "hexagon" => new Polyline(Enumerable.Range(0, 6).Select(k => new Point3D(r * Math.Cos(k * Math.PI / 3), r * Math.Sin(k * Math.PI / 3), 0)), close: true),
            _ => throw new ArgumentException(kind),
        };
        return ((IShape)(at * wire)).AsShape();
    }

    private static Kerf.Topology.Shape CircleSection(Placement at, double r)
    {
        Frame3D f = at * Frame3D.XY;
        return global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(f, r)).Value]).Value;
    }

    internal static Kerf.Topology.Shape Sec(Placement at, string kind, double r) => kind == "circle" ? CircleSection(at, r) : Section(at, kind, r);

    // Closed form: the helix's coils' closest approach (double normal), by dense search then refining
    private static double CoilGap(double pitch, double radius)
    {
        double c = pitch / (2 * Math.PI);
        double D(double t) => Math.Sqrt(2 * radius * radius * (1 - Math.Cos(t)) + c * c * t * t);
        double lo = Math.PI, hi = 3 * Math.PI;
        for (int k = 0; k < 200; k++) { double m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3; if (D(m1) < D(m2)) hi = m2; else lo = m1; }
        return D(0.5 * (lo + hi));
    }

    [Fact]
    public void HelixLofts()
    {
        double gap = CoilGap(5, 8);
        Log("helix", FormattableString.Invariant($"coil gap {gap:R} half {gap / 2:R}"));
        foreach (string kind in new[] { "circle", "spline" })
        foreach (int perTurn in new[] { 8, 16 })
        foreach (double depth in new[] { -1e-4, 1e-5, 3e-5, 1e-4, 3e-4, 1e-3, 3e-3, 3e-2 })
        {
            double r = (gap + depth) / 2;
            var helix = new Helix(5, 20, 8);
            int n = 4 * perTurn;
            var line = Verdict(() => KLoft(Enumerable.Range(0, n + 1).Select(k => Sec(helix.PlacementAt((double)k / n), kind, r))), out long ms);
            Log("helix", FormattableString.Invariant($"loft {kind} perTurn {perTurn} depth {depth} r {r:R}: {line} | {ms}ms"));
        }
    }

    [Fact]
    public void HelixPolyLofts()
    {
        foreach (string kind in new[] { "square", "square45", "hexagon" })
        foreach (double r in new[] { 2.4, 2.48, 2.49, 2.5, 2.55, 2.7, 2.9 })
        {
            var helix = new Helix(5, 20, 8);
            int n = 32;
            var line = Verdict(() => KLoft(Enumerable.Range(0, n + 1).Select(k => Sec(helix.PlacementAt((double)k / n), kind, r)), ruled: false), out long ms);
            Log("helixpoly", FormattableString.Invariant($"loft {kind} r {r}: {line} | {ms}ms"));
        }
    }

    [Fact]
    public void HelixScaleLofts()
    {
        double gap = CoilGap(5, 8);
        foreach (var (name, s, far) in new[] { ("x1e-3", 1e-3, 0.0), ("x1e3", 1e3, 0.0), ("far1e6", 1.0, 1e6) })
        foreach (string kind in new[] { "circle", "spline" })
        foreach (double depth in new[] { -1e-4, 3e-5, 3e-4, 3e-3 })
        {
            double r = (gap + depth) / 2 * s;
            var helix = new Helix(5 * s, 20 * s, 8 * s, new Point3D(far, -far, far));
            int n = 32;
            var line = Verdict(() => KLoft(Enumerable.Range(0, n + 1).Select(k => Sec(helix.PlacementAt((double)k / n), kind, r))), out long ms);
            Log("helixscale", FormattableString.Invariant($"loft {name} {kind} depth {depth}(x scale) r {r:R}: {line} | {ms}ms"));
        }
    }

    // Two near-straight strands crossing in plan at angle 2·atan(k), D apart in z at the crossing, joined by a wide loop
    internal static IShape1D CrossPath(double k, double D, double s, double far) => Cross(k, D, s, far);
    internal static double Gap(IShape1D path) => StrandGap(path, 1);

    private static IShape1D Cross(double k, double D, double s, double far)
    {
        Point3D P(double x, double y, double z) => new(s * x + far, s * y - far, s * z + far);
        return new Spline([P(-15, -15 * k, D / 2), P(-7.5, -7.5 * k, D / 2), P(0, 0, D / 2), P(7.5, 7.5 * k, D / 2), P(15, 15 * k, D / 2),
            P(24, 8, D / 4), P(28, 0, 0), P(24, -8, -D / 4),
            P(15, -15 * k, -D / 2), P(7.5, -7.5 * k, -D / 2), P(0, 0, -D / 2), P(-7.5, 7.5 * k, -D / 2), P(-15, 15 * k, -D / 2)]);
    }

    // Independent: the strands' closest approach, by dense sampling then golden refinement, over points more than 10 apart along the path
    private static double StrandGap(IShape1D path, double s)
    {
        int n = 4000;
        var pts = Enumerable.Range(0, n + 1).Select(i => path.PositionAt((double)i / n)).ToArray();
        double best = double.MaxValue; int bi = 0, bj = 0;
        for (int i = 0; i <= n; i++)
            for (int j = i + n / 4; j <= n; j++)
            {
                double d = pts[i].DistanceTo(pts[j]);
                if (d < best) { best = d; bi = i; bj = j; }
            }
        double a = (double)bi / n, b = (double)bj / n, h = 1.0 / n;
        for (int it = 0; it < 60; it++)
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

    [Fact]
    public void CrossingLofts()
    {
        foreach (var (name, s, far) in new[] { ("x1", 1.0, 0.0), ("x1e-3", 1e-3, 0.0), ("x1e3", 1e3, 0.0), ("far1e6", 1.0, 1e6) })
        foreach (double k in new[] { 1.0, 0.27, 0.1, 0.04 })
        {
            if (name != "x1" && k != 1.0 && k != 0.04) continue;
            var path = Cross(k, 0.6, s, far);
            double d = StrandGap(path, s);
            foreach (string kind in name == "x1" ? new[] { "circle", "spline", "square45" } : new[] { "circle" })
            foreach (double depth in new[] { -1e-3, 1e-5, 1e-4, 1e-3, 1e-2 })
            {
                double r = (d + depth * s) / 2;
                int n = 64;
                var line = Verdict(() => KLoft(Enumerable.Range(0, n + 1).Select(i => Sec(path.PlacementAt((double)i / n), kind, r))), out long ms);
                Log("cross", FormattableString.Invariant($"loft {name} k {k} gap {d / s:R} {kind} depth {depth} r {r:R}: {line} | {ms}ms"));
                if (kind == "circle" && name == "x1")
                {
                    var line2 = Verdict(() => Swp(path.PlacementAt(0) * new Circle(r), path, null), out long ms2);
                    Log("cross", FormattableString.Invariant($"sweep {name} k {k} circle depth {depth} r {r:R}: {line2} | {ms2}ms"));
                }
            }
        }
    }

    private static IShape1D Loop(double s = 1) =>
        new Spline([new Point3D(20 * s, 0, 0), new Point3D(0, 10 * s, 8 * s), new Point3D(-20 * s, 0, 3 * s), new Point3D(0, -10 * s, -6 * s), new Point3D(5 * s, -3 * s, 10 * s)], periodic: true);

    [Fact]
    public void LoopSample()
    {
        var sections = new (string, Sketch)[]
        {
            ("square", new Rectangle(0.2, 0.2)), ("flat", new Rectangle(0.3, 0.1)), ("tall", new Rectangle(0.1, 0.3)),
            ("hexagon", new RegularPolygon(0.12, 6)), ("triangle", new RegularPolygon(0.15, 3)), ("circle", new Circle(0.1)),
            ("ellipse", new Ellipse(0.15, 0.08)), ("L", new Rectangle(0.2, 0.05) + Placement.Translation(-0.075, 0.075) * new Rectangle(0.05, 0.2)),
            ("U", new Rectangle(0.24, 0.04) + Placement.Translation(-0.1, 0.08) * new Rectangle(0.04, 0.2) + Placement.Translation(0.1, 0.08) * new Rectangle(0.04, 0.2)),
        };
        foreach (var (name, sk) in sections)
        foreach (double off in new[] { 0.5, 0.6, 0.7 })
        foreach (double? tol in new double?[] { null, 1e-4, 5e-6, 1.5e-6, 1e-7 })
        {
            var loop = Loop();
            var line = Verdict(() => Swp(loop.PlacementAt(0) * (Placement.Translation(off, 0) * sk), loop, tol), out long ms);
            Log("loop", FormattableString.Invariant($"{name} off {off} tol {tol?.ToString() ?? "default"}: {line} | {ms}ms"));
        }
    }

    [Fact]
    public void CancelPrompt()
    {
        var loop = Loop();
        foreach (double limit in new[] { 1.0, 3.0 })
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            string what = "none";
            try
            {
                using (Kerf.Cancellation.Within(TimeSpan.FromSeconds(limit)))
                {
                    Sweep(loop.PlacementAt(0) * (Placement.Translation(0.6, 0) * new RegularPolygon(0.05, 64)), loop);
                }
            }
            catch (Exception e) { what = e.GetType().Name; }
            Log("cancel", FormattableString.Invariant($"limit {limit}s: {what} after {sw.ElapsedMilliseconds}ms"));
        }
    }
}
