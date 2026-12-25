namespace Kerf.Modeling.Tests.Objects;

using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Modeling;
using Xunit.Abstractions;

/// <summary>
/// Kernel decision 2884, round 6: the wire fillet's measure of how much of a curved edge it leaves, or how far past it
/// it runs, is along the curve. Each case's true gap is worked out here apart from the code under test: on a circular arc
/// from the fillet circle's centre, a radius in from the line and the arc; on an ellipse or a B-spline from where the
/// tangent-arc solver puts the fillet's end, its parameter found by a search of its own and the length by Simpson's rule.
/// The solver's touching points hold to the layer's tolerance, so within twice that of meeting either wording is taken
/// as true of the arcs it made.
/// </summary>
public class Fillet2DArcEdgeSweepTests(ITestOutputHelper output)
{
    private static readonly double[] Epsilons = [0.1, 5e-9, 1e-9, 0, -1e-9, -5e-9];

    private sealed record Case(string Name, Wire Wire, Edge Curved, Point3D[] Corners, Func<Point3D, double, double?> Along);

    private static Point3D P(double x, double y) => new(x, y, 0);

    // A circular arc's corner with a line, inside the circle: how far along the arc from the corner a fillet of radius r
    // touches it
    private static Func<Point3D, double, double?> CircleAlong(Point3D centre, double radius, Func<Point3D, Point3D> lineFar, Point3D inside) => (at, r) =>
    {
        var far = lineFar(at);
        var dir = (far - at).Normalized();
        var n = new Vector3D(-dir.Y, dir.X, 0);
        if (n.Dot(inside - at) < 0)
            n = -n;
        var m = at + n * r - centre;
        double b = m.Dot(dir), c = m.Dot(m) - (radius - r) * (radius - r), disc = b * b - c;
        if (disc < 0 || r >= radius)
            return null;
        // The fillet touches the line on it, towards its far end: the nearer root ahead of the corner
        double t1 = -b + Math.Sqrt(disc), t2 = -b - Math.Sqrt(disc);
        double t = t2 > 0 ? t2 : t1;
        if (t <= 0)
            return null;
        var q = at + n * r + dir * t;
        return radius * (at - centre).AngleTo(q - centre).Radians;
    };

    private static Case ArcCase(double degrees)
    {
        double half = degrees * Math.PI / 360, r = 5;
        Point3D a = P(r * Math.Cos(-half), r * Math.Sin(-half)), b = P(r * Math.Cos(half), r * Math.Sin(half)), p = P(-30, 0);
        var arc = new ThreePointArc(a, P(r, 0), b).Edge;
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([arc, global::Kerf.Construction.ShapeFactory.Line(b, p).Value, global::Kerf.Construction.ShapeFactory.Line(p, a).Value]).Value;
        return new(string.Create(CultureInfo.InvariantCulture, $"arc of {degrees}°"), wire, arc, [a, b], CircleAlong(Point3D.Origin, r, _ => p, P(-1, 0)));
    }

    private static Case Semicircle()
    {
        var arc = new ThreePointArc(P(10, 10), P(5, 15), P(0, 10)).Edge;
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(10, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(P(10, 0), P(10, 10)).Value, arc, global::Kerf.Construction.ShapeFactory.Line(P(0, 10), P(0, 0)).Value]).Value;
        return new("semicircle on a square", wire, arc, [P(10, 10), P(0, 10)],
                   CircleAlong(P(5, 10), 5, at => at.X > 5 ? P(10, 0) : P(0, 0), P(5, 5)));
    }

    // Where on a curved edge the solver puts the fillet's end, and how far along the edge from the corner that is
    private static Func<Point3D, double, double?> SolvedAlong(Wire wire, Edge curved) => (at, r) =>
    {
        var vertex = wire.Vertices().OrderByDistanceTo(at)[0];
        var corner = WireFillet.Analyze(wire, vertex);
        if (WireFillet.Solve(corner, r, out _) is not { } solution)
            return null;
        var end = solution.FilletEdge.Vertices().OrderByDistanceTo(curved)[0].Point;
        Assert.True(curved.TryGetCurve(out var curve, out var range));
        double Distance(double u) => curve.Evaluate(u).DistanceTo(end);
        // The parameter nearest the end: a fine scan, then golden sections about the best
        double best = range.Minimum, bestD = double.MaxValue;
        for (int i = 0; i <= 2000; i++)
        {
            double u = range.Minimum + (range.Maximum - range.Minimum) * i / 2000;
            if (Distance(u) < bestD)
                (best, bestD) = (u, Distance(u));
        }
        double step = (range.Maximum - range.Minimum) / 2000, lo = Math.Max(range.Minimum, best - step), hi = Math.Min(range.Maximum, best + step);
        for (int i = 0; i < 200; i++)
        {
            double m1 = hi - (hi - lo) * 0.618033988749895, m2 = lo + (hi - lo) * 0.618033988749895;
            if (Distance(m1) < Distance(m2))
                hi = m2;
            else
                lo = m1;
        }
        double uEnd = (lo + hi) / 2;
        double uCorner = curve.Evaluate(range.Minimum).DistanceTo(at) < curve.Evaluate(range.Maximum).DistanceTo(at) ? range.Minimum : range.Maximum;
        return Simpson(curve, Math.Min(uCorner, uEnd), Math.Max(uCorner, uEnd));
    };

    private static double Simpson(Kerf.Geometry.Curve3D curve, double a, double b)
    {
        const int n = 20000;
        double h = (b - a) / n, sum = 0;
        for (int i = 0; i <= n; i++)
        {
            double w = i == 0 || i == n ? 1 : i % 2 == 1 ? 4 : 2;
            sum += w * curve.Derivatives(a + i * h, 1).FirstDerivative.Magnitude;
        }
        return sum * h / 3;
    }

    private static Case Ellipse()
    {
        var ellipse = global::Kerf.Construction.ShapeFactory.Arc(new Ellipse3D(Frame3D.XY, 10, 5), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value;
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([ellipse, global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(10, 0)).Value]).Value;
        return new("ellipse arc", wire, ellipse, [P(10, 0), P(-10, 0)], SolvedAlong(wire, ellipse));
    }

    private static Case Spline()
    {
        var spline = new global::Kerf.Modeling.Spline([P(10, 0), P(5, 3), P(-4, 3.5), P(-10, 0)]).Edge;
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([spline, global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(10, 0)).Value]).Value;
        return new("B-spline", wire, spline, [P(10, 0), P(-10, 0)], SolvedAlong(wire, spline));
    }

    private static double? Gap(Case c, double r) =>
        c.Along(c.Corners[0], r) is { } first && c.Along(c.Corners[1], r) is { } second ? c.Curved.Length - first - second : null;

    // The radius at which the fillets at the curve's two ends just meet, or null: a scan up to the first radius that
    // leaves nothing (or has no fillet), then bisection, each loop bounded
    private static double? Meeting(Case c)
    {
        double lo = 0, hi = 0;
        for (double r = 1e-3; r < 50; r *= 1.05)
        {
            if (Gap(c, r) is { } gap && gap > 0)
                lo = r;
            else if (lo > 0)
            {
                hi = r;
                break;
            }
        }
        if (lo == 0 || hi == 0)
            return null;
        for (int i = 0; i < 200 && hi - lo > hi * 1e-15; i++)
        {
            double mid = (lo + hi) / 2;
            if (Gap(c, mid) is { } gap && gap > 0)
                lo = mid;
            else
                hi = mid;
        }
        return (lo + hi) / 2;
    }

    private static readonly Regex LeaveOnly = new(@"would leave only ([0-9.E+-]+) of");
    private static readonly Regex Short = new(@"falls ([0-9.E+-]+) short of");

    [Fact]
    public void How_much_of_a_curved_edge_the_wire_fillet_leaves_or_overruns_is_measured_along_it()
    {
        Case[] cases = [Semicircle(), ArcCase(90), ArcCase(179), ArcCase(181), ArcCase(270), Ellipse(), Spline()];
        var wrong = new List<string>();
        var table = new StringBuilder("| edge | ε = 0.1 | 5e-9 | 1e-9 | 0 | −1e-9 | −5e-9 |\n|---|---|---|---|---|---|---|\n");
        foreach (var c in cases)
        {
            if (Meeting(c) is not { } meeting)
            {
                // The arc runs on smoothly from its lines (the semicircle), or its corners are too open for fillets to meet on it
                table.Append($"| {c.Name} | no meeting radius | | | | | |\n");
                continue;
            }
            var corners = c.Corners.Select(p => c.Wire.Vertices().OrderByDistanceTo(p)[0]).ToList();
            var row = new List<string>();
            foreach (var epsilon in Epsilons)
            {
                var r = meeting * (1 - epsilon);
                var gap = Gap(c, r);
                var at = string.Create(CultureInfo.InvariantCulture, $"{c.Name} ε {epsilon} r {r:R} gap {gap:G6}");
                try
                {
                    var made = c.Wire.Fillet2DOrThrow(r, corners);
                    if (!made.IsValid || made.Edges().Any(e => e.Length < Constants.Tolerance))
                        wrong.Add($"{at}: built wrong");
                    row.Add("builds");
                }
                catch (ModelingException e)
                {
                    var message = e.Error.Message;
                    bool leaves = message.Contains("leave only", StringComparison.Ordinal) || message.Contains("all but", StringComparison.Ordinal);
                    bool overruns = message.Contains("past the far end", StringComparison.Ordinal);
                    row.Add(leaves ? "all but used up" : overruns ? "overruns" : message.Contains("too large", StringComparison.Ordinal) ? "too large"
                            : message.Contains("too small", StringComparison.Ordinal) ? "too small" : "other");
                    if (row[^1] == "other")
                        output.WriteLine($"{at}: {message}");
                    double truth = gap ?? (epsilon < 0 ? -1 : double.NaN);
                    // The tangent-arc solver's touching points are its own, to the layer's tolerance (1e-6), and the second
                    // corner's is solved again on the edge the first left: within twice that of meeting either wording holds
                    // of the arcs it made
                    if (gap is { } within && Math.Abs(within) < 2e-6)
                        continue;
                    if (leaves && truth < -1e-10)
                        wrong.Add($"{at}: past the edge, says it leaves some: {message}");
                    if (overruns && truth > 1e-10)
                        wrong.Add($"{at}: short of the edge, says it overruns: {message}");
                    foreach (var regex in new[] { LeaveOnly, Short })
                        if (gap is { } g && regex.Match(message) is { Success: true } m)
                        {
                            var said = double.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture);
                            if (Math.Abs(said - g) > 1e-9 + 1e-4 * Math.Abs(g))
                                wrong.Add(string.Create(CultureInfo.InvariantCulture, $"{at}: says {said}, where {g:G6} is left: {message}"));
                        }
                    if (message.Contains("too small", StringComparison.Ordinal) && !message.Contains("was shown to build", StringComparison.Ordinal))
                        wrong.Add($"{at}: too small, naming nothing: {message}");
                }
            }
            table.Append($"| {c.Name} | {string.Join(" | ", row)} |\n");
        }
        output.WriteLine(table.ToString());
        foreach (var w in wrong)
            output.WriteLine(w);
        if (Environment.GetEnvironmentVariable("KERF_SWEEP_TABLE") is { Length: > 0 } path)
            File.WriteAllText(path + ".modeling-arcs.md", table + "\n" + string.Join("\n", wrong));
        Assert.Empty(wrong);
    }
}
