// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Decision 2884, round 6: how much of an arc edge a 2D fillet or chamfer leaves, or how far past it it runs, is
/// measured along the arc. Round 5 measured the straight line from the corner, which on a semicircle chamfered from both
/// ends all but to its middle said 1.57 of its 15.7 was left. Each case's true gap is worked out here apart from the code
/// under test: a chamfer's distances are along the arc, so it leaves the arc's length less the two; a fillet's tangent
/// point on the arc is where its circle, a radius in from the line and the arc, touches the arc.
/// </summary>
public class Fillet2DArcEdgeSweepTests(ITestOutputHelper output)
{
    private const double Tolerance = 1e-7;

    private static readonly double[] Epsilons = [0.1, 5e-9, 1e-9, 0, -1e-9, -5e-9];

    // A corner between an arc of the circle about O of radius R and a line from the corner to Far; Inside a point inside
    private sealed record ArcCorner(Point3D At, Point3D Far, Point3D Inside);

    private sealed record Case(string Name, Face Face, Point3D Centre, double Radius, double ArcLength, ArcCorner[] Corners);

    private static Edge Line(Point3D a, Point3D b) => Edge.Line(a, b).Value;

    // An arc of φ degrees about the origin, radius 5, from -φ/2 to φ/2, closed by lines through (-30, 0, 0)
    private static Case ArcFace(double degrees)
    {
        double half = degrees * Math.PI / 360, r = 5;
        var a = new Point3D(r * Math.Cos(-half), r * Math.Sin(-half), 0);
        var b = new Point3D(r * Math.Cos(half), r * Math.Sin(half), 0);
        // the closing lines long enough that a chamfer's distance along them never passes their length
        var p = new Point3D(-30, 0, 0);
        Edge arc = Edge.Arc(new Circle3D(Frame3D.World, r), Angle.FromRadians(-half), Angle.FromRadians(half)).Value;
        Face face = Face.FromWire(Wire.FromEdges([arc, Line(b, p), Line(p, a)]).Value).Value;
        var inside = new Point3D(-1, 0, 0);
        return new(string.Create(CultureInfo.InvariantCulture, $"arc of {degrees}°"), face, Point3D.Origin, r, r * 2 * half,
                   [new(a, p, inside), new(b, p, inside)]);
    }

    // The reviewer's: a 10 square whose top is a semicircle about (5, 10) of radius 5
    private static Case Semicircle()
    {
        var o = new Point3D(5, 10, 0);
        Edge arc = Edge.Arc(new Circle3D(new Frame3D(o, Direction3D.UnitZ), 5), Angle.FromRadians(0), Angle.FromRadians(Math.PI)).Value;
        Face face = Face.FromWire(Wire.FromEdges([Line(new(0, 0, 0), new(10, 0, 0)), Line(new(10, 0, 0), new(10, 10, 0)), arc,
                                                  Line(new(0, 10, 0), new(0, 0, 0))]).Value).Value;
        var inside = new Point3D(5, 5, 0);
        return new("semicircle on a square", face, o, 5, 5 * Math.PI,
                   [new(new(10, 10, 0), new(10, 0, 0), inside), new(new(0, 10, 0), new(0, 0, 0), inside)]);
    }

    // How far along the arc from the corner a fillet of radius r touches it: its centre a radius in from the line and the
    // arc (the face lies inside the circle there), the touching point on the line from the arc's centre through it
    private static double? FilletAlong(Case c, ArcCorner k, double r)
    {
        var dir = (k.Far - k.At).Normalized();
        var n = new Vector3D(-dir.Y, dir.X, 0);
        if (n.Dot(k.Inside - k.At) < 0)
        {
            n = -n;
        }
        Vector3D m = (k.At + n * r) - c.Centre;
        double b = m.Dot(dir), cc = m.Dot(m) - (c.Radius - r) * (c.Radius - r), disc = b * b - cc;
        if (disc < 0 || r >= c.Radius)
        {
            return null;
        }
        // The fillet touches the line on it, towards its far end: the nearer root ahead of the corner
        double t1 = -b + Math.Sqrt(disc), t2 = -b - Math.Sqrt(disc);
        double t = t2 > 0 ? t2 : t1;
        if (t <= 0)
        {
            return null;
        }
        Point3D q = k.At + n * r + dir * t;
        Vector3D toCorner = k.At - c.Centre, toTouch = q - c.Centre;
        return c.Radius * toCorner.AngleTo(toTouch).Radians;
    }

    private static double? FilletGap(Case c, double r) =>
        FilletAlong(c, c.Corners[0], r) is { } first && FilletAlong(c, c.Corners[1], r) is { } second ? c.ArcLength - first - second : null;

    // The radius at which the fillets at the arc's two ends just meet, or null where none is found: a scan up from small
    // radii to the first that leaves nothing (or has no fillet), then bisection, each loop bounded
    private static double? Meeting(Case c)
    {
        double lo = 0, hi = 0;
        for (double r = 1e-4; r < c.Radius; r *= 1.05)
        {
            if (FilletGap(c, r) is { } gap && gap > 0)
            {
                lo = r;
            }
            else if (lo > 0)
            {
                hi = r;
                break;
            }
        }
        if (lo == 0 || hi == 0)
        {
            return null;
        }
        for (int i = 0; i < 200 && hi - lo > hi * 1e-15; i++)
        {
            double mid = (lo + hi) / 2;
            if (FilletGap(c, mid) is { } gap && gap > 0)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }
        return (lo + hi) / 2;
    }

    private static Vertex At(Face f, Point3D p) => f.AllVertices().First(v => v.Point.DistanceTo(p) < 1e-9);

    private static readonly Regex LeaveOnly = new(@"would leave only ([0-9.E+-]+) of");

    // Whether the message agrees with the true gap (less than nought: an overlap), to within the slack the operation's own
    // construction has: a chamfer's ends are at the distances asked, exactly, but a fillet's touching points come from
    // OCCT's tangent-circle solver, solved to the tolerance (Circ2d2TanRad with Confusion), so within that of meeting
    // either wording holds of the arcs it made
    private static string? Disagrees(string message, double gap, double solved)
    {
        if (Math.Abs(gap) < solved)
        {
            return LeaveOnly.Match(message) is { Success: true } within && double.Parse(within.Groups[1].Value, CultureInfo.InvariantCulture) >= 2 * solved
                ? "says it leaves more than the solver's tolerance where the ideal arcs all but meet" : null;
        }
        double slack = 1e-9 + 1e-4 * Math.Abs(gap);
        if (LeaveOnly.Match(message) is { Success: true } m)
        {
            double said = double.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture);
            if (gap < -1e-10)
            {
                return "says it leaves some of an edge it overruns";
            }
            if (Math.Abs(said - gap) > slack)
            {
                return string.Create(CultureInfo.InvariantCulture, $"says it leaves {said}, where {gap:G6} is left");
            }
        }
        if (message.Contains("all but", StringComparison.Ordinal) && gap < -1e-10)
        {
            return "says it all but uses up an edge it overruns";
        }
        if ((message.Contains("past the far end", StringComparison.Ordinal) || message.Contains("overlap", StringComparison.Ordinal)) && gap > 1e-10)
        {
            return string.Create(CultureInfo.InvariantCulture, $"says it overruns an edge of which {gap:G6} is left");
        }
        return message.Contains("Unorientable", StringComparison.Ordinal) ? "OCCT's words" : null;
    }

    private static string? Wrong(Face made)
    {
        double shortest = made.AllEdges().Min(static e => e.IntegrateLength().Value);
        return shortest < Tolerance ? string.Create(CultureInfo.InvariantCulture, $"an edge {shortest:G3} long")
            : made.Validate().IsValid ? null : "invalid";
    }

    [Fact]
    public void How_much_of_an_arc_edge_is_left_or_overrun_is_measured_along_it()
    {
        Case[] cases = [Semicircle(), ArcFace(90), ArcFace(179), ArcFace(181), ArcFace(270)];
        var wrong = new List<string>();
        var table = new StringBuilder("| edge | operation | ε = 0.1 | 5e-9 | 1e-9 | 0 | −1e-9 | −5e-9 |\n|---|---|---|---|---|---|---|---|\n");
        foreach (Case c in cases)
        {
            Vertex[] corners = [.. c.Corners.Select(k => At(c.Face, k.At))];
            double? meeting = Meeting(c);
            foreach (string op in (string[])["chamfer", "fillet"])
            {
                if (op == "fillet" && meeting is null)
                {
                    // No fillet below the arc's own radius meets its twin: the arc runs on smoothly from its lines (the semicircle
                    // on the square, tangency-error), or its corners are too open for fillets smaller than the arc to meet on it
                    table.Append(CultureInfo.InvariantCulture, $"| {c.Name} | {op} | no meeting radius under the arc's; radius 1: {c.Face.Fillet2D(corners, 1).Error?.Code.Value ?? "builds"} | | | | | |\n");
                    continue;
                }
                var row = new List<string>();
                foreach (double epsilon in Epsilons)
                {
                    double size = op == "chamfer" ? c.ArcLength / 2 * (1 - epsilon) : meeting!.Value * (1 - epsilon);
                    double? gap = op == "chamfer" ? c.ArcLength - 2 * size : FilletGap(c, size);
                    string at = string.Create(CultureInfo.InvariantCulture, $"{c.Name} {op} ε {epsilon} size {size:R} gap {gap:G6}");
                    Result<ShapeWithHistory<Face>> made = op == "chamfer" ? c.Face.Chamfer2D(corners, size) : c.Face.Fillet2D(corners, size);
                    if (made.IsSuccess)
                    {
                        if (Wrong(made.Value.Shape) is { } why)
                        {
                            wrong.Add($"{at}: built with {why}");
                        }
                        if (epsilon == 0.1 && gap is { } left)
                        {
                            // Well short, the check that the true gap is what's left: the arc's remaining piece
                            double piece = made.Value.Shape.AllEdges().Where(e => e.ToCurve().TryGetCircle(out Circle3D circle) && Math.Abs(circle.Radius - c.Radius) < 1e-9)
                                                                       .Sum(e => e.IntegrateLength().Value);
                            if (Math.Abs(piece - left) > 1e-7)
                            {
                                wrong.Add(string.Create(CultureInfo.InvariantCulture, $"{at}: the arc's piece left is {piece:G9}, not {left:G9}"));
                            }
                        }
                        row.Add("builds");
                        continue;
                    }
                    string message = made.Error!.Message;
                    output.WriteLine($"{at}: {message}");
                    row.Add(made.Error.Code.Value.Replace("fillet.", "", StringComparison.Ordinal)
                            + (message.Contains("leave only", StringComparison.Ordinal) ? " (leaves)" : message.Contains("past the far end", StringComparison.Ordinal) || message.Contains("overlap", StringComparison.Ordinal) ? " (overruns)" : ""));
                    // Round 7: OCCT's builder failing is said plainly, with the corner, never in OCCT's words
                    if (made.Error.Code.Value.StartsWith("engine.", StringComparison.Ordinal) || message.Contains("not done", StringComparison.Ordinal)
                        || message.Contains("couldn't complete", StringComparison.Ordinal))
                    {
                        wrong.Add($"{at}: OCCT's words: {made.Error.Code} {message}");
                    }
                    if (made.Error.Code == FilletDiagnostics.Failed
                        && (made.Error.Shapes.Length == 0 || !corners.Any(v => v.IsSame(made.Error.Shapes[0]))
                            || !message.Contains("couldn't be built at the corner at (", StringComparison.Ordinal)))
                    {
                        wrong.Add($"{at}: fillet.failed without its corner: {message}");
                    }
                    if (gap is { } g && Disagrees(message, g, op == "fillet" ? 2 * Tolerance : 0) is { } why2)
                    {
                        wrong.Add($"{at}: {why2}: {message}");
                    }
                    if (gap is null && epsilon < 0 && (message.Contains("leave only", StringComparison.Ordinal) || message.Contains("all but", StringComparison.Ordinal)))
                    {
                        wrong.Add($"{at}: past the meeting radius, says it leaves some: {message}");
                    }
                }
                table.Append(CultureInfo.InvariantCulture, $"| {c.Name} | {op} | {string.Join(" | ", row)} |\n");
            }
        }

        // An ellipse arc and a B-spline edge: ChFi2d joins only lines and circles, so each is refused as that, never with
        // a measure of what's left
        Edge ellipse = Edge.FromCurve(new EllipseCurve3D(Frame3D.World, 10, 5), new Interval(0, Math.PI)).Value;
        Face half = Face.FromWire(Wire.FromEdges([ellipse, Line(new(-10, 0, 0), new(10, 0, 0))]).Value).Value;
        var spline = new BSplineCurve3D([new(10, 0, 0), new(10, 6, 0), new(-10, 6, 0), new(-10, 0, 0)], [0, 1], [4, 4], 3);
        Face hump = Face.FromWire(Wire.FromEdges([Edge.FromCurve(spline).Value, Line(new(-10, 0, 0), new(10, 0, 0))]).Value).Value;
        foreach ((string name, Face face) in new[] { ("ellipse arc", half), ("B-spline", hump) })
        {
            Vertex[] ends = [.. face.AllVertices()];
            foreach ((string op, Result<ShapeWithHistory<Face>> made) in new[] { ("chamfer", face.Chamfer2D(ends, 5)), ("fillet", face.Fillet2D(ends, 5)) })
            {
                string outcome = made.IsSuccess ? "builds" : made.Error!.Code.Value.Replace("fillet.", "", StringComparison.Ordinal);
                table.Append(CultureInfo.InvariantCulture, $"| {name} | {op} | {outcome} | | | | | |\n");
                if (made.IsFailure && (made.Error!.Message.Contains("leave only", StringComparison.Ordinal) || made.Error.Message.Contains("all but", StringComparison.Ordinal)))
                {
                    wrong.Add($"{name} {op}: {made.Error.Message}");
                }
            }
        }

        output.WriteLine(table.ToString());
        foreach (string w in wrong)
        {
            output.WriteLine(w);
        }
        if (Environment.GetEnvironmentVariable("KERF_SWEEP_TABLE") is { Length: > 0 } path)
        {
            File.WriteAllText(path + ".arcs.md", table + "\n" + string.Join("\n", wrong));
        }
        Assert.Empty(wrong);
    }

    [Fact]
    public void LengthAlong_measures_along_the_curve_and_past_its_ends()
    {
        // A semicircle of radius 5 from (10, 10) to (0, 10) about (5, 10): its middle is a quarter turn along, 5π/2
        Edge arc = Edge.Arc(new Circle3D(new Frame3D(new Point3D(5, 10, 0), Direction3D.UnitZ), 5), Angle.FromRadians(0), Angle.FromRadians(Math.PI)).Value;
        Vertex start = arc.AllVertices().First(static v => v.Point.DistanceTo(new Point3D(10, 10, 0)) < 1e-9);
        Vertex end = arc.AllVertices().First(static v => v.Point.DistanceTo(new Point3D(0, 10, 0)) < 1e-9);
        Assert.Equal(5 * Math.PI / 2, arc.LengthAlong(start, new Point3D(5, 15, 0))!.Value, 1e-12);
        Assert.Equal(5 * Math.PI / 2, arc.LengthAlong(end, new Point3D(5, 15, 0))!.Value, 1e-12);
        // A thousandth of a radian past the far end, on the circle carried on, and back past the start
        Point3D past = new(5 + 5 * Math.Cos(Math.PI + 1e-3), 10 + 5 * Math.Sin(Math.PI + 1e-3), 0);
        Assert.Equal(5 * (Math.PI + 1e-3), arc.LengthAlong(start, past)!.Value, 1e-12);
        Assert.Equal(-5 * 1e-3, arc.LengthAlong(end, past)!.Value, 1e-12);

        // An arc of 270 degrees, where the straight line isn't monotone: three quarters along is 3/4 of its length
        Edge big = Edge.Arc(new Circle3D(Frame3D.World, 5), Angle.FromRadians(0), Angle.FromRadians(1.5 * Math.PI)).Value;
        Vertex from = big.AllVertices().First(static v => v.Point.DistanceTo(new Point3D(5, 0, 0)) < 1e-9);
        Assert.Equal(5 * 1.25 * Math.PI, big.LengthAlong(from, new Point3D(5 * Math.Cos(1.25 * Math.PI), 5 * Math.Sin(1.25 * Math.PI), 0))!.Value, 1e-12);

        // A bounded B-spline: past its end the point's distance from that end is added
        var spline = new BSplineCurve3D([new(0, 0, 0), new(10, 0, 0)], [0, 1], [2, 2], 1);
        Edge line = Edge.FromCurve(spline).Value;
        Vertex origin = line.AllVertices().First(static v => v.Point.DistanceTo(Point3D.Origin) < 1e-9);
        Assert.Equal(10.5, line.LengthAlong(origin, new Point3D(10.5, 0, 0))!.Value, 1e-12);
        Assert.Equal(-0.5, line.LengthAlong(origin, new Point3D(-0.5, 0, 0))!.Value, 1e-12);
    }
}
