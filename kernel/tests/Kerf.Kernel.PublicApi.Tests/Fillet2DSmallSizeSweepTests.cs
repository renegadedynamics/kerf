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
/// Decision 2884, round 3: a 2D fillet or chamfer of any size either builds, every edge it makes or cuts back at least the
/// tolerance long and the face valid, or is refused as too small, any size it names then building. Swept over corners of
/// lines, of a line and an arc and of two arcs, from 2 to 178 degrees and a reflex corner, with sizes from 1e-12 to 1e-4
/// and the reviewer's wedges (k·1e-7·tan(θ/2)).
/// </summary>
public class Fillet2DSmallSizeSweepTests(ITestOutputHelper output)
{
    private const double Tolerance = 1e-7;

    private static readonly double[] Angles = [2, 5, 15, 30, 45, 60, 90, 135, 170, 178];

    private static Edge Line(Point3D a, Point3D b) => Edge.Line(a, b).Value;

    // An arc leaving the origin along (cos θ, sin θ), radius 20, a fifth of a radian long, curving to the left of its way
    // when left is true and to the right otherwise; with its other end
    private static (Edge Arc, Point3D End) Arc(double theta, bool left)
    {
        const double r = 20, sweep = 0.2;
        var way = new Vector3D(Math.Cos(theta), Math.Sin(theta), 0);
        var side = left ? new Vector3D(-way.Y, way.X, 0) : new Vector3D(way.Y, -way.X, 0);
        var centre = new Point3D(side.X * r, side.Y * r, 0);
        var x = new Direction3D(-side.X, -side.Y, 0);
        var normal = left ? Direction3D.UnitZ : new Direction3D(0, 0, -1);
        var circle = new Circle3D(new Frame3D(centre, normal, x), r);
        var end = new Point3D(centre.X + r * (Math.Cos(sweep) * -side.X + Math.Sin(sweep) * way.X),
                              centre.Y + r * (Math.Cos(sweep) * -side.Y + Math.Sin(sweep) * way.Y), 0);
        return (Edge.Arc(circle, Angle.FromRadians(0), Angle.FromRadians(sweep)).Value, end);
    }

    // A face with a corner at the origin between a first edge along +x and a second leaving at θ degrees: lines, a line
    // and an arc, or two arcs (the first curving away below, the second away above)
    private static Result<Face> Corner(string kind, double degrees)
    {
        double t = degrees * Math.PI / 180;
        var o = Point3D.Origin;
        var far = new Point3D(10 * Math.Cos(t), 10 * Math.Sin(t), 0);
        Edge[] edges = kind switch
        {
            "line-line" => [Line(o, new Point3D(10, 0, 0)), Line(new Point3D(10, 0, 0), far), Line(far, o)],
            "line-arc" => LineArc(t),
            _ => ArcArc(t),
        };
        return Face.FromWire(Wire.FromEdges(edges).Value);

        static Edge[] LineArc(double t)
        {
            (Edge arc, Point3D end) = Arc(t, left: true);
            var x = new Point3D(4, 0, 0);
            Point3D away = Away(t);
            return [Line(Point3D.Origin, x), Line(x, away), Line(away, end), arc];
        }

        static Edge[] ArcArc(double t)
        {
            (Edge first, Point3D a) = Arc(0, left: false);
            (Edge second, Point3D b) = Arc(t, left: true);
            Point3D away = Away(t);
            return [first, Line(a, away), Line(away, b), second];
        }

        // A point well inside the corner, on its bisector, for the closing lines to pass through clear of it
        static Point3D Away(double t) => new(30 * Math.Cos(t / 2), 30 * Math.Sin(t / 2), 0);
    }

    // A reflex corner at the origin, of 233 degrees inside
    private static Face Reflex() =>
        Face.FromWire(Wire.Polygon([new(0, 0, 0), new(10, -5, 0), new(10, 10, 0), new(-10, 10, 0), new(-10, -5, 0)], closed: true).Value).Value;

    private static Vertex Origin(Face face) => face.AllVertices().First(static v => v.Point.DistanceTo(Point3D.Origin) < 1e-9);

    // Why a result isn't right, or null: an edge under the tolerance, or the face not valid
    private static string? Wrong(Face made)
    {
        double shortest = made.AllEdges().Min(static e => e.IntegrateLength().Value);
        if (shortest < Tolerance)
        {
            return string.Create(CultureInfo.InvariantCulture, $"an edge {shortest:G3} long");
        }
        return made.Validate().IsValid ? null : "invalid";
    }

    private static readonly Regex Named = new(@"(?:A radius of|A chamfer of) ([0-9.E+-]+)(?: and ([0-9.E+-]+))? was shown to build there\.$");

    [Fact]
    public void Every_size_builds_right_or_is_refused_as_too_small_naming_a_size_that_builds()
    {
        var cases = new List<(string Kind, string Angle, Face Face)>();
        var unmade = new List<string>();
        foreach (string kind in (string[])["line-line", "line-arc", "arc-arc"])
        {
            foreach (double a in Angles)
            {
                Result<Face> face = Corner(kind, a);
                if (face.IsSuccess)
                {
                    cases.Add((kind, a.ToString(CultureInfo.InvariantCulture), face.Value));
                }
                else
                {
                    output.WriteLine($"{kind} {a}: the corner couldn't be made: {face.Error!.Message}");
                    unmade.Add($"{kind} {a}");
                }
            }
        }
        cases.Add(("line-line", "233 (reflex)", Reflex()));

        double[] sizes = [1e-12, 1e-11, 1e-10, 1e-9, 1e-8, 3e-8, 1e-7, 3e-7, 1e-6, 1e-5, 1e-4];
        var wrong = new List<string>();
        var table = new StringBuilder("| corner | angle | operation | built from | refused (named a size) | refused (named none) |\n|---|---|---|---|---|---|\n");
        foreach ((string kind, string angle, Face face) in cases)
        {
            Vertex v = Origin(face);
            double half = double.TryParse(angle, CultureInfo.InvariantCulture, out double deg) ? Math.Tan(deg * Math.PI / 360) : 1;
            double[] all = [.. sizes, .. ((double[])[1.01, 2, 5, 10]).Select(k => k * 1e-7 * half)];
            foreach ((string op, Func<double, Result<ShapeWithHistory<Face>>> make, Func<double, double, Result<ShapeWithHistory<Face>>> again) in
                     new (string, Func<double, Result<ShapeWithHistory<Face>>>, Func<double, double, Result<ShapeWithHistory<Face>>>)[]
                     {
                         ("fillet", s => face.Fillet2D([v], s), (s, _) => face.Fillet2D([v], s)),
                         ("chamfer", s => face.Chamfer2D([v], s), (s, t) => face.Chamfer2D([v], s, t)),
                         ("chamfer 1:2", s => face.Chamfer2D([v], s, 2 * s), (s, t) => face.Chamfer2D([v], s, t)),
                     })
            {
                double? builtFrom = null;
                int namedCount = 0, noneCount = 0;
                foreach (double size in all.Order())
                {
                    string at = string.Create(CultureInfo.InvariantCulture, $"{kind} {angle} {op} {size:G3}");
                    Result<ShapeWithHistory<Face>> made = make(size);
                    if (made.IsSuccess)
                    {
                        if (Wrong(made.Value.Shape) is { } why)
                        {
                            wrong.Add($"{at}: built with {why}");
                        }
                        builtFrom ??= size;
                        continue;
                    }
                    if (made.Error!.Code != FilletDiagnostics.TooSmall)
                    {
                        wrong.Add($"{at}: {made.Error.Code} {made.Error.Message}");
                        continue;
                    }
                    foreach (string occt in (string[])["VERTEX", "not done", "NotDone"])
                    {
                        if (made.Error.Message.Contains(occt, StringComparison.Ordinal))
                        {
                            wrong.Add($"{at}: OCCT's words in \"{made.Error.Message}\"");
                        }
                    }
                    if (Named.Match(made.Error.Message) is { Success: true } m)
                    {
                        namedCount++;
                        double first = double.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture);
                        double second = m.Groups[2].Success ? double.Parse(m.Groups[2].Value, CultureInfo.InvariantCulture) : first;
                        Result<ShapeWithHistory<Face>> named = again(first, second);
                        if (!named.IsSuccess)
                        {
                            wrong.Add($"{at}: named {m.Value}, which fails: {named.Error!.Code} {named.Error.Message}");
                        }
                        else if (Wrong(named.Value.Shape) is { } why)
                        {
                            wrong.Add($"{at}: named {m.Value}, which builds with {why}");
                        }
                    }
                    else
                    {
                        noneCount++;
                    }
                }
                table.Append(CultureInfo.InvariantCulture,
                    $"| {kind} | {angle} | {op} | {(builtFrom is { } b ? b.ToString("G3", CultureInfo.InvariantCulture) : "none")} | {namedCount} | {noneCount} |\n");
            }
        }

        output.WriteLine(table.ToString());
        foreach (string w in wrong)
        {
            output.WriteLine(w);
        }
        if (Environment.GetEnvironmentVariable("KERF_SWEEP_TABLE") is { Length: > 0 } path)
        {
            File.WriteAllText(path, table + "\n" + string.Join("\n", wrong));
        }
        Assert.Empty(wrong);
        Assert.Empty(unmade);
    }

    [Fact]
    public void A_size_that_all_but_uses_an_edge_up_builds_right_or_says_so_in_plain_words()
    {
        // Round 4: sizes a hundred-millionth, a ten-millionth and a millionth short of using an edge up, at one corner and at
        // all, on a 10 square and a 10 by 2 rectangle (whose short sides take 1 from each end). Each builds with every
        // edge at least the tolerance and a valid face, or fails in plain words, never OCCT's ("Unorientable"), and never
        // calling the size too small unless it names a larger one that then builds
        Face square = Face.FromWire(ConstructionTests.Square(10)).Value;
        Face rectangle = Face.FromWire(Wire.Polygon([new(0, 0, 0), new(10, 0, 0), new(10, 2, 0), new(0, 2, 0)], closed: true).Value).Value;
        Vertex Near(Face f, Point3D p) => f.AllVertices().First(v => v.Point.DistanceTo(p) < 1e-9);
        var cases = new (string Name, Face Face, Vertex[] Corners, double Uses)[]
        {
            ("square, one corner", square, [Near(square, new Point3D(10, 0, 0))], 10),
            ("square, all corners", square, [.. square.AllVertices()], 5),
            ("rectangle, a short side's corners", rectangle, [Near(rectangle, new Point3D(10, 0, 0)), Near(rectangle, new Point3D(10, 2, 0))], 1),
            ("rectangle, all corners", rectangle, [.. rectangle.AllVertices()], 1),
            ("rectangle, one corner, its short side", rectangle, [Near(rectangle, new Point3D(10, 0, 0))], 2),
        };
        var wrong = new List<string>();
        var table = new StringBuilder("| case | operation | 1 − 1e-8 | 1 − 1e-7 | 1 − 1e-6 | exactly | 1 + 1e-8 | 1 + 1e-7 |\n|---|---|---|---|---|---|---|---|\n");
        foreach ((string name, Face face, Vertex[] corners, double uses) in cases)
        {
            foreach ((string op, Func<double, Result<ShapeWithHistory<Face>>> make) in new (string, Func<double, Result<ShapeWithHistory<Face>>>)[]
                     {
                         ("fillet", s => face.Fillet2D(corners, s)),
                         ("chamfer", s => face.Chamfer2D(corners, s)),
                     })
            {
                var row = new List<string>();
                foreach (double size in (double[])[uses * (1 - 1e-8), uses * (1 - 1e-7), uses * (1 - 1e-6), uses, uses * (1 + 1e-8), uses * (1 + 1e-7)])
                {
                    string at = string.Create(CultureInfo.InvariantCulture, $"{name} {op} {size:R}");
                    Result<ShapeWithHistory<Face>> made = make(size);
                    if (made.IsSuccess)
                    {
                        if (Wrong(made.Value.Shape) is { } why)
                        {
                            wrong.Add($"{at}: built with {why}");
                        }
                        row.Add("builds");
                        continue;
                    }
                    string message = made.Error!.Message;
                    row.Add(made.Error.Code.Value);
                    if (message.Contains("Unorientable", StringComparison.Ordinal) || message.Contains("not done", StringComparison.Ordinal))
                    {
                        wrong.Add($"{at}: OCCT's words: {message}");
                    }
                    if (size > uses && (message.Contains("leave only", StringComparison.Ordinal) || message.Contains("all but", StringComparison.Ordinal)))
                    {
                        wrong.Add($"{at}: past the edge, said to leave some of it: {message}");
                    }
                    if (message.Contains("too small", StringComparison.Ordinal))
                    {
                        if (Named.Match(message) is not { Success: true } m)
                        {
                            wrong.Add($"{at}: too small with no size shown to build: {message}");
                        }
                        else
                        {
                            double first = double.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture);
                            if (!make(first).IsSuccess)
                            {
                                wrong.Add($"{at}: named {first}, which fails");
                            }
                        }
                    }
                }
                table.Append(CultureInfo.InvariantCulture, $"| {name} | {op} | {string.Join(" | ", row)} |\n");
            }
        }

        output.WriteLine(table.ToString());
        foreach (string w in wrong)
        {
            output.WriteLine(w);
        }
        if (Environment.GetEnvironmentVariable("KERF_SWEEP_TABLE") is { Length: > 0 } path)
        {
            File.WriteAllText(path + ".near.md", table + "\n" + string.Join("\n", wrong));
        }
        Assert.Empty(wrong);
    }
}
