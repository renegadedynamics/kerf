using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    // How many points of the outer wires' pairing carry a hole's center from one section to the next
    private const int HoleCarry = 256;
    // A hole's partner must lie nearer its carried center than this share of the next nearest, both ways
    private const double HoleRatio = 0.5;

    /// <summary>
    /// The connectors given, sorted by the loop each joins (decision 3249): a connector whose points lie nearer a hole of
    /// their sections than the outer wires joins those holes, and says which hole of the next section is which; any other
    /// (a vertex named, or a point on the outer wires) joins the outer wires. Each hole connector is its pair's section and
    /// the holes it joins.
    /// </summary>
    private static (List<LoftConnector> Outer, List<(LoftConnector Connector, int From, int To)> Holes) RouteConnectors(
        List<Section> outer, List<List<Section>> holes, ModelLoftOptions options, LoftPairing pairing)
    {
        var k = outer.Count;
        var pairs = options.Closed ? k : k - 1;
        var (onOuter, onHoles) = (new List<LoftConnector>(), new List<(LoftConnector, int, int)>());
        // The hole a point is nearest, or -1 where the outer wire is nearer
        int Nearest(int s, Point3D p)
        {
            var (best, which) = (outer[s].Project(p, pairing).Distance, -1);
            for (int h = 0; h < holes[s].Count; h++)
            {
                var d = holes[s][h].Project(p, pairing).Distance;
                if (d < best)
                    (best, which) = (d, h);
            }
            return which;
        }
        foreach (var connector in options.Connectors)
        {
            if (connector.Section < 0 || connector.Section >= pairs || connector.From is not SectionPoint.Near from)
            {
                onOuter.Add(connector);
                continue;
            }
            var next = (connector.Section + 1) % k;
            var a = holes[connector.Section].Count > 0 ? Nearest(connector.Section, from.Point) : -1;
            var b = connector.To is SectionPoint.Near to && holes[next].Count > 0 ? Nearest(next, to.Point) : -1;
            if (a < 0 && b < 0)
                onOuter.Add(connector);
            else if (a >= 0 && b >= 0)
                onHoles.Add((connector, a, b));
            else
                throw Refusal(ModelingDiagnostics.LoftPointOffSection, string.Create(CultureInfo.InvariantCulture,
                    $"A connector from section {connector.Section + 1} joins {(a >= 0 ? "a hole" : "the outer wire")} to {(b >= 0 ? "a hole" : "the outer wire")} of section {next + 1}: a connector joins two holes or two outer wires."),
                    [("section", connector.Section)], outer[connector.Section].Given, outer[next].Given);
        }
        return (onOuter, onHoles);
    }

    /// <summary>
    /// The holes' chains (decision 3249): each hole of the first section followed through the sections, its partner in
    /// the next section the hole its center is carried nearest by the outer wires' own pairing (mean value coordinates
    /// over that pairing's points, which follow the outer's shape as it moves, turns, grows and leans), mutually, and by
    /// at least twice the next nearest both ways; or the hole a connector joins it to. Each chain lists its hole of each
    /// section. Sections whose hole counts differ fail with <see cref="ConstructionDiagnostics.LoftSectionsDiffer"/>; holes
    /// that can't be told apart, with <see cref="ModelingDiagnostics.LoftHolesAmbiguous"/>.
    /// </summary>
    private static List<int[]> HoleChains(List<Section> outer, List<List<Section>> holes, Correspondence c,
                                          List<(LoftConnector Connector, int From, int To)> joined, LoftPairing pairing, bool closed)
    {
        var k = outer.Count;
        var n = holes[0].Count;
        for (int s = 1; s < k; s++)
            if (holes[s].Count != n)
                throw Failures.Failed([Diagnostic.Error(ConstructionDiagnostics.LoftSectionsDiffer, string.Create(CultureInfo.InvariantCulture,
                    $"The loft's sections have different numbers of holes: section 1 has {n} and section {s + 1} has {holes[s].Count}, and a loft carries each hole through every section."))
                    .WithValue("section", s).WithValue("holes", holes[s].Count).WithValue("first-holes", n).WithShapes(outer[0].Given, outer[s].Given)]);
        if (n == 0)
            return [];
        var pairs = closed ? k : k - 1;
        // Each pair's partner of each hole of its first section
        var partner = new int[pairs][];
        for (int p = 0; p < pairs; p++)
        {
            var (a, b) = (p, (p + 1) % k);
            var match = Enumerable.Repeat(-1, n).ToArray();
            var taken = new bool[n];
            foreach (var (connector, from, to) in joined.Where(x => x.Connector.Section == p))
            {
                if ((match[from] >= 0 && match[from] != to) || (match[from] != to && taken[to]))
                    throw Refusal(ModelingDiagnostics.LoftConnectorsCross, string.Create(CultureInfo.InvariantCulture,
                        $"Connectors between sections {a + 1} and {b + 1} join one hole to two, so which hole is which can't be told."),
                        [("section", p), ("hole", from)], outer[a].Given, outer[b].Given);
                (match[from], taken[to]) = (to, true);
            }
            var free = Enumerable.Range(0, n).Where(h => match[h] < 0).ToList();
            var open = Enumerable.Range(0, n).Where(h => !taken[h]).ToList();
            if (free.Count == 1)
                match[free[0]] = open[0];
            else if (free.Count > 1)
            {
                // The outer wires' pairing, sampled: each point of the first section and its partner on the next
                var (from, to) = (new Point3D[HoleCarry], new Point3D[HoleCarry]);
                for (int i = 0; i < HoleCarry; i++)
                {
                    var here = c.ToSection(p, (double)i / HoleCarry);
                    (from[i], to[i]) = (outer[a].AtFraction(here, pairing), outer[b].AtFraction(c.Map(p, here), pairing));
                }
                var forward = free.Select(h => Carried(from, to, outer[a], holes[a][h].Centroid)).ToList();
                var backward = open.Select(h => Carried(to, from, outer[b], holes[b][h].Centroid)).ToList();
                // Each hole's nearest among the others' and its ratio to the next nearest
                (int Nearest, double Ratio) Closest(Point3D x, List<int> among, List<Section> targets)
                {
                    var d = among.Select(h => x.DistanceTo(targets[h].Centroid)).ToList();
                    var best = d.IndexOf(d.Min());
                    var second = d.Where((_, i) => i != best).Min();
                    return (best, second > 0 ? d[best] / second : double.PositiveInfinity);
                }
                var ahead = forward.Select(x => Closest(x, open, holes[b])).ToList();
                var behind = backward.Select(x => Closest(x, free, holes[a])).ToList();
                for (int i = 0; i < free.Count; i++)
                {
                    var (j, ratio) = ahead[i];
                    var (back, backRatio) = behind[j];
                    var worst = Math.Max(ratio, backRatio);
                    if (back != i || !(worst <= HoleRatio))
                        throw Refusal(ModelingDiagnostics.LoftHolesAmbiguous, string.Create(CultureInfo.InvariantCulture,
                            $"Hole {free[i] + 1} of section {a + 1} can't be told from the next section's holes: carried along the outer wires, it lies {(back != i ? "nearest a hole that lies nearest another" : $"{worst:G3} of the way to the next nearest as to the nearest, past {HoleRatio:G2}")}. Join it to its partner with a connector."),
                            [("section", p), ("hole", free[i]), ("ratio", worst)], outer[a].Given, outer[b].Given);
                    match[free[i]] = open[j];
                }
            }
            partner[p] = match;
        }
        // Followed from the first section; round a ring, each hole must come back to itself
        var chains = new List<int[]>();
        for (int h = 0; h < n; h++)
        {
            var chain = new int[k];
            chain[0] = h;
            for (int s = 1; s < k; s++)
                chain[s] = partner[s - 1][chain[s - 1]];
            if (closed && partner[k - 1][chain[k - 1]] != h)
                throw Refusal(ModelingDiagnostics.LoftRingTwisted, string.Create(CultureInfo.InvariantCulture,
                    $"Followed round the ring, hole {h + 1} of the first section comes back as hole {partner[k - 1][chain[k - 1]] + 1}, so the loft can't close: join the holes alike round the ring."),
                    [("hole", h)], outer[0].Given);
            chains.Add(chain);
        }
        return chains;
    }

    /// <summary>
    /// A point carried from one section to the next by mean value coordinates (Floater) over the pairing's points: its
    /// weights over the first section's points, in that section's plane, applied to their partners.
    /// </summary>
    private static Point3D Carried(Point3D[] from, Point3D[] to, Section plane, Point3D x)
    {
        var count = from.Length;
        var normal = plane.Normal;
        var e1 = (Math.Abs(normal.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Cross(normal).Normalized();
        var e2 = normal.Cross(e1);
        var (dx, dy, r) = (new double[count], new double[count], new double[count]);
        for (int i = 0; i < count; i++)
        {
            var d = from[i] - x;
            (dx[i], dy[i]) = (d.Dot(e1), d.Dot(e2));
            r[i] = Math.Sqrt(dx[i] * dx[i] + dy[i] * dy[i]);
            if (r[i] < 1e-12 * Math.Max(1, plane.Size))
                return to[i];
        }
        var tanHalf = new double[count];
        for (int i = 0; i < count; i++)
        {
            var j = (i + 1) % count;
            tanHalf[i] = Math.Tan(Math.Atan2(dx[i] * dy[j] - dy[i] * dx[j], dx[i] * dx[j] + dy[i] * dy[j]) / 2);
        }
        double sum = 0, sx = 0, sy = 0, sz = 0;
        for (int i = 0; i < count; i++)
        {
            var w = (tanHalf[(i + count - 1) % count] + tanHalf[i]) / r[i];
            sum += w;
            (sx, sy, sz) = (sx + w * to[i].X, sy + w * to[i].Y, sz + w * to[i].Z);
        }
        return new Point3D(sx / sum, sy / sum, sz / sum);
    }

    /// <summary>The holes' chains as the report gives them.</summary>
    private static ImmutableArray<LoftReport.HoleChain> HoleReport(List<Loop> loops, LoftPairing pairing, LoftLateralFaces[] sides) =>
        [.. loops.Skip(1).Select((loop, h) => new LoftReport.HoleChain([.. loop.Sections.Select(x => x.Hole)],
            [.. loop.Sections.Select((x, s) => loop.Placed(s, x.AtFraction(0, pairing)))], [.. loop.C.Connectors.Select(loop.Placed)], sides[h + 1] == LoftLateralFaces.Split ? loop.Columns.Length : 1) { LateralFaces = sides[h + 1] })];
}
