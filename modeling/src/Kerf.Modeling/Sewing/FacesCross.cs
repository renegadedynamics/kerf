using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// Two faces looked at for going through one another, where <c>Enclose</c>'s section found no crossing: the kernel's section can miss one and still
/// say that it succeeded (kernel decision 95359). What it finds is shown by points of the two faces; that it finds nothing proves nothing.
/// </summary>
/// <remarks>
/// Points of each face, 49 each way and closer together towards its ends, are followed to their nearest points on the other, and the side of the other they lie
/// on is taken with the distance. A crossing is found where a run of neighbouring points, each inside both faces, goes from the one side to the
/// other: some point between is then on both faces, and it is found too. From a point nearer to the other face than those round it, the way down is
/// followed between the points as well, for a crossing narrower than they are apart. Points nearer to an edge or corner of either face than those state,
/// or than its samples are known to, count for nothing. The work is the same for any two faces, so that a part always gets the same answer.
/// </remarks>
internal static class FacesCross
{
    private const int Steps = 48;

    /// <summary>What was found: a point on both faces, and how far the one goes past the other on both sides of it, the smaller of the two.</summary>
    internal readonly record struct Crossing(Point3D At, double Depth);

    /// <summary>
    /// The crossing found by following either face along the other, whichever is given first, if it is deeper than <paramref name="least"/>. Where both ways
    /// find one, the less deep: a bump through a wall goes a little past the wall, though the wall goes on far past the bump on both sides.
    /// </summary>
    internal static Crossing? Deepest(Sampled a, Sampled b, double least)
    {
        Crossing? first = Along(a, b, least), second = Along(b, a, least);
        return second is { } s && !(first?.Depth <= s.Depth) ? s : first;
    }

    private readonly record struct Node(Point3D At, Point3D Foot, double P, double Q, double Off);

    // First only the points of the one that may be near the other, as most of a neighbour's aren't; then, where a crossing shows, all of them, for its depth
    private static Crossing? Along(Sampled a, Sampled b, double least) => Along(a, b, least, near: true) is null ? null : Along(a, b, least, near: false);

    private static Crossing? Along(Sampled a, Sampled b, double least, bool near)
    {
        const int across = Steps + 1;
        var nodes = new Node?[across * across];
        bool above = false, below = false;
        // The first time every second row and column, and then those between that aren't too far off for a crossing beside them
        for (int step = near ? 2 : 1, turn = 0; turn < (near ? 2 : 1); step = 1, turn++)
            for (int i = 0; i <= Steps; i += step)
            {
                Cancellation.ThrowIfRequested();
                (double P, double Q)? last = null;
                for (int j = 0; j <= Steps; j += step)
                {
                    int k = i * across + j;
                    if (turn > 0 && (i % 2 == 0 && j % 2 == 0 || IsFarOff(i, j)))
                        continue;
                    if (a.Points[k] is not { } at || near && !b.IsNear(at, 2 * a.Widest))
                    {
                        last = null;
                        continue;
                    }
                    nodes[k] = Follow(at, b, last);
                    last = nodes[k] is { } n ? (n.P, n.Q) : null;
                    above |= nodes[k]?.Off > least;
                    below |= nodes[k]?.Off < -least;
                }
            }
        // Whether one of the points round it, followed already, is off the other face by three times the way to it: then so is all beside it
        bool IsFarOff(int i, int j)
        {
            if (a.Points[i * across + j] is not { } at)
                return true;
            for (int r = i - i % 2; r <= i + i % 2; r += 2)
                for (int c = j - j % 2; c <= j + j % 2; c += 2)
                    if (nodes[r * across + c] is { } n && Math.Abs(n.Off) > 3 * n.At.DistanceTo(at))
                        return true;
            return false;
        }
        bool Leads(int k, int o)
        {
            if (nodes[k] is not { } here || nodes[o] is not { } there)
                return false;
            // On one sheet of the other face the nearest point moves about as far as the point does, and the distance changes by no more
            double way = there.At.DistanceTo(here.At);
            return there.Foot.DistanceTo(here.Foot) <= 4 * way && Math.Abs(there.Off - here.Off) <= 2 * way;
        }
        if (!above || !below)
        {
            // All on one side: where a point is nearer than those round it, a narrow crossing may lie between them
            if (!above && !below || !Dips(a, b, nodes, least))
                return null;
            if (near)
                return new Crossing(default, 0);
        }
        // Runs of neighbouring points on one side that each lead on to the next, with the furthest in each that is clear of what the edges and corners state
        var runs = new int[nodes.Length];
        var furthest = new List<(double Off, int K)> { (0, 0) };
        var next = new Stack<int>();
        for (int start = 0; start < nodes.Length; start++)
        {
            if (runs[start] > 0 || nodes[start] is not { } first)
                continue;
            int run = furthest.Count;
            bool over = first.Off > 0;
            (double Off, int K) clear = (0, start);
            runs[start] = run;
            next.Push(start);
            while (next.TryPop(out int k))
            {
                var here = nodes[k]!.Value;
                if (Math.Abs(here.Off) > Math.Max(clear.Off, least) && a.IsClear(here.At) && b.IsClear(here.At))
                    clear = (Math.Abs(here.Off), k);
                foreach (int o in Beside(k))
                    if (runs[o] == 0 && nodes[o]?.Off > 0 == over && Leads(k, o))
                    {
                        runs[o] = run;
                        next.Push(o);
                    }
            }
            furthest.Add(clear);
        }
        // Where two such runs, one on each side, lead on to each other, the faces cross between: the deepest that is found there on both
        var through = new List<(int From, int To, double Depth)>();
        for (int k = 0; k < nodes.Length; k++)
            if (nodes[k]?.Off > 0)
                foreach (int o in Beside(k))
                    if (nodes[o]?.Off <= 0 && Leads(k, o) && Math.Min(furthest[runs[k]].Off, furthest[runs[o]].Off) is > 0 and var depth)
                        through.Add((k, o, depth));
        foreach (var (from, to, _) in through.OrderByDescending(t => t.Depth))
            if (Meeting(a, b, a.Place(from), a.Place(to), nodes[from]!.Value) is { } meeting)
                return new(meeting, Math.Min(Peak(runs[from]), Peak(runs[to])));
        // How far a run goes at the most: its furthest point, and on from there between the points
        double Peak(int run)
        {
            var (off, k) = furthest[run];
            return Walk(a, b, k, nodes[k]!.Value, down: false).Last is { } peak && a.IsClear(peak.At) && b.IsClear(peak.At) ? Math.Max(off, Math.Abs(peak.Off)) : off;
        }
        // Or between the points: from each that is nearer than those round it, as far to the other side as the way there leads
        Crossing? found = null;
        foreach (int k in Lowest(a, nodes))
        {
            var (place, beyond) = Walk(a, b, k, nodes[k]!.Value, down: true);
            double depth = Math.Min(furthest[runs[k]].Off, beyond is { } far && far.Off > 0 != nodes[k]!.Value.Off > 0 ? Math.Abs(far.Off) : 0);
            if (depth > Math.Max(least, found?.Depth ?? 0) && a.IsClear(beyond!.Value.At) && b.IsClear(beyond.Value.At)
                && Meeting(a, b, a.Place(k), place, nodes[k]!.Value) is { } meeting)
                found = new(meeting, depth);
        }
        return found;
    }

    // The points beside one: itself where there is none
    private static int[] Beside(int k)
    {
        int i = k / (Steps + 1), j = k % (Steps + 1);
        return [i > 0 ? k - Steps - 1 : k, i < Steps ? k + Steps + 1 : k, j > 0 ? k - 1 : k, j < Steps ? k + 1 : k];
    }

    // Whether the way down from a point nearer than those round it leads past the other face
    private static bool Dips(Sampled a, Sampled b, Node?[] nodes, double least) =>
        Lowest(a, nodes).Any(k => Walk(a, b, k, nodes[k]!.Value, down: true).Last is { } far && Math.Abs(far.Off) > least && far.Off > 0 != nodes[k]!.Value.Off > 0);

    // The points nearer to the other face than those beside them, all within this one, by no more than the way to one of those: a crossing narrower
    // than that way can lie there. The nearest 16, for that way
    private static IEnumerable<int> Lowest(Sampled a, Node?[] nodes)
    {
        var lowest = new List<(double Share, int K)>();
        for (int i = 1; i < Steps; i++)
            for (int j = 1; j < Steps; j++)
            {
                int k = i * (Steps + 1) + j;
                if (nodes[k] is not { } here)
                    continue;
                double off = Math.Abs(here.Off), way = 0;
                bool low = true;
                foreach (int o in (ReadOnlySpan<int>)[k - Steps - 1, k + Steps + 1, k - 1, k + 1])
                {
                    // Of two as near, the first
                    double beside = nodes[o] is { } n ? Math.Abs(n.Off) : double.PositiveInfinity;
                    if (a.Points[o] is not { } at || beside < off || beside == off && o < k)
                    {
                        low = false;
                        break;
                    }
                    way = Math.Max(way, at.DistanceTo(here.At));
                }
                if (low && off < way)
                    lowest.Add((off / way, k));
            }
        lowest.Sort();
        return lowest.Take(16).Select(l => l.K);
    }

    // From a point down towards the other face and past it, or up away from it, each step the best of four, or half as long where none is better
    private static ((double U, double V) Place, Node? Last) Walk(Sampled a, Sampled b, int k, Node from, bool down)
    {
        var place = a.Place(k);
        double side = from.Off > 0 == down ? 1 : -1, du = Math.Abs(a.Place(k / (Steps + 1) < Steps ? k + Steps + 1 : k - Steps - 1).U - place.U) / 2,
            dv = Math.Abs(a.Place(k % (Steps + 1) < Steps ? k + 1 : k - 1).V - place.V) / 2;
        var best = from;
        for (int turn = 0; turn < 24; turn++)
        {
            bool better = false;
            double way = 0;
            foreach (var (u, v) in (ReadOnlySpan<(double, double)>)[(place.U + du, place.V), (place.U - du, place.V), (place.U, place.V + dv), (place.U, place.V - dv)])
            {
                if (!a.Holds(u, v) || Follow(a.On.Evaluate(u, v), b, (best.P, best.Q)) is not { } node)
                    continue;
                double step = node.At.DistanceTo(best.At);
                way = Math.Max(way, step);
                if (side * node.Off < side * best.Off && Math.Abs(node.Off - best.Off) <= 2 * step)
                {
                    (place, best, better) = ((u, v), node, true);
                    break;
                }
            }
            if (better)
                continue;
            // All the shorter steps to come lead no further than twice this one
            if (down && side * best.Off > 2 * way)
                break;
            (du, dv) = (du / 2, dv / 2);
        }
        return (place, best);
    }

    // The point on both faces between two places on the first that lie on different sides of the second: halved until they are one
    private static Point3D? Meeting(Sampled a, Sampled b, (double U, double V) from, (double U, double V) to, Node start)
    {
        var last = start;
        for (int turn = 0; turn < 50; turn++)
        {
            (double U, double V) middle = ((from.U + to.U) / 2, (from.V + to.V) / 2);
            if (!a.Holds(middle.U, middle.V) || Follow(a.On.Evaluate(middle.U, middle.V), b, (last.P, last.Q)) is not { } node)
                return null;
            last = node;
            if (Math.Abs(node.Off) < 1e-9)
                break;
            if (node.Off > 0 == start.Off > 0)
                from = middle;
            else
                to = middle;
        }
        return Math.Abs(last.Off) < 1e-7 && a.IsClear(last.At) && b.IsClear(last.At) ? last.At : null;
    }

    // A point with its nearest on the face and the side it lies on, or null where that is outside the face's edges: from the last one's nearest, or
    // else from the nearest of some spread over the face
    private static Node? Follow(Point3D at, Sampled b, (double P, double Q)? last)
    {
        if ((last is null ? null : Foot(b, at, last.Value)) is { } near && b.Holds(near.P, near.Q))
            return new Node(at, near.At, near.P, near.Q, near.Off);
        return Foot(b, at, b.Nearest(at)) is { } foot && b.Holds(foot.P, foot.Q) ? new Node(at, foot.At, foot.P, foot.Q, foot.Off) : null;
    }

    private static (Point3D At, double P, double Q, double Off)? Foot(Sampled b, Point3D to, (double P, double Q) from)
    {
        var (p, q) = from;
        for (int turn = 0; turn < 25; turn++)
        {
            // The surface taken for flat there at first, which settles most; then with its bend, as a point some way off a bent one takes many turns else
            bool bent = turn > 2;
            var d = b.On.Derivatives(p, q, bent ? 2 : 1);
            Vector3D du = d.DerivativeU, dv = d.DerivativeV, r = to - d.Point;
            double uu = du.Dot(du), uv = du.Dot(dv), vv = dv.Dot(dv), ru = r.Dot(du), rv = r.Dot(dv), det = uu * vv - uv * uv;
            if (!(det > 1e-12 * uu * vv))
                return null;
            double a = uu, c = uv, e = vv, over = det;
            if (bent)
            {
                double ua = uu - r.Dot(d.DerivativeUU), uc = uv - r.Dot(d.DerivativeUV), ue = vv - r.Dot(d.DerivativeVV);
                if (ua > 0 && ua * ue - uc * uc > 1e-6 * det)
                    (a, c, e, over) = (ua, uc, ue, ua * ue - uc * uc);
            }
            double su = (ru * e - rv * c) / over, sv = (a * rv - c * ru) / over;
            double np = Within(p + su, b.U, b.IsRoundU), nq = Within(q + sv, b.V, b.IsRoundV);
            double moved = np == p && nq == q ? 0 : Math.Min(Math.Abs(su), Math.Abs(np - p)) * Math.Sqrt(uu) + Math.Min(Math.Abs(sv), Math.Abs(nq - q)) * Math.Sqrt(vv);
            (p, q) = (np, nq);
            if (moved < 1e-10 * (1 + r.Magnitude))
            {
                // Held at an end of the surface, it isn't square to it
                if (Math.Abs(su) * Math.Sqrt(uu) + Math.Abs(sv) * Math.Sqrt(vv) > 1e-8 * (1 + r.Magnitude))
                    return null;
                var n = du.Cross(dv);
                return (d.Point, p, q, r.Dot(n) / n.Magnitude);
            }
        }
        return null;
    }

    // A place past an end is held there, or, where the face closes on itself, taken on from the other end
    private static double Within(double at, Interval ends, bool round) =>
        !round || at >= ends.Minimum && at <= ends.Maximum ? Math.Clamp(at, ends.Minimum, ends.Maximum) : at - ends.Length * Math.Floor((at - ends.Minimum) / ends.Length);

    /// <summary>A face made ready to be followed: its surface, its borders on it, its edges, and its points.</summary>
    internal sealed class Sampled
    {
        private readonly List<Point2D[]> _borders = [];
        private readonly List<(Point3D[] Run, double Reach)> _edges = [];
        private readonly (double P, double Q, Point3D At)[] _coarse;
        // The longest way across one of the 64 cells of those: no point of the surface is further than that from one of them
        private readonly double _cell;
        // The borders' lines by where they lie along V, so that few are asked for a place
        private readonly List<(Point2D From, Point2D To)>[] _bands = [.. Enumerable.Range(0, Bands).Select(_ => new List<(Point2D, Point2D)>())];
        private const int Bands = 64;
        private readonly Point3D _low, _high;
        // Whether its borders are the ends of its surface, all four
        private bool _whole;

        /// <summary>Its points, row by row, none where the place is outside its edges.</summary>
        internal Point3D?[] Points { get; } = new Point3D?[(Steps + 1) * (Steps + 1)];

        /// <summary>The furthest apart that two of its points beside each other are.</summary>
        internal double Widest { get; private set; }

        /// <summary>The tolerance of its loosest edge or corner.</summary>
        internal double Loosest { get; private init; }

        internal FaceSurface On { get; }
        internal Interval U { get; }
        internal Interval V { get; }

        /// <summary>Whether it closes on itself, each way: a seam runs along both ends.</summary>
        internal bool IsRoundU { get; private set; }
        internal bool IsRoundV { get; private set; }

        private Sampled(FaceSurface on, Interval u, Interval v, BoundingBox box)
        {
            double wide = 0.02 * box.Maximum.DistanceTo(box.Minimum);
            (_low, _high) = (box.Minimum - new Vector3D(wide, wide, wide), box.Maximum + new Vector3D(wide, wide, wide));
            (On, U, V) = (on, u, v);
            _coarse = [.. Enumerable.Range(0, 81).Select(k => (P: u.Minimum + u.Length * (k / 9) / 8, Q: v.Minimum + v.Length * (k % 9) / 8)).Select(c => (c.P, c.Q, on.Evaluate(c.P, c.Q)))];
            for (int k = 0; k < 72; k++)
                if (k % 9 < 8)
                    _cell = Math.Max(_cell, Math.Max(_coarse[k].At.DistanceTo(_coarse[k + 10].At), _coarse[k + 1].At.DistanceTo(_coarse[k + 9].At)));
        }

        internal static Sampled? Of(Face face)
        {
            if (!face.ToSurface().TryGetValue(out var on))
                return null;
            var (u, v) = on.Bounds;
            if (!double.IsFinite(u.Length + v.Length) || !(u.Length > 0) || !(v.Length > 0) || !face.Bounds().TryGetValue(out var box))
                return null;
            var made = new Sampled(on, u, v, box) { Loosest = face.SubShapes<Edge>().Select(e => e.Tolerance).Concat(face.SubShapes<Vertex>().Select(c => c.Tolerance)).DefaultIfEmpty(0).Max() };
            const int count = 256;
            foreach (var edge in face.SubShapes<Edge>())
            {
                // A seam comes twice, once for each way it is run, with its two places on the surface
                if (!edge.CurveOnFace(face).TryGetValue(out var found) || found is not var (curve, range))
                    return null;
                var border = new Point2D[count + 1];
                for (int i = 0; i <= count; i++)
                    border[i] = curve.Evaluate(range.Minimum + range.Length * i / count);
                made._borders.Add(IsStraight(border) ? [border[0], border[^1]] : border);
                bool seam = edge.IsSeam(face);
                made.IsRoundU |= seam && IsAt(made._borders[^1], p => p.X, u);
                made.IsRoundV |= seam && IsAt(made._borders[^1], p => p.Y, v);
                if (edge.IsDegenerate)
                    continue;
                // The chords stand for the edge, give or take what the points halfway along them show, twice over
                Point3D[] fine = [.. Sewing.Samples(edge, 2 * count + 1)], run = [.. fine.Where((_, i) => i % 2 == 0)];
                double sag = 0;
                for (int i = 0; i < run.Length - 1; i++)
                    sag = Math.Max(sag, fine[2 * i + 1].DistanceTo(run[i] + (run[i + 1] - run[i]) * 0.5));
                made._edges.Add((edge.GeometryKind == GeometryKind.Line ? [run[0], run[^1]] : run, edge.Tolerance + 2 * sag));
            }
            made._whole = made._borders.Count == 4 && made._borders.TrueForAll(b => b.Length == 2 && (IsAt(b, p => p.X, u) || IsAt(b, p => p.Y, v)));
            foreach (var corner in face.SubShapes<Vertex>())
                made._edges.Add(([corner.Point, corner.Point], corner.Tolerance));
            foreach (var border in made._borders)
                for (int i = 1; i < border.Length; i++)
                    for (int k = made.Band(Math.Min(border[i - 1].Y, border[i].Y)); k <= made.Band(Math.Max(border[i - 1].Y, border[i].Y)); k++)
                        made._bands[k].Add((border[i - 1], border[i]));
            for (int k = 0; k < made.Points.Length; k++)
                if (made.Place(k) is var (p, q) && made.Holds(p, q))
                    made.Points[k] = on.Evaluate(p, q);
            for (int k = 0; k < made.Points.Length; k++)
                foreach (int o in (ReadOnlySpan<int>)[k % (Steps + 1) < Steps ? k + 1 : k, k + Steps + 1])
                    if (o < made.Points.Length && made.Points[k] is { } here && made.Points[o] is { } beside)
                        made.Widest = Math.Max(made.Widest, here.DistanceTo(beside));
            // None of it held within its borders: they aren't read right, and it isn't looked at
            return Array.Exists(made.Points, p => p is not null) ? made : null;
        }

        // The places are closer together towards the ends
        internal (double U, double V) Place(int k)
        {
            static double Even(int i) => (1 - Math.Cos(Math.PI * i / Steps)) / 2;
            return (U.Minimum + U.Length * Even(k / (Steps + 1)), V.Minimum + V.Length * Even(k % (Steps + 1)));
        }

        private int Band(double v) => Math.Clamp((int)((v - V.Minimum) / V.Length * Bands), 0, Bands - 1);

        // Whether the face may come within some reach of a point: not if that is outside its box, nor if it is further from all of the coarse points
        internal bool IsNear(Point3D at, double reach) => IsInBox(at) && Array.Exists(_coarse, c => c.At.DistanceTo(at) <= _cell + reach);

        private bool IsInBox(Point3D at) => at.X >= _low.X && at.Y >= _low.Y && at.Z >= _low.Z && at.X <= _high.X && at.Y <= _high.Y && at.Z <= _high.Z;

        // A border drawn as a straight line on the surface, or along one end of it
        private static bool IsStraight(Point2D[] border)
        {
            double x = border[^1].X - border[0].X, y = border[^1].Y - border[0].Y, length = Math.Sqrt(x * x + y * y);
            return length > 0 && Array.TrueForAll(border, p => Math.Abs((p.X - border[0].X) * y - (p.Y - border[0].Y) * x) <= 1e-12 * length * length);
        }

        private static bool IsAt(Point2D[] line, Func<Point2D, double> way, Interval of) =>
            new[] { of.Minimum, of.Maximum }.Any(end => line.All(p => Math.Abs(way(p) - end) <= 1e-9 * of.Length));

        internal (double P, double Q) Nearest(Point3D to)
        {
            var best = _coarse[0];
            foreach (var c in _coarse)
                if (c.At.DistanceTo(to) < best.At.DistanceTo(to))
                    best = c;
            return (best.P, best.Q);
        }

        // Whether a place on the surface is within the borders: the borders crossed on the way out are counted
        internal bool Holds(double u, double v)
        {
            if (_whole)
                return (IsRoundU || u > U.Minimum && u < U.Maximum) && (IsRoundV || v > V.Minimum && v < V.Maximum);
            bool held = IsOdd(u, v, out bool isLevel);
            // Level with a corner, the ends of the two borders there can lie on either side of the place by their last digits, and one is counted and
            // not the other. A hair above and a hair below there is no such doubt: where those two agree, they are right
            return isLevel && IsOdd(u, v + Hair, out _) is var above && above == IsOdd(u, v - Hair, out _) ? above : held;
        }

        private double Hair => 1e-9 * V.Length;

        private bool IsOdd(double u, double v, out bool isLevel)
        {
            bool odd = false;
            isLevel = false;
            foreach (var (p, q) in _bands[Band(v)])
            {
                isLevel |= Math.Abs(p.Y - v) <= Hair || Math.Abs(q.Y - v) <= Hair;
                if (p.Y > v != q.Y > v && u < p.X + (v - p.Y) / (q.Y - p.Y) * (q.X - p.X))
                    odd = !odd;
            }
            return odd;
        }

        // Whether a point is further from every edge and corner than those state
        internal bool IsClear(Point3D at)
        {
            foreach (var (run, reach) in _edges)
                for (int i = 1; i < run.Length; i++)
                {
                    var side = run[i] - run[i - 1];
                    double square = side.Dot(side), t = square > 0 ? Math.Clamp((at - run[i - 1]).Dot(side) / square, 0, 1) : 0;
                    if (at.DistanceTo(run[i - 1] + side * t) <= reach)
                        return false;
                }
            return true;
        }
    }
}
