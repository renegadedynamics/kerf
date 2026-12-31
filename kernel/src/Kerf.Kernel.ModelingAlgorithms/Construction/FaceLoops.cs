// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// A face's boundary in its surface's parameters: its edges in the order they join, which loops are holes, the holes a seam crosses,
/// new edges along a line of the surface, and pieces of a face that meet along a seam made one (decisions 189501 to 189503). Every face
/// here is one turned forward, so that it lies on the left of its edges.
/// </summary>
internal static class FaceLoops
{
    internal static Face Forward(Face face) => face.AsShape().Oriented(Orientation.Forward).As<Face>();

    internal static Edge As(Edge edge, bool reversed) => edge.AsShape().Oriented(reversed ? Orientation.Reversed : Orientation.Forward).As<Edge>();

    /// <summary>The edge's curve on the face, for the way it is used there; null where it has none.</summary>
    internal static Curve2D? Along(Edge use, Face face, out double first, out double last) => Tool.CurveOnSurface(use, face, out first, out last);

    /// <summary>Points along an edge as it runs, in the surface's parameters.</summary>
    internal static Point2D[]? Sampled(Edge use, Face face, int steps)
    {
        if (Along(use, face, out double first, out double last) is not { } curve)
        {
            return null;
        }
        var points = new Point2D[steps + 1];
        for (int k = 0; k <= steps; k++)
        {
            double part = (double)k / steps;
            points[k] = curve.Evaluate(use.Orientation == Orientation.Reversed ? last + (first - last) * part : first + (last - first) * part);
        }
        return points;
    }

    /// <summary>A loop's edges in the order they join.</summary>
    internal static List<Edge> Walk(Wire loop, Face face)
    {
        var edges = new List<Edge>();
        for (var walk = new Kerf.Engine.Topology.Tools.WireExplorer(loop, face); walk.More(); walk.Next())
        {
            edges.Add(walk.Current());
        }
        return edges;
    }

    internal static List<Wire> Loops(Face face)
    {
        var loops = new List<Wire>();
        for (var wires = new Explorer(face, ShapeKind.Wire); wires.More(); wires.Next())
        {
            loops.Add(ShapeCasts.Wire(wires.Current()));
        }
        return loops;
    }

    /// <summary>
    /// Whether an edge of a loop bounds nothing, but is a pole, or a seam: used both ways, whatever curves it carries. An edge that was
    /// a seam's, with a hole on one side of it, is an edge as others are.
    /// </summary>
    internal static bool IsNoBound(Edge edge, List<Edge> walk) => edge.IsDegenerate || walk.Count(e => e.IsSame(edge)) > 1;

    /// <summary>
    /// What edges in the order they join, of which none is a pole or a seam, go round: their area in the surface's parameters, more than
    /// 0 counterclockwise; or null where they don't close there, going round the surface.
    /// </summary>
    internal static double? Enclosed(List<Edge> loop, Face face)
    {
        face.TryGetSurface(out Surface? surface);
        double periodU = surface!.IsUPeriodic ? surface.UPeriod : 0, periodV = surface.IsVPeriodic ? surface.VPeriod : 0;
        double area = 0, reach = 0;
        Point2D? begun = null;
        Point2D before = default;
        foreach (Edge edge in loop)
        {
            if (edge.Orientation is not (Orientation.Forward or Orientation.Reversed) || Sampled(edge, face, 64) is not { } points)
            {
                return null;
            }
            // The same place a period on is the same place
            Vector2D shift = begun is null ? default : new Vector2D(Nearest(before.X - points[0].X, periodU), Nearest(before.Y - points[0].Y, periodV));
            if (begun is null)
            {
                begun = before = points[0];
            }
            Point2D origin = begun.Value;
            foreach (Point2D point in points)
            {
                Point2D p = point + shift;
                area += ((before.X - origin.X) * (p.Y - origin.Y) - (p.X - origin.X) * (before.Y - origin.Y)) / 2;
                reach = Math.Max(reach, p.DistanceTo(origin));
                before = p;
            }
        }
        double near = Math.Max(1e-6, 1e-3 * reach);
        return begun is { } first && Math.Abs(before.X - first.X) < near && Math.Abs(before.Y - first.Y) < near ? area : null;

        static double Nearest(double gap, double period) => period > 0 ? Math.Round(gap / period) * period : 0;
    }

    /// <summary>
    /// The area of a forward face in its surface's parameters, by its edges' curves alone, and how far their tolerances let it be off; null where an edge has no
    /// curve on it. The curves of a seam count one against the other, so what the pieces of a face sum to is the face's.
    /// </summary>
    internal static (double Area, double Slack)? ParameterArea(Face face)
    {
        double area = 0, slack = 0;
        foreach (Edge use in Loops(face).SelectMany(w => Walk(w, face)))
        {
            if (Along(use, face, out double first, out double last) is not { } curve)
            {
                return null;
            }
            // Gauss's three points in each part: u dv round the outline. The parts end at a spline's knots, where three points are exact
            // up to its third degree; between knots of any other they are many
            double[] ends = Parts(curve, first, last);
            double sum = 0, length = 0;
            for (int k = 1; k < ends.Length; k++)
            {
                double step = ends[k] - ends[k - 1], middle = ends[k - 1] + step / 2;
                foreach ((double at, double weight) in (ReadOnlySpan<(double, double)>)[(-0.7745966692414834, 5.0 / 18), (0, 8.0 / 18), (0.7745966692414834, 5.0 / 18)])
                {
                    double t = middle + at * step / 2;
                    Vector2D d = curve.Derivative(t, 1);
                    sum += weight * step * curve.Evaluate(t).X * d.Y;
                    length += weight * step * d.Magnitude;
                }
            }
            area += use.Orientation == Orientation.Reversed ? -sum : sum;
            double inSpace = use.IsDegenerate ? 0 : use.ToCurve().Length;
            slack += inSpace > 0 ? use.Tolerance * length * length / inSpace : 0;
        }
        return (area, slack);

        static double[] Parts(Curve2D curve, double first, double last)
        {
            while (curve is TrimmedCurve2D trimmed)
            {
                curve = trimmed.BasisCurve;
            }
            if (curve is LineCurve2D)
            {
                return [first, last];
            }
            if (curve is not BSplineCurve2D { IsPeriodic: false } spline)
            {
                return Between([first, last], 128);
            }
            double[] spans = [first, .. spline.Knots.Where(k => k > first && k < last), last];
            return Between(spans, spline.Degree <= 3 && !spline.IsRational ? 1 : Math.Max(4, 128 / (spans.Length - 1)));
        }

        static double[] Between(double[] spans, int each) =>
            [spans[0], .. Enumerable.Range(1, spans.Length - 1).SelectMany(i => Enumerable.Range(1, each).Select(m => spans[i - 1] + (spans[i] - spans[i - 1]) * m / each))];
    }

    /// <summary>The loops of a face that are holes, and all its loops; none are where no loop would be left as the outline.</summary>
    internal static List<Wire> Holes(Face face, out List<Wire> loops)
    {
        loops = Loops(face);
        List<Wire> holes = [.. loops.Where(w => Walk(w, face) is var walk && !walk.Any(e => IsNoBound(e, walk)) && Enclosed(walk, face) < 0)];
        return holes.Count < loops.Count ? holes : [];
    }

    /// <summary>A forward edge of the same curves and corners as another, not yet frozen.</summary>
    internal static Edge Copied(Edge edge)
    {
        var builder = new BrepBuilder();
        Edge copy = ShapeCasts.Edge(As(edge, false).EmptyCopied());
        foreach (Shape vertex in new Iterates(As(edge, false)))
        {
            builder.Add(copy, vertex);
        }
        return copy;
    }

    // ---- holes a seam crosses ----

    /// <summary>
    /// A hole that the surface's seam crosses or runs along, so that it is part of the outline: its edges on the one side of the seam and
    /// on the other, and the seam's edges before and after it as the first side runs.
    /// </summary>
    internal sealed record Window(List<Edge> Side, List<Edge> Other, Edge Before, Edge After)
    {
        internal IEnumerable<Edge> Edges => Side.Concat(Other);
    }

    // The edges of an outline between its seams' and poles' edges, each run with those before and after it
    private static List<(Edge Before, List<Edge> Edges, Edge After)> Runs(List<Edge> walk)
    {
        bool[] no = [.. walk.Select(e => IsNoBound(e, walk))];
        int from = Array.IndexOf(no, true);
        var runs = new List<(Edge, List<Edge>, Edge)>();
        if (from < 0)
        {
            return runs;
        }
        int At(int k) => (from + k) % walk.Count;
        for (int k = 1; k < walk.Count; k++)
        {
            if (no[At(k)])
            {
                continue;
            }
            Edge before = walk[At(k - 1)];
            var edges = new List<Edge>();
            for (; !no[At(k)]; k++)
            {
                edges.Add(walk[At(k)]);
            }
            runs.Add((before, edges, walk[At(k)]));
        }
        return runs;
    }

    private static Vertex Start(List<Edge> run) => Exploration.FirstVertex(run[0], true);

    private static Vertex End(List<Edge> run) => Exploration.LastVertex(run[^1], true);

    internal static List<Window> Windows(List<Edge> walk, Face face)
    {
        var runs = Runs(walk);
        var windows = new List<Window>();
        for (int i = 0; i < runs.Count; i++)
        {
            for (int j = i + 1; j < runs.Count; j++)
            {
                var (a, b) = (runs[i], runs[j]);
                if (!a.Before.IsDegenerate && !a.After.IsDegenerate && !a.Before.IsSame(a.After) && a.Before.IsSame(b.After) && a.After.IsSame(b.Before)
                    && End(a.Edges).IsSame(Start(b.Edges)) && End(b.Edges).IsSame(Start(a.Edges)) && Enclosed([.. a.Edges, .. b.Edges], face) < 0)
                {
                    windows.Add(new Window(a.Edges, b.Edges, a.Before, a.After));
                }
            }
        }
        return windows;
    }

    /// <summary>
    /// The edges of the holes in an outline that aren't <see cref="Windows"/>: the seam crosses them more than once, or two seams cross in
    /// them.
    /// </summary>
    internal static List<Edge> Tangled(List<Edge> walk, Face face)
    {
        var windows = Windows(walk, face);
        var runs = Runs(walk).Where(r => !windows.Any(w => w.Edges.Any(e => e.IsSame(r.Edges[0])))).Select(static r => r.Edges).ToList();
        var tangled = new List<Edge>();
        while (runs.Count > 0)
        {
            List<Edge> loop = [.. runs[0]];
            runs.RemoveAt(0);
            for (int next; !End(loop).IsSame(Start(loop)) && (next = runs.FindIndex(r => Start(r).IsSame(End(loop)))) >= 0; runs.RemoveAt(next))
            {
                loop.AddRange(runs[next]);
            }
            if (End(loop).IsSame(Start(loop)) && Enclosed(loop, face) < 0)
            {
                tangled.AddRange(loop);
            }
        }
        return tangled;
    }

    /// <summary>
    /// An outline with a hole the seam crosses closed: the seam's edges either side of it made one edge, and the hole's halves as faces; or
    /// null where the seam doesn't run along a line of the surface's parameters there.
    /// </summary>
    internal static (List<Edge> Walk, Edge Seam, Face[] Halves)? Closed(Window window, List<Edge> walk, Face face)
    {
        int at = walk.FindIndex(e => e.IsSame(window.Side[0]));
        Edge before = walk[(at + walk.Count - 1) % walk.Count];
        int last = walk.FindIndex(e => e.IsSame(window.Side[^1]));
        Edge after = walk[(last + 1) % walk.Count];
        if (Sampled(before, face, 8) is not { } low || Sampled(after, face, 8) is not { } high || Sampled(As(before, before.Orientation != Orientation.Reversed), face, 8) is not { } other)
        {
            return null;
        }
        // The other side's uses run back
        Vector2D across = other[^1] - low[0];
        Point2D from = low[0], to = high[^1];
        Vector2D along = to - from;
        double[] places = [.. low.Concat(high).Select(p => (p - from).Dot(along) / along.Dot(along))];
        if (!low.Concat(high).All(p => OnLine(p, from, along)) || Enumerable.Range(1, places.Length - 1).Any(k => !(places[k] > places[k - 1])))
        {
            return null;
        }
        var builder = new BrepBuilder();
        double tolerance = Math.Max(before.Tolerance, after.Tolerance);
        if (EdgeBetween(builder, face, from, to, Exploration.FirstVertex(before, true), Exploration.LastVertex(after, true), tolerance, across) is not { } whole)
        {
            return null;
        }
        var joined = new List<Edge>();
        foreach (Edge edge in walk)
        {
            if (edge.IsSame(before))
            {
                joined.Add(edge.Orientation == before.Orientation ? whole : whole.Reversed());
            }
            else if (!edge.IsSame(after) && !window.Edges.Any(e => e.IsSame(edge)))
            {
                joined.Add(edge);
            }
        }
        var halves = new List<Face>();
        foreach ((List<Edge> run, bool first) in ((List<Edge>, bool)[])[(window.Side, true), (window.Other, false)])
        {
            // What the side leaves of the hole each time it goes out from the seam and comes back; where it runs along it, nothing
            Point2D at0 = first ? from : from + across;
            face.TryGetSurface(out Surface? surface);
            double near = Math.Max(1e-6, tolerance);
            bool OnSeam(Point2D p) => surface!.Evaluate(p.X, p.Y).DistanceTo(surface.Evaluate(at0.X + along.X * Part(p), at0.Y + along.Y * Part(p))) <= near;
            double Part(Point2D p) => (p - at0).Dot(along) / along.Dot(along);
            var chunk = new List<Edge>();
            foreach (Edge edge in run)
            {
                if (Sampled(edge, face, 64) is not { } points)
                {
                    return null;
                }
                if (chunk.Count == 0 && points.All(OnSeam))
                {
                    continue;
                }
                chunk.Add(edge);
                if (!OnSeam(points[^1]))
                {
                    continue;
                }
                // Its ends put on the seam's line, which they are on but for rounding
                Point2D On(Point2D p) => at0 + along * Part(p);
                if (EdgeBetween(builder, face, On(Sampled(chunk[0], face, 1)![0]), On(points[^1]), Start(chunk), End(chunk), tolerance) is not { } gap)
                {
                    return null;
                }
                Face half = ShapeCasts.Face(face.EmptyCopied());
                builder.Add(half, WireOf(builder, [.. Enumerable.Reverse(chunk).Select(static e => e.Reversed()), gap]));
                half.TShape()?.FreezeGraph();
                halves.Add(half);
                chunk = [];
            }
            if (chunk.Count > 0)
            {
                return null;
            }
        }
        return (joined, whole, [.. halves]);
    }

    // ---- making edges ----

    // Whether a point of the parameters is on the line through another one that way, by what its rounding allows
    internal static bool OnLine(Point2D p, Point2D from, Vector2D along) =>
        Math.Abs((p - from).Cross(along)) <= 1e-8 * (1 + Math.Abs(from.X) + Math.Abs(from.Y)) * along.Magnitude;

    /// <summary>
    /// An edge of the face's surface between two of its points, straight in the surface's parameters: any line of a plane, else one along
    /// u or v. With <paramref name="across"/>, a seam: the way back is that far away. It comes as it runs from the first to the second.
    /// </summary>
    internal static Edge? EdgeBetween(BrepBuilder builder, Face face, Point2D from, Point2D to, Vertex first, Vertex last, double tolerance, Vector2D? across = null)
    {
        face.TryGetSurface(out Surface? surface);
        Vector2D way = to - from;
        Curve3D curve;
        Curve2D on;
        double start, end;
        bool reversed = false;
        if (surface is PlaneSurface)
        {
            Point3D a = surface.Evaluate(from.X, from.Y), b = surface.Evaluate(to.X, to.Y);
            curve = new LineCurve3D(a, new Direction3D(b - a));
            on = new LineCurve2D(from, new Direction2D(way.X, way.Y));
            (start, end) = (0, way.Magnitude);
        }
        else
        {
            bool alongU = Math.Abs(way.X) > Math.Abs(way.Y);
            if (!OnLine(to, from, alongU ? new Vector2D(1, 0) : new Vector2D(0, 1)))
            {
                return null;
            }
            curve = alongU ? surface!.VIsoCurve(from.Y) : surface!.UIsoCurve(from.X);
            on = alongU ? new LineCurve2D(new Point2D(0, from.Y), new Direction2D(1, 0)) : new LineCurve2D(new Point2D(from.X, 0), new Direction2D(0, 1));
            (start, end) = alongU ? (from.X, to.X) : (from.Y, to.Y);
            reversed = end < start;
        }
        var edge = new Edge();
        builder.MakeEdge(ref edge, curve, tolerance);
        if (across is { } shift)
        {
            var other = (Curve2D)on.Translated(shift);
            builder.UpdateEdge(edge, reversed ? other : on, reversed ? on : other, face, tolerance);
        }
        else
        {
            builder.UpdateEdge(edge, on, face, tolerance);
        }
        builder.Add(edge, (reversed ? last : first).Oriented(Orientation.Forward));
        builder.Add(edge, (reversed ? first : last).Oriented(Orientation.Reversed));
        builder.Range(edge, Math.Min(start, end), Math.Max(start, end));
        return As(edge, reversed);
    }

    internal static Wire WireOf(BrepBuilder builder, IEnumerable<Edge> edges)
    {
        var wire = new Wire();
        builder.MakeWire(ref wire);
        foreach (Edge edge in edges)
        {
            builder.Add(wire, edge);
        }
        wire.Closed(true);
        return wire;
    }

    // ---- pieces that meet along a seam ----

    // How far round a face with a seam may go, bulging out over it: it is cut and meshed rightly to at least 1.4 turns (decision 189501)
    private const double MostTurns = 1.5;

    /// <summary>
    /// Pieces of one face, each turned forward, made one where they meet along <paramref name="joints"/>: their edges' curves moved by whole periods
    /// of the surface, so that the pieces lie side by side in its parameters, and the joints gone. A joint they still meet at a period apart,
    /// all the way round, stays as the new face's seam. The face is on a copy of the surface, since an edge between it and a piece that
    /// isn't moved has another curve there; its edges are new ones, in <paramref name="copies"/>.
    /// </summary>
    /// <returns>The face; or null where the surface isn't periodic across a joint, or the pieces wind more than once round it.</returns>
    internal static Face? Glued(Face[] pieces, IReadOnlyList<Edge> joints, Dictionary<Shape, Edge> copies)
    {
        Surface surface = Tool.Surface(pieces[0], out Placement placed)!;
        double periodU = surface.IsUPeriodic ? surface.UPeriod : 0, periodV = surface.IsVPeriodic ? surface.VPeriod : 0;
        List<Edge>[] uses = [.. pieces.Select(static p => Loops(p).SelectMany(w => Walk(w, p)).ToList())];

        // Each piece's shift, from joint to joint
        var shifts = new Vector2D?[pieces.Length];
        shifts[0] = default(Vector2D);
        var gone = new List<Edge>();
        for (bool more = true; more;)
        {
            more = false;
            foreach (Edge joint in joints)
            {
                int[] beside = [.. Enumerable.Range(0, pieces.Length).Where(i => uses[i].Any(e => e.IsSame(joint)))];
                if (beside.Length != 2 || gone.Any(g => g.IsSame(joint)))
                {
                    continue;
                }
                var (a, b) = (beside[0], beside[1]);
                if (shifts[a] is null)
                {
                    (a, b) = (b, a);
                }
                if (shifts[a] is not { } known)
                {
                    continue;
                }
                Point2D[]? here = Sampled(uses[a].First(e => e.IsSame(joint)), pieces[a], 2), there = Sampled(uses[b].First(e => e.IsSame(joint)), pieces[b], 2);
                if (here is null || there is null)
                {
                    return null;
                }
                Vector2D apart = here[1] - there[1];
                if (!Whole(apart.X, periodU) || !Whole(apart.Y, periodV))
                {
                    return null;
                }
                Vector2D shift = known + apart;
                if (shifts[b] is null)
                {
                    shifts[b] = shift;
                    more = true;
                }
                if ((shifts[b]!.Value - shift).Magnitude <= 1e-6 * (periodU + periodV))
                {
                    gone.Add(joint);
                }
            }
        }
        if (shifts.Any(static s => s is null))
        {
            return null;
        }

        // The edges left, where they are now
        var left = new List<(Edge Use, Curve2D Curve, Point2D Start, Point2D End)>();
        var ranges = new Dictionary<Shape, (double First, double Last)>(ShapeComparer.Same);
        double lowU = double.PositiveInfinity, highU = double.NegativeInfinity, lowV = lowU, highV = highU;
        for (int i = 0; i < pieces.Length; i++)
        {
            foreach (Edge use in uses[i].Where(e => !gone.Any(g => g.IsSame(e))))
            {
                if (Along(use, pieces[i], out double first, out double last) is not { } curve)
                {
                    return null;
                }
                var moved = (Curve2D)curve.Translated(shifts[i]!.Value);
                ranges[use] = (first, last);
                bool back = use.Orientation == Orientation.Reversed;
                left.Add((use, moved, moved.Evaluate(back ? last : first), moved.Evaluate(back ? first : last)));
                for (int k = 0; k <= 32; k++)
                {
                    Point2D p = moved.Evaluate(first + (last - first) * k / 32);
                    (lowU, highU, lowV, highV) = (Math.Min(lowU, p.X), Math.Max(highU, p.X), Math.Min(lowV, p.Y), Math.Max(highV, p.Y));
                }
            }
        }
        // A piece that winds round the surface is refused past one turn: a Boolean can't cut it after. One that keeps a seam and only
        // bulges out over it can be more than a turn across
        bool seamed = left.Any(l => !l.Use.IsDegenerate && left.Count(o => o.Use.IsSame(l.Use)) > 1);
        double most = seamed ? MostTurns : 1 + 1e-6;
        if ((periodU > 0 && highU - lowU > periodU * most) || (periodV > 0 && highV - lowV > periodV * most))
        {
            return null;
        }

        var builder = new BrepBuilder();
        var on = (Surface)surface.Copy();
        var face = new Face();
        builder.MakeFace(ref face, on, placed, pieces.Max(static p => p.Tolerance));
        foreach (Edge edge in left.Select(static l => l.Use).DistinctBy(static e => (Shape)e, ShapeComparer.Same))
        {
            if (!copies.TryGetValue(edge, out Edge copy))
            {
                copies[edge] = copy = Copied(edge);
            }
            Curve2D? forward = null, reversed = null;
            foreach (var (use, curve, _, _) in left.Where(l => l.Use.IsSame(edge)))
            {
                if (use.Orientation == Orientation.Reversed)
                {
                    reversed = curve;
                }
                else
                {
                    forward = curve;
                }
            }
            if (forward is not null && reversed is not null)
            {
                builder.UpdateEdge(copy, forward, reversed, on, placed, edge.Tolerance);
            }
            else
            {
                builder.UpdateEdge(copy, forward ?? reversed, on, placed, edge.Tolerance);
            }
            // A pole has no curve in space for the new one to take its range from
            if (edge.IsDegenerate)
            {
                builder.Range(copy, on, placed, ranges[edge].First, ranges[edge].Last);
            }
        }

        // Joined up into loops: from each edge to the nearest that starts from its corner
        while (left.Count > 0)
        {
            var loop = new List<(Edge Use, Curve2D Curve, Point2D Start, Point2D End)> { left[0] };
            left.RemoveAt(0);
            while (true)
            {
                // On from here, or closed where the first edge is the one that comes next
                var current = loop[^1];
                Vertex corner = Exploration.LastVertex(current.Use, true);
                (Edge Use, Curve2D Curve, Point2D Start, Point2D End)[] next =
                    [.. left.Append(loop[0]).Where(l => Exploration.FirstVertex(l.Use, true).IsSame(corner)).OrderBy(l => l.Start.DistanceTo(current.End))];
                if (next.Length == 0)
                {
                    return null;
                }
                double near = next[0].Start.DistanceTo(current.End) + 1e-6;
                if (next.Length > 1 && next[1].Start.DistanceTo(current.End) <= near)
                {
                    // The face touches itself here: it goes on along the edge first met turning clockwise from the way back, the face being on the left
                    Vector2D back = Leaving(current.Use, current.Curve, atEnd: true);
                    next = [.. next.Where(l => l.Start.DistanceTo(current.End) <= near).OrderBy(l => Clockwise(back, Leaving(l.Use, l.Curve, atEnd: false)))];
                }
                if (next[0].Use.Equals(loop[0].Use))
                {
                    break;
                }
                loop.Add(next[0]);
                left.RemoveAt(left.FindIndex(l => l.Use.Equals(next[0].Use)));
            }
            foreach (var simple in Simple(loop))
            {
                OnePole(simple);
                builder.Add(face, WireOf(builder, simple.Select(l => As(copies[l.Use], l.Use.Orientation == Orientation.Reversed))));
            }
        }
        return face;

        // A loop that comes back to a corner of its own, as where a hole touches the outline, in loops that don't
        static List<List<(Edge Use, Curve2D Curve, Point2D Start, Point2D End)>> Simple(List<(Edge Use, Curve2D Curve, Point2D Start, Point2D End)> loop)
        {
            var simple = new List<List<(Edge Use, Curve2D Curve, Point2D Start, Point2D End)>>();
            var open = new List<(Edge Use, Curve2D Curve, Point2D Start, Point2D End)>();
            foreach (var part in loop)
            {
                int back = open.FindIndex(o => Exploration.FirstVertex(o.Use, true).IsSame(Exploration.FirstVertex(part.Use, true)) && o.Start.DistanceTo(part.Start) <= 1e-6);
                if (back >= 0)
                {
                    simple.Add(open.GetRange(back, open.Count - back));
                    open.RemoveRange(back, open.Count - back);
                }
                open.Add(part);
            }
            simple.Add(open);
            return simple;
        }

        // A pole's edges that come one after the other made one: a face has one edge at each time it comes to a pole
        void OnePole(List<(Edge Use, Curve2D Curve, Point2D Start, Point2D End)> loop)
        {
            for (int i = 0; i < loop.Count && loop.Count > 1; i++)
            {
                var (a, b) = (loop[i], loop[(i + 1) % loop.Count]);
                if (!a.Use.IsDegenerate || !b.Use.IsDegenerate || a.End.DistanceTo(b.Start) > 1e-6 || !OnLine(b.End, a.Start, a.End - a.Start) || !((a.End - a.Start).Dot(b.End - b.Start) > 0))
                {
                    continue;
                }
                Vector2D way = b.End - a.Start;
                Shape vertex = Exploration.FirstVertex(a.Use, true);
                var pole = new Edge();
                builder.MakeEdge(ref pole);
                builder.UpdateEdge(pole, new LineCurve2D(a.Start, new Direction2D(way.X, way.Y)), on, placed, Math.Max(a.Use.Tolerance, b.Use.Tolerance));
                builder.Add(pole, vertex.Oriented(Orientation.Forward));
                builder.Add(pole, vertex.Oriented(Orientation.Reversed));
                builder.Range(pole, 0, way.Magnitude);
                builder.Degenerated(pole, true);
                foreach (Shape old in copies.Where(c => c.Value.IsSame(copies[a.Use]) || c.Value.IsSame(copies[b.Use])).Select(static c => c.Key).ToArray())
                {
                    copies[old] = pole;
                }
                copies[pole] = pole;
                loop[i] = (pole, new LineCurve2D(a.Start, new Direction2D(way.X, way.Y)), a.Start, b.End);
                loop.RemoveAt((i + 1) % loop.Count);
                i = -1;
            }
        }

        // Which way an edge leaves one of its ends
        static Vector2D Leaving(Edge use, Curve2D curve, bool atEnd)
        {
            Interval range = use.Range;
            bool high = atEnd != (use.Orientation == Orientation.Reversed);
            double from = high ? range.Maximum : range.Minimum;
            return curve.Evaluate(from + (high ? -1e-3 : 1e-3) * (range.Maximum - range.Minimum)) - curve.Evaluate(from);
        }

        static double Clockwise(Vector2D from, Vector2D to)
        {
            double angle = Math.Atan2(-from.Cross(to), from.Dot(to));
            return angle > 1e-9 ? angle : angle + 2 * Math.PI;
        }

        static bool Whole(double gap, double period) => Math.Abs(period > 0 ? gap - Math.Round(gap / period) * period : gap) <= 1e-6 * Math.Max(1, period);
    }

    // A shape's own parts, as they are in it
    private sealed class Iterates(Shape shape) : List<Shape>(Parts(shape))
    {
        private static IEnumerable<Shape> Parts(Shape shape)
        {
            for (var parts = new Iterator(shape, false); parts.More(); parts.Next())
            {
                yield return parts.Value();
            }
        }
    }
}
