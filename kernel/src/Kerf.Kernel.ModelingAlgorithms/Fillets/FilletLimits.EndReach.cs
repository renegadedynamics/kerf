// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Fillets;

// What a fillet's settled ends leave unseen (lane RCF, review 1; decision 88709). Once its ends are right where faces meet smoothly, ChFi3d
// finishes, and nothing has looked at the faces between: where another boss, a hole or the face's own end is within the blend's reach, its
// contact runs off the face there and ChFi3d goes on over whatever is next, valid and wrong.
internal static partial class FilletLimits
{
    /// <summary>How near something else on a face beside the edges comes, where that is within the blend's reach of them; else null. The edges
    /// that lead away from the blend's ends don't count, nor do convex straight edges, whose blends are held to their own figure. Another edge
    /// blended counts where it is in another run, not joined to this one by the edges blended, and the two blends together span the gap.</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="chain">Every edge blended.</param>
    /// <param name="size">The radius, or the longest length.</param>
    /// <param name="chamfer">Whether the size is a length along the faces.</param>
    public static double? OtherWithinReach(Shape shape, IReadOnlyList<Edge> chain, double size, bool chamfer)
    {
        var neighbours = new Neighbours(shape);
        double? nearest = null;
        int[] runs = Runs(chain);
        for (int at = 0; at < chain.Count; at++)
        {
            Cancellation.ThrowIfRequested();
            Edge edge = chain[at];
            IReadOnlyList<Face> faces = neighbours.Faces(edge);
            bool concave = IsConcave(neighbours, edge);
            if (faces.Count != 2 || (!concave && new EdgeCurveAdaptor(edge).GetType() == CurveKind.Line))
            {
                continue;
            }
            Tool.Range(edge, out double a, out double b);
            double reach = Reach(neighbours, edge, size, chamfer);
            Edge[] run = [.. chain.Where((_, i) => runs[i] == runs[at])];
            Point3D on = new EdgeCurveAdaptor(edge).Value((a + b) / 2);
            for (int side = 0; side < 2; side++)
            {
                // On the blend's side of the other face, where that is a plane: a wall goes on past the plane it stands on
                Vector3D? off = neighbours.Normal(faces[1 - side]) is { } n ? new Vector3D(n) * (concave ? 1 : -1) : null;
                HashSet<Shape>? leading = null;
                foreach (Edge other in neighbours.Edges(faces[side]))
                {
                    if (Tool.Degenerated(other) || run.Any(e => e.IsSame(other)))
                    {
                        continue;
                    }
                    if (chain.Any(e => e.IsSame(other)) || Gap(other, edge) is not { } gap || gap >= reach - Tolerance)
                    {
                        continue;
                    }
                    if ((off is { } up && Points(other).All(p => new Vector3D(on, p).Dot(up) <= Tolerance))
                        || (leading ??= WaysOut([.. neighbours.Edges(faces[side])], run, reach)).Contains(other))
                    {
                        continue;
                    }
                    nearest = Math.Min(nearest ?? double.PositiveInfinity, gap);
                }
            }
        }
        return nearest;
    }

    /// <summary>How near a wall comes to the foot of a round boss, where the wall stands on the boss's flat, all round it, within the blend's reach;
    /// else null. ChFi3d brings its ball to rest on the wall's foot there, and leaves less than the blend, valid (decision 88718).</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="chain">Every edge blended.</param>
    /// <param name="size">The radius, or the longest length.</param>
    /// <param name="chamfer">Whether the size is a length along the faces.</param>
    public static double? WallWithinReach(Shape shape, IReadOnlyList<Edge> chain, double size, bool chamfer)
    {
        if (!chain.Any(static e => !Tool.Degenerated(e) && new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        double? nearest = null;
        foreach (Edge foot in chain)
        {
            if (Tool.Degenerated(foot) || new EdgeCurveAdaptor(foot).GetType() != CurveKind.Circle || neighbours.Faces(foot) is not { Count: 2 } faces || !IsConcave(neighbours, foot))
            {
                continue;
            }
            foreach (Face flat in faces.Where(f => neighbours.Normal(f) is not null))
            {
                foreach (Edge wall in Kerf.Engine.Topology.Tools.BrepTools.OuterWire(flat).AllEdges())
                {
                    if (!Tool.Degenerated(wall) && !chain.Any(e => e.IsSame(wall)) && neighbours.Faces(wall).Count == 2 && IsConcave(neighbours, wall)
                        && Gap(wall, foot) is { } gap && gap > Tolerance && gap < Reach(neighbours, foot, size, chamfer) - Tolerance)
                    {
                        nearest = Math.Min(nearest ?? double.PositiveInfinity, gap);
                    }
                }
            }
        }
        return nearest;
    }

    // How far a blend's contact is from its edge, at the most: a chamfer's length, or what the angle between the faces makes of the radius
    private static double Reach(Neighbours neighbours, Edge edge, double size, bool chamfer)
    {
        IReadOnlyList<Face> faces = neighbours.Faces(edge);
        if (chamfer || faces.Count != 2)
        {
            return size;
        }
        Tool.Range(edge, out double a, out double b);
        return Enumerable.Range(0, 9).Max(i =>
        {
            double t = a + (b - a) * i / 8;
            Vector3D n1 = OutwardAt(faces[0], edge, t), n2 = OutwardAt(faces[1], edge, t);
            return size * Math.Tan(Math.Min(Math.Atan2(n1.Cross(n2).Magnitude, n1.Dot(n2)), 0.95 * Math.PI) / 2);
        });
    }

    // Which run each edge is in: edges that share a vertex, directly or through others
    private static int[] Runs(IReadOnlyList<Edge> edges)
    {
        int[] run = [.. Enumerable.Range(0, edges.Count)];
        var first = new Dictionary<Shape, int>(ShapeHasher.Instance);
        for (int i = 0; i < edges.Count; i++)
        {
            foreach (Vertex vertex in edges[i].AllVertices())
            {
                if (!first.TryAdd(vertex, i) && run[first[vertex]] is var to && run[i] is var from && to != from)
                {
                    run = [.. run.Select(r => r == from ? to : r)];
                }
            }
        }
        return run;
    }

    private static Point3D[] Points(Edge edge)
    {
        Tool.Range(edge, out double from, out double to);
        var curve = new EdgeCurveAdaptor(edge);
        return [.. Enumerable.Range(0, 33).Select(i => curve.Value(from + (to - from) * i / 32))];
    }

    // The edges of a face that lead from the blend's ends out of its reach: each goes away all along, and the next goes on from it where it
    // ends within the reach still. The last doesn't come back, but to an end of the same run, straight as it left
    private static HashSet<Shape> WaysOut(Edge[] own, IReadOnlyList<Edge> run, double reach)
    {
        var found = new HashSet<Shape>(ShapeHasher.Instance);
        var chained = new HashSet<Shape>(run.SelectMany(static e => e.AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
        Edge[] others = [.. own.Where(e => !Tool.Degenerated(e) && !run.Any(c => c.IsSame(e)))];
        foreach ((Shape start, int first) in chained.SelectMany(v => Enumerable.Range(0, others.Length).Where(i => others[i].AllVertices().Any(w => w.IsSame(v))).Select(i => (v, i))))
        {
            Shape at = start;
            double last = 0;
            for (bool goesOn = true; goesOn;)
            {
                goesOn = false;
                int place = at.IsSame(start) ? first : Array.FindIndex(others, e => !found.Contains(e) && e.AllVertices().Any(v => v.IsSame(at)));
                if (place < 0 || others[place].AllVertices().Where(v => !v.IsSame(at)).ToArray() is not [Vertex end, ..])
                {
                    break;
                }
                Edge next = others[place];
                Point3D[] points = Points(next);
                Point3D from = Tool.Pnt(ShapeCasts.Vertex(at));
                if (points[^1].DistanceTo(from) < points[0].DistanceTo(from))
                {
                    Array.Reverse(points);
                }
                double[] away = [.. points.Select(p => run.Min(e => Gap(new MakeVertex(p).Vertex(), e) ?? 0))];
                int clear = Array.FindIndex(away, d => d >= reach - Tolerance), until = clear < 0 ? away.Length - 1 : clear;
                bool back = chained.Contains(end);
                int stays = back ? Array.FindLastIndex(away, d => d >= reach - Tolerance) : away.Length - 1;
                if ((back && clear < 0) || away[0] < last - Tolerance || !Enumerable.Range(1, until).All(i => away[i] >= away[i - 1] - Tolerance)
                    || (clear >= 0 && !(away[clear..(stays + 1)].All(d => d >= reach - Tolerance) && Enumerable.Range(stays + 1, away.Length - 1 - stays).All(i => away[i] <= away[i - 1] + Tolerance))))
                {
                    break;
                }
                found.Add(next);
                (at, last, goesOn) = (end, away[^1], clear < 0);
            }
        }
        return found;
    }

    private static double? Gap(Shape one, Shape other) => MeasureOperations.Distance(one, other).TryGetValue(out var off) ? off.Value : null;

    /// <summary>The failure where something else is within the blend's reach and the blend couldn't be built there (decision 88709).</summary>
    public static Diagnostic WithinReachFailure(Edge[] edges, double size, double gap, string what, string measure) =>
        Diagnostic.Error(FilletDiagnostics.OffRound, FormattableString.Invariant(
                $"The {what} with a {measure} of {size:G6} on {Edges(edges)} reaches something else on a face beside {(edges.Length == 1 ? "it" : "them")}, {(gap < Tolerance ? "another edge that meets " + (edges.Length == 1 ? "it" : "them") : FormattableString.Invariant($"another edge {gap:G6} away"))}, and it couldn't be built there. ")
                + $"Try a smaller {measure}.")
            .WithShapes(edges.Select(static e => (Shape)e));

    /// <summary>The failure where a convex edge and a concave one are so near that their blends overlap, and couldn't be built one kind after the
    /// other (decision 88712).</summary>
    /// <param name="edges">The edges asked for.</param>
    /// <param name="apart">How near they come, and over what.</param>
    /// <param name="what">What was asked.</param>
    /// <param name="measure">What its size is called.</param>
    public static Diagnostic OverlapFailure(Edge[] edges, Crowding apart, string what, string measure) =>
        Diagnostic.Error(FilletDiagnostics.OffRound, FormattableString.Invariant(
                $"The {what} on {Edges(edges)} {(apart.Hole ? $"has a convex edge whose {what} runs over a hole beside it, and a concave edge as well" : FormattableString.Invariant($"has a convex edge and a concave one {apart.Gap:G6} apart on one face, nearer than their two {what}s reach together"))}, ")
                + $"and it couldn't be built there. Try a smaller {measure}.")
            .WithShapes(edges.Select(static e => (Shape)e));

    /// <summary>Whether a convex edge and a concave one meet where the faces beside them touch and go on smoothly, as at a round boss in the middle of a
    /// bar as wide as the boss: the boss's wall touches the bar's side at a point, with no edge between (decision 88710).</summary>
    public static bool MeetAtTouch(Shape shape, IReadOnlyList<Edge> edges)
    {
        if (edges.Count < 2)
        {
            return false;
        }
        var neighbours = new Neighbours(shape);
        var kinds = new Dictionary<Shape, bool>(ShapeHasher.Instance);
        bool Concave(Edge e) => kinds.TryGetValue(e, out bool known) ? known : kinds[e] = IsConcave(neighbours, e);
        foreach (IGrouping<Shape, (Shape Vertex, Edge Edge)> at in edges.SelectMany(static e => e.AllVertices().Select(v => ((Shape)v, e))).GroupBy(static p => p.Item1, ShapeHasher.Instance))
        {
            Cancellation.ThrowIfRequested();
            Vertex vertex = ShapeCasts.Vertex(at.Key);
            Edge[] concave = [.. at.Select(static p => p.Edge).Where(Concave)], convex = [.. at.Select(static p => p.Edge).Where(e => !Concave(e))];
            if (concave.Length > 0 && convex.Length > 0 && concave.Any(one => convex.Any(other => Touch(neighbours, vertex, one, other))))
            {
                return true;
            }
        }
        return false;
    }

    /// <summary>Whether one of the arcs of a foot ends where its wall touches another face so.</summary>
    public static bool EndsAtTouch(Shape shape, IReadOnlyList<Edge> arcs)
    {
        var neighbours = new Neighbours(shape);
        return arcs.Any(arc => arc.AllVertices().Any(v => neighbours.Edges(v).Any(e => !arcs.Any(a => a.IsSame(e)) && Touch(neighbours, v, arc, e))));
    }

    // Whether a face beside one edge and another beside the other are tangent at a vertex of both, one of them at least curved
    private static bool Touch(Neighbours neighbours, Vertex at, Edge one, Edge other)
    {
        foreach (Face a in neighbours.Faces(one))
        {
            foreach (Face b in neighbours.Faces(other))
            {
                if (a.IsSame(b) || neighbours.Faces(one).Any(f => f.IsSame(b)) || neighbours.Faces(other).Any(f => f.IsSame(a))
                    || (neighbours.Normal(a) is not null && neighbours.Normal(b) is not null))
                {
                    continue;
                }
                Vector3D n1 = OutwardAt(a, one, Tool.Parameter(at, one)), n2 = OutwardAt(b, other, Tool.Parameter(at, other));
                if (n1.Dot(n2) > 0 && n1.Cross(n2).Magnitude <= 1e-6 * n1.Magnitude * n2.Magnitude)
                {
                    return true;
                }
            }
        }
        return false;
    }
}
