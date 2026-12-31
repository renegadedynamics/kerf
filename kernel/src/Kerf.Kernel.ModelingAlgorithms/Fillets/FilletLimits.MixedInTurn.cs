// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Topology;

namespace Kerf.Fillets;

// Corners where a convex edge and a concave one end and another sharp edge isn't asked for (lane MXC; decision 95102). ChFi3d fills them with a patch.
// The shape there is the convex edges' blends first and then the concave ones' over them, the ball rolling out over the round, or the chamfer
// carried on over the other. Each step is the public operation, with its checks; anything that isn't sure leaves ChFi3d's patch and its warning.
internal static partial class FilletLimits
{
    // Counted for the tests: calls built in steps for such a corner, and those the steps were tried on and left as they were
    internal static long s_mixedInTurn;
    internal static long s_mixedLeft;

    /// <summary>The blend made one kind after the other where a corner needs it; null where none does, or it can't be, or can't be shown to be
    /// what was asked.</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="specs">What was asked, an edge each.</param>
    /// <param name="builder">The algorithm with the edges' contours found, before it builds.</param>
    /// <param name="rolls">Whether a ball leaves the blends: rounds, not chamfers.</param>
    /// <param name="edge">A spec's edge.</param>
    /// <param name="moved">A spec for an edge that took its edge's place, on the shape the history leads to; null where it can't be.</param>
    /// <param name="build">The public operation, of a shape and its edges, which leaves such corners as patches.</param>
    public static EngineOutcome? MixedInTurn<T>(Shape shape, T[] specs, FilletBuilderBase builder, bool rolls, Func<T, Edge> edge, Func<T, Edge, History, T?> moved,
                                                Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build) where T : struct
    {
        if (specs.Length < 2 || StepsAtMixedCorners(builder, rolls, out List<Vertex> left) is not { } steps)
        {
            return null;
        }
        EngineOutcome? made = Safely(() => InSteps(shape, specs, builder, steps, left, edge, moved, build));
        Interlocked.Increment(ref made is null ? ref s_mixedLeft : ref s_mixedInTurn);
        return made;
    }

    // The step each contour is built in, from 0 and by its number less one, where a corner of both kinds has an edge left sharp; null where there's no such
    // corner, or no order. Contours that share any other corner are built in one step, as a whole corner is ChFi3d's own
    // left: the corners that stay patches. A round's own edge with the third face is tangent to both edges it lies between, so at a corner of three edges
    // where an inside edge is the one left sharp the ball would run on along that one too, which nobody asked for: a boss's upright and one side of its foot
    private static int[]? StepsAtMixedCorners(FilletBuilderBase builder, bool rolls, out List<Vertex> left)
    {
        left = [];
        int count = builder.NbElements();
        if (count < 2)
        {
            return null;
        }
        int[] group = [.. Enumerable.Range(0, count)];
        int Root(int i) => group[i] == i ? i : group[i] = Root(group[i]);
        void Join(IEnumerable<int> contours)
        {
            int? first = null;
            foreach (int contour in contours)
            {
                first ??= contour;
                group[Root(contour)] = Root(first.Value);
            }
        }
        var order = new List<(int Convex, int Concave)>();
        var kinds = new TypeOfConcavity[count];
        foreach (var (corner, sharp, ends) in builder.ContourCorners(true))
        {
            foreach (var (contour, _, kind, _) in ends)
            {
                kinds[contour - 1] = kind;
            }
            if (ends.Count < 2)
            {
                continue;
            }
            List<Edge> blended = [.. ends.Select(static e => e.Edge)];
            int[] convex = [.. ends.Where(static e => e.Kind != TypeOfConcavity.Concave).Select(static e => e.Contour - 1)];
            int[] concave = [.. ends.Where(static e => e.Kind == TypeOfConcavity.Concave).Select(static e => e.Contour - 1)];
            if (convex.Length > 0 && concave.Length > 0 && builder.LeavesSharp(corner, blended) && !(rolls && sharp == 3 && builder.LeavesConcave(corner, blended)))
            {
                if (ends.Exists(static e => e.Kind is not (TypeOfConcavity.Convex or TypeOfConcavity.Concave)))
                {
                    return null;
                }
                Join(convex);
                Join(concave);
                order.Add((convex[0], concave[0]));
            }
            else
            {
                if (convex.Length > 0 && concave.Length > 0 && builder.LeavesSharp(corner, blended))
                {
                    left.Add(corner);
                }
                Join([.. convex, .. concave]);
            }
        }
        if (order.Count == 0)
        {
            return null;
        }

        // The longest way to each group: one that comes back to itself has no order
        int[] step = new int[count];
        for (int round = 0; ; round++)
        {
            bool changed = false;
            foreach ((int convex, int concave) in order)
            {
                int from = Root(convex), to = Root(concave);
                if (step[to] < step[from] + 1)
                {
                    step[to] = step[from] + 1;
                    changed = true;
                }
            }
            if (!changed)
            {
                break;
            }
            if (round > count)
            {
                return null;
            }
        }

        // A group at no such corner goes first, or with the last where all of it is concave, so that every convex edge it could be near is there
        int last = step.Max();
        var held = order.SelectMany(o => new[] { Root(o.Convex), Root(o.Concave) }).ToHashSet();
        var outside = Enumerable.Range(0, count).Where(i => kinds[i] != TypeOfConcavity.Concave).Select(Root).ToHashSet();
        return [.. Enumerable.Range(0, count).Select(i => held.Contains(Root(i)) ? step[Root(i)] : outside.Contains(Root(i)) ? 0 : last)];
    }

    private static EngineOutcome? InSteps<T>(Shape shape, T[] specs, FilletBuilderBase builder, int[] steps, List<Vertex> left, Func<T, Edge> edge, Func<T, Edge, History, T?> moved,
                                             Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build) where T : struct
    {
        // The edges each step is of: those asked for, and those that run on smoothly from them, blended with them today too
        int count = steps.Max() + 1;
        var asked = new List<T>[count];
        var along = new List<Edge>[count];
        for (int i = 0; i < count; i++)
        {
            (asked[i], along[i]) = ([], []);
        }
        foreach (T spec in specs)
        {
            if (builder.Contains(edge(spec), out _) is > 0 and var contour)
            {
                asked[steps[contour - 1]].Add(spec);
            }
        }
        for (int contour = 1; contour <= steps.Length; contour++)
        {
            Spine spine = builder.Value(contour)!;
            for (int i = 1; i <= spine.EdgeCount; i++)
            {
                along[steps[contour - 1]].Add(spine.Edges(i));
            }
        }
        if (asked.Any(static a => a.Count == 0))
        {
            return null;
        }

        Shape current = shape;
        History? history = null;
        var warnings = new List<Diagnostic>();
        for (int i = 0; i < count; i++)
        {
            T[] next = [.. asked[i]];
            if (history is not null)
            {
                Edge[] own = [.. current.AllEdges()];
                var now = new List<T>();
                foreach (T spec in next)
                {
                    if (Pieces(edge(spec), own, history) is not { Count: > 0 } pieces)
                    {
                        return null;
                    }
                    foreach (Edge piece in pieces)
                    {
                        if (moved(spec, piece, history) is not { } there)
                        {
                            return null;
                        }
                        now.Add(there);
                    }
                }
                next = [.. now];
                if (!OnlyAsked(shape, current, [.. next.Select(edge)], [.. along[i].SelectMany(e => Pieces(e, own, history) ?? [])], history))
                {
                    return null;
                }
            }
            if (build(current, next) is not { IsSuccess: true } done || done.Value.Shape.AllSolids().Length != shape.AllSolids().Length
                || Validity.IsLoose(done.Value.Shape, [shape], Validity.LargestTolerance(done.Value.Shape), out _) is true
                || done.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastArcEnd) // its shape past the arc's end is off (decision 195501)
                || done.Diagnostics.Any(d => MixedCorners.IsMixed(d) && !left.Exists(v => v.Point.DistanceTo(ShapeCasts.Vertex(d.Shapes[0]).Point) < Tolerance)))
            {
                return null;
            }
            warnings.AddRange(done.Diagnostics.Where(d => !warnings.Any(w => w.Code == d.Code && w.Message == d.Message)));
            History made = done.Value.History.ToEngine();
            if (history is null)
            {
                history = new History(made);
            }
            else
            {
                history.Merge(made, keepsMakers: true);
            }
            current = done.Value.Shape;
        }

        // However it was built, no edge that wasn't asked for, nor runs on from one that was, is blended
        var blended = new HashSet<Shape>(along.SelectMany(static a => a).Select(static e => (Shape)e), ShapeHasher.Instance);
        if (shape.AllEdges().Any(e => !blended.Contains(e) && history!.Generated(e).Any(static f => f.Type == ShapeKind.Face)))
        {
            return null;
        }
        Shape result = current;
        return new EngineOutcome(true, () => result, history!, Valid: true, Warnings: [.. warnings]);
    }

    // What is left of an edge on a later shape, whose edges are given: itself, or every piece of it. Null where the history has something that isn't there
    private static List<Edge>? Pieces(Edge edge, Edge[] own, History history)
    {
        IReadOnlyList<Shape> images = history.Modified(edge);
        if (images.Count == 0)
        {
            return history.IsRemoved(edge) || !own.Any(e => e.IsSame(edge)) ? null : [edge];
        }

        // With the pieces the history can leave out, where a blend cut the edge in several
        return images.All(i => own.Any(e => e.IsSame(i))) ? [.. own.Where(e => images.Any(i => i.IsSame(e)) || LiesAlong(e, edge)).DistinctBy(static e => (Shape)e, ShapeHasher.Instance)] : null;
    }

    // Whether the tangent chains of the edges take in only those asked for, what ran on from them before, and edges the steps before made: that is, whose
    // faces one at least isn't any of the shape's own. Asked of the contours the operation will find, not of what comes out
    private static bool OnlyAsked(Shape shape, Shape current, Edge[] edges, IReadOnlyList<Edge> along, History history)
    {
        var chains = new MakeFillet(current);
        foreach (Edge edge in edges)
        {
            chains.Add(1.0, edge);
        }
        HashSet<Shape>? given = null;
        Neighbours? neighbours = null;
        for (int c = 1; c <= chains.ContourCount; c++)
        {
            for (int i = 1; i <= chains.NbEdges(c); i++)
            {
                Edge edge = chains.Edge(c, i);
                if (edges.Any(e => e.IsSame(edge)) || along.Any(e => e.IsSame(edge)))
                {
                    continue;
                }
                if (given is null)
                {
                    given = new HashSet<Shape>(ShapeHasher.Instance);
                    foreach (Face face in shape.AllFaces())
                    {
                        given.Add(face);
                        given.UnionWith(history.Modified(face));
                    }
                    neighbours = new Neighbours(current);
                }
                if (neighbours!.Faces(edge).All(f => given.Contains(f)))
                {
                    return false;
                }
            }
        }
        return true;
    }
}
