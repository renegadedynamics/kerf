// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Topology;

namespace Kerf.Fillets;

// Edges that end where a face beside them runs smoothly into a wall, as a bar's top edges and a round boss's foot on a bar as wide as the
// boss (lane RCF). ChFi3d ends one such edge there right (decisions 88701 and 88702), but not where the wall's seam comes up to the same
// vertex, nor where the convex edge and the concave one are asked for together. The first is asked again with the seam moved, the second one
// kind after the other: the convex edges first, so that the ball rolling round the foot rolls over their rounds too (decision 88703).
internal static partial class FilletLimits
{
    /// <summary>The fillet or chamfer of edges that end where faces meet smoothly, asked again of the public operation, with its own checks, on
    /// the shape with its seams moved off the edges' ends, or of the convex edges and then the concave ones. Null where neither applies or
    /// builds.</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="specs">What was asked, an edge each.</param>
    /// <param name="edge">A spec's edge.</param>
    /// <param name="together">Whether convex edges and concave ones may be built one kind after the other: rounds, whose ball rolls over the
    /// rounds before it, not chamfers, where each edge's own is meant.</param>
    /// <param name="build">The public operation, of a shape and its edges.</param>
    /// <param name="moved">A spec for an edge that took its edge's place, on the shape the history leads to; null where it can't be.</param>
    public static EngineOutcome? AtTangentEnds<T>(Shape shape, T[] specs, Func<T, Edge> edge, Func<T, Edge, History, T?> moved, bool together,
                                                  Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build)
        where T : struct => Safely(() => OffSeams(shape, specs, edge, moved, build) ?? (together ? ConvexThenConcave(shape, specs, edge, moved, build) : null));

    /// <summary>Whether some of the edges are concave and some not.</summary>
    public static bool BothKinds(Shape shape, IReadOnlyList<Edge> edges)
    {
        var neighbours = new Neighbours(shape);
        return edges.Select(e => IsConcave(neighbours, e)).Distinct().Count() > 1;
    }

    private static EngineOutcome? OffSeams<T>(Shape shape, T[] specs, Func<T, Edge> edge, Func<T, Edge, History, T?> moved, Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build)
        where T : struct
    {
        Edge[] edges = [.. specs.Select(edge)];
        if (shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound) || !EndsOnSeam(shape, edges)
            || Reseam(shape, edges) is not { } reseamed)
        {
            return null;
        }
        (Shape remade, ReShape reshape, History history) = reseamed;
        var next = new List<T>();
        var images = new List<(Edge From, Edge To)>();
        foreach (T spec in specs)
        {
            if (Images(reshape, edge(spec)) is not { } own)
            {
                return null;
            }
            foreach (Edge image in own)
            {
                if (moved(spec, image, history) is not { } there)
                {
                    return null;
                }
                next.Add(there);
                images.Add((edge(spec), image));
            }
        }
        if (EndsOnSeam(remade, [.. next.Select(edge)]) || build(remade, [.. next]) is not { IsSuccess: true } done)
        {
            return null;
        }

        // Each edge asked for made what its image made, and is gone
        var made = done.Value.History.ToEngine();
        history.Merge(made, keepsMakers: true);
        foreach ((Edge from, Edge to) in images)
        {
            foreach (Shape face in made.Generated(to))
            {
                history.AddGenerated(from, face);
            }
        }
        foreach (T spec in specs)
        {
            history.Remove(edge(spec));
        }
        Shape result = done.Value.Shape;
        return new EngineOutcome(true, () => result, history, Valid: true, Warnings: done.Diagnostics);
    }

    private static EngineOutcome? ConvexThenConcave<T>(Shape shape, T[] specs, Func<T, Edge> edge, Func<T, Edge, History, T?> moved,
                                                       Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build) where T : struct
    {
        var neighbours = new Neighbours(shape);
        T[] concave = [.. specs.Where(s => IsConcave(neighbours, edge(s)))], convex = [.. specs.Where(s => !IsConcave(neighbours, edge(s)))];
        if (concave.Length == 0 || convex.Length == 0 || build(shape, convex) is not { IsSuccess: true } first)
        {
            return null;
        }
        Shape middle = first.Value.Shape;
        var history = new History(first.Value.History.ToEngine());
        var own = new HashSet<Shape>(middle.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
        var next = new List<T>();
        foreach (T spec in concave)
        {
            Shape[] images = [.. history.Modified(edge(spec))];
            if (images.Length == 0 && history.IsRemoved(edge(spec)))
            {
                return null;
            }
            // With every piece of an edge the convex edges' blends cut in several, which the history can leave out, in the shape's order
            images = images.Length == 0 ? [edge(spec)]
                : images.All(own.Contains) ? [.. middle.AllEdges().Where(e => images.Any(i => i.IsSame(e)) || LiesAlong(e, edge(spec))).Select(static e => (Shape)e)] : images;
            foreach (Shape image in images)
            {
                if (!own.Contains(image) || moved(spec, ShapeCasts.Edge(image), history) is not { } there)
                {
                    return null;
                }
                next.Add(there);
            }
        }

        // Nothing but what was asked for: a ball that runs on along a round's own edge can come to one that was meant to stay sharp, as a boss's
        // foot does past an upright of it (decision 95104)
        Edge[] now = [.. middle.AllEdges()];
        if (!OnlyAsked(shape, middle, [.. next.Select(edge)], [.. Along(shape, concave.Select(edge)).SelectMany(e => Pieces(e, now, history) ?? [])], history)
            || build(middle, [.. next]) is not { IsSuccess: true } done)
        {
            return null;
        }
        history.Merge(done.Value.History.ToEngine(), keepsMakers: true);
        Shape result = done.Value.Shape;
        return new EngineOutcome(true, () => result, history, Valid: true, Warnings: [.. first.Diagnostics, .. done.Diagnostics]);
    }

    // The edges blended with those given: they and what runs on smoothly from them
    private static List<Edge> Along(Shape shape, IEnumerable<Edge> edges)
    {
        var chains = new MakeFillet(shape);
        foreach (Edge edge in edges)
        {
            chains.Add(1.0, edge);
        }
        return [.. Enumerable.Range(1, chains.ContourCount).SelectMany(c => Enumerable.Range(1, chains.NbEdges(c)).Select(i => chains.Edge(c, i)))];
    }

    // Whether an edge lies on another all along
    private static bool LiesAlong(Edge piece, Edge whole)
    {
        if (Tool.Degenerated(piece) || Tool.Degenerated(whole))
        {
            return false;
        }
        Tool.Range(piece, out double a, out double b);
        var curve = new EdgeCurveAdaptor(piece);
        return Enumerable.Range(1, 5).All(i => Gap(new MakeVertex(curve.Value(a + (b - a) * i / 6)).Vertex(), whole) is { } off && off < Tolerance);
    }

    /// <summary>The convex edges built, and then the concave ones, by the public operation; null where one doesn't build.</summary>
    public static EngineOutcome? ConvexEdgesFirst<T>(Shape shape, T[] specs, Func<T, Edge> edge, Func<T, Edge, History, T?> moved, Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build)
        where T : struct => Safely(() => ConvexThenConcave(shape, specs, edge, moved, build));

    // The face of a later shape a face became: itself, or what it was modified to where the edge lies on it; null where it's gone
    private static Face? Became(Face face, Edge beside, History history)
    {
        IReadOnlyList<Shape> images = history.Modified(face);
        if (images.Count == 0)
        {
            return history.IsRemoved(face) ? null : face;
        }
        foreach (Shape image in images)
        {
            if (image.Type == ShapeKind.Face && image.AllEdges().Any(e => e.IsSame(beside)))
            {
                return ShapeCasts.Face(image);
            }
        }
        return null;
    }

    /// <summary>A round's edge as a later shape holds it; null for one whose radius varies.</summary>
    public static EdgeFillet? Moved(EdgeFillet spec, Edge to, History history) => spec.Varies ? null : spec with { Edge = to };

    /// <summary>A chamfer's edge, and the face its first length is measured on, as a later shape holds them.</summary>
    public static EdgeChamfer? Moved(EdgeChamfer spec, Edge to, History history) =>
        spec.ReferenceFace is not { } on ? spec with { Edge = to } : Became(on, to, history) is { } there ? spec with { Edge = to, ReferenceFace = there } : null;

    /// <summary>Whether the convex edges build, and then the concave ones: what the failure below may then say to do.</summary>
    public static bool ConvexFirstBuilds<T>(Shape shape, T[] specs, Func<T, Edge> edge, Func<T, Edge, History, T?> moved, Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build)
        where T : struct => Safely(() => ConvexThenConcave(shape, specs, edge, moved, build)) is { IsDone: true };

    /// <summary>The failure where ChFi3d ended some of the edges at a smooth meeting of faces and guessed at others.</summary>
    /// <param name="edges">The edges asked for.</param>
    /// <param name="what">What was asked.</param>
    /// <param name="convexFirst">Whether the convex edges and then the others were found to build.</param>
    public static Diagnostic TangentEndsFailure(Edge[] edges, string what, bool convexFirst = false) =>
        Diagnostic.Error(FilletDiagnostics.TangentEnd, $"The {what} on {Edges(edges)} ends where the faces beside {(edges.Length == 1 ? "it" : "them")} meet smoothly, and it couldn't be built there right"
                                                       + (convexFirst ? $" in one step. It builds in two: {what} the convex edges first, and then the others." : "."))
            .WithShapes(edges.Select(static e => (Shape)e));
}
