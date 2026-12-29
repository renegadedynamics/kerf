// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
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
    /// <param name="chain">For rounds, every edge they take: the edges asked for and those that run on smoothly from them.</param>
    public static EngineOutcome? AtTangentEnds<T>(Shape shape, T[] specs, Func<T, Edge> edge, Func<T, Edge, History, T?> moved, bool together,
                                                  Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build, Edge[]? chain = null)
        where T : struct => Safely(() => OffSeams(shape, specs, edge, moved, build) ?? (together ? ConvexThenConcave(shape, specs, edge, moved, build, chain) : null));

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
                                                       Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build, Edge[]? chain = null) where T : struct
    {
        var neighbours = new Neighbours(shape);
        T[] concave = [.. specs.Where(s => IsConcave(neighbours, edge(s)))], convex = [.. specs.Where(s => !IsConcave(neighbours, edge(s)))];
        if (concave.Length == 0 || convex.Length == 0)
        {
            return null;
        }
        if (chain is null)
        {
            return InTwo(shape, concave, convex, [], edge, moved, build);
        }

        // Rounding a rib's upright makes its two feet run on into one another, and a round asked on the one then takes the other too. So a convex edge
        // that ends where a concave edge is asked for and another isn't waits, and is rounded with the concave ones (decision 95271). Where that isn't
        // built, as at a rib as long as its plate, every convex edge that ends on a concave one asked for waits
        var taken = new HashSet<Shape>(chain.Select(static e => (Shape)e), ShapeHasher.Instance);
        Edge[] spared = [.. shape.AllEdges().Where(e => !taken.Contains(e) && IsConcave(neighbours, e))];
        T[] meeting = [.. convex.Where(s => At(s, static (_, inside) => inside))], waiting = [.. meeting.Where(s => At(s, static (left, inside) => left && inside))];
        return Split(waiting) ?? (meeting.Length > waiting.Length ? Split(meeting) : null);

        EngineOutcome? Split(T[] waiting) => InTwo(shape, [.. concave, .. waiting], [.. convex.Except(waiting)], spared, edge, moved, build);

        // Whether at an end of a spec's edge: a concave edge left sharp is there, and a concave one that is rounded
        bool At(T spec, Func<bool, bool, bool> holds) => edge(spec).AllVertices().Any(v =>
        {
            Edge[] inside = [.. neighbours.Edges(v).Where(e => IsConcave(neighbours, e))];
            return holds(inside.Any(e => !taken.Contains(e)), inside.Any(e => taken.Contains(e)));
        });
    }

    // The convex edges built, and the concave ones over them; null where one doesn't build, or it rounds or takes away one of the spared edges
    private static EngineOutcome? InTwo<T>(Shape shape, T[] concave, T[] convex, Edge[] spared, Func<T, Edge> edge, Func<T, Edge, History, T?> moved,
                                           Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build) where T : struct
    {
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
        if (build(middle, [.. next]) is not { IsSuccess: true } done)
        {
            return null;
        }
        history.Merge(done.Value.History.ToEngine(), keepsMakers: true);

        // However it was built, no concave edge left out of the call is rounded, or gone but where the convex edges' rounds took all of it, as a
        // dimple's in one of them (decision 95272)
        Shape result = done.Value.Shape;
        if (spared.Any(e => history.Generated(e).Any(static f => f.Type == ShapeKind.Face) || (history.IsRemoved(e) && !IsCutAway(e, result))))
        {
            return null;
        }
        return new EngineOutcome(true, () => result, history, Valid: true, Warnings: [.. first.Diagnostics, .. done.Diagnostics]);
    }

    // Whether an edge is outside a shape all along: what was round it has been cut away, not built over
    private static bool IsCutAway(Edge edge, Shape from)
    {
        if (Tool.Degenerated(edge))
        {
            return false;
        }
        Tool.Range(edge, out double a, out double b);
        var curve = new EdgeCurveAdaptor(edge);
        return from.AllSolids() is { Length: > 0 } solids && solids.All(solid =>
        {
            var classifier = new SolidClassifier(solid);
            return Enumerable.Range(0, 9).All(i =>
            {
                classifier.Perform(curve.Value(a + (b - a) * i / 8), Tolerance);
                return classifier.State() == Containment.Out;
            });
        });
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

    /// <summary>The convex edges built, and then the concave ones, by the public operation; null where one doesn't build, or an edge outside
    /// <paramref name="chain"/>, the edges the rounds take, would be rounded too.</summary>
    public static EngineOutcome? ConvexEdgesFirst<T>(Shape shape, T[] specs, Func<T, Edge> edge, Func<T, Edge, History, T?> moved, Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build, Edge[] chain)
        where T : struct => Safely(() => ConvexThenConcave(shape, specs, edge, moved, build, chain));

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
    /// <param name="shape">The shape.</param>
    /// <param name="edges">The edges asked for.</param>
    /// <param name="what">What was asked.</param>
    /// <param name="convexFirst">Whether the convex edges and then the others were found to build.</param>
    public static Diagnostic TangentEndsFailure(Shape shape, Edge[] edges, string what, bool convexFirst = false) =>
        Diagnostic.Error(FilletDiagnostics.TangentEnd, $"The {what} on {Edges(edges)} ends where the faces beside {(edges.Length == 1 ? "it" : "them")} meet smoothly, and it couldn't be built there right"
                                                       + (convexFirst ? $" in one step. It builds in two: {what} the convex edges first, and then the others."
                                                          : Runs(edges) > 1 && BothKinds(shape, edges) ? ". Blending the edges in two calls, those at the foot first and the others after, may build it." : "."))
            .WithShapes(edges.Select(static e => (Shape)e));

    // How many runs the edges form, each of edges that touch one another
    private static int Runs(Edge[] edges)
    {
        var runs = new List<HashSet<Shape>>();
        foreach (Edge edge in edges)
        {
            var run = new HashSet<Shape>(edge.AllVertices().Select(static v => (Shape)v), ShapeHasher.Instance);
            foreach (HashSet<Shape> met in runs.Where(r => r.Overlaps(run)).ToArray())
            {
                run.UnionWith(met);
                runs.Remove(met);
            }
            runs.Add(run);
        }
        return runs.Count;
    }
}
