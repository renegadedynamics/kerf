// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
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
    /// <param name="reaches">For rounds, how far from each edge they reach.</param>
    public static EngineOutcome? AtTangentEnds<T>(Shape shape, T[] specs, Func<T, Edge> edge, Func<T, Edge, History, T?> moved, bool together,
                                                  Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build, Edge[]? chain = null, Func<IReadOnlyList<(Edge Edge, double Reach)>>? reaches = null)
        where T : struct => Safely(() => OffSeams(shape, specs, edge, moved, build) ?? (together ? ConvexThenConcave(shape, specs, edge, moved, build, chain, reaches) : null));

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
                                                       Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build, Edge[]? chain = null,
                                                       Func<IReadOnlyList<(Edge Edge, double Reach)>>? reaches = null) where T : struct
    {
        var neighbours = new Neighbours(shape);
        T[] concave = [.. specs.Where(s => IsConcave(neighbours, edge(s)))], convex = [.. specs.Where(s => !IsConcave(neighbours, edge(s)))];
        if (concave.Length == 0 || convex.Length == 0)
        {
            return null;
        }
        if (chain is null)
        {
            return InTwo(shape, concave, convex, [], [], edge, moved, build);
        }

        // Rounding a rib's upright makes its two feet run on into one another, and a round asked on the one then takes the other too. So a convex edge
        // that ends where a concave edge is asked for and another isn't waits, and is rounded with the concave ones (decision 95271). Where that isn't
        // built, as at a rib as long as its plate, every convex edge that ends on a concave one asked for waits. Convex edges that share a corner stay in one step
        // (decision 95274): where one of two is rounded first, the other runs on over the end of its round into the third edge there
        var taken = new HashSet<Shape>(chain.Select(static e => (Shape)e), ShapeHasher.Instance);
        Edge[] others = [.. shape.AllEdges().Where(e => !taken.Contains(e))], spared = [.. others.Where(e => IsConcave(neighbours, e))];
        T[] meeting = Joined(convex.Where(s => At(s, static (_, inside) => inside))), waiting = Joined(convex.Where(s => At(s, static (left, inside) => left && inside)));
        return Split(waiting) ?? (meeting.Length > waiting.Length ? Split(meeting) : null);

        EngineOutcome? Split(T[] waiting) =>
            InTwo(shape, [.. concave, .. waiting], [.. convex.Except(waiting)], others, spared, edge, moved, build) is { } built && (reaches is null || EndsStand(others, taken, reaches(), built.Shape())) ? built : null;

        // Convex specs with every other that shares a corner with one of them, or with one that does
        T[] Joined(IEnumerable<T> some)
        {
            var corners = new HashSet<Shape>(some.SelectMany(s => edge(s).AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
            for (int was = -1; was != corners.Count;)
            {
                was = corners.Count;
                corners.UnionWith(convex.Where(Touches).SelectMany(s => edge(s).AllVertices()).Select(static v => (Shape)v));
            }
            return [.. convex.Where(Touches)];

            bool Touches(T spec) => edge(spec).AllVertices().Any(v => corners.Contains(v));
        }

        // Whether at an end of a spec's edge: a concave edge left sharp is there, and a concave one that is rounded
        bool At(T spec, Func<bool, bool, bool> holds) => edge(spec).AllVertices().Any(v =>
        {
            Edge[] inside = [.. neighbours.Edges(v).Where(e => IsConcave(neighbours, e))];
            return holds(inside.Any(e => !taken.Contains(e)), inside.Any(e => taken.Contains(e)));
        });
    }

    // The convex edges built, and the concave ones over them; null where one doesn't build, or it rounds one of the others, or takes away one of them that is spared
    private static EngineOutcome? InTwo<T>(Shape shape, T[] concave, T[] convex, Edge[] others, Edge[] spared, Func<T, Edge> edge, Func<T, Edge, History, T?> moved,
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
        if (RunsInto(middle, [.. next.Select(edge)], others, history) || build(middle, [.. next]) is not { IsSuccess: true } done)
        {
            return null;
        }
        history.Merge(done.Value.History.ToEngine(), keepsMakers: true);

        // However it was built, no edge the call doesn't take is rounded, and no concave one is gone (decision 95272). A hollow's goes where a round takes the
        // hollow whole: the part is then rounded without the hollow, which is cut again (86101)
        Shape result = done.Value.Shape;
        if (others.Any(e => history.Generated(e).Any(static f => f.Type == ShapeKind.Face)) || spared.Any(e => history.IsRemoved(e)))
        {
            return null;
        }
        return new EngineOutcome(true, () => result, history, Valid: true, Warnings: [.. first.Diagnostics, .. done.Diagnostics]);
    }

    // Whether each edge that starts at the end of one the rounds take is still an edge of the result where it is farthest from them, if that is past their reach: asked
    // of the shape, as the history may leave a round out (decision 95274)
    private static bool EndsStand(Edge[] others, HashSet<Shape> taken, IReadOnlyList<(Edge Edge, double Reach)> reaches, Shape result)
    {
        var ends = new HashSet<Shape>(taken.SelectMany(static e => e.AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
        Shape[]? edges = null;
        foreach (Edge other in others.Where(e => !Tool.Degenerated(e) && e.AllVertices().Any(v => ends.Contains(v))))
        {
            Tool.Range(other, out double a, out double b);
            var curve = new EdgeCurveAdaptor(other);
            // The rounds may reach a little further where a ball rolls over another round, so half as much again
            (Point3D at, double past) = Enumerable.Range(0, 9).Select(i => curve.Value(a + (b - a) * i / 8)).Select(p => (p, reaches.Min(r => Distance(p, r.Edge) - 1.5 * r.Reach))).MaxBy(static p => p.Item2);
            if (past > 0)
            {
                edges ??= [.. result.AllEdges().Where(static e => !Tool.Degenerated(e)).Select(static e => (Shape)e)];
                if (!edges.Any(e => Distance(at, e) <= 10 * Tolerance))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // Whether the rounds of a step would run on into one of the others, as the step before left it. An edge whose neighbour at a corner is rounded and it isn't
    // yet runs on smoothly, over the end of that round, into the third edge there (decision 95274)
    private static bool RunsInto(Shape middle, Edge[] asked, Edge[] others, History history)
    {
        if (others.Length == 0)
        {
            return false;
        }
        var chains = new MakeFillet(middle);
        foreach (Edge edge in asked)
        {
            if (!chains.InternalBuilder().IsSmooth(edge, global::Kerf.Engine.Fillets.ChFi3d.SmoothAngle) && chains.Contour(edge) == 0)
            {
                chains.Add(1, edge);
            }
        }
        var taken = new HashSet<Shape>(Enumerable.Range(1, chains.ContourCount).SelectMany(c => Enumerable.Range(1, chains.NbEdges(c)).Select(j => (Shape)chains.Edge(c, j))), ShapeHasher.Instance);
        taken.ExceptWith(asked.Select(static e => (Shape)e));
        return taken.Count > 0 && others.Any(e => taken.Contains(e) || history.Modified(e).Any(taken.Contains));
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
    public static EngineOutcome? ConvexEdgesFirst<T>(Shape shape, T[] specs, Func<T, Edge> edge, Func<T, Edge, History, T?> moved, Func<Shape, T[], Result<ShapeWithHistory<Shape>>> build, Edge[] chain,
                                                      Func<IReadOnlyList<(Edge Edge, double Reach)>> reaches)
        where T : struct => Safely(() => ConvexThenConcave(shape, specs, edge, moved, build, chain, reaches));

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
