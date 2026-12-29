// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Fillets;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The corners where a convex edge and a concave one end together and another sharp edge is left as it is (lane MXC; decision 95101). Whatever
/// goes there has one blend pass over the other, and ChFi3d fills the corner with a smooth patch between the two instead.
/// </summary>
internal static class MixedCorners
{
    /// <summary>A corner ChFi3d filled with a patch, and the edges blended there.</summary>
    /// <param name="At">The corner, a vertex of the shape blended.</param>
    /// <param name="Convex">The convex edges blended there.</param>
    /// <param name="Concave">The concave ones.</param>
    public readonly record struct Corner(Vertex At, ImmutableArray<Edge> Convex, ImmutableArray<Edge> Concave);

    /// <summary>The corners of both kinds, with an edge left sharp, that the algorithm filled with a patch.</summary>
    /// <param name="shape">The shape blended.</param>
    /// <param name="builder">The algorithm, after it has built.</param>
    public static List<Corner> Patched(Shape shape, FilletBuilderBase builder)
    {
        var found = new List<Corner>();
        FilletLimits.Neighbours? neighbours = null;
        foreach ((Vertex vertex, List<Edge> blended) in builder.PatchedVertices())
        {
            neighbours ??= new FilletLimits.Neighbours(shape);
            Edge[] concave = [.. blended.Where(e => FilletLimits.IsConcave(neighbours, e))];
            if (concave.Length > 0 && concave.Length < blended.Count && builder.LeavesSharp(vertex, blended))
            {
                found.Add(new Corner(vertex, [.. blended.Where(e => !concave.Contains(e))], [.. concave]));
            }
        }
        return found;
    }

    /// <summary>A warning for each such corner, but for those already warned of.</summary>
    /// <param name="shape">The shape blended.</param>
    /// <param name="builder">The algorithm, after it has built.</param>
    /// <param name="what">"fillet" or "chamfer".</param>
    /// <param name="said">What is said of the result already.</param>
    public static ImmutableArray<Diagnostic> Warnings(Shape shape, FilletBuilderBase builder, string what, ImmutableArray<Diagnostic> said) =>
        [.. Patched(shape, builder)
            .Where(c => said.IsDefaultOrEmpty || !said.Any(d => d.Code == FilletDiagnostics.CornerPatched && !d.Shapes.IsDefaultOrEmpty && d.Shapes[0].IsSame(c.At)))
            .Select(c => Warning(c, what))];

    /// <summary>What a result says of its patched corners, for one built on from it.</summary>
    public static ImmutableArray<Diagnostic> Said(Result<ShapeWithHistory<Shape>> made) =>
        [.. made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.CornerPatched && !d.IsError)];

    /// <summary>Whether a warning is of such a corner.</summary>
    public static bool IsMixed(Diagnostic said) => said.Code == FilletDiagnostics.CornerPatched && said.Message.Contains(Meets, StringComparison.Ordinal);

    private const string Meets = "where an outside edge and an inside edge meet and another edge is left sharp";

    private static Diagnostic Warning(Corner corner, string what)
    {
        // A chamfer's whole corner is a face across the ends of the three, which lie in one plane only where the faces there are square to one another
        string all = what == "chamfer" ? "gives a small face across the corner instead, flat where the faces there are square to one another" : "usually gives the exact one";
        return Diagnostic.Warning(FilletDiagnostics.CornerPatched,
                $"The {what}'s corner at {LocalFrame.Said(corner.At.Point, static c => c.ToString("G6", CultureInfo.InvariantCulture))}, {Meets}, "
                + $"is filled with a smooth patch, which isn't the exact shape. The {what}s along the edges are right. Taking all of the corner's edges together {all}.")
            .WithShapes([corner.At, .. corner.Convex, .. corner.Concave]);
    }
}
