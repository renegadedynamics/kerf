// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Approximation;
using Kerf.Engine.Collections;
using Kerf.Engine.Topology;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// Kerf (decision 98302): the proved distances of a Boolean's new edges from their faces, computed only when asked, for
/// the assurance layer to read. A new edge is one of the result whose edge (its TShape) is in none of the inputs: the
/// section edges, built from the faces' intersection curves and their fits, and the pieces of the inputs' edges the
/// sections split.
/// </summary>
internal static class SectionEdgeDistances
{
    /// <summary>
    /// The new edges of <paramref name="result"/> (none of <paramref name="inputs"/>' edges), each with its distance from
    /// its faces: proved within its tolerance where the proof succeeds, the tolerance as measured where not, at least the
    /// proved distance where a point is proved beyond it. Degenerated edges are left out. Never fails the Boolean: a
    /// curve or surface the proof doesn't model leaves its edge measured. Hears the cancellation in force at every edge, face
    /// and piece.
    /// </summary>
    public static IReadOnlyList<EdgeDistance> Of(in Shape result, IEnumerable<Shape> inputs,
                                                 int budget = CurveOnSurfaceProof.DefaultBudget)
    {
        var old = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        foreach (Shape input in inputs)
        {
            for (var explorer = new Explorer(input, ShapeKind.Edge); explorer.More(); explorer.Next())
            {
                if (explorer.Current().TShape() is { } tshape)
                {
                    old.Add(tshape);
                }
            }
        }

        var faces = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        Exploration.MapShapesAndUniqueAncestors(result, ShapeKind.Edge, ShapeKind.Face, faces);
        var distances = new List<EdgeDistance>();
        for (int i = 0; i < faces.Count; i++)
        {
            Cancellation.ThrowIfRequested();
            Shape shape = faces.KeyAt(i);
            if (shape.TShape() is { } tshape && old.Contains(tshape))
            {
                continue;
            }

            var ofEdge = new List<Face>();
            foreach (Shape face in faces.ValueAt(i))
            {
                ofEdge.Add(ShapeCasts.Face(face));
            }

            EdgeDistance? distance = EdgeDistances.Prove(ShapeCasts.Edge(shape), ofEdge, budget);
            if (distance is not null)
            {
                distances.Add(distance);
            }
        }

        return distances;
    }
}
