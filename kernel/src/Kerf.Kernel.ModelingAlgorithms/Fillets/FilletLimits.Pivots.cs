// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// Two straight edges rounded round a re-entrant corner of a plane, as an L's top at its inner corner (unit 18E). The ball rolling along
/// one comes to the corner and pivots on it to the other, so the plane is left with an arc round the corner, as the plan inset by the
/// radius has: a torus, as <see cref="BuildCorners"/> builds it (decision 1908) and as <c>FilletLimitSweepTests</c> proves layer by layer.
/// ChFi3d instead carries the two cylinders on past the corner until they meet, which takes off more, so its result there, though valid,
/// is wrong: an L of 20 with arms 6 wide and 8 tall, its top loop at 1, 1615.215 for 1615.236. Where Kerf's construction builds the edges
/// asked, which its check against the planes proves, it's taken in ChFi3d's place. It costs some twenty times ChFi3d's bytes there (52.9 MB
/// for 2.56 MB on that L), which the owner accepted, correct results first (decision 32104); a fillet with no such corner doesn't pay it.
/// </summary>
internal static partial class FilletLimits
{
    // Counted for the tests: ChFi3d's results set aside for the pivot's
    internal static long s_pivotsInstead;

    /// <summary>Kerf's construction in place of ChFi3d's result, where two of the straight edges asked meet round a re-entrant corner
    /// of a plane beside both and that construction builds them all; null otherwise, and ChFi3d's stands.</summary>
    public static EngineOutcome? PivotsInstead(Shape shape, FilletSpec[] specs, FilletOptions options)
    {
        if (options.Shape != FilletShape.Rational || specs.Length < 2 || specs.Any(s => s.EndRadius is not null || s.Radius != specs[0].Radius))
        {
            return null;
        }
        EngineOutcome? instead = Safely(() => HasPivot(shape, specs) ? BuildCorners(shape, specs) : null);
        if (instead is not null)
        {
            Interlocked.Increment(ref s_pivotsInstead);
        }
        return instead;
    }

    // Whether two of the straight edges share a vertex where a plane beside both turns back into itself
    private static bool HasPivot(Shape shape, FilletSpec[] specs)
    {
        // Only straight edges, by the vertices they share: nothing to look at unless two meet
        var atVertex = new Dictionary<Shape, List<Edge>>(ShapeHasher.Instance);
        foreach (FilletSpec spec in specs)
        {
            Edge edge = spec.Edge;
            if (Tool.Degenerated(edge) || edge.AllVertices().Length != 2 || new EdgeCurveAdaptor(edge).GetType() != CurveKind.Line)
            {
                continue;
            }
            foreach (Vertex vertex in edge.AllVertices())
            {
                if (!atVertex.TryGetValue(vertex, out List<Edge>? list))
                {
                    atVertex[vertex] = list = [];
                }
                if (!list.Any(e => e.IsSame(edge)))
                {
                    list.Add(edge);
                }
            }
        }
        if (!atVertex.Values.Any(static l => l.Count == 2))
        {
            return false;
        }
        var neighbours = new Neighbours(shape);
        foreach ((Shape vertex, List<Edge> edges) in atVertex)
        {
            if (edges.Count != 2)
            {
                continue;
            }
            foreach ((Edge one, Edge other) in new[] { (edges[0], edges[1]), (edges[1], edges[0]) })
            {
                foreach (Face face in neighbours.Faces(one))
                {
                    if (!neighbours.Faces(other).Any(f => f.IsSame(face)) || neighbours.Normal(face) is not { } normal)
                    {
                        continue;
                    }

                    // The face lies to the left of its oriented edge, seen from outside
                    Edge oriented = neighbours.Oriented(face, one);
                    var curve = new EdgeCurveAdaptor(oriented);
                    Vector3D tangent = new(curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter()));
                    if (oriented.Orientation == Orientation.Reversed)
                    {
                        tangent *= -1;
                    }
                    Vector3D inward = new Vector3D(normal).Crossed(tangent);
                    Vertex[] ends = [.. other.AllVertices()];
                    int at = ends[0].IsSame(vertex) ? 0 : 1;
                    Vector3D away = new(Tool.Pnt(ends[at]), Tool.Pnt(ends[1 - at]));
                    if (away.Dot(inward) < -1e-9 * away.Magnitude * inward.Magnitude)
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }
}
