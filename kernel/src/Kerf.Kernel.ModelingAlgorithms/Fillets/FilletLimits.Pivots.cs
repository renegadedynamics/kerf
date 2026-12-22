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
/// for 2.56 MB on that L), which the owner accepted, correct results first (decision 2559); a fillet with no such corner doesn't pay it.
/// </summary>
internal static partial class FilletLimits
{
    // Counted for the tests: ChFi3d's results set aside for the pivot's
    internal static long s_pivotsInstead;

    /// <summary>Kerf's construction in place of ChFi3d's result, where two of the straight edges asked meet round a re-entrant corner
    /// of a plane beside both: all the edges by it if it builds them; else those at such corners by it, then the rest by
    /// <paramref name="rest"/>, the whole fillet with its own checks, on what that leaves. Where neither builds (radii that differ or vary
    /// at such a corner, or edges it doesn't build there), ChFi3d's result is mitred there and wrong, so <paramref name="refused"/> says
    /// so and the fillet fails. Null with no refusal where there's no such corner, and ChFi3d's stands.</summary>
    public static EngineOutcome? PivotsInstead(Shape shape, EdgeFillet[] specs, FilletOptions options, Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> rest,
                                               out Diagnostic? refused)
    {
        refused = null;
        if (options.SurfaceForm != FilletSurfaceForm.Rational || specs.Length < 2)
        {
            return null;
        }
        List<(Point3D At, Edge One, Edge Other)> pivots = [];
        EngineOutcome? instead = Safely(() =>
        {
            pivots = ReentrantPairs(shape, specs);
            if (pivots.Count == 0)
            {
                return null;
            }
            if (specs.All(s => s.EndRadius is null && s.Radius == specs[0].Radius) && BuildCorners(shape, specs) is { } all)
            {
                return all;
            }

            // The edges at such corners first, of one radius, then the rest, where the two share no vertex: their fillets are apart, as
            // the faces' widths and arms hold them (decisions 1898, 2557), and each step is proved, the first against the planes
            EdgeFillet[] pivoting = [.. specs.Where(s => pivots.Any(p => p.One.IsSame(s.Edge) || p.Other.IsSame(s.Edge)))];
            EdgeFillet[] others = [.. specs.Where(s => !pivoting.Contains(s))];
            if (others.Length == 0 || pivoting.Any(s => s.EndRadius is not null || s.Radius != pivoting[0].Radius)
                || pivoting.Any(p => others.Any(o => o.Edge.AllVertices().Any(v => p.Edge.AllVertices().Any(w => w.IsSame(v)))))
                || BuildCorners(shape, pivoting) is not { IsDone: true } first)
            {
                return null;
            }
            return ThenTheRest(first, others, rest);
        });
        if (instead is not null)
        {
            Interlocked.Increment(ref s_pivotsInstead);
            return instead;
        }
        if (pivots.Count > 0)
        {
            (Point3D p, Edge one, Edge other) = pivots[0];
            refused = Diagnostic.Error(FilletDiagnostics.Failed, FormattableString.Invariant(
                          $"The fillet couldn't be built: two of its edges meet round a re-entrant corner at ({Math.Round(p.X, 6):G6}, {Math.Round(p.Y, 6):G6}, {Math.Round(p.Z, 6):G6}), ")
                          + "where the ball has to pivot, and OCCT's fillet mitres them there instead, taking off too much, while Kerf's construction "
                          + "can't build these edges together. With one radius on the edges at that corner, or fewer edges there, it builds.")
                      .WithShapes([one, other]);
        }
        return null;
    }

    // Each two of the straight edges, alone at a vertex among those asked, where a plane beside both turns back into itself
    private static List<(Point3D At, Edge One, Edge Other)> ReentrantPairs(Shape shape, EdgeFillet[] specs)
    {
        var pairs = new List<(Point3D At, Edge One, Edge Other)>();
        // By the vertices the edges share: nothing to look at unless two meet, and only two straight ones
        var atVertex = new Dictionary<Shape, List<Edge>>(ShapeHasher.Instance);
        foreach (EdgeFillet spec in specs)
        {
            Edge edge = spec.Edge;
            if (Tool.Degenerated(edge))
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
        static bool Straight(Edge e) => e.AllVertices().Length == 2 && new EdgeCurveAdaptor(e).GetType() == CurveKind.Line;
        if (!atVertex.Values.Any(static l => l.Count == 2 && Straight(l[0]) && Straight(l[1])))
        {
            return pairs;
        }
        var neighbours = new Neighbours(shape);
        foreach ((Shape vertex, List<Edge> edges) in atVertex)
        {
            if (edges.Count != 2 || !Straight(edges[0]) || !Straight(edges[1]))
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
                    Vector3D inward = new Vector3D(normal).Cross(tangent);
                    Vertex[] ends = [.. other.AllVertices()];
                    int at = ends[0].IsSame(vertex) ? 0 : 1;
                    Vector3D away = new(Tool.Pnt(ends[at]), Tool.Pnt(ends[1 - at]));
                    if (away.Dot(inward) < -1e-9 * away.Magnitude * inward.Magnitude && !pairs.Any(p => p.One.IsSame(other) && p.Other.IsSame(one)))
                    {
                        pairs.Add((Tool.Pnt(ends[at]), one, other));
                    }
                }
            }
        }
        return pairs;
    }
}
