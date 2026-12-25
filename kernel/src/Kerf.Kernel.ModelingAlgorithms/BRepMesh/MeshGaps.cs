// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Meshing;

/// <summary>Kerf: fills the holes the triangulation of a face leaves beside its internal edges (decision 84405).</summary>
/// <remarks>
/// OCCT's triangulator meshes the two sides of each internal link in turn. Meshing one can take away triangles beside another
/// met before it, and nothing puts them back, so the mesh is left open, mostly by the two triangles beside one link. Here each
/// such hole's outline is found from the triangles left, those sides with no triangle beside them that aren't the face's own
/// outline, and filled with triangles between its nodes. No node is made, and no triangle taken away but two that run along one
/// side the same way, of which one lies over others: the ground of both is filled again.
/// </remarks>
internal static class MeshGaps
{
    /// <summary>
    /// The mesh with its holes filled, or null where it has none. <paramref name="inside"/> are the links of the internal edges,
    /// the lesser node first, and <paramref name="outline"/> those of the face's outlines, each from node to node with the face
    /// to its left; nodes count from 0.
    /// </summary>
    public static Triangulation? Filled(Triangulation mesh, HashSet<(int, int)> inside, HashSet<(int, int)> outline)
    {
        var kept = new List<(int A, int B, int C)>(mesh.TriangleCount);
        var beside = new Dictionary<(int, int), int>();
        var doubled = new HashSet<int>();
        for (int t = 1; t <= mesh.TriangleCount; t++)
        {
            mesh.Triangle(t).Get(out int a, out int b, out int c);
            kept.Add((a - 1, b - 1, c - 1));
            foreach ((int, int) side in (ReadOnlySpan<(int, int)>)[(a - 1, b - 1), (b - 1, c - 1), (c - 1, a - 1)])
            {
                if (!beside.TryAdd(side, t - 1))
                {
                    doubled.Add(t - 1);
                    doubled.Add(beside[side]);
                }
            }
        }

        if (doubled.Count > 0)
        {
            kept = [.. kept.Where((_, t) => !doubled.Contains(t))];
        }

        var sides = new HashSet<(int, int)>(kept.SelectMany(static t => ((int, int)[])[(t.A, t.B), (t.B, t.C), (t.C, t.A)]));

        // The sides a triangle is missing from, in its own direction: the other way along one with no neighbour, and an
        // outline's with no triangle at all
        var missing = new SortedDictionary<int, List<int>>();
        void Miss(int from, int to)
        {
            if (!missing.TryGetValue(from, out List<int>? ends))
            {
                missing[from] = ends = [];
            }

            ends.Add(to);
        }

        foreach ((int a, int b) in sides.Order())
        {
            if (!sides.Contains((b, a)) && !outline.Contains((a, b)))
            {
                Miss(b, a);
            }
        }

        if (missing.Count == 0)
        {
            return null;
        }

        foreach ((int a, int b) in outline.Order())
        {
            if (!sides.Contains((a, b)) && !outline.Contains((b, a)))
            {
                Miss(a, b);
            }
        }

        var made = new List<(int A, int B, int C)>();
        foreach (List<int> hole in Holes(missing))
        {
            // Cutting its corners off can come to a side there already, which four triangles would then share
            if ((Cut(mesh, inside, sides, [.. hole]) ?? Divided(mesh, inside, sides, hole)) is { } filling)
            {
                made.AddRange(filling);
                foreach ((int a, int b, int c) in filling)
                {
                    sides.UnionWith([(a, b), (b, c), (c, a)]);
                }
            }
        }

        if (made.Count == 0)
        {
            return null;
        }

        int count = kept.Count;
        var filled = new Triangulation();
        filled.ResizeTriangles(count + made.Count, false);
        for (int t = 0; t < count + made.Count; t++)
        {
            (int a, int b, int c) = t < count ? kept[t] : made[t - count];
            filled.SetTriangle(t + 1, new Triangle1(a + 1, b + 1, c + 1));
        }

        filled.ResizeNodes(mesh.NodeCount, false);
        filled.AddUVNodes();
        for (int i = 1; i <= mesh.NodeCount; i++)
        {
            filled.SetNode(i, mesh.Node(i));
            filled.SetUVNode(i, mesh.UVNode(i));
        }

        return filled;
    }

    // The closed runs of the missing sides, each cut off where it comes back to a node it has been through; one that ends
    // without closing is no hole's outline and is left
    private static List<List<int>> Holes(SortedDictionary<int, List<int>> missing)
    {
        var holes = new List<List<int>>();
        foreach (int start in missing.Keys.ToArray())
        {
            while (missing[start].Count > 0)
            {
                List<int> run = [start];
                while (missing.TryGetValue(run[^1], out List<int>? ends) && ends.Count > 0)
                {
                    int next = ends[^1];
                    ends.RemoveAt(ends.Count - 1);
                    int back = run.IndexOf(next);
                    if (back < 0)
                    {
                        run.Add(next);
                        continue;
                    }

                    if (run.Count - back > 2)
                    {
                        holes.Add(run.GetRange(back, run.Count - back));
                    }

                    run.RemoveRange(back + 1, run.Count - back - 1);
                }
            }
        }

        return holes;
    }

    // Twice the area of three nodes in the parameters, positive where they turn left
    private static double Turned(Triangulation mesh, int a, int b, int c)
    {
        Point2D p = mesh.UVNode(a + 1), q = mesh.UVNode(b + 1), r = mesh.UVNode(c + 1);
        return (q.X - p.X) * (r.Y - p.Y) - (q.Y - p.Y) * (r.X - p.X);
    }

    // The most corners of a hole divided the slow way, whose time rises with their cube
    private const int MostDivided = 150;

    // The best of all the ways to divide a hole that use no side there already: with the fewest triangles turned wrong and the
    // most of the internal edges' links, then the shortest cuts. Null where there is none, and the hole is left open
    private static List<(int A, int B, int C)>? Divided(Triangulation mesh, HashSet<(int, int)> inside, HashSet<(int, int)> sides, List<int> hole)
    {
        int n = hole.Count;
        if (n > MostDivided)
        {
            return null;
        }

        var best = new (int Wrong, double Length, int Middle)?[n, n];
        for (int span = 1; span < n; span++)
        {
            Cancellation.ThrowIfRequested();
            for (int i = 0; i + span < n; i++)
            {
                int j = i + span, a = hole[i], b = hole[j];
                if (span == 1)
                {
                    best[i, j] = (0, 0.0, -1);
                    continue;
                }

                int own = 0;
                double length = 0.0;
                if (span < n - 1)
                {
                    if (sides.Contains((a, b)) || sides.Contains((b, a)))
                    {
                        continue;
                    }

                    own = inside.Contains(a < b ? (a, b) : (b, a)) ? -1 : 0;
                    length = mesh.UVNode(a + 1).DistanceTo(mesh.UVNode(b + 1));
                }

                for (int k = i + 1; k < j; k++)
                {
                    if (best[i, k] is { } left && best[k, j] is { } right)
                    {
                        (int Wrong, double Length, int Middle) found = (own + left.Wrong + right.Wrong + (Turned(mesh, a, hole[k], b) > 0 ? 0 : 1),
                                                                        length + left.Length + right.Length, k);
                        if (best[i, j] is not { } before || found.CompareTo(before) < 0)
                        {
                            best[i, j] = found;
                        }
                    }
                }
            }
        }

        if (best[0, n - 1] is null)
        {
            return null;
        }

        var made = new List<(int A, int B, int C)>();
        var spans = new Stack<(int I, int J)>([(0, n - 1)]);
        while (spans.TryPop(out var at))
        {
            int middle = best[at.I, at.J]!.Value.Middle;
            if (middle >= 0)
            {
                made.Add((hole[at.I], hole[middle], hole[at.J]));
                spans.Push((at.I, middle));
                spans.Push((middle, at.J));
            }
        }

        return made;
    }

    // Cuts a hole's corners off one by one: one whose cut is an internal edge's link, if any; else, of those with no other node
    // of the outline inside them, the one with the most room for its longest side; or failing any, the one turned least wrong.
    // Null where it comes to every corner's cut being a side there already
    private static List<(int A, int B, int C)>? Cut(Triangulation mesh, HashSet<(int, int)> inside, HashSet<(int, int)> sides, List<int> hole)
    {
        var made = new List<(int A, int B, int C)>();
        var cuts = new HashSet<(int, int)>();
        double Turn(int a, int b, int c) => Turned(mesh, a, b, c);
        bool There(int a, int c) => sides.Contains((a, c)) || sides.Contains((c, a)) || cuts.Contains((a, c));

        while (hole.Count > 3)
        {
            Cancellation.ThrowIfRequested();
            int best = 0;
            (int Rank, double Room) most = (-2, 0);
            for (int i = 0; i < hole.Count; i++)
            {
                int a = hole[(i + hole.Count - 1) % hole.Count], b = hole[i], c = hole[(i + 1) % hole.Count];
                double turn = Turn(a, b, c);
                (int Rank, double Room) found = There(a, c) ? (-1, turn)
                    : inside.Contains(a < c ? (a, c) : (c, a)) ? (2, turn)
                    : turn > 0 && !hole.Any(d => d != a && d != b && d != c && Turn(a, b, d) >= 0 && Turn(b, c, d) >= 0 && Turn(c, a, d) >= 0)
                        ? (1, turn / mesh.UVNode(a + 1).DistanceSquaredTo(mesh.UVNode(c + 1)))
                    : (0, turn);
                if (most.Rank < -1 || found.CompareTo(most) > 0)
                {
                    (best, most) = (i, found);
                }
            }

            if (most.Rank < 0)
            {
                return null;
            }

            (int before, int after) = (hole[(best + hole.Count - 1) % hole.Count], hole[(best + 1) % hole.Count]);
            made.Add((before, hole[best], after));
            cuts.Add((after, before));
            cuts.Add((before, after));
            hole.RemoveAt(best);
        }

        made.Add((hole[0], hole[1], hole[2]));
        return made;
    }
}
