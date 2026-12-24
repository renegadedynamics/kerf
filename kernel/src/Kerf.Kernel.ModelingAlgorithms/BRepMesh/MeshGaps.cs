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
            Fill(mesh, inside, sides, hole, made);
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

    // Cuts a hole's corners off one by one: one whose cut is an internal edge's link, if any; else, of those with no other node
    // of the outline inside them, the one with the most room for its longest side; or failing any, the one turned least wrong.
    // One whose cut is a side there already only where every corner's is
    private static void Fill(Triangulation mesh, HashSet<(int, int)> inside, HashSet<(int, int)> sides, List<int> hole, List<(int A, int B, int C)> made)
    {
        double Turn(int a, int b, int c)
        {
            Point2D p = mesh.UVNode(a + 1), q = mesh.UVNode(b + 1), r = mesh.UVNode(c + 1);
            return (q.X - p.X) * (r.Y - p.Y) - (q.Y - p.Y) * (r.X - p.X);
        }

        while (hole.Count > 3)
        {
            Cancellation.ThrowIfRequested();
            int best = 0;
            (int Rank, double Room) most = (-2, 0);
            for (int i = 0; i < hole.Count; i++)
            {
                int a = hole[(i + hole.Count - 1) % hole.Count], b = hole[i], c = hole[(i + 1) % hole.Count];
                double turn = Turn(a, b, c);
                (int Rank, double Room) found = sides.Contains((a, c)) || sides.Contains((c, a)) ? (-1, turn)
                    : inside.Contains(a < c ? (a, c) : (c, a)) ? (2, turn)
                    : turn > 0 && !hole.Any(d => d != a && d != b && d != c && Turn(a, b, d) >= 0 && Turn(b, c, d) >= 0 && Turn(c, a, d) >= 0)
                        ? (1, turn / mesh.UVNode(a + 1).DistanceSquaredTo(mesh.UVNode(c + 1)))
                    : (0, turn);
                if (most.Rank < -1 || found.CompareTo(most) > 0)
                {
                    (best, most) = (i, found);
                }
            }

            (int before, int after) = (hole[(best + hole.Count - 1) % hole.Count], hole[(best + 1) % hole.Count]);
            made.Add((before, hole[best], after));
            sides.Add((after, before));
            sides.Add((before, after));
            hole.RemoveAt(best);
        }

        made.Add((hole[0], hole[1], hole[2]));
    }
}
