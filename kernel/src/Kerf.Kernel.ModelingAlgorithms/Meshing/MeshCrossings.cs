// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Meshing;

/// <summary>
/// Whether a mesh's triangles cross or touch each other anywhere but where they share a corner or an edge (decision
/// 2805): a bounding-volume tree over the triangles' boxes finds the pairs whose boxes meet, and each pair is decided by
/// the exact orientation tests, so touching counts as touching however close. Pairs sharing a corner are crossing only
/// where they meet beyond it; pairs sharing an edge only where they fold onto each other in one plane.
/// </summary>
internal static class MeshCrossings
{
    private const int LeafSize = 4;

    /// <summary>
    /// How many pairs of the triangles <paramref name="tri"/> (three point indices each, every point distinct, every
    /// triangle of some area) on <paramref name="p"/> cross or touch, counting up to <paramref name="cap"/>; the first
    /// pair found (triangle indices from 0, the lower first), or (-1, -1). Where <paramref name="consider"/> is given, only
    /// the pairs it accepts are tested (separate solids aren't checked against each other).
    /// </summary>
    public static int Count(double[] p, int[] tri, int cap, out (int A, int B) first, CancellationToken cancellationToken = default,
                            Func<int, int, bool>? consider = null)
    {
        int n = tri.Length / 3;
        first = (-1, -1);
        if (n < 2)
        {
            return 0;
        }

        var boxes = new double[6 * n];
        var centres = new double[3 * n];
        for (int t = 0; t < n; t++)
        {
            for (int axis = 0; axis < 3; axis++)
            {
                double a = p[3 * tri[3 * t] + axis], b = p[3 * tri[3 * t + 1] + axis], c = p[3 * tri[3 * t + 2] + axis];
                double lo = Math.Min(a, Math.Min(b, c)), hi = Math.Max(a, Math.Max(b, c));
                boxes[6 * t + axis] = lo;
                boxes[6 * t + 3 + axis] = hi;
                centres[3 * t + axis] = 0.5 * (lo + hi);
            }
        }

        var tree = new Tree(boxes, centres, n);
        int found = 0;
        (int, int) firstFound = (-1, -1);
        var stack = new Stack<(int, int)>();
        stack.Push((0, 0));
        long visited = 0;
        while (stack.Count > 0 && found < cap)
        {
            if ((++visited & 0xFFFF) == 0)
            {
                cancellationToken.ThrowIfCancellationRequested();
            }

            var (i, j) = stack.Pop();
            if (i == j)
            {
                if (tree.IsLeaf(i))
                {
                    for (int x = tree.Start[i]; x < tree.Start[i] + tree.Count[i]; x++)
                    {
                        for (int y = x + 1; y < tree.Start[i] + tree.Count[i]; y++)
                        {
                            Pair(tree.Order[x], tree.Order[y]);
                        }
                    }
                }
                else
                {
                    stack.Push((tree.Left[i], tree.Right[i]));
                    stack.Push((tree.Right[i], tree.Right[i]));
                    stack.Push((tree.Left[i], tree.Left[i]));
                }

                continue;
            }

            if (!Overlap(tree.Box, i, tree.Box, j))
            {
                continue;
            }

            bool leafI = tree.IsLeaf(i), leafJ = tree.IsLeaf(j);
            if (leafI && leafJ)
            {
                for (int x = tree.Start[i]; x < tree.Start[i] + tree.Count[i]; x++)
                {
                    for (int y = tree.Start[j]; y < tree.Start[j] + tree.Count[j]; y++)
                    {
                        Pair(tree.Order[x], tree.Order[y]);
                    }
                }
            }
            else if (!leafI && (leafJ || tree.Count[i] >= tree.Count[j]))
            {
                stack.Push((tree.Right[i], j));
                stack.Push((tree.Left[i], j));
            }
            else
            {
                stack.Push((i, tree.Right[j]));
                stack.Push((i, tree.Left[j]));
            }
        }

        first = firstFound;
        return found;

        void Pair(int a, int b)
        {
            if (found >= cap || !Overlap(boxes, a, boxes, b) || (consider is not null && !consider(a, b)) || !Touch(p, tri, a, b))
            {
                return;
            }

            found++;
            (int lo, int hi) = a < b ? (a, b) : (b, a);
            if (firstFound.Item1 < 0 || lo < firstFound.Item1 || (lo == firstFound.Item1 && hi < firstFound.Item2))
            {
                firstFound = (lo, hi);
            }
        }
    }

    private static bool Overlap(double[] boxesA, int a, double[] boxesB, int b)
    {
        for (int axis = 0; axis < 3; axis++)
        {
            if (boxesA[6 * a + axis] > boxesB[6 * b + 3 + axis] || boxesB[6 * b + axis] > boxesA[6 * a + 3 + axis])
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>Whether triangles <paramref name="s"/> and <paramref name="t"/> meet anywhere they don't share.</summary>
    internal static bool Touch(double[] p, int[] tri, int s, int t)
    {
        int a0 = tri[3 * s], a1 = tri[3 * s + 1], a2 = tri[3 * s + 2];
        int b0 = tri[3 * t], b1 = tri[3 * t + 1], b2 = tri[3 * t + 2];
        int shared = (a0 == b0 || a0 == b1 || a0 == b2 ? 1 : 0) + (a1 == b0 || a1 == b1 || a1 == b2 ? 1 : 0)
                     + (a2 == b0 || a2 == b1 || a2 == b2 ? 1 : 0);
        switch (shared)
        {
            case 0:
                // Two triangles meet only if an edge of one meets the other: where they cross, the ends of the segment
                // they share lie on edges; where one holds the other in its plane, the held one's edges are in it
                return SegmentTriangle(p, a0, a1, b0, b1, b2) || SegmentTriangle(p, a1, a2, b0, b1, b2) || SegmentTriangle(p, a2, a0, b0, b1, b2)
                       || SegmentTriangle(p, b0, b1, a0, a1, a2) || SegmentTriangle(p, b1, b2, a0, a1, a2) || SegmentTriangle(p, b2, b0, a0, a1, a2);
            case 1:
            {
                // Sharing corner v, they meet elsewhere only if the edge of one opposite v meets the other: what they
                // share is convex and holds v, so it reaches from v to a point on one of those edges
                int v = a0 == b0 || a0 == b1 || a0 == b2 ? a0 : a1 == b0 || a1 == b1 || a1 == b2 ? a1 : a2;
                (int x, int y) = Opposite(a0, a1, a2, v);
                (int z, int w) = Opposite(b0, b1, b2, v);
                return SegmentTriangle(p, x, y, b0, b1, b2) || SegmentTriangle(p, z, w, a0, a1, a2);
            }

            case 2:
            {
                // Sharing an edge, they meet elsewhere only if they lie in one plane on the same side of it: folded
                int a = a0 != b0 && a0 != b1 && a0 != b2 ? a0 : a1 != b0 && a1 != b1 && a1 != b2 ? a1 : a2;
                int b = b0 != a0 && b0 != a1 && b0 != a2 ? b0 : b1 != a0 && b1 != a1 && b1 != a2 ? b1 : b2;
                (int u, int w) = Opposite(a0, a1, a2, a);
                if (ExactPredicates.Orient3D(p, u, w, a, b) != 0)
                {
                    return false;
                }

                int axis = DropAxis(p, u, w, a);
                return Orient2(p, axis, u, w, a) * Orient2(p, axis, u, w, b) > 0;
            }

            default:
                // The same three corners: a duplicate, which the edges' count refuses before this is asked
                return true;
        }
    }

    private static (int, int) Opposite(int a, int b, int c, int v) => v == a ? (b, c) : v == b ? (c, a) : (a, b);

    /// <summary>Whether the closed segment p–q meets the closed triangle a, b, c (of some area).</summary>
    internal static bool SegmentTriangle(double[] pts, int p, int q, int a, int b, int c)
    {
        int o1 = ExactPredicates.Orient3D(pts, a, b, c, p), o2 = ExactPredicates.Orient3D(pts, a, b, c, q);
        if ((o1 > 0 && o2 > 0) || (o1 < 0 && o2 < 0))
        {
            return false;
        }

        if (o1 == 0 && o2 == 0)
        {
            return Coplanar(pts, p, q, a, b, c);
        }

        int s1 = ExactPredicates.Orient3D(pts, p, q, a, b), s2 = ExactPredicates.Orient3D(pts, p, q, b, c), s3 = ExactPredicates.Orient3D(pts, p, q, c, a);
        return (s1 >= 0 && s2 >= 0 && s3 >= 0) || (s1 <= 0 && s2 <= 0 && s3 <= 0);
    }

    // In the triangle's plane, seen along an axis it doesn't stand edge-on to, so the projection keeps every incidence
    private static bool Coplanar(double[] pts, int p, int q, int a, int b, int c)
    {
        int axis = DropAxis(pts, a, b, c);
        if (Inside(pts, axis, a, b, c, p) || Inside(pts, axis, a, b, c, q))
        {
            return true;
        }

        return Segments(pts, axis, p, q, a, b) || Segments(pts, axis, p, q, b, c) || Segments(pts, axis, p, q, c, a);
    }

    private static bool Inside(double[] pts, int axis, int a, int b, int c, int x)
    {
        int s1 = Orient2(pts, axis, a, b, x), s2 = Orient2(pts, axis, b, c, x), s3 = Orient2(pts, axis, c, a, x);
        return (s1 >= 0 && s2 >= 0 && s3 >= 0) || (s1 <= 0 && s2 <= 0 && s3 <= 0);
    }

    private static bool Segments(double[] pts, int axis, int p, int q, int r, int s)
    {
        int d1 = Orient2(pts, axis, r, s, p), d2 = Orient2(pts, axis, r, s, q);
        int d3 = Orient2(pts, axis, p, q, r), d4 = Orient2(pts, axis, p, q, s);
        if (d1 * d2 < 0 && d3 * d4 < 0)
        {
            return true;
        }

        return (d1 == 0 && Between(pts, axis, r, s, p)) || (d2 == 0 && Between(pts, axis, r, s, q))
               || (d3 == 0 && Between(pts, axis, p, q, r)) || (d4 == 0 && Between(pts, axis, p, q, s));
    }

    // Whether x, in a line with r and s, lies between them (both projected coordinates, exactly)
    private static bool Between(double[] pts, int axis, int r, int s, int x)
    {
        (int i, int j) = Kept(axis);
        return Math.Min(pts[3 * r + i], pts[3 * s + i]) <= pts[3 * x + i] && pts[3 * x + i] <= Math.Max(pts[3 * r + i], pts[3 * s + i])
               && Math.Min(pts[3 * r + j], pts[3 * s + j]) <= pts[3 * x + j] && pts[3 * x + j] <= Math.Max(pts[3 * r + j], pts[3 * s + j]);
    }

    private static (int, int) Kept(int dropped) => dropped == 0 ? (1, 2) : dropped == 1 ? (2, 0) : (0, 1);

    private static int Orient2(double[] pts, int axis, int a, int b, int c)
    {
        (int i, int j) = Kept(axis);
        return ExactPredicates.Orient2D(pts[3 * a + i], pts[3 * a + j], pts[3 * b + i], pts[3 * b + j], pts[3 * c + i], pts[3 * c + j]);
    }

    /// <summary>
    /// The axis to look along at triangle a, b, c: its normal's largest component where the triangle isn't edge-on that
    /// way (checked exactly), otherwise another that it isn't edge-on to.
    /// </summary>
    internal static int DropAxis(double[] pts, int a, int b, int c)
    {
        double ux = pts[3 * b] - pts[3 * a], uy = pts[3 * b + 1] - pts[3 * a + 1], uz = pts[3 * b + 2] - pts[3 * a + 2];
        double vx = pts[3 * c] - pts[3 * a], vy = pts[3 * c + 1] - pts[3 * a + 1], vz = pts[3 * c + 2] - pts[3 * a + 2];
        double nx = Math.Abs(uy * vz - uz * vy), ny = Math.Abs(uz * vx - ux * vz), nz = Math.Abs(ux * vy - uy * vx);
        int best = nx >= ny && nx >= nz ? 0 : ny >= nz ? 1 : 2;
        if (Orient2(pts, best, a, b, c) != 0)
        {
            return best;
        }

        for (int axis = 0; axis < 3; axis++)
        {
            if (Orient2(pts, axis, a, b, c) != 0)
            {
                return axis;
            }
        }

        return best;
    }

    /// <summary>A bounding-volume tree over boxes, split at the median of the longest side of their centres.</summary>
    private sealed class Tree
    {
        public readonly int[] Order;
        public readonly List<int> Start = [], Count = [], Left = [], Right = [];
        public double[] Box = [];
        private readonly List<double> _box = [];

        public Tree(double[] boxes, double[] centres, int n)
        {
            Order = new int[n];
            for (int i = 0; i < n; i++)
            {
                Order[i] = i;
            }

            var keys = new double[n];
            var work = new Stack<(int Node, int From, int To)>();
            work.Push((NewNode(), 0, n));
            while (work.Count > 0)
            {
                var (node, from, to) = work.Pop();
                Bound(node, boxes, from, to);
                Start[node] = from;
                Count[node] = to - from;
                if (to - from <= LeafSize)
                {
                    continue;
                }

                int axis = LongestAxis(centres, from, to);
                for (int i = from; i < to; i++)
                {
                    keys[i] = centres[3 * Order[i] + axis];
                }

                // Sorting the range by the key splits it at its median; ties keep their indices' order, so the tree
                // is the same each run
                Array.Sort(keys, Order, from, to - from);
                int middle = (from + to) / 2;
                int left = NewNode(), right = NewNode();
                Left[node] = left;
                Right[node] = right;
                work.Push((right, middle, to));
                work.Push((left, from, middle));
            }

            Box = [.. _box];
        }

        public bool IsLeaf(int node) => Left[node] < 0;

        private int NewNode()
        {
            Start.Add(0);
            Count.Add(0);
            Left.Add(-1);
            Right.Add(-1);
            for (int i = 0; i < 6; i++)
            {
                _box.Add(0);
            }

            return Start.Count - 1;
        }

        private void Bound(int node, double[] boxes, int from, int to)
        {
            for (int axis = 0; axis < 3; axis++)
            {
                double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
                for (int i = from; i < to; i++)
                {
                    lo = Math.Min(lo, boxes[6 * Order[i] + axis]);
                    hi = Math.Max(hi, boxes[6 * Order[i] + 3 + axis]);
                }

                _box[6 * node + axis] = lo;
                _box[6 * node + 3 + axis] = hi;
            }
        }

        private int LongestAxis(double[] centres, int from, int to)
        {
            int best = 0;
            double longest = -1;
            for (int axis = 0; axis < 3; axis++)
            {
                double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
                for (int i = from; i < to; i++)
                {
                    lo = Math.Min(lo, centres[3 * Order[i] + axis]);
                    hi = Math.Max(hi, centres[3 * Order[i] + axis]);
                }

                if (hi - lo > longest)
                {
                    longest = hi - lo;
                    best = axis;
                }
            }

            return best;
        }
    }
}
