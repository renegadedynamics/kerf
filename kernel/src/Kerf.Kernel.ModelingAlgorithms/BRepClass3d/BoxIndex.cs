// Kerf: a tree of axis-aligned boxes, for the point classifiers of faces of many edges (not a port of an OCCT file;
// decision 89901).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Classification;

/// <summary>
/// A balanced tree of axis-aligned boxes in two or three dimensions, made once and only read after (so it can be shared
/// across threads), each node holding the least box round its items. It finds the items whose box meets a box, the items
/// whose box is within a distance of a point, and the item whose box is nearest a point. Each query is exact against the
/// boxes as stored: a node is passed over only where its box rules out every item under it (distances are taken by
/// <see cref="Distance"/>, the same arithmetic as an item's own, and are no larger for a node than for any item it
/// holds, its box holding theirs, the arithmetic being monotone), so the items found are exactly those a visit of every
/// item finds. Boxes may be infinite but not NaN (refused when made); queries are for finite points only, callers
/// visiting every item otherwise. Each query gives the nodes and items it looked at, for the callers' work counts.
/// </summary>
internal sealed class BoxIndex
{
    private const int Leaf = 4;

    private readonly int _dims;
    // Items' boxes: item i's lower corner at _lo[i * dims ..], upper at _hi[i * dims ..]
    private readonly double[] _lo, _hi;
    // The items in tree order; node k covers _order[_start[k] .. _end[k]), its children _left[k] and _right[k] (-1 for a
    // leaf), its box _nodeLo/_nodeHi[k * dims ..]
    private readonly int[] _order;
    private readonly int[] _start, _end, _left, _right;
    private readonly double[] _nodeLo, _nodeHi;
    private int _nodes;

    /// <summary>The number of items.</summary>
    public int Count { get; }

    /// <summary>A tree of <paramref name="count"/> boxes in <paramref name="dims"/> (2 or 3) dimensions, item i's lower
    /// corner at <c>lo[i * dims ..]</c> and upper at <c>hi[i * dims ..]</c> (the arrays are kept, not copied).</summary>
    public BoxIndex(int dims, int count, double[] lo, double[] hi)
    {
        _dims = dims;
        Count = count;
        _lo = lo;
        _hi = hi;
        // A NaN corner would make its nodes' boxes NaN, which every comparison passes over, items with finite boxes too
        for (int i = 0; i < count * dims; i++)
        {
            if (double.IsNaN(lo[i]) || double.IsNaN(hi[i]))
            {
                throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("A box of a BoxIndex has a NaN corner.", double.IsNaN(lo[i]) ? nameof(lo) : nameof(hi)));
            }
        }

        _order = new int[count];
        for (int i = 0; i < count; i++)
        {
            _order[i] = i;
        }

        int most = (2 * count) + 1;
        _start = new int[most];
        _end = new int[most];
        _left = new int[most];
        _right = new int[most];
        _nodeLo = new double[most * dims];
        _nodeHi = new double[most * dims];
        if (count > 0)
        {
            Build(0, count);
        }
    }

    // Node for _order[start..end): its box, then its children, split at the middle by the items' centers along the
    // longest spread of them
    private int Build(int start, int end)
    {
        int node = _nodes++;
        _start[node] = start;
        _end[node] = end;
        _left[node] = _right[node] = -1;
        for (int d = 0; d < _dims; d++)
        {
            double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
            for (int k = start; k < end; k++)
            {
                lo = Math.Min(lo, _lo[(_order[k] * _dims) + d]);
                hi = Math.Max(hi, _hi[(_order[k] * _dims) + d]);
            }
            _nodeLo[(node * _dims) + d] = lo;
            _nodeHi[(node * _dims) + d] = hi;
        }

        if (end - start <= Leaf)
        {
            return node;
        }

        int axis = 0;
        double widest = -1;
        for (int d = 0; d < _dims; d++)
        {
            double cLo = double.PositiveInfinity, cHi = double.NegativeInfinity;
            for (int k = start; k < end; k++)
            {
                double c = Center(_order[k], d);
                cLo = Math.Min(cLo, c);
                cHi = Math.Max(cHi, c);
            }
            if (cHi - cLo > widest)
            {
                (axis, widest) = (d, cHi - cLo);
            }
        }

        int a = axis;
        Array.Sort(_order, start, end - start, Comparer<int>.Create((x, y) =>
        {
            int c = Center(x, a).CompareTo(Center(y, a));
            return c != 0 ? c : x.CompareTo(y);
        }));
        int middle = start + ((end - start) / 2);
        _left[node] = Build(start, middle);
        _right[node] = Build(middle, end);
        return node;
    }

    // An item's center along d (0 for a box infinite that way): only to order the items, so any value serves
    private double Center(int item, int d)
    {
        double c = 0.5 * (_lo[(item * _dims) + d] + _hi[(item * _dims) + d]);
        return double.IsFinite(c) ? c : 0;
    }

    /// <summary>The distance from the point to the box (0 inside it): the arithmetic the 3D queries, and their callers'
    /// own tests, share.</summary>
    public static double Distance(double x0, double y0, double z0, double x1, double y1, double z1, in Point3D p)
    {
        double dx = Math.Max(0, Math.Max(x0 - p.X, p.X - x1));
        double dy = Math.Max(0, Math.Max(y0 - p.Y, p.Y - y1));
        double dz = Math.Max(0, Math.Max(z0 - p.Z, p.Z - z1));
        return Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
    }

    private double NodeDistance(int node, in Point3D p)
    {
        int b = node * 3;
        return Distance(_nodeLo[b], _nodeLo[b + 1], _nodeLo[b + 2], _nodeHi[b], _nodeHi[b + 1], _nodeHi[b + 2], p);
    }

    private double ItemDistance(int item, in Point3D p)
    {
        int b = item * 3;
        return Distance(_lo[b], _lo[b + 1], _lo[b + 2], _hi[b], _hi[b + 1], _hi[b + 2], p);
    }

    private static bool Meets(double[] boxLo, double[] boxHi, int at, int dims, ReadOnlySpan<double> lo, ReadOnlySpan<double> hi)
    {
        for (int d = 0; d < dims; d++)
        {
            if (!(boxLo[at + d] <= hi[d] && boxHi[at + d] >= lo[d]))
            {
                return false;
            }
        }
        return true;
    }

    /// <summary>Adds to <paramref name="into"/> the items whose box meets the closed box lo..hi, in no set order; gives
    /// the nodes and items looked at.</summary>
    public int Overlapping(ReadOnlySpan<double> lo, ReadOnlySpan<double> hi, List<int> into)
    {
        int looked = 0;
        if (Count == 0)
        {
            return looked;
        }

        Span<int> stack = stackalloc int[96];
        int top = 0;
        stack[top++] = 0;
        while (top > 0)
        {
            int node = stack[--top];
            looked++;
            if (!Meets(_nodeLo, _nodeHi, node * _dims, _dims, lo, hi))
            {
                continue;
            }

            if (_left[node] < 0)
            {
                for (int k = _start[node]; k < _end[node]; k++)
                {
                    looked++;
                    if (Meets(_lo, _hi, _order[k] * _dims, _dims, lo, hi))
                    {
                        into.Add(_order[k]);
                    }
                }
                continue;
            }

            stack[top++] = _left[node];
            stack[top++] = _right[node];
        }

        return looked;
    }

    /// <summary>Adds to <paramref name="into"/> the items (3D) whose box is no further than <paramref name="reach"/> from
    /// the point by <see cref="Distance"/>, in no set order; gives the nodes and items looked at.</summary>
    public int Within(in Point3D p, double reach, List<int> into)
    {
        int looked = 0;
        if (Count == 0)
        {
            return looked;
        }

        Span<int> stack = stackalloc int[96];
        int top = 0;
        stack[top++] = 0;
        while (top > 0)
        {
            int node = stack[--top];
            looked++;
            if (NodeDistance(node, p) > reach)
            {
                continue;
            }

            if (_left[node] < 0)
            {
                for (int k = _start[node]; k < _end[node]; k++)
                {
                    looked++;
                    if (!(ItemDistance(_order[k], p) > reach))
                    {
                        into.Add(_order[k]);
                    }
                }
                continue;
            }

            stack[top++] = _left[node];
            stack[top++] = _right[node];
        }

        return looked;
    }

    /// <summary>The item (3D) whose box is nearest the point by <see cref="Distance"/>, the lowest of those equally near,
    /// as a visit of the items in order keeping only a strictly nearer one finds (-1 where none is nearer than infinity);
    /// gives the nodes and items looked at.</summary>
    public int Nearest(in Point3D p, out double distance, out int looked)
    {
        distance = double.PositiveInfinity;
        looked = 0;
        int best = -1;
        if (Count == 0)
        {
            return best;
        }

        Span<int> stack = stackalloc int[96];
        int top = 0;
        stack[top++] = 0;
        while (top > 0)
        {
            int node = stack[--top];
            looked++;
            // A node as near as the best is still visited: a lower item in it may tie
            if (NodeDistance(node, p) > distance)
            {
                continue;
            }

            if (_left[node] < 0)
            {
                for (int k = _start[node]; k < _end[node]; k++)
                {
                    looked++;
                    int item = _order[k];
                    double d = ItemDistance(item, p);
                    if (d < distance || (d == distance && best >= 0 && item < best))
                    {
                        (best, distance) = (item, d);
                    }
                }
                continue;
            }

            // The nearer child last, so it is taken first
            int left = _left[node], right = _right[node];
            bool leftFirst = NodeDistance(left, p) <= NodeDistance(right, p);
            stack[top++] = leftFirst ? right : left;
            stack[top++] = leftFirst ? left : right;
        }

        return best;
    }
}
