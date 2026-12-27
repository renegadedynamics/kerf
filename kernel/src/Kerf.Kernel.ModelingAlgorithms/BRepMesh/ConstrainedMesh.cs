// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Meshing.Tools;
using Kerf.Geometry;
using Kerf.Meshing;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: the triangles of a face with internal edges, found again where the triangulator left a hole beside one or laid
/// triangles over others (decision 84405).
/// </summary>
/// <remarks>
/// <para>
/// OCCT's triangulator meshes the two sides of each internal link in turn. Meshing one can take away triangles beside another
/// met before it, and nothing puts them back; and it can leave triangles turned over, whose folds lie on the surface, so
/// neither the mesh's volume nor its distance from the surface shows them. <see cref="IsSound"/> finds both.
/// </para>
/// <para>
/// Such a mesh isn't patched: <see cref="Made"/> joins its nodes again by a constrained Delaunay triangulation. The nodes are
/// put in one by one, the outline's links and then the internal edges' are forced by changing over the diagonals across them,
/// and the triangles on the face's side of its outline are kept. Each has its nodes anticlockwise by an exact test and each of its
/// sides but the outline's has one neighbour, so there is no hole and no fold. No node is made. The time is close to
/// proportional to the nodes.
/// </para>
/// </remarks>
internal sealed class ConstrainedMesh
{
    // A triangle's height under this share of its longest side is taken as none: which way it is wound says nothing
    private const double Flat = 1e-9;

    private readonly List<Point2D> _at;
    private readonly int _count;
    // Three to a triangle: its nodes, anticlockwise, and the triangle beside the side from each to the next, or -1
    private readonly List<int> _nodes = [];
    private readonly List<int> _beside = [];
    // A triangle of each node
    private readonly int[] _of;
    private readonly HashSet<(int, int)> _kept = [];
    private int _last;

    private ConstrainedMesh(Point2D[] at)
    {
        _count = at.Length;
        _at = [.. at];
        _of = new int[at.Length + 3];
        double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
        foreach (Point2D p in at)
        {
            (x0, y0, x1, y1) = (Math.Min(x0, p.X), Math.Min(y0, p.Y), Math.Max(x1, p.X), Math.Max(y1, p.Y));
        }

        // One triangle about them all, far enough that it takes little part
        double size = 1000 * Math.Max(Math.Max(x1 - x0, y1 - y0), double.Epsilon), x = 0.5 * (x0 + x1), y = 0.5 * (y0 + y1);
        _at.Add(new Point2D(x - size, y - size));
        _at.Add(new Point2D(x + size, y - size));
        _at.Add(new Point2D(x, y + size));
        AddTriangle(_count, _count + 1, _count + 2, -1, -1, -1);
    }

    /// <summary>
    /// Whether the mesh covers the face once: each side of a triangle has one neighbour the other way along it, or is a link of
    /// the outline and has none, and no triangle is wound clockwise. <paramref name="at"/> are the nodes in the triangulator's
    /// parameters and <paramref name="outline"/> the links of the face's outlines, each from node to node with the face to its left;
    /// nodes count from 0.
    /// </summary>
    public static bool IsSound(Triangulation mesh, Point2D[] at, HashSet<(int, int)> outline)
    {
        var sides = new HashSet<(int, int)>(3 * mesh.TriangleCount);
        for (int t = 1; t <= mesh.TriangleCount; t++)
        {
            mesh.Triangle(t).Get(out int a, out int b, out int c);
            (a, b, c) = (a - 1, b - 1, c - 1);
            if (!sides.Add((a, b)) || !sides.Add((b, c)) || !sides.Add((c, a)))
            {
                return false;
            }

            Point2D p = at[a], q = at[b], r = at[c];
            double turn = (q.X - p.X) * (r.Y - p.Y) - (q.Y - p.Y) * (r.X - p.X);
            if (turn < -Flat * Math.Max(p.DistanceSquaredTo(q), Math.Max(q.DistanceSquaredTo(r), r.DistanceSquaredTo(p))))
            {
                return false;
            }
        }

        // (an outline's link both ways along has the face on its two sides)
        return outline.All(sides.Contains) && sides.All(side => outline.Contains((side.Item2, side.Item1)) == outline.Contains(side)
                                                                    ? sides.Contains((side.Item2, side.Item1))
                                                                    : outline.Contains(side) && !sides.Contains((side.Item2, side.Item1)));
    }

    /// <summary>
    /// The mesh's nodes joined again, or null where that can't be done: two of them at one place, or an outline that crosses
    /// itself, passes through a node or isn't closed. A link of <paramref name="inside"/>, the internal edges', the lesser node
    /// first, that crosses another or the outline is left out.
    /// </summary>
    public static Triangulation? Made(Triangulation mesh, Point2D[] at, HashSet<(int, int)> inside, HashSet<(int, int)> outline, Action<long>? count = null)
    {
        var made = new ConstrainedMesh(at) { _steps = count };
        if (outline.Count == 0 || !made.PutIn())
        {
            return null;
        }

        foreach ((int a, int b) in outline.Order())
        {
            if (!made.Force(a, b, through: false))
            {
                return null;
            }
        }

        foreach ((int a, int b) in inside.Order())
        {
            made.Force(a, b, through: true);
        }

        return made.Inside(outline) is { } triangles ? Of(mesh, triangles) : null;
    }

    private static Triangulation? Of(Triangulation mesh, List<(int A, int B, int C)> triangles)
    {
        var used = new bool[mesh.NodeCount];
        foreach ((int a, int b, int c) in triangles)
        {
            used[a] = used[b] = used[c] = true;
        }

        if (used.Contains(false))
        {
            // A node outside the outline: its number can't be given up, nor may it be left on no triangle
            return null;
        }

        var made = new Triangulation();
        made.ResizeTriangles(triangles.Count, false);
        for (int t = 0; t < triangles.Count; t++)
        {
            (int a, int b, int c) = triangles[t];
            made.SetTriangle(t + 1, new Triangle1(a + 1, b + 1, c + 1));
        }

        made.ResizeNodes(mesh.NodeCount, false);
        made.AddUVNodes();
        for (int i = 1; i <= mesh.NodeCount; i++)
        {
            made.SetNode(i, mesh.Node(i));
            made.SetUVNode(i, mesh.UVNode(i));
        }

        return made;
    }

    private int AddTriangle(int a, int b, int c, int ab, int bc, int ca)
    {
        int t = _nodes.Count / 3;
        _nodes.AddRange([a, b, c]);
        _beside.AddRange([ab, bc, ca]);
        _of[a] = _of[b] = _of[c] = t;
        return t;
    }

    private void SetTriangle(int t, int a, int b, int c, int ab, int bc, int ca)
    {
        (_nodes[3 * t], _nodes[3 * t + 1], _nodes[3 * t + 2]) = (a, b, c);
        (_beside[3 * t], _beside[3 * t + 1], _beside[3 * t + 2]) = (ab, bc, ca);
        _of[a] = _of[b] = _of[c] = t;
    }

    private void ChangeBeside(int t, int from, int to)
    {
        if (t >= 0)
        {
            int k = _beside[3 * t] == from ? 0 : _beside[3 * t + 1] == from ? 1 : 2;
            _beside[3 * t + k] = to;
        }
    }

    private int Turn(int a, int b, int c) => ExactPredicates.Orient2D(_at[a].X, _at[a].Y, _at[b].X, _at[b].Y, _at[c].X, _at[c].Y);

    // Counts the triangles passed through and changed (decision 84406)
    private Action<long>? _steps;

    private static (int, int) Key(int a, int b) => a < b ? (a, b) : (b, a);

    // Every node, in strips to and fro, so that each is found near the one before
    private bool PutIn()
    {
        int strips = Math.Max(1, (int)Math.Sqrt(_count / 2.0));
        double low = double.MaxValue, high = double.MinValue;
        for (int i = 0; i < _count; i++)
        {
            (low, high) = (Math.Min(low, _at[i].Y), Math.Max(high, _at[i].Y));
        }

        int Strip(int i) => high > low ? Math.Min(strips - 1, (int)((_at[i].Y - low) / (high - low) * strips)) : 0;
        var order = Enumerable.Range(0, _count).Select(i => (Strip: Strip(i), X: Strip(i) % 2 == 0 ? _at[i].X : -_at[i].X, I: i)).Order().ToArray();
        for (int k = 0; k < order.Length; k++)
        {
            if ((k & 255) == 0)
            {
                Cancellation.ThrowIfRequested();
            }

            if (!PutIn(order[k].I))
            {
                return false;
            }
        }

        return true;
    }

    private bool PutIn(int node)
    {
        // Walked to, from triangle to triangle across a side the node is beyond: that ends where the triangles are Delaunay's,
        // and the count is for those that rounding has left not quite so
        int t = _last, on = -1;
        for (int step = 0; ; step++)
        {
            _steps?.Invoke(MeshWork.Link);
            if (step > _nodes.Count)
            {
                return false;
            }

            int across = -1;
            on = -1;
            for (int i = 0; i < 3; i++)
            {
                int k = (i + step) % 3, side = Turn(_nodes[3 * t + k], _nodes[3 * t + (k + 1) % 3], node);
                if (side < 0)
                {
                    across = k;
                    break;
                }

                if (side == 0)
                {
                    if (on >= 0)
                    {
                        // On two sides: at a node there already
                        return false;
                    }

                    on = k;
                }
            }

            if (across < 0)
            {
                break;
            }

            t = _beside[3 * t + across];
            if (t < 0)
            {
                return false;
            }
        }

        var doubtful = new Stack<(int T, int Node)>();
        if (on < 0)
        {
            (int a, int b, int c) = (_nodes[3 * t], _nodes[3 * t + 1], _nodes[3 * t + 2]);
            (int ab, int bc, int ca) = (_beside[3 * t], _beside[3 * t + 1], _beside[3 * t + 2]);
            int second = _nodes.Count / 3, third = second + 1;
            SetTriangle(t, a, b, node, ab, second, third);
            AddTriangle(b, c, node, bc, third, t);
            AddTriangle(c, a, node, ca, t, second);
            ChangeBeside(bc, t, second);
            ChangeBeside(ca, t, third);
            doubtful.Push((t, node));
            doubtful.Push((second, node));
            doubtful.Push((third, node));
        }
        else
        {
            // On a side: both its triangles halved
            int o = _beside[3 * t + on];
            if (o < 0)
            {
                return false;
            }

            (int a, int b, int c) = (_nodes[3 * t + on], _nodes[3 * t + (on + 1) % 3], _nodes[3 * t + (on + 2) % 3]);
            (int bc, int ca) = (_beside[3 * t + (on + 1) % 3], _beside[3 * t + (on + 2) % 3]);
            int j = _nodes[3 * o] == b ? 0 : _nodes[3 * o + 1] == b ? 1 : 2;
            int d = _nodes[3 * o + (j + 2) % 3];
            (int ad, int db) = (_beside[3 * o + (j + 1) % 3], _beside[3 * o + (j + 2) % 3]);
            int t2 = _nodes.Count / 3, o2 = t2 + 1;
            // (c, a, node), (b, c, node), (d, b, node), (a, d, node)
            SetTriangle(t, c, a, node, ca, o2, t2);
            AddTriangle(b, c, node, bc, t, o);
            AddTriangle(a, d, node, ad, o, t);
            SetTriangle(o, d, b, node, db, t2, o2);
            ChangeBeside(bc, t, t2);
            ChangeBeside(ad, o, o2);
            doubtful.Push((t, node));
            doubtful.Push((t2, node));
            doubtful.Push((o, node));
            doubtful.Push((o2, node));
        }

        // Each has the node for its last corner; the side across from it is changed over where the corner beyond is in its circle
        while (doubtful.TryPop(out var at))
        {
            _steps?.Invoke(MeshWork.Corner);
            int k = _nodes[3 * at.T] == at.Node ? 1 : _nodes[3 * at.T + 1] == at.Node ? 2 : 0;
            int o = _beside[3 * at.T + k];
            if (o >= 0 && IsInCircle(at.T, Beyond(at.T, k)))
            {
                ChangeOver(at.T, k);
                doubtful.Push((at.T, at.Node));
                doubtful.Push((o, at.Node));
            }
        }

        _last = _of[node];
        return true;
    }

    // The corner across the triangle's side k from it
    private int Beyond(int t, int k)
    {
        int o = _beside[3 * t + k], a = _nodes[3 * t + k], b = _nodes[3 * t + (k + 1) % 3];
        int p = _nodes[3 * o], q = _nodes[3 * o + 1];
        return p != a && p != b ? p : q != a && q != b ? q : _nodes[3 * o + 2];
    }

    // Changes the triangle's side k, from a to b, for the link between the corners across it, c and d: (a, d, c) and (d, b, c)
    private void ChangeOver(int t, int k)
    {
        int o = _beside[3 * t + k];
        (int a, int b, int c) = (_nodes[3 * t + k], _nodes[3 * t + (k + 1) % 3], _nodes[3 * t + (k + 2) % 3]);
        (int bc, int ca) = (_beside[3 * t + (k + 1) % 3], _beside[3 * t + (k + 2) % 3]);
        int j = _nodes[3 * o] == b ? 0 : _nodes[3 * o + 1] == b ? 1 : 2;
        int d = _nodes[3 * o + (j + 2) % 3];
        (int ad, int db) = (_beside[3 * o + (j + 1) % 3], _beside[3 * o + (j + 2) % 3]);
        SetTriangle(t, a, d, c, ad, o, ca);
        SetTriangle(o, d, b, c, db, bc, t);
        ChangeBeside(ad, o, t);
        ChangeBeside(bc, t, o);
    }

    // Whether the node is inside the circle about the triangle, by more than rounding: what is in doubt isn't changed over,
    // so changing over ends
    private bool IsInCircle(int t, int node)
    {
        Point2D d = _at[node], a = _at[_nodes[3 * t]], b = _at[_nodes[3 * t + 1]], c = _at[_nodes[3 * t + 2]];
        double ax = a.X - d.X, ay = a.Y - d.Y, bx = b.X - d.X, by = b.Y - d.Y, cx = c.X - d.X, cy = c.Y - d.Y;
        double aa = ax * ax + ay * ay, bb = bx * bx + by * by, cc = cx * cx + cy * cy;
        double value = aa * (bx * cy - cx * by) + bb * (cx * ay - ax * cy) + cc * (ax * by - bx * ay);
        double most = aa * (Math.Abs(bx * cy) + Math.Abs(cx * by)) + bb * (Math.Abs(cx * ay) + Math.Abs(ax * cy)) + cc * (Math.Abs(ax * by) + Math.Abs(bx * ay));
        return value > 1.2e-15 * most;
    }

    // The triangle with the side from a to b, and which of its sides that is; -1 where there is none
    private (int T, int K) Side(int a, int b)
    {
        int start = _of[a], t = start;
        do
        {
            int k = _nodes[3 * t] == a ? 0 : _nodes[3 * t + 1] == a ? 1 : 2;
            if (_nodes[3 * t + (k + 1) % 3] == b)
            {
                return (t, k);
            }

            _steps?.Invoke(MeshWork.Link);
            // Round a, anticlockwise: across the side that comes to it
            t = _beside[3 * t + (k + 2) % 3];
        }
        while (t >= 0 && t != start);

        return (-1, 0);
    }

    // Makes the link from a to b a side, by changing over the sides across it one by one, those that can't be yet put off
    // (S. W. Sloan, 1993). One through a node is taken in its parts where asked. False where it can't be: it crosses a link kept
    private bool Force(int a, int b, bool through)
    {
        while (a != b)
        {
            if (Side(a, b).T >= 0)
            {
                _kept.Add(Key(a, b));
                return true;
            }

            var across = new Queue<(int, int)>();
            int end = Crossed(a, b, across);
            if (end < 0 || (end != b && !through) || across.Any(_kept.Contains))
            {
                return false;
            }

            var made = new List<(int, int)>();
            long most = 100L + 10L * across.Count * across.Count;
            while (across.TryDequeue(out (int P, int Q) link))
            {
                _steps?.Invoke(MeshWork.Corner);
                if (most-- == 0)
                {
                    return false;
                }

                (int t, int k) = Side(link.P, link.Q);
                int c = _nodes[3 * t + (k + 2) % 3], d = Beyond(t, k);
                if (Turn(link.P, d, c) <= 0 || Turn(d, link.Q, c) <= 0)
                {
                    across.Enqueue(link);
                    continue;
                }

                ChangeOver(t, k);
                if (c != a && c != end && d != a && d != end && Turn(a, end, c) * Turn(a, end, d) < 0)
                {
                    across.Enqueue(Key(c, d));
                }
                else
                {
                    made.Add(Key(c, d));
                }
            }

            if (Side(a, end).T < 0)
            {
                return false;
            }

            _kept.Add(Key(a, end));
            Restore(made);
            a = end;
        }

        return true;
    }

    // The links the one from a to b crosses, and the first node it comes to: b, or one it passes through
    private int Crossed(int a, int b, Queue<(int, int)> across)
    {
        int start = _of[a], t = start, k;
        while (true)
        {
            k = _nodes[3 * t] == a ? 0 : _nodes[3 * t + 1] == a ? 1 : 2;
            int p = _nodes[3 * t + (k + 1) % 3], q = _nodes[3 * t + (k + 2) % 3];
            int right = Turn(a, b, p), left = Turn(a, b, q);
            // (a node on the line but behind a isn't on the link)
            if (right == 0 && IsAhead(a, b, p))
            {
                return p;
            }

            if (right < 0 && left > 0 && Turn(p, q, a) > 0)
            {
                break;
            }

            t = _beside[3 * t + (k + 2) % 3];
            if (t < 0 || t == start)
            {
                return -1;
            }
        }

        int side = (k + 1) % 3;
        while (true)
        {
            _steps?.Invoke(MeshWork.Corner);
            across.Enqueue(Key(_nodes[3 * t + side], _nodes[3 * t + (side + 1) % 3]));
            int next = Beyond(t, side), o = _beside[3 * t + side], turn = next == b ? 0 : Turn(a, b, next);
            if (turn == 0)
            {
                return next;
            }

            // Out by the side that has the new corner on one side of the link and the old on the other
            int j = _nodes[3 * o] == next ? 0 : _nodes[3 * o + 1] == next ? 1 : 2;
            side = turn < 0 ? j : (j + 2) % 3;
            t = o;
        }
    }

    private bool IsAhead(int a, int b, int p) =>
        (_at[p].X - _at[a].X) * (_at[b].X - _at[a].X) + (_at[p].Y - _at[a].Y) * (_at[b].Y - _at[a].Y) > 0;

    // Changes over the links made on the way, and those about them, until each is Delaunay's again but for the links kept
    private void Restore(List<(int, int)> made)
    {
        var doubtful = new Stack<(int, int)>(made);
        while (doubtful.TryPop(out (int P, int Q) link))
        {
            _steps?.Invoke(MeshWork.Corner);
            (int t, int k) = Side(link.P, link.Q);
            if (t < 0 || _kept.Contains(link) || _beside[3 * t + k] < 0)
            {
                continue;
            }

            int c = _nodes[3 * t + (k + 2) % 3], d = Beyond(t, k);
            if (IsInCircle(t, d) && Turn(link.P, d, c) > 0 && Turn(d, link.Q, c) > 0)
            {
                ChangeOver(t, k);
                doubtful.Push(Key(link.P, c));
                doubtful.Push(Key(link.P, d));
                doubtful.Push(Key(link.Q, c));
                doubtful.Push(Key(link.Q, d));
            }
        }
    }

    // The triangles to the left of the outline's links and all those reached from them without crossing one; null where that
    // comes to the outside
    private List<(int A, int B, int C)>? Inside(HashSet<(int, int)> outline)
    {
        var found = new bool[_nodes.Count / 3];
        var waiting = new Stack<int>();
        foreach ((int a, int b) in outline)
        {
            int t = Side(a, b).T;
            if (t < 0)
            {
                return null;
            }

            if (!found[t])
            {
                found[t] = true;
                waiting.Push(t);
            }
        }

        while (waiting.TryPop(out int t))
        {
            for (int k = 0; k < 3; k++)
            {
                int a = _nodes[3 * t + k], b = _nodes[3 * t + (k + 1) % 3], o = _beside[3 * t + k];
                if (a >= _count)
                {
                    return null;
                }

                if (outline.Contains((a, b)))
                {
                    continue;
                }

                if (o < 0 || outline.Contains((b, a)))
                {
                    // Out over an outline's link from its other side
                    return null;
                }

                if (!found[o])
                {
                    found[o] = true;
                    waiting.Push(o);
                }
            }
        }

        var triangles = new List<(int, int, int)>();
        for (int t = 0; t < found.Length; t++)
        {
            if (found[t])
            {
                triangles.Add((_nodes[3 * t], _nodes[3 * t + 1], _nodes[3 * t + 2]));
            }
        }

        return triangles;
    }
}
