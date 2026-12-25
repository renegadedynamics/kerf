// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: a face's mesh that strays from its surface further than the deflection asked, brought within it by splitting the
/// triangles that stray (decision 84402).
/// </summary>
/// <remarks>
/// <para>
/// OCCT's control puts nodes in the triangles that stray and has Delaunay's algorithm join them again, in the face's
/// parameters scaled, for eleven passes. Joined that way a node put in one long triangle makes another beside it: on a
/// turned spline, straight or nearly so one way and round the other, the passes put 16 or 200 nodes each and the furthest
/// triangle stayed as far off at the eleventh as at the first. Here nothing is joined again. A link inside the face is split
/// at its middle in the parameters, and the triangles on its two sides with it, so each piece covers half of what its
/// triangle did in the parameters, and its distance from a smooth surface falls with the square of that.
/// </para>
/// <para>
/// Links of the face's edges are never split, and their nodes never moved, so the mesh stays closed with the faces beside
/// it, and each triangle keeps its winding in the parameters. A triangle on such a link comes down to the link's own
/// distance from the surface. Nodes the mesh had keep their numbers, as the edges' polygons name them.
/// </para>
/// <para>
/// <b>What every split satisfies</b> (<see cref="Fits"/>, <see cref="IsSpent"/>): its node is apart from the link's ends and from the
/// corners across it; each triangle made has a real width, on the surface and in the parameters; none is turned over against the surface
/// or in the parameters; and the splits of one spot bring it nearer, or it is given up. Two triangles' link is changed over on the
/// same terms. So the mesh is sound after each step, whenever the splitting ends.
/// </para>
/// </remarks>
internal sealed class MeshRefinement
{
    private readonly FaceSurfaceAdaptor _surface;
    private readonly MeshDeviation.Checker _checker;
    private readonly double _limit;
    private readonly double _minSize;
    private readonly long _most;
    private readonly List<Point3D> _points = [];
    private readonly List<Point2D> _parameters = [];
    // How far each node is from the surface at its parameters: an edge's node, by the edge's tolerance; one made here, 0
    private readonly List<double> _gaps = [];
    private readonly List<(int A, int B, int C)> _triangles = [];
    // The triangles each link has beside it: -1 for none
    private readonly Dictionary<(int, int), (int First, int Second)> _links = [];
    private readonly HashSet<(int, int)> _fixed;
    private readonly Dictionary<(int, int), double> _edgeDeviations = [];
    // The nodes of an edge of no length, as a cone's tip, each with the parameters of that edge's two ends: one place on the
    // surface with a line of parameters
    private readonly Dictionary<int, (Point2D From, Point2D To)> _tips = [];

    private MeshRefinement(FaceSurfaceAdaptor surface, MeshDeviation.Checker checker, Triangulation mesh, HashSet<(int, int)> edgeLinks, double limit, double minSize, long most)
    {
        (_surface, _checker, _fixed, _limit, _minSize, _most) = (surface, checker, edgeLinks, limit, minSize, most);
        for (int i = 1; i <= mesh.NodeCount; i++)
        {
            _points.Add(mesh.Node(i));
            _parameters.Add(mesh.UVNode(i));
            _gaps.Add(0.0);
        }

        foreach ((int a, int b) in edgeLinks)
        {
            _gaps[a] = Gap(a);
            _gaps[b] = Gap(b);
            if (_points[a].DistanceTo(_points[b]) <= Flat)
            {
                _tips[a] = _tips[b] = (_parameters[a], _parameters[b]);
            }
        }

        for (int t = 1; t <= mesh.TriangleCount; t++)
        {
            mesh.Triangle(t).Get(out int a, out int b, out int c);
            _triangles.Add((a - 1, b - 1, c - 1));
            Join(a - 1, b - 1, t - 1);
            Join(b - 1, c - 1, t - 1);
            Join(c - 1, a - 1, t - 1);
        }
    }

    /// <summary>
    /// The mesh with its straying triangles split until each is within <paramref name="limit"/>, or can't be
    /// split further: a link shorter than twice <paramref name="minSize"/> isn't, nor the mesh past <paramref name="most"/>
    /// triangles, nor once it has taken longer than its size allows (<see cref="Allowance"/>). Null where nothing was split, or a triangle
    /// further than <paramref name="hopeless"/> can't be brought nearer: the mesh would then be no better than the first. <paramref name="suspects"/> are the triangles, by their numbers from 1, that may
    /// not be within the limit. <paramref name="edgeLinks"/> are the links of the face's edges, each by its
    /// nodes counted from 0, the lesser first.
    /// </summary>
    public static Triangulation? Refined(FaceSurfaceAdaptor surface, MeshDeviation.Checker checker, Triangulation mesh, HashSet<(int, int)> edgeLinks, List<int> suspects, double limit, double minSize, long most, double hopeless)
    {
        long measures = mesh.TriangleCount / 4 + (checker.IsClosedForm ? 10 : 1) * Allowance;
        if (suspects.Count > measures)
        {
            return null;
        }

        return new MeshRefinement(surface, checker, mesh, edgeLinks, limit, minSize, most).Split(suspects, measures, hopeless);
    }

    // How many triangles are measured beyond a quarter of the mesh's own: a triangle here is measured to the end, which takes
    // four times as long as the mesh's measure does for each, so splitting a large mesh takes no longer than measuring it did.
    // A mesh with more that may stray than that is wrong throughout, as a pinched loft's of 362,252 triangles, 176,539 of
    // them suspect: it is left with its warning, where splitting took nine times as long and left it eleven times too far.
    // Ten times as many where the measure is a closed form, which takes next to nothing
    private const int Allowance = 1000;

    /// <summary>
    /// The mesh of a face with a tip (an edge of no length, as a cone's) with each triangle that has the tip for a corner and
    /// no width, its three corners in line, taken out: the link along it and the one beside it are changed over, so the
    /// triangle beside is divided where the thin one's middle corner lay on its side (decision 84404). The triangles cover the
    /// same ground, on the same nodes. Null where there is none.
    /// </summary>
    public static Triangulation? Widened(FaceSurfaceAdaptor surface, MeshDeviation.Checker checker, Triangulation mesh, HashSet<(int, int)> edgeLinks)
    {
        var refinement = new MeshRefinement(surface, checker, mesh, edgeLinks, 0.0, 0.0, 0);
        return refinement.Widen() ? refinement.Made() : null;
    }

    /// <summary>
    /// The mesh with links changed over so that triangles that face against the surface, or wind clockwise in its parameters,
    /// do so no longer, where that leaves none past <paramref name="limit"/>; null where there is none to change.
    /// </summary>
    public static Triangulation? Unfolded(FaceSurfaceAdaptor surface, MeshDeviation.Checker checker, Triangulation mesh, HashSet<(int, int)> edgeLinks, double limit)
    {
        var refinement = new MeshRefinement(surface, checker, mesh, edgeLinks, limit, 0.0, 0);
        return refinement.Unfold() ? refinement.Made() : null;
    }

    private bool Widen()
    {
        var thin = new List<int>();
        for (int t = 0; t < _triangles.Count; t++)
        {
            (int a, int b, int c) = _triangles[t];
            if ((_tips.ContainsKey(a) || _tips.ContainsKey(b) || _tips.ContainsKey(c)) && IsThin(a, b, c))
            {
                thin.Add(t);
            }
        }

        // One beside another thin one waits until that one is wide: each round takes at least one, or is the last
        bool any = false;
        for (bool changed = true; changed && thin.Count > 0;)
        {
            changed = thin.RemoveAll(ChangeOver) > 0;
            any |= changed;
        }

        return any;
    }

    // How near a line, or each other, corners are taken as in line, or as one point
    private const double Flat = 1e-9;

    private bool IsThin(int a, int b, int c)
    {
        Point3D p = _points[a], q = _points[b], r = _points[c];
        double pq = p.DistanceTo(q), qr = q.DistanceTo(r), rp = r.DistanceTo(p);
        return Math.Min(pq, Math.Min(qr, rp)) > Flat
               && new Vector3D(p, q).Cross(new Vector3D(p, r)).Magnitude <= Flat * Math.Max(pq, Math.Max(qr, rp));
    }

    // Changes a thin triangle's longest side for the link from its middle corner to the far corner of the triangle beside
    private bool ChangeOver(int t)
    {
        (int a, int b, int c) = _triangles[t];
        double ab = _points[a].DistanceTo(_points[b]), bc = _points[b].DistanceTo(_points[c]), ca = _points[c].DistanceTo(_points[a]);
        // Turned so that the longest side is from a to b
        (a, b, c) = bc > ab && bc >= ca ? (b, c, a) : ca > ab && ca > bc ? (c, a, b) : (a, b, c);
        (int, int) key = Key(a, b);
        (int first, int second) = _links[key];
        if (_fixed.Contains(key) || second < 0)
        {
            return false;
        }

        int beside = first == t ? second : first;
        (int p, int q, int r) = _triangles[beside];
        int far = p != a && p != b ? p : q != a && q != b ? q : r;
        // The two made, (a, far, c) and (far, b, c), wind in the parameters as the two they replace
        double side = Turn(a, b, c);
        if (_links.ContainsKey(Key(c, far)) || IsThin(a, far, c) || IsThin(far, b, c) || !(Turn(a, far, c) * side > 0) || !(Turn(far, b, c) * side > 0))
        {
            return false;
        }

        ChangeOver(t, beside, a, b, c, far);
        return true;
    }

    // Changes the link from a to b, of the triangle (a, b, c) and the one beside with the corner far, for the one from c to far
    private void ChangeOver(int t, int beside, int a, int b, int c, int far)
    {
        _triangles[t] = (a, far, c);
        _triangles[beside] = (far, b, c);
        _links.Remove(Key(a, b));
        Replace(b, c, t, beside);
        Replace(a, far, beside, t);
        Join(c, far, t);
        Join(c, far, beside);
    }

    private double Turn(int a, int b, int c) => Turn(_parameters[a], _parameters[b], _parameters[c]);

    private static double Turn(in Point2D p, in Point2D q, in Point2D r) => (q.X - p.X) * (r.Y - p.Y) - (q.Y - p.Y) * (r.X - p.X);

    private double Gap(int node)
    {
        Point2D at = _parameters[node];
        return _points[node].DistanceTo(_surface.Value(at.X, at.Y));
    }

    private static (int, int) Key(int a, int b) => a < b ? (a, b) : (b, a);

    private void Join(int a, int b, int triangle)
    {
        (int, int) key = Key(a, b);
        if (!_links.TryGetValue(key, out (int First, int Second) beside))
        {
            _links[key] = (triangle, -1);
        }
        else if (beside.Second < 0)
        {
            _links[key] = (beside.First, triangle);
        }
        else
        {
            // A link of three triangles is no link of a surface's mesh: left as it is
            _fixed.Add(key);
        }
    }

    private void Replace(int a, int b, int from, int to)
    {
        (int, int) key = Key(a, b);
        (int first, int second) = _links[key];
        _links[key] = first == from ? (to, second) : second == from ? (first, to) : (first, second);
    }

    // The triangles in turn, those made put after the rest, so the mesh is split evenly and the same way each time
    private Triangulation? Split(List<int> suspects, long measures, double hopeless)
    {
        var waiting = new Queue<int>(suspects.Select(t => t - 1));
        bool split = false;
        for (int count = 0; Next(waiting, out int t); count++)
        {
            if ((count & 63) == 0)
            {
                Cancellation.ThrowIfRequested();
            }

            if (count >= measures)
            {
                break;
            }

            if (Within(t))
            {
                continue;
            }

            if (_triangles.Count + 2 > _most)
            {
                break;
            }

            bool isSplit = !IsSpent(t, out double far) && (SplitLink(t, waiting) || SplitInside(t, waiting) || Joined(t, waiting));
            split |= isSplit;
            if (!isSplit && far > Math.Max(hopeless, _limit) && (_heldBack.Count == 0 || _heldBack[^1] != t))
            {
                return null;
            }
        }

        return split ? Made() : null;
    }

    // The next triangle waiting. When none is, those with no split that fits are tried again, the triangles about them being
    // smaller now, while that splits any, twice at most, and a last time with splits that leave a triangle steep. A fan of long
    // triangles through the surface comes round only once all of it is split, each turning its neighbour over until that is split too
    private bool Next(Queue<int> waiting, out int t)
    {
        if (waiting.Count == 0 && _heldBack.Count > 0 && !_last)
        {
            _last = _triangles.Count == _heldAt || ++_rounds > 2;
            _heldAt = _triangles.Count;
            foreach (int back in _heldBack)
            {
                waiting.Enqueue(back);
            }

            _heldBack.Clear();
        }

        return waiting.TryDequeue(out t);
    }

    // How far a triangle's links inside the face were from the surface when that last fell by a quarter, and how often it, or
    // those it was made from, have been split since. Given up after Patience times: each link of it has been halved twice then,
    // which brings a smooth surface sixteen times nearer
    private const int Patience = 6;

    private bool IsSpent(int t, out double far)
    {
        (int a, int b, int c) = _triangles[t];
        far = Math.Max(Deviation(a, b), Math.Max(Deviation(b, c), Deviation(c, a)));
        (double was, int times) = _progress.TryGetValue(t, out (double Far, int Times) known) ? known : (double.PositiveInfinity, 0);
        _progress[t] = far <= 0.75 * was ? (far, 0) : (was, times + 1);
        return times >= Patience;
    }

    private readonly Dictionary<int, (double Far, int Times)> _progress = [];

    // How far a link inside the face is from the surface; 0 for one of the face's edges, which isn't split
    private double Deviation(int a, int b)
    {
        (int, int) key = Key(a, b);
        return _fixed.Contains(key) || _links[key].Second < 0 ? 0.0 : Measured(a, b);
    }

    // The same whether the link is there or not. Nodes don't move, so each is measured once: its triangles ask for it in turn
    private double Measured(int a, int b)
    {
        (int, int) key = Key(a, b);
        if (!_deviations.TryGetValue(key, out double far))
        {
            _deviations[key] = far = _checker.LinkDeviation(_points[a], At(a, _parameters[b]), _points[b], At(b, _parameters[a]));
        }

        return far;
    }

    private readonly Dictionary<(int, int), double> _deviations = [];

    // Changes over the links of triangles turned over where that turns both the right way and leaves neither straying, unless one
    // of the two did
    private bool Unfold()
    {
        bool any = false;
        for (bool changed = true; changed; any |= changed)
        {
            changed = false;
            for (int t = 0; t < _triangles.Count; t++)
            {
                changed |= IsOver(t) && Unfold(t);
            }
        }

        return any;
    }

    private bool Unfold(int t)
    {
        (int a, int b, int c) = _triangles[t];
        for (int k = 0; k < 3; k++, (a, b, c) = (b, c, a))
        {
            (int first, int second) = _links[Key(a, b)];
            if (_fixed.Contains(Key(a, b)) || second < 0)
            {
                continue;
            }

            int beside = first == t ? second : first;
            (int p, int q, int r) = _triangles[beside];
            int far = p != a && p != b ? p : q != a && q != b ? q : r;
            if (_links.ContainsKey(Key(c, far)) || IsOver(a, far, c) || IsOver(far, b, c)
                || ((Strays(a, far, c) || Strays(far, b, c)) && !Strays(a, b, c) && !Strays(p, q, r)))
            {
                continue;
            }

            ChangeOver(t, beside, a, b, c, far);
            return true;
        }

        return false;
    }

    private bool IsOver(int t) => IsOver(_triangles[t].A, _triangles[t].B, _triangles[t].C);

    private bool IsOver(int a, int b, int c)
    {
        (Point2D p, Point2D q, Point2D r) = Corners(a, b, c);
        return IsOver(_points[a], _points[b], _points[c], p, q, r) || Turn(a, b, c) < 0;
    }

    private bool Strays(int a, int b, int c) =>
        _checker.Strays([_points[a], _points[b], _points[c]], [_parameters[a], _parameters[b], _parameters[c]], _limit);

    private bool Within(int t)
    {
        (int a, int b, int c) = _triangles[t];
        Span<Point3D> corners = [_points[a], _points[b], _points[c]];
        Span<Point2D> parameters = [_parameters[a], _parameters[b], _parameters[c]];
        if (!_checker.Strays(corners, parameters, _limit))
        {
            return true;
        }

        // So does a side of it that is the face's edge's, from which it comes no nearer than that side is
        double edge = Math.Max(EdgeDeviation(a, b), Math.Max(EdgeDeviation(b, c), EdgeDeviation(c, a)));
        if (edge > 0.9 * _limit && !_checker.Strays(corners, parameters, Math.Max(_limit, 1.05 * edge)))
        {
            return true;
        }

        // An edge's node off the surface holds the triangle off it whatever its size. The triangle is as near as it can be
        // where, with its corners on the surface, it is within what the limit leaves beside that, or half the limit
        double gap = Math.Max(_gaps[a], Math.Max(_gaps[b], _gaps[c]));
        if (!(gap > 0.01 * _limit))
        {
            return false;
        }

        for (int k = 0; k < 3; k++)
        {
            corners[k] = _surface.Value(parameters[k].X, parameters[k].Y);
        }

        return !_checker.Strays(corners, parameters, Math.Max(_limit - gap, 0.5 * _limit));
    }

    // How far a link is from the surface where it is the face's edges', which aren't split; 0 for another
    private double EdgeDeviation(int a, int b)
    {
        (int, int) key = Key(a, b);
        if (!_fixed.Contains(key))
        {
            return 0.0;
        }

        if (!_edgeDeviations.TryGetValue(key, out double far))
        {
            _edgeDeviations[key] = far = Math.Max(_checker.LinkDeviation(_points[a], _parameters[a], _points[b], _parameters[b]), Math.Max(_gaps[a], _gaps[b]));
        }

        return far;
    }

    // Splits the triangle's link that strays the furthest, or else its longest first, and of these the first that turns nothing over
    private bool SplitLink(int t, Queue<int> waiting)
    {
        (int a, int b, int c) = _triangles[t];
        Span<(int P, int Q)> sides = [(a, b), (b, c), (c, a)];
        // One with its corners in line covers nothing: a node on its longest side would come at its middle corner, again and
        // again, so that side is changed over instead
        if (!IsWide(a, b, c))
        {
            return ChangeOverLongest(t, waiting);
        }

        Span<double> order = stackalloc double[3];
        int furthest = -1;
        double most = 0.25 * _limit;
        for (int k = 0; k < 3; k++)
        {
            (int p, int q) = sides[k];
            if (!CanSplit(p, q))
            {
                order[k] = -1.0;
                continue;
            }

            order[k] = _points[p].DistanceTo(_points[q]);
            double far = Deviation(p, q);
            if (far > most)
            {
                (furthest, most) = (k, far);
            }
        }

        // A side much shorter than the longest isn't split for another's sake: that makes needles, and brings nothing nearer
        double least = 0.5 * Math.Max(order[0], Math.Max(order[1], order[2]));
        if (furthest >= 0)
        {
            order[furthest] = double.PositiveInfinity;
        }

        int chosen = -1;
        Point2D at = default;
        while (chosen < 0)
        {
            int next = order[1] > order[0] ? 1 : 0;
            next = order[2] > order[next] ? 2 : next;
            if (!(order[next] >= Math.Max(least, 0.0)))
            {
                return false;
            }

            order[next] = -1.0;
            // At its middle, or where that would lie past the chord of an edge near one end, nearer the other
            foreach (double share in (ReadOnlySpan<double>)[0.5, 0.25, 0.75])
            {
                at = Along(sides[next].P, sides[next].Q, share);
                if (Fits(sides[next], at))
                {
                    chosen = next;
                    break;
                }
            }
        }

        (int from, int to) = sides[chosen];
        (int first, int second) = _links[Key(from, to)];
        int middle = Add(at);
        _links.Remove(Key(from, to));
        Halve(first, from, to, middle, waiting);
        Halve(second, from, to, middle, waiting);
        return true;
    }

    // Whether a triangle has a width, on the surface and in the parameters: each half of a split one must
    private bool IsWide(int a, int b, int c) => !IsThin(_points[a], _points[b], _points[c]) && !IsInLine(a, b, c);

    // A share of the longest side squared under which twice a triangle's area is none
    private const double Width = 1e-6;

    private static bool IsThin(in Point3D p, in Point3D q, in Point3D r) =>
        new Vector3D(p, q).Cross(new Vector3D(p, r)).Magnitude <= Width * Math.Max(p.DistanceSquaredTo(q), Math.Max(q.DistanceSquaredTo(r), r.DistanceSquaredTo(p)));

    /// <summary>How many of a mesh's triangles have no width.</summary>
    public static int Thin(Triangulation mesh)
    {
        int count = 0;
        for (int t = 1; t <= mesh.TriangleCount; t++)
        {
            mesh.Triangle(t).Get(out int a, out int b, out int c);
            count += IsThin(mesh.Node(a), mesh.Node(b), mesh.Node(c)) ? 1 : 0;
        }

        return count;
    }

    // Where no split of a triangle fits: a triangle of no width beside it is changed over, or its own link for the other across
    // the two triangles where that is nearer the surface by a quarter; or it is put back until those about it are split
    private bool Joined(int t, Queue<int> waiting)
    {
        (int a, int b, int c) = _triangles[t];
        for (int k = 0; k < 3; k++, (a, b, c) = (b, c, a))
        {
            (int first, int second) = _links[Key(a, b)];
            if (_fixed.Contains(Key(a, b)) || second < 0)
            {
                continue;
            }

            int beside = first == t ? second : first;
            (int p, int q, int r) = _triangles[beside];
            if (!IsWide(p, q, r))
            {
                if (ChangeOverLongest(beside, waiting))
                {
                    waiting.Enqueue(t);
                    return true;
                }

                continue;
            }

            int far = p != a && p != b ? p : q != a && q != b ? q : r;
            if (!_links.ContainsKey(Key(c, far)) && IsWide(a, far, c) && IsWide(far, b, c) && !IsOver(a, far, c) && !IsOver(far, b, c)
                && Measured(c, far) <= 0.75 * Deviation(a, b))
            {
                ChangeOver(t, beside, a, b, c, far);
                _progress[beside] = _progress[t];
                waiting.Enqueue(t);
                waiting.Enqueue(beside);
                return true;
            }
        }

        if (!_last)
        {
            _heldBack.Add(t);
        }

        return false;
    }

    private bool IsInLine(int a, int b, int c)
    {
        return IsInLine(_parameters[a], _parameters[b], _parameters[c]);
    }

    private static bool IsInLine(in Point2D p, in Point2D q, in Point2D r) =>
        Math.Abs(Turn(p, q, r)) <= Width * Math.Max(p.DistanceSquaredTo(q), Math.Max(q.DistanceSquaredTo(r), r.DistanceSquaredTo(p)));

    // Changes over the side of a triangle in line that is longest in the parameters, where both that makes have some width
    private bool ChangeOverLongest(int t, Queue<int> waiting)
    {
        (int a, int b, int c) = _triangles[t];
        double ab = _parameters[a].DistanceTo(_parameters[b]), bc = _parameters[b].DistanceTo(_parameters[c]), ca = _parameters[c].DistanceTo(_parameters[a]);
        (a, b, c) = bc > ab && bc >= ca ? (b, c, a) : ca > ab && ca > bc ? (c, a, b) : (a, b, c);
        (int first, int second) = _links[Key(a, b)];
        if (_fixed.Contains(Key(a, b)) || second < 0)
        {
            return false;
        }

        int beside = first == t ? second : first;
        (int p, int q, int r) = _triangles[beside];
        int far = p != a && p != b ? p : q != a && q != b ? q : r;
        if (_links.ContainsKey(Key(c, far)) || !IsWide(a, far, c) || !IsWide(far, b, c) || IsOver(a, far, c) || IsOver(far, b, c))
        {
            return false;
        }

        ChangeOver(t, beside, a, b, c, far);
        waiting.Enqueue(t);
        waiting.Enqueue(beside);
        return true;
    }

    // The triangles with no split that fits as yet, with how many triangles there were when they were last tried, and whether
    // this is the last time
    private readonly List<int> _heldBack = [];
    private bool _last;
    private int _heldAt;
    private int _rounds;

    private Point2D Middle(int a, int b) => Along(a, b, 0.5);

    private Point2D Along(int a, int b, double share)
    {
        Point2D p = At(a, _parameters[b]), q = At(b, _parameters[a]);
        return share == 0.5 ? new(0.5 * (p.X + q.X), 0.5 * (p.Y + q.Y)) : new(p.X + share * (q.X - p.X), p.Y + share * (q.Y - p.Y));
    }

    // A node's parameters, seen from others: those of a tip are the nearest to them on its edge's line. The node has the
    // parameters of one end of that, often the far side of the cone, and halfway to there isn't on the link
    private Point2D At(int node, in Point2D from)
    {
        if (!_tips.TryGetValue(node, out (Point2D From, Point2D To) line))
        {
            return _parameters[node];
        }

        double x = line.To.X - line.From.X, y = line.To.Y - line.From.Y, along = x * x + y * y;
        double share = along > 0 ? Math.Clamp(((from.X - line.From.X) * x + (from.Y - line.From.Y) * y) / along, 0.0, 1.0) : 0.0;
        return new(line.From.X + share * x, line.From.Y + share * y);
    }

    // The parameters of a triangle's corners, a tip's as seen from the others
    private (Point2D P, Point2D Q, Point2D R) Corners(int a, int b, int c)
    {
        if (_tips.Count == 0)
        {
            return (_parameters[a], _parameters[b], _parameters[c]);
        }

        Point2D Between(int i, int j) => new(0.5 * (_parameters[i].X + _parameters[j].X), 0.5 * (_parameters[i].Y + _parameters[j].Y));
        return (At(a, Between(b, c)), At(b, Between(c, a)), At(c, Between(a, b)));
    }

    // Whether the two triangles at a link can be halved at a place on it: the node is apart from every corner of theirs, and each
    // half has a width and isn't turned over, against the surface or in the parameters, unless its triangle was so. Beside an
    // edge whose nodes or chords are off the surface a node on it may lie past the edge
    private bool Fits((int A, int B) link, in Point2D at)
    {
        (int first, int second) = _links[Key(link.A, link.B)];
        Point3D point = _surface.Value(at.X, at.Y);
        if (!IsClear(link.A, point) || !IsClear(link.B, point))
        {
            return false;
        }

        foreach (int t in (ReadOnlySpan<int>)[first, second])
        {
            (int a, int b, int c) = _triangles[t];
            while (Key(a, b) != Key(link.A, link.B))
            {
                (a, b, c) = (b, c, a);
            }

            if (!IsClear(c, point) || IsThin(_points[a], point, _points[c]) || IsThin(point, _points[b], _points[c])
                || IsInLine(_parameters[a], at, _parameters[c]) || IsInLine(at, _parameters[b], _parameters[c]))
            {
                return false;
            }

            Point3D p = _points[a], q = _points[b], r = _points[c];
            (Point2D pAt, Point2D qAt, Point2D rAt) = Corners(a, b, c);
            // (or on edge, the triangle not standing so either, until the last time)
            foreach (double least in (ReadOnlySpan<double>)[0.0, _last ? 0.0 : Upright])
            {
                if ((IsOver(p, point, r, pAt, at, rAt, least) || IsOver(point, q, r, at, qAt, rAt, least)) && !IsOver(p, q, r, pAt, qAt, rAt, least))
                {
                    return false;
                }
            }

            // (the parameters the mesh keeps, a tip's own among them, stay the right way round too)
            (pAt, qAt, rAt) = (_parameters[a], _parameters[b], _parameters[c]);
            if ((Turn(pAt, at, rAt) < 0 || Turn(at, qAt, rAt) < 0) && Turn(pAt, qAt, rAt) >= 0)
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// Whether a face's second mesh has more triangles turned over against the surface than its first, by their number or their
    /// area. Splitting holds such a split back; this is the last word. With <paramref name="edgeLinks"/> the second is split
    /// from the first, and triangles that weren't split keep their numbers and aren't measured; without, it was made anew.
    /// </summary>
    public static bool IsMoreFolded(FaceSurfaceAdaptor surface, Triangulation first, Triangulation second, HashSet<(int, int)>? edgeLinks)
    {
        var tips = new HashSet<int>();
        foreach ((int a, int b) in edgeLinks ?? [])
        {
            if (first.Node(a + 1).DistanceTo(first.Node(b + 1)) <= Flat)
            {
                tips.Add(a + 1);
                tips.Add(b + 1);
            }
        }

        (int Count, double Area) before = default, after = default;
        for (int t = 1; t <= Math.Max(first.TriangleCount, second.TriangleCount); t++)
        {
            (int, int, int) was = Corners(first, t), now = Corners(second, t);
            if (was != now || edgeLinks is null)
            {
                Count(first, was, ref before);
                Count(second, now, ref after);
            }
        }

        return after.Count > before.Count || after.Area > before.Area * (1 + 1e-9);

        static (int, int, int) Corners(Triangulation mesh, int t)
        {
            if (t > mesh.TriangleCount)
            {
                return default;
            }

            mesh.Triangle(t).Get(out int a, out int b, out int c);
            return (a, b, c);
        }

        void Count(Triangulation mesh, (int A, int B, int C) corners, ref (int Count, double Area) over)
        {
            (int a, int b, int c) = corners;
            if (a == 0)
            {
                return;
            }

            // (a tip's own parameters say nothing of where the triangle is)
            double u = 0.0, v = 0.0;
            int counted = 0;
            foreach (int node in (ReadOnlySpan<int>)[a, b, c])
            {
                if (!tips.Contains(node))
                {
                    (u, v, counted) = (u + mesh.UVNode(node).X, v + mesh.UVNode(node).Y, counted + 1);
                }
            }

            if (counted == 0)
            {
                return;
            }

            surface.D1(u / counted, v / counted, out _, out Vector3D alongU, out Vector3D alongV);
            Point3D p = mesh.Node(a), q = mesh.Node(b), r = mesh.Node(c);
            Vector3D normal = new Vector3D(p, q).Cross(new Vector3D(p, r));
            double longest = Math.Max(p.DistanceSquaredTo(q), Math.Max(q.DistanceSquaredTo(r), r.DistanceSquaredTo(p)));
            if (normal.Magnitude > 1e-9 * longest && normal.Dot(alongU.Cross(alongV)) < 0)
            {
                over = (over.Count + 1, over.Area + 0.5 * normal.Magnitude);
            }
        }
    }

    // The least cosine of the angle between a half and the surface at its middle for a split to be made at once: one within 3
    // degrees of standing on its edge is put off as one turned over is
    private const double Upright = 0.05;

    // Whether a triangle faces against the surface at its middle, or winds clockwise in the parameters
    private bool IsOver(in Point3D p, in Point3D q, in Point3D r, in Point2D pAt, in Point2D qAt, in Point2D rAt, double least = 0.0)
    {
        _surface.D1((pAt.X + qAt.X + rAt.X) / 3, (pAt.Y + qAt.Y + rAt.Y) / 3, out _, out Vector3D alongU, out Vector3D alongV);
        Vector3D normal = new Vector3D(p, q).Cross(new Vector3D(p, r)), up = alongU.Cross(alongV);
        double along = normal.Dot(up);
        return Turn(pAt, qAt, rAt) < 0 || along < 0 || (least > 0 && along < least * normal.Magnitude * up.Magnitude);
    }

    // Whether the link is inside the face, and its halves no shorter than the least size, nor than an edge's node at its end
    // is off the surface, beside which a shorter triangle could turn over
    private bool CanSplit(int a, int b)
    {
        (int, int) key = Key(a, b);
        if (_fixed.Contains(key) || _links[key].Second < 0)
        {
            return false;
        }

        Point2D at = Middle(a, b);
        Point3D point = _surface.Value(at.X, at.Y);
        return IsClear(a, point) && IsClear(b, point);
    }

    private bool IsClear(int node, in Point3D point) => point.DistanceTo(_points[node]) >= Math.Max(_minSize, 2 * _gaps[node]);

    private int Add(Point2D at)
    {
        _parameters.Add(at);
        _points.Add(_surface.Value(at.X, at.Y));
        _gaps.Add(0.0);
        return _points.Count - 1;
    }

    // The triangle halved from the middle of its link between p and q to its other corner
    private void Halve(int t, int p, int q, int middle, Queue<int> waiting)
    {
        (int a, int b, int c) = _triangles[t];
        // Turned so that the link is its first side, in its own direction
        while (!((a == p && b == q) || (a == q && b == p)))
        {
            (a, b, c) = (b, c, a);
        }

        int made = _triangles.Count;
        _triangles[t] = (a, middle, c);
        _triangles.Add((middle, b, c));
        if (_progress.TryGetValue(t, out (double Far, int Times) progress))
        {
            _progress[made] = progress;
        }

        Replace(b, c, t, made);
        Join(a, middle, t);
        Join(middle, b, made);
        Join(middle, c, t);
        Join(middle, c, made);
        waiting.Enqueue(t);
        waiting.Enqueue(made);
    }

    // A triangle with no link to split, as one whose three sides are the face's edges, divided about its middle
    private bool SplitInside(int t, Queue<int> waiting)
    {
        (int a, int b, int c) = _triangles[t];
        var at = new Point2D((_parameters[a].X + _parameters[b].X + _parameters[c].X) / 3, (_parameters[a].Y + _parameters[b].Y + _parameters[c].Y) / 3);
        Point3D point = _surface.Value(at.X, at.Y);
        if (!_fixed.Contains(Key(a, b)) || !_fixed.Contains(Key(b, c)) || !_fixed.Contains(Key(c, a)))
        {
            // A link inside the face too short to split: so is the triangle
            return false;
        }

        // (as for the halves of a link, see Fits)
        foreach ((int p, int q) in (ReadOnlySpan<(int, int)>)[(a, b), (b, c), (c, a)])
        {
            if (!IsClear(p, point) || IsThin(_points[p], _points[q], point) || IsInLine(_parameters[p], _parameters[q], at)
                || (IsOver(_points[p], _points[q], point, _parameters[p], _parameters[q], at) && !IsOver(t)))
            {
                return false;
            }
        }

        int middle = Add(at), second = _triangles.Count, third = second + 1;
        _triangles[t] = (a, b, middle);
        _triangles.Add((b, c, middle));
        _triangles.Add((c, a, middle));
        Replace(b, c, t, second);
        Replace(c, a, t, third);
        Join(a, middle, t);
        Join(a, middle, third);
        Join(b, middle, t);
        Join(b, middle, second);
        Join(c, middle, second);
        Join(c, middle, third);
        _progress[second] = _progress[third] = _progress[t];
        waiting.Enqueue(t);
        waiting.Enqueue(second);
        waiting.Enqueue(third);
        return true;
    }

    private Triangulation Made()
    {
        Triangulation mesh = new();
        mesh.ResizeTriangles(_triangles.Count, false);
        for (int t = 0; t < _triangles.Count; t++)
        {
            (int a, int b, int c) = _triangles[t];
            mesh.SetTriangle(t + 1, new Triangle1(a + 1, b + 1, c + 1));
        }

        mesh.ResizeNodes(_points.Count, false);
        mesh.AddUVNodes();
        for (int i = 0; i < _points.Count; i++)
        {
            mesh.SetNode(i + 1, _points[i]);
            mesh.SetUVNode(i + 1, _parameters[i]);
        }

        return mesh;
    }
}
