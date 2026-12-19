// Kerf: the faces of a solid a classifier's line can reach, found by trees of their boxes (not a port of an OCCT file;
// decision 2702).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Topology;
using ReachKind = Kerf.Engine.Intersection.CurveSurface.CurveSurfaceIntersector.ReachKind;

namespace Kerf.Engine.Classification;

/// <summary>
/// The faces of a solid as its classifier walks them for a line (shell by shell, face by face, a face in two shells twice),
/// numbered in that order, and the ones a line can reach: the classifier asks only those, in that order, and leaves out
/// a face only where the face's own intersector would have returned nothing at its first test.
/// </summary>
/// <remarks>
/// <para>
/// Each face is in one of three groups, by its intersector's <see cref="CurveSurfaceIntersector.Reach"/>: an elementary
/// face (but a torus) in a tree of the boxes <see cref="CurveSurfaceIntersector.MissesFace"/> tests, asked for a part of a
/// line; a spline face whose poles bound it in a tree of the boxes <see cref="CurveSurfaceIntersector.MissesHullBox"/> tests,
/// asked for the whole line; and every other face, asked by every line. A face a tree's node rules out is one whose own
/// test says the line misses it, as the node's box holds the face's and the slab test's interval is monotone in a box's
/// sides; a face the tree reaches is asked its own test, so the faces left out are exactly those whose
/// <c>Perform</c> would return nothing, done, with its flag of a line found parallel cleared (decision 2701), and which so
/// add nothing to the walk.
/// </para>
/// <para>
/// A working object of one <see cref="SolidExplorer"/>, made when its first line asks and read only afterwards; it holds
/// the explorer's intersectors, so it is used where they are, by one caller at a time.
/// </para>
/// </remarks>
internal sealed class FaceIndex
{
    private readonly Face[] _faces;
    private readonly CurveSurfaceIntersector[] _intersectors;
    // Each face's intersector, as the explorer had it when the index was made; see Holds
    private readonly Dictionary<Shape, CurveSurfaceIntersector> _byFace;
    private readonly BoxTree? _segments;
    private readonly BoxTree? _lines;
    private readonly int[] _always;
    private readonly int[] _splines;
    private readonly List<int> _reached = [];

    // The lines this thread walked with an index, and the faces they asked, for the tests
    [ThreadStatic]
    internal static int s_lines;

    [ThreadStatic]
    internal static int s_asked;

    private FaceIndex(Face[] faces, CurveSurfaceIntersector[] intersectors, BoxTree? segments, BoxTree? lines, int[] always, int[] splines)
    {
        _faces = faces;
        _intersectors = intersectors;
        _segments = segments;
        _lines = lines;
        _always = always;
        _splines = splines;
        _byFace = new Dictionary<Shape, CurveSurfaceIntersector>(faces.Length, ShapeHasher.Instance);
        for (int k = 0; k < faces.Length; k++)
        {
            _byFace[faces[k]] = intersectors[k];
        }
    }

    /// <summary>
    /// True if <paramref name="intersector"/> is the one this index holds for <paramref name="face"/>, whose box it tests:
    /// the explorer drops the index wherever a face is given any other (decision 2702).
    /// </summary>
    public bool Holds(in Shape face, CurveSurfaceIntersector? intersector) =>
        _byFace.TryGetValue(face, out CurveSurfaceIntersector? held) && ReferenceEquals(held, intersector);

    /// <summary>The faces, numbered as the walk meets them.</summary>
    public int Count => _faces.Length;

    /// <summary>The face numbered <paramref name="k"/>, as the walk's explorer gives it.</summary>
    public Face Face(int k) => _faces[k];

    /// <summary>
    /// The numbers of the B-spline and Bézier faces, in order: the only ones
    /// <see cref="RayProof.MayCross(in Face, in Line3D, double, double)"/> can let a
    /// line's proof look at (<see cref="RayProof.IsSpline"/>).
    /// </summary>
    public ReadOnlySpan<int> Splines => _splines;

    /// <summary>
    /// The faces of <paramref name="explorer"/>'s shape, in the walk's order, with their intersectors' boxes sorted into
    /// trees. Only for an explorer whose intersectors are the restricted ones it was made with.
    /// </summary>
    public static FaceIndex Build(SolidExplorer explorer)
    {
        var faces = new List<Face>();
        for (explorer.InitShell(); explorer.MoreShell(); explorer.NextShell())
        {
            for (explorer.InitFace(); explorer.MoreFace(); explorer.NextFace())
            {
                faces.Add(explorer.CurrentFace());
            }
        }

        var intersectors = new CurveSurfaceIntersector[faces.Count];
        var segments = new List<(int, double, double, double, double, double, double)>();
        var lines = new List<(int, double, double, double, double, double, double)>();
        var always = new List<int>();
        var splines = new List<int>();
        for (int k = 0; k < faces.Count; k++)
        {
            CurveSurfaceIntersector intersector = explorer.Intersector(faces[k]);
            intersectors[k] = intersector;
            ReachKind reach = intersector.Reach(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            // A side that isn't a number would make a node's join of boxes not a number, and every slab test of it a miss
            if (!double.IsFinite(x0) || !double.IsFinite(y0) || !double.IsFinite(z0) || !double.IsFinite(x1) || !double.IsFinite(y1) || !double.IsFinite(z1))
            {
                reach = ReachKind.Always;
            }
            switch (reach)
            {
                case ReachKind.Segment:
                    segments.Add((k, x0, y0, z0, x1, y1, z1));
                    break;
                case ReachKind.Line:
                    lines.Add((k, x0, y0, z0, x1, y1, z1));
                    break;
                default:
                    always.Add(k);
                    break;
            }

            if (RayProof.IsSpline(faces[k]))
            {
                splines.Add(k);
            }
        }

        return new FaceIndex([.. faces], intersectors, BoxTree.Of(segments), BoxTree.Of(lines), [.. always], [.. splines]);
    }

    /// <summary>
    /// Into <paramref name="into"/>, cleared first, the numbers in ascending order of the faces whose intersector's
    /// <c>Perform</c> over [<paramref name="from"/>, <paramref name="to"/>] of <paramref name="l"/> (or any part of it) may
    /// find something: every face but those its own first test says the line misses.
    /// </summary>
    /// <param name="l">The line.</param>
    /// <param name="from">Where on it the faces with no polyhedron are asked from.</param>
    /// <param name="to">And to.</param>
    /// <param name="into">The faces' numbers.</param>
    public void Candidates(in Line3D l, double from, double to, List<int> into)
    {
        into.Clear();
        s_lines++;
        if (_segments is not null)
        {
            _reached.Clear();
            _segments.Reached(l, from, to, _reached);
            foreach (int k in _reached)
            {
                // Exactly the test Perform makes first on such a face (MissesFace), over this part of the line or a larger:
                // a face it rules out returns nothing
                if (!_intersectors[k].MissesFace(l, from, to))
                {
                    into.Add(k);
                }
            }
        }

        if (_lines is not null)
        {
            _reached.Clear();
            _lines.Reached(l, double.NegativeInfinity, double.PositiveInfinity, _reached);
            foreach (int k in _reached)
            {
                // Exactly the test Perform makes first on a spline face whose polyhedron isn't built (MissesHullBox), and one
                // whose polyhedron is built misses that polyhedron's box, which is inside the hull's (unit 15D)
                if (!_intersectors[k].MissesHullBox(l))
                {
                    into.Add(k);
                }
            }
        }

        into.AddRange(_always);
        // The walk's own order, so that the faces asked are asked as the walk of them all asks them
        into.Sort();
        s_asked += into.Count;
    }

    // A tree of boxes, two to a node, at most four faces to a leaf, split at the middle of their centres along the longest
    // side; a node's box is the join of its children's
    private sealed class BoxTree
    {
        private const int LeafSize = 4;

        private readonly double[] _boxes;  // six to a node: x, y, z low then high
        private readonly int[] _first;     // a leaf's first item, or an inner node's first child
        private readonly int[] _count;     // a leaf's items; 0 for an inner node, whose children are _first and _first + 1
        private readonly int[] _items;     // the faces' numbers, the leaves' runs of them

        private BoxTree(double[] boxes, int[] first, int[] count, int[] items)
        {
            _boxes = boxes;
            _first = first;
            _count = count;
            _items = items;
        }

        public static BoxTree? Of(List<(int Face, double X0, double Y0, double Z0, double X1, double Y1, double Z1)> boxes)
        {
            if (boxes.Count == 0)
            {
                return null;
            }

            int[] order = [.. Enumerable.Range(0, boxes.Count)];
            var nodeBoxes = new List<double>();
            var first = new List<int>();
            var count = new List<int>();
            // The root, then each inner node's two children made side by side
            first.Add(0);
            count.Add(0);
            nodeBoxes.AddRange(new double[6]);
            var pending = new Stack<(int Node, int Start, int Length)>();
            pending.Push((0, 0, boxes.Count));
            double[] keys = new double[boxes.Count];
            while (pending.Count > 0)
            {
                (int node, int start, int length) = pending.Pop();
                double x0 = double.PositiveInfinity, y0 = double.PositiveInfinity, z0 = double.PositiveInfinity;
                double x1 = double.NegativeInfinity, y1 = double.NegativeInfinity, z1 = double.NegativeInfinity;
                double cx0 = double.PositiveInfinity, cy0 = double.PositiveInfinity, cz0 = double.PositiveInfinity;
                double cx1 = double.NegativeInfinity, cy1 = double.NegativeInfinity, cz1 = double.NegativeInfinity;
                for (int i = start; i < start + length; i++)
                {
                    var b = boxes[order[i]];
                    x0 = Math.Min(x0, b.X0);
                    y0 = Math.Min(y0, b.Y0);
                    z0 = Math.Min(z0, b.Z0);
                    x1 = Math.Max(x1, b.X1);
                    y1 = Math.Max(y1, b.Y1);
                    z1 = Math.Max(z1, b.Z1);
                    double cx = (b.X0 + b.X1) / 2, cy = (b.Y0 + b.Y1) / 2, cz = (b.Z0 + b.Z1) / 2;
                    cx0 = Math.Min(cx0, cx);
                    cy0 = Math.Min(cy0, cy);
                    cz0 = Math.Min(cz0, cz);
                    cx1 = Math.Max(cx1, cx);
                    cy1 = Math.Max(cy1, cy);
                    cz1 = Math.Max(cz1, cz);
                }

                // The join of the faces' boxes holds each of them exactly; a node's box need be no larger
                nodeBoxes[6 * node] = x0;
                nodeBoxes[(6 * node) + 1] = y0;
                nodeBoxes[(6 * node) + 2] = z0;
                nodeBoxes[(6 * node) + 3] = x1;
                nodeBoxes[(6 * node) + 4] = y1;
                nodeBoxes[(6 * node) + 5] = z1;
                if (length <= LeafSize)
                {
                    first[node] = start;
                    count[node] = length;
                    continue;
                }

                int axis = (cx1 - cx0) >= (cy1 - cy0) && (cx1 - cx0) >= (cz1 - cz0) ? 0 : (cy1 - cy0) >= (cz1 - cz0) ? 1 : 2;
                for (int i = start; i < start + length; i++)
                {
                    var b = boxes[order[i]];
                    keys[i] = axis == 0 ? b.X0 + b.X1 : axis == 1 ? b.Y0 + b.Y1 : b.Z0 + b.Z1;
                }
                Array.Sort(keys, order, start, length);

                int children = first.Count;
                first[node] = children;
                count[node] = 0;
                for (int c = 0; c < 2; c++)
                {
                    first.Add(0);
                    count.Add(0);
                    nodeBoxes.AddRange(new double[6]);
                }
                int half = length / 2;
                pending.Push((children, start, half));
                pending.Push((children + 1, start + half, length - half));
            }

            int[] items = new int[boxes.Count];
            for (int i = 0; i < items.Length; i++)
            {
                items[i] = boxes[order[i]].Face;
            }
            return new BoxTree([.. nodeBoxes], [.. first], [.. count], items);
        }

        // Into `into`, the faces of the leaves whose boxes [from, to] of the line meets, by the slab test of the faces' own
        public void Reached(in Line3D l, double from, double to, List<int> into)
        {
            Point3D o = l.Origin;
            Direction3D d = l.Direction;
            Span<int> stack = stackalloc int[128];
            int top = 0;
            stack[top++] = 0;
            while (top > 0)
            {
                int node = stack[--top];
                int b = 6 * node;
                double low = from, high = to;
                if (!CurveSurfaceIntersector.Slab(o.X, d.X, _boxes[b], _boxes[b + 3], ref low, ref high)
                    || !CurveSurfaceIntersector.Slab(o.Y, d.Y, _boxes[b + 1], _boxes[b + 4], ref low, ref high)
                    || !CurveSurfaceIntersector.Slab(o.Z, d.Z, _boxes[b + 2], _boxes[b + 5], ref low, ref high))
                {
                    continue;
                }

                if (_count[node] > 0)
                {
                    for (int i = _first[node]; i < _first[node] + _count[node]; i++)
                    {
                        into.Add(_items[i]);
                    }
                }
                else
                {
                    stack[top++] = _first[node];
                    stack[top++] = _first[node] + 1;
                }
            }
        }
    }
}
