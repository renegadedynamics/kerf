using Kerf.Construction;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// Gaps between edges measured for sewing (decision 94507): the largest distance from an edge's points to other edges,
/// found by sampling the edge where its shape can change (every knot of a B-spline, several points in each span) and
/// refining each local largest by a one-dimensional search, every distance the kernel's measured distance to the other
/// edge (a pair of points it found, so never less than the true distance there).
/// </summary>
internal static class SewingGaps
{
    private const int Uniform = 17;       // points along any edge, ends included
    private const int PerSpan = 4;        // more inside each B-spline span
    private const int MostSamples = 2000; // so a crafted edge can't make the measure unbounded
    private const int Refined = 8;        // local largest values refined, the largest first
    private const int Steps = 40;         // golden-section steps for each (the bracket shrinks by 0.618⁴⁰)

    /// <summary>The parameters an edge is sampled at, in order, its range's ends included.</summary>
    internal static List<double> Parameters(Edge edge, out Curve3D? curve)
    {
        var list = new List<double>();
        if (!edge.TryGetCurve(out curve, out var range) || curve is null)
            return list;
        double a = range.Minimum, b = range.Maximum;
        var set = new SortedSet<double>();
        for (int i = 0; i < Uniform; i++)
            set.Add(a + (b - a) * i / (Uniform - 1));
        var basis = curve;
        while (basis is TrimmedCurve3D trimmed)
            basis = trimmed.BasisCurve;
        if (basis is BSplineCurve3D spline)
        {
            var knots = spline.Knots.Where(k => k > a && k < b).Prepend(a).Append(b).Distinct().Order().ToList();
            for (int k = 0; k + 1 < knots.Count && set.Count < MostSamples; k++)
                for (int j = 0; j <= PerSpan; j++)
                    set.Add(knots[k] + (knots[k + 1] - knots[k]) * j / (PerSpan + 1));
            set.Add(b);
        }
        list.AddRange(set);
        return list;
    }

    /// <summary>
    /// The largest of <paramref name="distance"/> over the points of <paramref name="edge"/>, and where: sampled as
    /// <see cref="Parameters"/> says, each of the largest local values refined by golden section between its neighbors.
    /// </summary>
    internal static (double Value, Point3D At) Largest(Edge edge, Func<Point3D, double> distance)
    {
        var ts = Parameters(edge, out var curve);
        if (curve is null || ts.Count == 0)
            return (0, default);
        var values = ts.Select(t => distance(curve.Evaluate(t))).ToArray();
        int best = 0;
        for (int i = 1; i < values.Length; i++)
            if (values[i] > values[best])
                best = i;
        double largest = values[best];
        var at = curve.Evaluate(ts[best]);
        var peaks = Enumerable.Range(0, values.Length)
            .Where(i => (i == 0 || values[i] >= values[i - 1]) && (i == values.Length - 1 || values[i] >= values[i + 1]))
            .OrderByDescending(i => values[i]).Take(Refined);
        foreach (int i in peaks)
        {
            double lo = ts[Math.Max(0, i - 1)], hi = ts[Math.Min(ts.Count - 1, i + 1)];
            const double g = 0.6180339887498949;
            double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo);
            double f1 = distance(curve.Evaluate(x1)), f2 = distance(curve.Evaluate(x2));
            for (int s = 0; s < Steps && hi - lo > 1e-15 * Math.Max(1, Math.Abs(hi)); s++)
            {
                if (f1 >= f2)
                {
                    hi = x2;
                    (x2, f2) = (x1, f1);
                    x1 = hi - g * (hi - lo);
                    f1 = distance(curve.Evaluate(x1));
                }
                else
                {
                    lo = x1;
                    (x1, f1) = (x2, f2);
                    x2 = lo + g * (hi - lo);
                    f2 = distance(curve.Evaluate(x2));
                }
            }
            foreach (var (x, f) in new[] { (x1, f1), (x2, f2) })
                if (f > largest)
                    (largest, at) = (f, curve.Evaluate(x));
        }
        return (largest, at);
    }

    /// <summary>
    /// The distance from a point to an edge: to a straight edge in closed form (the segment between its ends), to any other
    /// the kernel's measured distance (a pair of points it found); infinite where it found none.
    /// </summary>
    internal static double DistanceTo(Edge edge, Point3D p) =>
        edge.GeometryKind == GeometryKind.Line ? ToSegment(edge.StartPoint(), edge.EndPoint(), p)
        : MeasureOperations.Distance(edge, ShapeFactory.VertexAt(p)).TryGetValue(out var d) ? d.Value : double.PositiveInfinity;

    /// <summary>The kernel's measured distance from a point to a face (a pair of points it found); infinite where it found none.</summary>
    internal static double DistanceTo(Face face, Point3D p) =>
        MeasureOperations.Distance(face, ShapeFactory.VertexAt(p)).TryGetValue(out var d) ? d.Value : double.PositiveInfinity;

    internal static double ToSegment(Point3D a, Point3D b, Point3D p)
    {
        var ab = b - a;
        double length = ab.Dot(ab);
        double t = length > 0 ? Math.Clamp((p - a).Dot(ab) / length, 0, 1) : 0;
        return p.DistanceTo(a + ab * t);
    }

    /// <summary>
    /// Edges held in a grid of their boxes, for the nearest of them to a point (decision 94508): the cells about the point
    /// in rings, until no edge not yet measured can be nearer than the nearest found.
    /// </summary>
    internal sealed class EdgeIndex
    {
        private readonly List<Edge> _edges;
        private readonly (Point3D, Point3D, bool)[] _segments;
        private readonly BoundingBox?[] _boxes;
        private readonly Dictionary<(int, int, int), List<int>> _cells = [];
        private readonly List<int> _large = [];
        private readonly double _cell;
        private readonly Point3D _origin;
        private readonly int _extent;

        internal EdgeIndex(List<Edge> edges)
        {
            _edges = edges;
            _segments = [.. edges.Select(e => e.GeometryKind == GeometryKind.Line ? (e.StartPoint(), e.EndPoint(), true) : (default(Point3D), default(Point3D), false))];
            _boxes = [.. edges.Select(e => e.Bounds().TryGetValue(out var b) ? b : (BoundingBox?)null)];
            var known = _boxes.Where(b => b is not null).Select(b => b!.Value).ToList();
            if (known.Count == 0)
            {
                _cell = 1;
                _large.AddRange(Enumerable.Range(0, edges.Count));
                return;
            }
            double minX = known.Min(b => b.Minimum.X), minY = known.Min(b => b.Minimum.Y), minZ = known.Min(b => b.Minimum.Z);
            double maxX = known.Max(b => b.Maximum.X), maxY = known.Max(b => b.Maximum.Y), maxZ = known.Max(b => b.Maximum.Z);
            _origin = new Point3D(minX, minY, minZ);
            var sizes = known.Select(b => Math.Max(b.Maximum.X - b.Minimum.X, Math.Max(b.Maximum.Y - b.Minimum.Y, b.Maximum.Z - b.Minimum.Z))).Order().ToList();
            double whole = Math.Max(maxX - minX, Math.Max(maxY - minY, maxZ - minZ));
            _cell = Math.Max(Math.Max(sizes[sizes.Count / 2], whole / 64), 1e-9);
            _extent = (int)Math.Ceiling(whole / _cell) + 1;
            for (int i = 0; i < edges.Count; i++)
            {
                if (_boxes[i] is not { } b)
                {
                    _large.Add(i);
                    continue;
                }
                var (x0, y0, z0) = Cell(b.Minimum);
                var (x1, y1, z1) = Cell(b.Maximum);
                if ((long)(x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1) > 64)
                {
                    _large.Add(i);
                    continue;
                }
                for (int x = x0; x <= x1; x++)
                    for (int y = y0; y <= y1; y++)
                        for (int z = z0; z <= z1; z++)
                        {
                            if (!_cells.TryGetValue((x, y, z), out var list))
                                _cells[(x, y, z)] = list = [];
                            list.Add(i);
                        }
            }
        }

        private (int, int, int) Cell(Point3D p) =>
            ((int)Math.Floor((p.X - _origin.X) / _cell), (int)Math.Floor((p.Y - _origin.Y) / _cell), (int)Math.Floor((p.Z - _origin.Z) / _cell));

        /// <summary>The distance from <paramref name="p"/> to the nearest edge not skipped; infinite where there is none.</summary>
        internal double Nearest(Point3D p, Func<int, bool> skip)
        {
            double best = double.PositiveInfinity;
            var measured = new HashSet<int>();
            void Try(int i)
            {
                if (!measured.Add(i) || skip(i) || BoxDistance(_boxes[i], p) >= best)
                    return;
                var (a, b, straight) = _segments[i];
                best = Math.Min(best, straight ? ToSegment(a, b, p) : DistanceTo(_edges[i], p));
            }
            foreach (int i in _large)
                Try(i);
            var (cx, cy, cz) = Cell(p);
            int outside = Math.Max(0, Math.Max(Math.Max(-cx, -cy), Math.Max(-cz, Math.Max(cx, Math.Max(cy, cz)) - _extent)));
            for (int r = 0; r <= _extent + outside + 1; r++)
            {
                // Every cell of ring r is at least (r - 1) cells from the point: once the nearest is within that, done
                if (best <= (r - 1) * _cell)
                    break;
                // The ring's cells inside the grid (cells outside it hold nothing)
                int xa = Math.Max(cx - r, 0), xb = Math.Min(cx + r, _extent), ya = Math.Max(cy - r, 0), yb = Math.Min(cy + r, _extent);
                int za = Math.Max(cz - r, 0), zb = Math.Min(cz + r, _extent);
                for (int x = xa; x <= xb; x++)
                    for (int y = ya; y <= yb; y++)
                    {
                        bool side = Math.Abs(x - cx) == r || Math.Abs(y - cy) == r;
                        for (int z = za; z <= zb; z += side ? 1 : Math.Max(1, zb - za))
                        {
                            if (!side && Math.Abs(z - cz) != r)
                                continue;
                            if (_cells.TryGetValue((x, y, z), out var list))
                                foreach (int i in list)
                                    Try(i);
                        }
                    }
            }
            return best;
        }

        private static double BoxDistance(BoundingBox? box, Point3D p)
        {
            if (box is not { } b)
                return 0;
            double dx = Math.Max(0, Math.Max(b.Minimum.X - p.X, p.X - b.Maximum.X));
            double dy = Math.Max(0, Math.Max(b.Minimum.Y - p.Y, p.Y - b.Maximum.Y));
            double dz = Math.Max(0, Math.Max(b.Minimum.Z - p.Z, p.Z - b.Maximum.Z));
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }
    }
}
