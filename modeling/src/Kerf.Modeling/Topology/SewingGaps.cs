using Kerf.Construction;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// Gaps between edges measured for sewing (decisions 94507, 94510): the largest distance from an edge's points to other
/// edges, found by sampling the edge where its shape can change (17 even points, every knot of a B-spline and several
/// points inside every span, none left out) and refining the local largest values by a one-dimensional search. Every
/// distance is one between actual points (in closed form to a straight edge, by projection onto a B-spline's spans,
/// else the kernel's measured distance), so never less than the true distance there.
/// </summary>
internal static class SewingGaps
{
    private const int Uniform = 17;            // points along any edge, ends included
    private const int PerSpan = 4;             // points inside each B-spline span
    private const int MostSamples = 200_000;   // past this, fewer inside each span, but every span keeps its knots: capped
    private const int Refined = 8;             // the largest local values refined in any case
    private const int MostRefined = 64;        // and any other within half the largest, up to this many
    private const int Steps = 40;              // golden-section steps for each (the bracket shrinks by 0.618⁴⁰)

    /// <summary>
    /// The parameters an edge is sampled at, in order, its range's ends included: every knot inside the range and
    /// <see cref="PerSpan"/> points in every span (fewer, at least the knots, where that would pass
    /// <see cref="MostSamples"/>, <paramref name="capped"/> then true).
    /// </summary>
    internal static List<double> Parameters(Edge edge, out Curve3D? curve, out bool capped)
    {
        capped = false;
        var list = new List<double>();
        if (!edge.TryGetCurve(out curve, out var range) || curve is null)
            return list;
        double a = range.Minimum, b = range.Maximum;
        var set = new SortedSet<double>();
        for (int i = 0; i < Uniform; i++)
            set.Add(a + (b - a) * i / (Uniform - 1));
        if (Basis(curve) is BSplineCurve3D spline)
        {
            var knots = spline.Knots.Where(k => k > a && k < b).Prepend(a).Append(b).Distinct().Order().ToList();
            int inside = Math.Min(PerSpan, Math.Max(0, MostSamples / Math.Max(1, knots.Count) - 1));
            capped = inside < PerSpan;
            for (int k = 0; k + 1 < knots.Count; k++)
                for (int j = 0; j <= inside; j++)
                    set.Add(knots[k] + (knots[k + 1] - knots[k]) * j / (inside + 1));
            set.Add(b);
        }
        // An offset curve's spans are its basis's, which aren't read here: its even points don't meet the every-span rule,
        // so its figure is a least value too (FIG review, decision 97602)
        capped |= Basis(curve) is OffsetCurve3D;
        list.AddRange(set);
        return list;
    }

    private static Curve3D Basis(Curve3D curve)
    {
        while (curve is TrimmedCurve3D trimmed)
            curve = trimmed.BasisCurve;
        return curve;
    }

    /// <summary>
    /// The largest of <paramref name="distance"/> over the points of <paramref name="edge"/>, where, and whether the
    /// sampling was capped (then the figure is a least value: decision 94510): sampled as <see cref="Parameters"/> says,
    /// the largest local values refined by golden section between their neighbors (the <see cref="Refined"/> largest,
    /// and every other within half the largest, up to <see cref="MostRefined"/>).
    /// </summary>
    internal static (double Value, Point3D At, bool Capped) Largest(Edge edge, Func<Point3D, double> distance)
        => Largest(edge, (_, p) => distance(p), null);

    /// <summary>
    /// As <see cref="Largest(Edge, Func{Point3D, double})"/>, of a function of the edge's parameter and its point there,
    /// sampled at <paramref name="extra"/> parameters too (another curve's knots, as a pcurve's, decision 96002).
    /// </summary>
    internal static (double Value, Point3D At, bool Capped) Largest(Edge edge, Func<double, Point3D, double> deviation, IReadOnlyCollection<double>? extra)
    {
        var ts = Parameters(edge, out var curve, out bool capped);
        if (curve is null || ts.Count == 0)
            return (0, default, false);
        if (extra is { Count: > 0 })
        {
            double a = ts[0], b = ts[^1];
            var set = new SortedSet<double>(ts);
            foreach (var t in extra)
                if (t > a && t < b)
                    set.Add(t);
            ts = [.. set];
        }
        var values = new double[ts.Count];
        for (int i = 0; i < ts.Count; i++)
            values[i] = deviation(ts[i], curve.Evaluate(ts[i]));
        int best = 0;
        for (int i = 1; i < values.Length; i++)
            if (values[i] > values[best])
                best = i;
        double largest = values[best];
        var at = curve.Evaluate(ts[best]);
        var local = Enumerable.Range(0, values.Length)
            .Where(i => (i == 0 || values[i] >= values[i - 1]) && (i == values.Length - 1 || values[i] >= values[i + 1]))
            .OrderByDescending(i => values[i]).ToList();
        // On a B-spline a peak may hide in any span: every local largest within half the largest is refined (up to
        // MostRefined); on other curves the largest few
        bool spline = Basis(curve) is BSplineCurve3D;
        var near = spline ? local.Skip(Refined).Where(i => values[i] >= 0.5 * largest).ToList() : [];
        // More peaks within half the largest than the budget refines: the figure is a least value (FIG review, decision 97602)
        capped |= near.Count > MostRefined - Refined;
        var peaks = local.Take(Refined).Concat(near.Take(MostRefined - Refined));
        foreach (int i in peaks)
        {
            double lo = ts[Math.Max(0, i - 1)], hi = ts[Math.Min(ts.Count - 1, i + 1)];
            const double g = 0.6180339887498949;
            double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo);
            double f1 = deviation(x1, curve.Evaluate(x1)), f2 = deviation(x2, curve.Evaluate(x2));
            for (int s = 0; s < Steps && hi - lo > 1e-15 * Math.Max(1, Math.Abs(hi)); s++)
            {
                if (f1 >= f2)
                {
                    hi = x2;
                    (x2, f2) = (x1, f1);
                    x1 = hi - g * (hi - lo);
                    f1 = deviation(x1, curve.Evaluate(x1));
                }
                else
                {
                    lo = x1;
                    (x1, f1) = (x2, f2);
                    x2 = lo + g * (hi - lo);
                    f2 = deviation(x2, curve.Evaluate(x2));
                }
            }
            foreach (var (x, f) in new[] { (x1, f1), (x2, f2) })
                if (f > largest)
                    (largest, at) = (f, curve.Evaluate(x));
        }
        return (largest, at, capped);
    }

    /// <summary>
    /// How far a point is from an edge, fast where the edge's curve allows (decision 94510): a straight edge in closed
    /// form; a B-spline (not periodic, any positive weights) by its spans, each bounded by the ball round its poles (the
    /// span lies in their hull), the spans that could hold the nearest point projected onto by Newton's method from
    /// several starts; anything else, the kernel's measured distance. Each figure is a distance to an actual point of the
    /// edge.
    /// </summary>
    internal sealed class EdgeDistance
    {
        private readonly Edge _edge;
        private readonly Curve3D? _curve;
        private readonly (double A, double B, Point3D Center, double Radius)[]? _spans;
        private readonly (Point3D, Point3D)? _line;

        internal EdgeDistance(Edge edge)
        {
            _edge = edge;
            if (edge.GeometryKind == GeometryKind.Line)
            {
                _line = (edge.StartPoint(), edge.EndPoint());
                return;
            }
            if (!edge.TryGetCurve(out var curve, out var range) || curve is null || Basis(curve) is not BSplineCurve3D spline || spline.IsPeriodic)
                return;
            var poles = spline.ControlPoints;
            var flat = spline.KnotSequence;
            var weights = spline.Weights;
            int p = spline.Degree, n = poles.Count;
            if (flat.Count != n + p + 1 || (spline.IsRational && weights.Any(w => !(w > 0))))
                return;
            var spans = new List<(double, double, Point3D, double)>();
            for (int j = p; j < n; j++)
            {
                double a = Math.Max(flat[j], range.Minimum), b = Math.Min(flat[j + 1], range.Maximum);
                if (!(b > a))
                    continue;
                double cx = 0, cy = 0, cz = 0;
                for (int i = j - p; i <= j; i++)
                    (cx, cy, cz) = (cx + poles[i].X, cy + poles[i].Y, cz + poles[i].Z);
                var center = new Point3D(cx / (p + 1), cy / (p + 1), cz / (p + 1));
                double radius = 0;
                for (int i = j - p; i <= j; i++)
                    radius = Math.Max(radius, poles[i].DistanceTo(center));
                spans.Add((a, b, center, radius * (1 + 1e-12) + 1e-12));
            }
            if (spans.Count == 0)
                return;
            _curve = curve;
            _spans = [.. spans];
        }

        internal double To(Point3D p)
        {
            if (_line is { } line)
                return ToSegment(line.Item1, line.Item2, p);
            if (_spans is null || _curve is null)
                return DistanceTo(_edge, p);
            // An actual point first, the nearest span centre's curve point; then every span that could be nearer
            double best = double.PositiveInfinity;
            var order = Enumerable.Range(0, _spans.Length).OrderBy(i => _spans[i].Center.DistanceTo(p) - _spans[i].Radius).ToList();
            foreach (int i in order)
            {
                var (sa, sb, c, r) = _spans[i];
                if (c.DistanceTo(p) - r >= best)
                    break;
                best = Math.Min(best, Project(sa, sb, p));
            }
            return best;
        }

        // The least distance found from p to the curve over [a, b]: Newton's method on (C - p)·C' from five starts, kept in
        // the range; every point it reaches is one of the curve's
        private double Project(double a, double b, Point3D p)
        {
            double best = double.PositiveInfinity;
            for (int s = 0; s <= 4; s++)
            {
                double t = a + (b - a) * s / 4;
                for (int k = 0; k < 12; k++)
                {
                    var d = _curve!.Derivatives(t, 2);
                    var v = d.Point - p;
                    best = Math.Min(best, v.Magnitude);
                    double g = v.Dot(d.FirstDerivative), h = d.FirstDerivative.Dot(d.FirstDerivative) + v.Dot(d.SecondDerivative);
                    if (!(h > 0))
                        break;
                    double next = Math.Clamp(t - g / h, a, b);
                    if (Math.Abs(next - t) <= 1e-15 * Math.Max(1, Math.Abs(t)))
                        break;
                    t = next;
                }
                best = Math.Min(best, _curve!.Evaluate(t).DistanceTo(p));
            }
            return best;
        }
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
        private readonly EdgeDistance[] _distances;
        private readonly BoundingBox?[] _boxes;
        private readonly Dictionary<(int, int, int), List<int>> _cells = [];
        private readonly List<int> _large = [];
        private readonly double _cell;
        private readonly Point3D _origin;
        private readonly int _extent;

        internal EdgeIndex(List<Edge> edges)
        {
            _distances = [.. edges.Select(e => new EdgeDistance(e))];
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
                best = Math.Min(best, _distances[i].To(p));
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
