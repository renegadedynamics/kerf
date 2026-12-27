// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Numerics;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Measurement;

/// <summary>
/// What closes a set of faces across their edges' tolerances, for the measures of the volume they bound and of their area
/// (decisions 3407 and 3408).
/// </summary>
/// <remarks>
/// <para>
/// A face is integrated over its parameters, inside its edges' curves on its surface; its neighbour inside its own. Where an
/// edge's tolerance has grown (a Boolean's section edge, an import), those curves, mapped onto the two surfaces, lie apart
/// and off the edge's 3D curve by up to the tolerance, so the faces don't close: the volume they bound about a point then
/// depends on the point, by the gaps' vector area times its distance (the 400-hole plate split at a scale of 1e-3: ±0.4%
/// over its box, and 5e-4 to 9e-4 short about the default point). The faces' figures are each right; what lies between
/// them is missing.
/// </para>
/// <para>
/// So each face is joined to its edges' 3D curves by a strip: the ruled surface from each point of the face's boundary (the
/// edge's curve on the face, on its surface) to the point of the edge's 3D curve at the same parameter, which the same
/// parameter ties it to; and each strip's ends are joined to the edge's vertices by two triangles. The two faces of an edge
/// meet its 3D curve from either side, and the strips' ends meet at the vertices, so faces and strips close, and the volume
/// they bound is the same about any point: the volume of the solid as its edges' 3D curves bound it, along which the mesher
/// joins its faces too. A strip's volume, centre and moments about a point are integrals along the edge, in closed form
/// across the strip, by Gauss's points on each span of the two curves, checked against more points.
/// </para>
/// <para>
/// Edges whose tolerance is past the model's precision (1e-7) are joined; in a shape under 1 across, an edge within it too
/// where its gap, read at three points, could matter to the figure (1e-7 is 1e-4 of a part 1e-3 across). A face's area is joined the same way, by the strips' width across its boundary on its surface:
/// the area of the face as its edges' 3D curves bound it.
/// </para>
/// <para>
/// The same pass finds where the faces don't close at all: an edge used by them more one way than the other (a free edge;
/// not a seam, used both ways by its face, nor a degenerate one). The faces' vector area is then half the integral of
/// r × dr round those edges, and the volume they bound about a point moves by a third of its dot product with the point's
/// move (<see cref="OpeningSpread"/>).
/// </para>
/// </remarks>
internal sealed class EdgeStrips
{
    // Gauss's points and weights on [-1, 1], two orders to check one against the other
    private static readonly (double[] X, double[] W) LowRule = Rule(6), HighRule = Rule(10);

    // The points an edge within the model's precision is read at for its gap
    private static readonly (double[] X, double[] W) ScreenRule = Rule(3);

    // The tolerance past which an edge has grown: the model's precision, 1e-7, and a millionth of it, so that an edge whose
    // tolerance is the precision but for its rounding (a Boolean's 1.0000000000000001e-7) is taken as within it, as the rest of
    // Kerf takes it (review 1's S2)
    internal static readonly double Grown = global::Kerf.Engine.Foundation.Precision.Confusion() * (1 + 1e-6);

    // How many times a span is halved at most where the two orders disagree
    private const int MaxDepth = 8;

    private readonly Point3D _about;
    private readonly bool _moments;
    private readonly bool _forArea;

    // The volume, about _about: mass, first moments, second moments (∫ r rᵀ)
    private double _mass;
    private Xyz _first;
    private double _sxx, _syy, _szz, _sxy, _sxz, _syz;

    // The area, likewise
    private double _area;
    private Xyz _areaFirst;
    private double _axx, _ayy, _azz, _axy, _axz, _ayz;

    // The free edges' half integral of r × dr, about _about
    private Xyz _opening;

    // The free edges, and how many more times the faces use each one way (forward) than the other
    private readonly List<(Edge Edge, int Count)> _free = [];

    // The vertices' extent: how far a point the volume could be taken about can be from the faces
    private double _minX = double.MaxValue, _minY = double.MaxValue, _minZ = double.MaxValue;
    private double _maxX = double.MinValue, _maxY = double.MinValue, _maxZ = double.MinValue;

    private EdgeStrips(in Point3D about, bool moments, bool forArea)
    {
        _about = about;
        _moments = moments;
        _forArea = forArea;
    }

    /// <summary>How many edge uses were joined by a strip.</summary>
    public int Joined { get; private set; }

    /// <summary>How many edges the faces use more one way than the other (free edges).</summary>
    public int FreeEdges { get; private set; }

    /// <summary>The volume the strips and their ends bound about the point.</summary>
    public double Volume => _mass;

    /// <summary>The area of the strips across the faces' boundaries, on their surfaces.</summary>
    public double Area => _area;

    /// <summary>How far the strips' figures may be out: the sum of the differences between the two orders.</summary>
    public double Doubt { get; private set; }

    /// <summary>The strips' figures' sizes, added: what their doubt is judged against, as a face's is against its own.</summary>
    public double Parts { get; private set; }

    /// <summary>The diagonal of the faces' vertices' box.</summary>
    public double Extent => _minX > _maxX ? 0.0
        : Math.Sqrt((_maxX - _minX) * (_maxX - _minX) + (_maxY - _minY) * (_maxY - _minY) + (_maxZ - _minZ) * (_maxZ - _minZ));

    /// <summary>
    /// The vector area of the faces with their strips: nought where they close, otherwise half the integral of r × dr round
    /// their free edges.
    /// </summary>
    public Vector3D Opening => new(_opening.X(), _opening.Y(), _opening.Z());

    /// <summary>
    /// How far the volume about a point anywhere in the faces' vertices' box could be from the volume about the point taken: a
    /// third of the opening's size times the furthest corner's distance; nought where no edge is free.
    /// </summary>
    public double OpeningSpread
    {
        get
        {
            if (FreeEdges == 0 || _minX > _maxX)
            {
                return 0.0;
            }

            double furthest = 0.0;
            for (int i = 0; i < 8; i++)
            {
                var corner = new Point3D((i & 1) == 0 ? _minX : _maxX, (i & 2) == 0 ? _minY : _maxY, (i & 4) == 0 ? _minZ : _maxZ);
                furthest = Math.Max(furthest, corner.DistanceTo(_about));
            }

            return furthest * _opening.Modulus() / 3.0;
        }
    }

    /// <summary>
    /// How much volume the holes in the faces could stand for, whatever their openings add up to (decision 3658), or nought
    /// where that is no more than <paramref name="allowed"/>: every free edge runs along another used the other way (faces that
    /// meet and don't share the edge, as an import or a sewing leaves them) or a slit too narrow to matter from it, or the
    /// holes are too small to matter.
    /// <see cref="OpeningSpread"/> sees only the sum of the openings, and two that face each other cancel in it: the lids of a
    /// cylinder without its side bound the same figure about every point, and no volume.
    /// </summary>
    /// <remarks>
    /// A free edge is followed at the Gauss points of its spans. A point is closed where another free edge (or another part of
    /// the same one) passes within the two edges' tolerances of it, running the other way; or within the width at which a slit
    /// as long as all the free edges, as far off as the faces reach, holds no more than <paramref name="allowed"/>. Most free
    /// edges have a twin, the same points taken backwards, and are paired first; that is closed by the same rule. A point
    /// left open with such an edge a little further off (<see cref="Narrow"/>) is on a slit, not a hole: what closes it is
    /// known, the strip across it, so its volume is added with its sign, and without it too, held to
    /// <see cref="Unsigned"/> times as much, as slits that face each other can cancel. What isn't
    /// closed is joined to the middle of all that isn't: the volume over those triangles from the corner of the faces' box
    /// where it is largest, added without its sign, so nothing cancels; nought for faces all in one plane, which bound none. It is
    /// nought too for a dome whose one edge has one vertex, all the box there is: where <paramref name="figure"/>, the volume
    /// found, isn't nought but for its arithmetic, each triangle's whole size is taken, whichever way it faces.
    /// </remarks>
    public double HoleSpread(double allowed, double figure)
    {
        if (_free.Count == 0 || _minX > _maxX)
        {
            return 0.0;
        }

        var edges = new List<FreeEdge>(_free.Count);
        double length = 0.0;
        foreach ((Edge edge, int count) in _free)
        {
            if (FreeEdge.Of(edge, count) is { } read)
            {
                edges.Add(read);
                length += read.Length * Math.Abs(count);
            }
        }

        if (edges.Count == 0)
        {
            return 0.0;
        }

        // The faces' vertices' box with the free edges' in it, and the arithmetic's share of a volume that size, there
        double reach = 0.0, away = 0.0;
        for (int i = 0; i < 3; i++)
        {
            double low = i == 0 ? _minX : i == 1 ? _minY : _minZ, high = i == 0 ? _maxX : i == 1 ? _maxY : _maxZ;
            foreach (FreeEdge edge in edges)
            {
                low = Math.Min(low, i == 0 ? edge.Low.X : i == 1 ? edge.Low.Y : edge.Low.Z);
                high = Math.Max(high, i == 0 ? edge.High.X : i == 1 ? edge.High.Y : edge.High.Z);
            }

            reach += (high - low) * (high - low);
            away = Math.Max(away, Math.Max(Math.Abs(low), Math.Abs(high)));
        }

        reach = Math.Sqrt(reach);
        double noise = ((1e-12 * reach) + (1e-15 * away)) * reach * reach;
        allowed = Math.Max(allowed, noise);
        double Judged(double spread, double loose) =>
            spread > allowed ? spread : loose > allowed && Math.Abs(figure) > noise ? loose : 0.0;

        // Most holes left by an import's slivers are nothing to the figure, whatever runs along them
        if (Judged(Over(edges, closed: null, reach, out double whole), whole) == 0.0)
        {
            return 0.0;
        }

        double slit = 3.0 * allowed / (reach * length);
        double slack = Math.Max(2.0 * edges.Max(static e => e.Tolerance), slit);
        bool[] twinned = Twinned(edges, Math.Max(1e3 * slack, 1e-9 * reach));
        if (Array.TrueForAll(twinned, static t => t))
        {
            return 0.0;
        }

        // The twins stay in the grid: a third edge along two of them is closed by the one that runs the other way
        var near = new Neighbours(edges, slack);
        var closed = new bool[edges.Count][];
        for (int i = 0; i < edges.Count; i++)
        {
            Cancellation.ThrowIfRequested();
            FreeEdge one = edges[i];
            bool[] along = closed[i] = new bool[one.Points.Length];
            if (twinned[i])
            {
                Array.Fill(along, true);
                continue;
            }

            // The edge itself last: only one bent back on itself is closed by another part of it
            int left = along.Length;
            foreach (int j in near.Of(i).Where(j => j != i).Append(i))
            {
                FreeEdge other = edges[j];
                double within = Math.Max(one.Tolerance + other.Tolerance, slit);
                if (!one.IsNear(other, within))
                {
                    continue;
                }

                for (int k = 0; k < along.Length; k++)
                {
                    if (!along[k] && other.Meets(one.Points[k], one.Ways[k], within, foot: false, out _))
                    {
                        along[k] = true;
                        left--;
                    }
                }

                if (left == 0)
                {
                    break;
                }
            }
        }

        if (Judged(Over(edges, closed, reach, out double open), open) == 0.0)
        {
            return 0.0;
        }

        double slits = Slits(edges, closed, out double signed);
        double holes = Judged(Over(edges, closed, reach, out open), open);
        return holes > 0 || signed > allowed || slits > Unsigned * allowed ? holes + slits : 0.0;
    }

    // How far apart, of the shorter's length, two edges that run opposite ways may be and bound a slit, not a hole
    private const double Narrow = 1e-3;

    // How many times what is allowed the slits may hold, added without their signs
    private const double Unsigned = 10.0;

    // The free edges that are another's points, taken backwards, within their two tolerances, each paired with one: what faces
    // that meet and don't share an edge have. Found by the middle of their boxes, in cells of the grain; two that straddle a
    // cell's border, or lie in a crowded one, are left to the grid, as is an edge whose neighbour is cut elsewhere
    private static bool[] Twinned(List<FreeEdge> edges, double grain)
    {
        const int Tries = 8;
        var twinned = new bool[edges.Count];
        // The last edge in each cell still without a twin, and the one before each
        var last = new Dictionary<(double, double, double), int>(edges.Count);
        var before = new int[edges.Count];
        for (int i = 0; i < edges.Count; i++)
        {
            var (low, high) = edges[i].Box;
            var cell = (Math.Floor((low.X + high.X) / grain), Math.Floor((low.Y + high.Y) / grain), Math.Floor((low.Z + high.Z) / grain));
            int head = last.GetValueOrDefault(cell, -1);
            int after = -1, j = head;
            for (int tries = 0; j >= 0 && tries < Tries; tries++, after = j, j = before[j])
            {
                if (edges[i].IsTwinOf(edges[j]))
                {
                    twinned[i] = twinned[j] = true;
                    break;
                }
            }

            if (!twinned[i])
            {
                before[i] = head;
                last[cell] = i;
            }
            else if (after < 0)
            {
                last[cell] = before[j];
            }
            else
            {
                before[after] = before[j];
            }
        }

        return twinned;
    }

    // The volume of the slits: the strips from the points left open to an edge that runs the other way a little further off, half
    // from each side, about the point the faces are taken about (signed, its size), and from the corner of the faces' box where
    // each is largest, added without its sign. Their points are marked closed
    private double Slits(List<FreeEdge> edges, bool[][] closed, out double signed)
    {
        double sum = 0.0, sizes = 0.0;
        var near = new Neighbours(edges, Narrow * edges.Max(static e => e.Length));
        for (int i = 0; i < edges.Count; i++)
        {
            Cancellation.ThrowIfRequested();
            FreeEdge one = edges[i];
            bool[] along = closed[i];
            if (Array.TrueForAll(along, static c => c))
            {
                continue;
            }

            var gaps = new double[along.Length];
            var feet = new Point3D[along.Length];
            Array.Fill(gaps, double.PositiveInfinity);
            foreach (int j in near.Of(i))
            {
                FreeEdge other = edges[j];
                double within = Narrow * Math.Min(one.Length, other.Length);
                if (!one.IsNear(other, within))
                {
                    continue;
                }

                for (int k = 0; k < along.Length; k++)
                {
                    if (!along[k] && other.Meets(one.Points[k], one.Ways[k], Math.Min(within, gaps[k]), foot: true, out Point3D q))
                    {
                        (gaps[k], feet[k]) = (q.DistanceTo(one.Points[k]), q);
                    }
                }
            }

            for (int k = 0; k < along.Length; k++)
            {
                if (gaps[k] < double.PositiveInfinity)
                {
                    along[k] = true;
                    Vector3D across = feet[k] - one.Points[k], area = across.Cross(one.Ways[k]) * 0.5;
                    Point3D middle = one.Points[k] + across * 0.5;
                    sum += area.Dot(middle - _about) / 3.0;
                    sizes += FromFurthest(area, middle);
                }
            }
        }

        signed = Math.Abs(sum);
        return sizes;
    }

    // The volume over a piece of area at a point, from the corner of the faces' box where it is largest
    private double FromFurthest(in Vector3D area, in Point3D at)
    {
        // The box's middle's, and as much again as its half sizes can add
        double middle = (area.X * (0.5 * (_minX + _maxX) - at.X)) + (area.Y * (0.5 * (_minY + _maxY) - at.Y)) + (area.Z * (0.5 * (_minZ + _maxZ) - at.Z));
        double half = 0.5 * ((Math.Abs(area.X) * (_maxX - _minX)) + (Math.Abs(area.Y) * (_maxY - _minY)) + (Math.Abs(area.Z) * (_maxZ - _minZ)));
        return (Math.Abs(middle) + half) / 3.0;
    }

    // The volume over the triangles that join the free edges' points left open to their middle, each from the corner of the
    // faces' box where it's largest; loose, from a point as far as reach above each
    private double Over(List<FreeEdge> edges, bool[][]? closed, double reach, out double loose)
    {
        loose = 0.0;
        double x = 0, y = 0, z = 0, length = 0;
        void Each(Action<Point3D, Vector3D> use)
        {
            for (int i = 0; i < edges.Count; i++)
            {
                for (int k = 0; k < edges[i].Points.Length; k++)
                {
                    if (closed is null || !closed[i][k])
                    {
                        use(edges[i].Points[k], edges[i].Ways[k]);
                    }
                }
            }
        }

        Each((p, d) =>
        {
            double l = d.Magnitude;
            x += l * p.X;
            y += l * p.Y;
            z += l * p.Z;
            length += l;
        });
        if (!(length > 0))
        {
            return 0.0;
        }

        var middle = new Point3D(x / length, y / length, z / length);
        double sum = 0.0, sizes = 0.0;
        Each((p, d) =>
        {
            Vector3D area = (middle - p).Cross(d) * 0.5;
            sum += FromFurthest(area, p);
            sizes += area.Magnitude * reach / 3.0;
        });
        loose = sizes;
        return sum;
    }

    // The free edges by the cells of a grid their boxes reach, so each is held against those beside it, not every other: a solid
    // never sewn has a free edge for each side of each face, 66,000 in one of 16,000 faces
    private sealed class Neighbours
    {
        private const int Most = 64;
        private readonly Dictionary<(long X, long Y, long Z), List<int>> _cells = [];
        private readonly List<int> _wide = [];
        private readonly List<FreeEdge> _edges;
        private readonly double _slack, _cell;
        private readonly int[] _asked;

        public Neighbours(List<FreeEdge> edges, double slack)
        {
            (_edges, _slack, _asked) = (edges, slack, new int[edges.Count]);
            _cell = Math.Max(edges.Average(static e => e.Widest), slack);
            for (int i = 0; i < edges.Count; i++)
            {
                if (Cells(edges[i]) is not { } cells)
                {
                    _wide.Add(i);
                    continue;
                }

                foreach (var cell in cells)
                {
                    if (!_cells.TryGetValue(cell, out List<int>? there))
                    {
                        _cells[cell] = there = [];
                    }

                    there.Add(i);
                }
            }
        }

        // Every edge whose box is within the slack of the edge's, itself among them, each once, and some that aren't
        public IEnumerable<int> Of(int i)
        {
            if (Cells(_edges[i]) is not { } cells)
            {
                return Enumerable.Range(0, _edges.Count);
            }

            return Beside(cells, i + 1);
        }

        private IEnumerable<int> Beside(List<(long, long, long)> cells, int mark)
        {
            foreach (var cell in cells)
            {
                foreach (int j in _cells.GetValueOrDefault(cell) ?? [])
                {
                    if (_asked[j] != mark)
                    {
                        _asked[j] = mark;
                        yield return j;
                    }
                }
            }

            foreach (int j in _wide)
            {
                yield return j;
            }
        }

        // The cells the edge's box, wider by the slack, reaches; null where they are many
        private List<(long, long, long)>? Cells(FreeEdge edge)
        {
            var (low, high) = edge.Box;
            double x0 = Math.Floor((low.X - _slack) / _cell), y0 = Math.Floor((low.Y - _slack) / _cell), z0 = Math.Floor((low.Z - _slack) / _cell);
            double x1 = Math.Floor((high.X + _slack) / _cell), y1 = Math.Floor((high.Y + _slack) / _cell), z1 = Math.Floor((high.Z + _slack) / _cell);
            // Past 2^53 cells from the origin neighbouring cells are one number
            if (!((x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1) <= Most)
                || Math.Max(Math.Max(Math.Abs(x0), Math.Abs(x1)), Math.Max(Math.Max(Math.Abs(y0), Math.Abs(y1)), Math.Max(Math.Abs(z0), Math.Abs(z1)))) > 1e15)
            {
                return null;
            }

            var cells = new List<(long, long, long)>();
            for (long x = (long)x0; x <= (long)x1; x++)
            {
                for (long y = (long)y0; y <= (long)y1; y++)
                {
                    for (long z = (long)z0; z <= (long)z1; z++)
                    {
                        cells.Add((x, y, z));
                    }
                }
            }

            return cells;
        }
    }

    // A free edge's curve in space, read at the Gauss points of its spans: each point, and the way the faces run past it, as
    // long as the piece it stands for
    private sealed class FreeEdge
    {
        private readonly Curve3D? _curve;
        private readonly Placement _placement;
        // The edge's curve on its face, where it has none in space
        private readonly EdgeCurveAdaptor? _onFace;
        private readonly double _first, _last;

        // The furthest two points next to each other are apart
        private readonly double _apart;
        private readonly double[] _at;

        // A line's first end and the way to its last; or a circle's middle, the unit vectors its angle runs from and to, and
        // its radius (nought for other curves)
        private readonly bool _line;
        private readonly Point3D _middle;
        private readonly Vector3D _x, _y;
        private readonly double _radius;
        private readonly int _way;
        private double _x0 = double.MaxValue, _y0 = double.MaxValue, _z0 = double.MaxValue;
        private double _x1 = double.MinValue, _y1 = double.MinValue, _z1 = double.MinValue;

        public readonly Point3D[] Points;
        public readonly Vector3D[] Ways;
        public readonly double Tolerance;
        public readonly double Length;

        // The box of the points and the spans' ends
        public readonly Point3D Low, High;

        private FreeEdge(Curve3D? curve, in Placement placement, EdgeCurveAdaptor? onFace, double first, double last, double tolerance, int count)
        {
            (_curve, _placement, _onFace, _first, _last, Tolerance, _way) = (curve, placement, onFace, first, last, tolerance, Math.Sign(count));
            double[] breaks = onFace is null ? IntegrationSpans.OfCurve(curve, first, last) : IntegrationSpans.Of(onFace);
            int order = HighRule.X.Length, spans = Math.Max(breaks.Length - 1, 0);
            _at = new double[spans * order];
            Points = new Point3D[_at.Length];
            Ways = new Vector3D[_at.Length];
            double widest = 0.0;
            for (int i = 0; i < spans; i++)
            {
                double half = 0.5 * (breaks[i + 1] - breaks[i]), mid = 0.5 * (breaks[i + 1] + breaks[i]), span = 0.0;
                At(breaks[i], out Point3D from, out _);
                Reach(from);
                for (int g = 0; g < order; g++)
                {
                    int k = i * order + g;
                    _at[k] = mid + half * HighRule.X[g];
                    At(_at[k], out Points[k], out Vector3D along);
                    Ways[k] = along * (half * HighRule.W[g] * count);
                    span += half * HighRule.W[g] * along.Magnitude;
                    Reach(Points[k]);
                    widest = Math.Max(widest, from.DistanceTo(Points[k]));
                    from = Points[k];
                }

                At(breaks[i + 1], out Point3D end, out _);
                Reach(end);
                widest = Math.Max(widest, from.DistanceTo(end));
                Length += span;
            }

            _apart = widest;
            (Low, High) = (new Point3D(_x0, _y0, _z0), new Point3D(_x1, _y1, _z1));

            // Between two points next to each other the curve strays from their box by about half their distance at most; a line
            // doesn't
            if (curve is LineCurve3D)
            {
                widest = 0.0;
            }

            // Most edges are lines and circles, whose nearest point is known without a search
            if (curve is LineCurve3D)
            {
                At(first, out _middle, out _);
                At(last, out Point3D end, out _);
                _x = end - _middle;
                _line = _x.Dot(_x) > 0;
            }
            else if (curve is CircleCurve3D { Radius: > 0 })
            {
                At(0.0, out Point3D from, out Vector3D along);
                At(Math.PI, out Point3D opposite, out _);
                _middle = from + (opposite - from) * 0.5;
                (_x, _y) = (from - _middle, along);
                _radius = _x.Magnitude;
                (_x, _y) = (_x / _radius, _y / _y.Magnitude);
            }

            (_x0, _y0, _z0) = (_x0 - widest, _y0 - widest, _z0 - widest);
            (_x1, _y1, _z1) = (_x1 + widest, _y1 + widest, _z1 + widest);
            if (_radius > 0)
            {
                // Nor does an arc leave its circle's own box, but for rounding. Wider, each of many small circles in a row is held
                // against dozens of others
                double x = Half(_x.X, _y.X), y = Half(_x.Y, _y.Y), z = Half(_x.Z, _y.Z);
                (_x0, _y0, _z0) = (Math.Max(_x0, _middle.X - x), Math.Max(_y0, _middle.Y - y), Math.Max(_z0, _middle.Z - z));
                (_x1, _y1, _z1) = (Math.Min(_x1, _middle.X + x), Math.Min(_y1, _middle.Y + y), Math.Min(_z1, _middle.Z + z));
            }

            double Half(double a, double b) => _radius * (Math.Sqrt((a * a) + (b * b)) + 1e-9);
        }

        public static FreeEdge? Of(in Edge edge, int count)
        {
            Curve3D? curve = Tool.Curve(edge, out Placement placement, out double c0, out double c1);
            EdgeCurveAdaptor? onFace = null;
            if (curve is null)
            {
                Tool.CurveOnSurface(edge, out Curve2D? flat, out Surface? surface, out _, out c0, out c1);
                if (flat is null || surface is null || !(c1 > c0))
                {
                    return null;
                }

                onFace = new EdgeCurveAdaptor(edge);
            }

            return !(c1 > c0) ? null : new FreeEdge(curve, placement, onFace, c0, c1, Tool.Tolerance(edge), count);
        }

        // Whether the other's points are this edge's, within the two edges' tolerances, and run past them the other way
        public bool IsTwinOf(FreeEdge other)
        {
            int n = Points.Length;
            if (n == 0 || other.Points.Length != n)
            {
                return false;
            }

            double within = Tolerance + other.Tolerance;
            bool back = Matches(other, 0, n - 1, within);
            for (int k = 0; k < n; k++)
            {
                if (!Matches(other, k, back ? n - 1 - k : k, within))
                {
                    return false;
                }
            }

            return true;
        }

        private bool Matches(FreeEdge other, int k, int m, double within) =>
            Points[k].DistanceSquaredTo(other.Points[m]) <= within * within && Ways[k].Dot(other.Ways[m]) < 0;

        private void Reach(in Point3D p)
        {
            (_x0, _y0, _z0) = (Math.Min(_x0, p.X), Math.Min(_y0, p.Y), Math.Min(_z0, p.Z));
            (_x1, _y1, _z1) = (Math.Max(_x1, p.X), Math.Max(_y1, p.Y), Math.Max(_z1, p.Z));
        }

        public (Point3D Low, Point3D High) Box => (new Point3D(_x0, _y0, _z0), new Point3D(_x1, _y1, _z1));

        public double Widest => Math.Max(_x1 - _x0, Math.Max(_y1 - _y0, _z1 - _z0));

        public bool IsNear(FreeEdge other, double within) =>
            _x0 <= other._x1 + within && other._x0 <= _x1 + within
            && _y0 <= other._y1 + within && other._y0 <= _y1 + within
            && _z0 <= other._z1 + within && other._z0 <= _z1 + within;

        // Whether this edge passes within the distance of the point, run the other way by its face: from the nearest of its
        // points that is, to the foot of the perpendicular (or its end); or only until it is within, where the foot isn't wanted
        public bool Meets(in Point3D p, in Vector3D way, double within, bool foot, out Point3D q)
        {
            q = p;
            if (p.X < _x0 - within || p.X > _x1 + within || p.Y < _y0 - within || p.Y > _y1 + within || p.Z < _z0 - within || p.Z > _z1 + within)
            {
                return false;
            }

            if (!foot && Runs(p, way, within))
            {
                return true;
            }

            int nearest = -1;
            double best = double.MaxValue;
            for (int k = 0; k < Points.Length; k++)
            {
                double d = Points[k].DistanceSquaredTo(p);
                if (d < best && Ways[k].Dot(way) < 0)
                {
                    (nearest, best) = (k, d);
                }
            }

            // The curve comes no nearer than its nearest point by more than the points are apart
            if (nearest < 0 || best > (within + _apart) * (within + _apart))
            {
                return false;
            }

            double reached = Math.Sqrt(best);
            q = Points[nearest];
            if (reached <= within && !foot)
            {
                return true;
            }

            double t = _at[nearest];
            At(t, out q, out Vector3D along);
            for (int step = 0; step < 20; step++)
            {
                double speed = along.Dot(along);
                double next = speed > 0 ? Math.Clamp(t + (p - q).Dot(along) / speed, _first, _last) : t;
                if (Math.Abs(next - t) <= 1e-14 * Math.Max(Math.Abs(_first), Math.Abs(_last)))
                {
                    break;
                }

                t = next;
                At(t, out q, out along);
                reached = q.DistanceTo(p);
                if (reached <= within && !foot)
                {
                    break;
                }
            }

            return reached <= within && along.Dot(way) * _way < 0;
        }

        // Whether a line or a circle is within the distance of the point at the foot of the perpendicular, there running the other
        // way: read from its own shape. False says nothing: its ends, and other curves, are left to the search
        private bool Runs(in Point3D p, in Vector3D way, double within)
        {
            Vector3D d = p - _middle;
            if (_line)
            {
                double t = d.Dot(_x) / _x.Dot(_x);
                return t >= 0 && t <= 1 && (d - _x * t).Magnitude <= within && _x.Dot(way) * _way < 0;
            }

            double x = d.Dot(_x), y = d.Dot(_y), flat = Math.Sqrt((x * x) + (y * y));
            if (!(_radius > 0) || !(flat > 0))
            {
                return false;
            }

            Vector3D gap = d - (_x * x + _y * y) * (_radius / flat);
            if (gap.Magnitude > within || ((_y * x) - (_x * y)).Dot(way) * _way >= 0)
            {
                return false;
            }

            double angle = Math.Atan2(y, x), turn = 2 * Math.PI;
            angle += turn * Math.Ceiling((_first - angle) / turn);
            return angle <= _last;
        }

        private void At(double t, out Point3D p, out Vector3D along)
        {
            if (_onFace is not null)
            {
                _onFace.D1(t, out p, out along);
                return;
            }

            _curve!.D1(t, out p, out along);
            if (!_placement.IsIdentity)
            {
                p = p.Transformed(_placement.Transform);
                along = along.Transformed(_placement.Transform);
            }
        }
    }

    /// <summary>
    /// The strips and the opening of the faces of <paramref name="s"/>, taken as <see cref="MassPropertiesBuilder"/> takes them
    /// (forward and reversed faces with a surface, each once where <paramref name="skipShared"/> says), about
    /// <paramref name="about"/>; the strips integrated until the two orders agree to <paramref name="target"/>, shared out
    /// among them.
    /// </summary>
    /// <param name="s">The faces.</param>
    /// <param name="about">The point the faces' volume is taken about.</param>
    /// <param name="target">How far all the strips together may be out.</param>
    /// <param name="skipShared">A face met again with the same orientation is counted once.</param>
    /// <param name="useTriangulation">A face measured on its mesh is bounded by it, and left out.</param>
    /// <param name="moments">The centre and moments are wanted too.</param>
    /// <param name="forArea">The area is wanted, and judged against the target, rather than the volume.</param>
    public static EdgeStrips Of(in Shape s, in Point3D about, double target, bool skipShared, bool useTriangulation, bool moments,
                                bool forArea = false)
    {
        var strips = new EdgeStrips(about, moments, forArea);
        double confusion = Grown;
        var uses = new Dictionary<Shape, (int Count, Edge Edge)>(ShapeHasher.Instance);
        var faced = new Dictionary<Shape, int>(ShapeHasher.Instance);
        var joined = new List<Use>();
        var screened = new List<Use>();
        var fwdFMap = new HashSet<Shape>(ShapeHasher.Instance);
        var rvsFMap = new HashSet<Shape>(ShapeHasher.Instance);
        for (var faces = new Explorer(s, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face f = ShapeCasts.Face(faces.Current());
            bool isFwd = f.Orientation == Forward, isRvs = f.Orientation == Reversed;
            if (!isFwd && !isRvs)
            {
                continue;
            }

            if (skipShared && ((isFwd && !fwdFMap.Add(f)) || (isRvs && !rvsFMap.Add(f))))
            {
                continue;
            }

            if (Tool.Surface(f, out _) is null
                || (useTriangulation && Tool.Triangulation(f, out _) is { NodeCount: > 0, TriangleCount: > 0 }))
            {
                continue;
            }

            Face forward = ShapeCasts.Face(f.Oriented(Forward));
            Surface surface = Tool.Surface(forward, out Placement surfacePlacement)!;
            for (var edges = new Explorer(forward, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Edge e = ShapeCasts.Edge(edges.Current());
                bool reversed = e.Orientation == Reversed;
                if (!reversed && e.Orientation != Forward)
                {
                    continue;
                }

                Exploration.Vertices(e, out Vertex v1, out Vertex v2);
                strips.Extend(v1);
                strips.Extend(v2);
                if (Tool.Degenerated(e))
                {
                    continue;
                }

                // Counted as the face uses it in the shell: forward +1, reversed -1, a reversed face's uses turned round
                int way = reversed == isRvs ? 1 : -1;
                uses[e] = uses.TryGetValue(e, out var counted) ? (counted.Count + way, counted.Edge) : (way, ShapeCasts.Edge(e.Oriented(Forward)));
                faced[e] = faced.GetValueOrDefault(e) + 1;
                (Tool.Tolerance(e) > confusion ? joined : screened).Add(new Use(f, forward, surface, surfacePlacement, e, reversed));
            }
        }

        // Only an edge two faces (or a seam's two sides) use is joined: a strip closes one face's boundary to another's, and
        // an edge only one face uses has nothing to close to, so its face's area is its own (a lone face's is as before)
        joined.RemoveAll(use => faced[use.Edge] < 2);
        screened.RemoveAll(use => faced[use.Edge] < 2);

        // In a shape under 1 across an edge within the model's precision is joined too where its gap could matter: at a scale
        // of 1e-3 a gap of 1e-7 is 1e-4 of the part, and a common of two cylinders there moved 3.6e-5 with the point. Its gap is
        // read at three points, and it is joined where the gap times its length times the furthest the point is from the faces
        // could pass its share of the target; an exact edge (a primitive's, its curves one) is left out at that
        // cost. From 1 across, such an edge is taken as exact, as the rest of Kerf takes it (and as the gaps at its vertices
        // are, GapClosures.SmallestGap)
        if (screened.Count > 0 && strips.Extent < 1.0)
        {
            double share = target / screened.Count, furthest = strips.Furthest();
            foreach (var use in screened)
            {
                if (strips.Bound(use, furthest) > share)
                {
                    joined.Add(use);
                }
            }
        }

        double each = joined.Count == 0 ? 0.0 : target / joined.Count;
        foreach (Use use in joined)
        {
            strips.Join(use, each);
        }

        strips.Joined = joined.Count;
        foreach ((int count, Edge edge) in uses.Values)
        {
            if (count != 0)
            {
                strips.FreeEdges++;
                strips._free.Add((edge, count));
                strips.AddOpening(edge, count);
            }
        }

        return strips;
    }

    /// <summary>
    /// Whether the faces of <paramref name="s"/>, whose volume measured <paramref name="faces"/>, could need closing at all
    /// (decision 3407): read from its TShapes alone, without a hash, as a part with none of these costs a
    /// fraction of its faces' measure. True where an edge of a face has grown past the model's precision (it may need a
    /// strip); where the shape may be under 1 across, so an edge within the precision is screened: its figure under 1 and its
    /// vertices' box, as the full pass reads it, under 1 across; where a face lies outside a shell marked closed, or a shell
    /// isn't marked so, beside a solid or a shell (its faces may not close: decision 3409).
    /// False otherwise: no edge is joined, none screened, and no edge is free, taking a shell marked closed
    /// as closed, as OCCT's builders mark it and its classifiers and Booleans take it. The gate trusts that flag: a shell
    /// marked closed that lacks a face, or holds one turned over (a BREP file carries the flag as written; Tool.IsClosed
    /// doesn't look at the faces' orientation), is measured as before, its free edges not found (review 1's S1, its own
    /// lane). A figure of 1 or more is taken as 1 across, as the solid it measures is (a ball of volume 1 is 1.24 across),
    /// though the box of its vertices may be smaller (a torus has one): there an edge within the precision is taken as
    /// exact, as from 1 across.
    /// </summary>
    public static bool MayNeedClosing(in Shape s, double faces, bool useTriangulation = false)
    {
        if (double.IsNaN(faces) || s.IsDefault)
        {
            return true;
        }

        // Its vertices' box is read only where the figure leaves its size open
        bool small = !(Math.Abs(faces) >= 1.0);
        var reach = new Reach(forArea: false, measure: small, useTriangulation, Turns(s.Placement));
        if (!IsPlain(s.Orientation) || reach.Needs(s.TShape()!, Placement.Identity, inShell: false) || (reach.LooseFace && reach.Part))
        {
            return true;
        }

        return small && !reach.AtLeastOneAcross(s.Placement);
    }

    /// <summary>
    /// Whether the strips could add to the area of the faces of <paramref name="s"/> at all (decision 3408): read
    /// from its TShapes alone, as <see cref="MayNeedClosing"/> is. False only where no edge of a face has grown past the model's
    /// precision and the faces' vertices' box is 1 or more across (no edge is joined, none screened); or, for a lone face, where
    /// none of its edges is used twice by it (a seam's two sides; only such an edge is joined in a lone face).
    /// </summary>
    public static bool MayNeedAreaClosing(in Shape s, bool useTriangulation = false)
    {
        if (s.IsDefault || !IsPlain(s.Orientation))
        {
            return true;
        }

        var reach = new Reach(forArea: true, measure: true, useTriangulation, Turns(s.Placement));
        if (s.TShape()!.ShapeType() == ShapeKind.Face)
        {
            return reach.SeamMayNeed(s);
        }

        return reach.Needs(s.TShape()!, Placement.Identity, inShell: false) || !reach.AtLeastOneAcross(s.Placement);
    }

    // How much larger than 1 the box read in the shape's TShape frame must be to be surely 1 across at its placement: 1
    // where the placement only moves it, √3 where it turns it (decision 3407)
    private static double Turns(in Placement placement) =>
        placement.IsIdentity || placement.Transform.Form is TransformForm.Identity or TransformForm.Translation ? 1.0 : Math.Sqrt(3.0);

    // An orientation the full pass takes (forward or reversed), whose vertices it reads
    private static bool IsPlain(Orientation o) => o == Forward || o == Reversed;

    // What the gates read, TShape by TShape, each solid and shell once: true at the first thing that needs the full pass; and,
    // where asked, the box of the vertices the full pass reads (those of the forward or reversed edges of the forward or
    // reversed faces with a surface), or of some of them, in the frame of the shape's TShape: never larger than the full
    // pass's box, so where it is 1 across, so is that
    private sealed class Reach(bool forArea, bool measure, bool useTriangulation, double turns)
    {
        private static readonly double Confusion = Grown;
        private HashSet<TShape>? _seen;
        private double _minX = double.MaxValue, _minY = double.MaxValue, _minZ = double.MaxValue;
        private double _maxX = double.MinValue, _maxY = double.MinValue, _maxZ = double.MinValue, _far;
        private bool _placed;

        // Twice the size needed, squared: once the box read is past it, it is surely 1 across whatever the rounding, and
        // no more vertices are read (they could only widen it)
        private readonly double _enough = 4.0 * turns * turns;
        private bool _across;

        // A face outside a shell, and a solid or shell, seen
        public bool LooseFace, Part;

        public bool Needs(TShape t, in Placement at, bool inShell)
        {
            var children = WorkingOverlay.View(t)._shapes;
            switch (t.ShapeType())
            {
                case ShapeKind.Compound:
                    for (int i = 0; i < children.Extent(); i++)
                    {
                        Shape child = children.ItemAt(i);
                        if (IsPlain(child.Orientation) && Needs(child.TShape()!, Below(at, child), inShell: false))
                        {
                            return true;
                        }
                    }

                    return false;
                case ShapeKind.CompositeSolid:
                case ShapeKind.Solid:
                case ShapeKind.Shell:
                    Part = true;
                    if (!(_seen ??= new HashSet<TShape>(ReferenceEqualityComparer.Instance)).Add(t))
                    {
                        return false;
                    }

                    // A shell not marked closed may have free edges: the full pass counts them (the area has none to count)
                    if (!forArea && t.ShapeType() == ShapeKind.Shell && !t.Closed())
                    {
                        return true;
                    }

                    for (int i = 0; i < children.Extent(); i++)
                    {
                        Shape child = children.ItemAt(i);
                        if (IsPlain(child.Orientation) && Needs(child.TShape()!, Below(at, child), inShell: t.ShapeType() == ShapeKind.Shell))
                        {
                            return true;
                        }
                    }

                    return false;
                case ShapeKind.Face:
                    LooseFace |= !inShell;
                    // A face the full pass leaves out (no surface, or measured on its mesh) adds no vertex to its box. A face
                    // that isn't a BRep face (only TFace.EmptyCopy makes one) has no surface to read: it adds none either, and
                    // its edges are still read for growth
                    bool counted = measure && !_across && t is BrepTFace bf && bf.Surface() is not null
                        && !(useTriangulation && bf.Triangulation() is { NodeCount: > 0, TriangleCount: > 0 });
                    for (int i = 0; i < children.Extent(); i++)
                    {
                        Shape child = children.ItemAt(i);
                        TShape tChild = child.TShape()!;
                        if (tChild.ShapeType() != ShapeKind.Wire)
                        {
                            if (tChild is BrepTEdge loose)
                            {
                                if (loose.Tolerance() > Confusion)
                                {
                                    return true;
                                }

                                if (counted && IsPlain(child.Orientation))
                                {
                                    AddVertices(tChild, Below(at, child));
                                }
                            }

                            continue;
                        }

                        bool plainWire = IsPlain(child.Orientation);
                        Placement wireAt = counted && plainWire ? Below(at, child) : at;
                        var edges = WorkingOverlay.View(tChild)._shapes;
                        for (int j = 0; j < edges.Extent(); j++)
                        {
                            Shape edge = edges.ItemAt(j);
                            if (edge.TShape() is not BrepTEdge tEdge)
                            {
                                continue;
                            }

                            if (tEdge.Tolerance() > Confusion)
                            {
                                return true;
                            }

                            if (counted && plainWire && !_across && IsPlain(edge.Orientation))
                            {
                                AddVertices(tEdge, Below(wireAt, edge));
                            }
                        }
                    }

                    return false;
                default:
                    return false;
            }
        }

        // A lone face (the area's gate): only an edge it uses twice is joined, where it grew, or where the face is under 1
        // across. Any grown edge used twice, or any edge used twice in a face under 1 across, needs the full pass. The edges
        // met are kept in a set by reference, so the read is linear in the face's edges (review 2, S1: a list was quadratic)
        public bool SeamMayNeed(in Shape face)
        {
            var met = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
            bool anyTwice = false;
            for (var all = new Explorer(face, ShapeKind.Edge); all.More(); all.Next())
            {
                TShape t = all.Current().TShape()!;
                if (met.Add(t))
                {
                    continue;
                }

                // Met before: the same TShape, so grown or not as it was then
                if (t is BrepTEdge e && e.Tolerance() > Confusion)
                {
                    return true;
                }

                anyTwice = true;
            }

            return anyTwice;
        }

        // The child's placement in the TShape's frame
        private static Placement Below(in Placement at, in Shape child) =>
            child.Placement.IsIdentity ? at : at.IsIdentity ? child.Placement : at * child.Placement;

        // The edge's first vertex (forward), as the full pass reads it: its last is the first of another edge in most
        // wires, and a vertex left unread only leaves the box smaller, never larger than the full pass's
        private void AddVertices(TShape edge, in Placement at)
        {
            var vertices = WorkingOverlay.View(edge)._shapes;
            for (int k = 0; k < vertices.Extent(); k++)
            {
                Shape v = vertices.ItemAt(k);
                if (v.Orientation != Forward || v.TShape() is not BrepTVertex tv)
                {
                    continue;
                }

                Point3D p = tv.Drawn();
                Placement where = Below(at, v) * tv.Location();
                if (!where.IsIdentity)
                {
                    p = p.Transformed(where.Transform);
                    _placed = true;
                }

                _minX = Math.Min(_minX, p.X);
                _minY = Math.Min(_minY, p.Y);
                _minZ = Math.Min(_minZ, p.Z);
                _maxX = Math.Max(_maxX, p.X);
                _maxY = Math.Max(_maxY, p.Y);
                _maxZ = Math.Max(_maxZ, p.Z);
                _far = Math.Max(_far, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
                double dx = _maxX - _minX, dy = _maxY - _minY, dz = _maxZ - _minZ;
                _across = dx * dx + dy * dy + dz * dz >= _enough && _far < 1e9;
                return;
            }
        }

        // Whether the full pass's vertices' box, the shape at the placement, is surely 1 or more across: as the box read (the
        // same arithmetic where nothing is placed); under a translation, up to its rounding; under a turn, a box's diagonal
        // is at least the points' widest distance, which the turn keeps, and that at least the diagonal read over √3
        public bool AtLeastOneAcross(in Placement placement)
        {
            if (_minX > _maxX)
            {
                return false;
            }

            double diagonal = Math.Sqrt((_maxX - _minX) * (_maxX - _minX) + (_maxY - _minY) * (_maxY - _minY) + (_maxZ - _minZ) * (_maxZ - _minZ));
            if (placement.IsIdentity && !_placed)
            {
                return diagonal >= 1.0;
            }

            Point3D origin = new Point3D(0, 0, 0).Transformed(placement.Transform);
            double far = _far + Math.Abs(origin.X) + Math.Abs(origin.Y) + Math.Abs(origin.Z);
            double needed = turns * (1 + 1e-12) + 1e-12 * far;
            return diagonal >= needed;
        }
    }

    /// <summary>
    /// Adds the strips' volume (and centre and moments, where they were wanted) to <paramref name="props"/>, a system of the
    /// faces' volume, about any point, and their doubt.
    /// </summary>
    public void AddVolumeTo(Properties props)
    {
        if (_moments)
        {
            props.AddAbout(_about, _mass, _first, _sxx, _syy, _szz, _sxy, _sxz, _syz);
        }
        else
        {
            props.AddMass(_mass);
        }

        props.Doubt += Doubt;
    }

    /// <summary>Adds the strips' area (and its centre and moments, where wanted) to <paramref name="props"/>, a system of the faces' area.</summary>
    public void AddAreaTo(Properties props)
    {
        if (_moments)
        {
            props.AddAbout(_about, _area, _areaFirst, _axx, _ayy, _azz, _axy, _axz, _ayz);
        }
        else
        {
            props.AddMass(_area);
        }
    }

    private void Extend(in Vertex v)
    {
        if (v.IsDefault)
        {
            return;
        }

        Point3D p = Tool.Pnt(v);
        _minX = Math.Min(_minX, p.X);
        _minY = Math.Min(_minY, p.Y);
        _minZ = Math.Min(_minZ, p.Z);
        _maxX = Math.Max(_maxX, p.X);
        _maxY = Math.Max(_maxY, p.Y);
        _maxZ = Math.Max(_maxZ, p.Z);
    }

    // The furthest corner of the vertices' box from the point
    private double Furthest()
    {
        if (_minX > _maxX)
        {
            return 0.0;
        }

        double furthest = 0.0;
        for (int i = 0; i < 8; i++)
        {
            var corner = new Point3D((i & 1) == 0 ? _minX : _maxX, (i & 2) == 0 ? _minY : _maxY, (i & 4) == 0 ? _minZ : _maxZ);
            furthest = Math.Max(furthest, corner.DistanceTo(_about));
        }

        return furthest;
    }

    // How large a strip along an edge within the model's precision could be, read at the low order's points: its largest gap
    // times its length, times how far the point is (its area: without); infinite where it can't be read
    private double Bound(in Use use, double furthest)
    {
        Curve2D? onFace = Tool.CurveOnSurface(use.Edge, use.Forward, out double t0, out double t1);
        Curve3D? curve = Tool.Curve(use.Edge, out Placement curvePlacement, out double c0, out double c1);
        if (onFace is null || curve is null || !(t1 > t0) || !(c1 > c0))
        {
            return 0.0;
        }

        var span = new Span(use.Surface, use.Placement, onFace, curve, curvePlacement, t0, t1, c0, c1);
        double half = 0.5 * (t1 - t0), mid = 0.5 * (t1 + t0), gap = 0.0, length = 0.0;
        for (int g = 0; g < ScreenRule.X.Length; g++)
        {
            span.At(mid + half * ScreenRule.X[g], out Point3D a, out Vector3D da, out Point3D b, out _, out _);
            gap = Math.Max(gap, a.DistanceTo(b));
            length += half * ScreenRule.W[g] * da.Magnitude;
        }

        double bound = gap * length * (_forArea ? 1.0 : furthest);
        return double.IsFinite(bound) ? bound : double.PositiveInfinity;
    }

    // One strip: the face's boundary along the edge to the edge's 3D curve, and its ends to the vertices
    private void Join(in Use use, double target)
    {
        Edge edge = use.Edge;
        Curve2D? onFace = Tool.CurveOnSurface(edge, use.Forward, out double t0, out double t1);
        Curve3D? curve = Tool.Curve(edge, out Placement curvePlacement, out double c0, out double c1);
        if (onFace is null || curve is null || !(t1 > t0) || !(c1 > c0))
        {
            return;
        }

        var span = new Span(use.Surface, use.Placement, onFace, curve, curvePlacement, t0, t1, c0, c1);
        // In the forward face's frame, along the edge's own way: the volume turns with the face and the edge's way in it, the
        // area only with the way
        double way = use.Reversed ? -1.0 : 1.0, sign = way * (use.Face.Orientation == Reversed ? -1.0 : 1.0);

        // The whole edge by both orders first: a strip across a tolerance is smooth enough along most edges that they agree
        // to a tenth of its share at once (a section edge's B-splines have scores of spans); otherwise span by span
        var sum = new Sums();
        Sums low = Rule(span, t0, t1, LowRule), high = Rule(span, t0, t1, HighRule);
        double whole = _forArea ? Math.Abs(high.Area - low.Area) : Math.Abs(high.Mass - low.Mass);
        if (whole <= 0.1 * target)
        {
            sum.Add(high);
            sum.Doubt += whole;
        }
        else
        {
            // The breaks of the two curves, the 3D curve's mapped to the face's curve's parameter
            double[] own = IntegrationSpans.OfCurve(curve, c0, c1);
            for (int i = 0; i < own.Length; i++)
            {
                own[i] = t0 + (own[i] - c0) / (c1 - c0) * (t1 - t0);
            }

            double[] breaks = IntegrationSpans.Merge(IntegrationSpans.OfCurve(onFace, t0, t1), own);
            for (int i = 0; i + 1 < breaks.Length; i++)
            {
                double lo = breaks[i], hi = breaks[i + 1];
                if (hi > lo)
                {
                    Integrate(span, lo, hi, target * (hi - lo) / (t1 - t0), 0, ref sum);
                }
            }
        }

        // The ends, from where the boundary and the curve start and end to the vertex there: along the edge's own way,
        // (vertex, curve, boundary) at its start and (vertex, boundary, curve) at its end
        Exploration.Vertices(edge, out Vertex first, out Vertex last);
        if (!first.IsDefault && !last.IsDefault)
        {
            span.At(t0, out Point3D a0, out _, out Point3D b0, out _, out _);
            span.At(t1, out Point3D a1, out _, out Point3D b1, out _, out _);
            Tetrahedron(Tool.Pnt(first), b0, a0, ref sum);
            Tetrahedron(Tool.Pnt(last), a1, b1, ref sum);
        }

        Doubt += sum.Doubt;
        Parts += Math.Abs(_forArea ? sum.Area : sum.Mass);
        _mass += sign * sum.Mass;
        _area += way * sum.Area;
        if (_moments)
        {
            _first = _first + new Xyz(sum.Fx, sum.Fy, sum.Fz) * sign;
            _sxx += sign * sum.Sxx;
            _syy += sign * sum.Syy;
            _szz += sign * sum.Szz;
            _sxy += sign * sum.Sxy;
            _sxz += sign * sum.Sxz;
            _syz += sign * sum.Syz;
            _areaFirst = _areaFirst + new Xyz(sum.AFx, sum.AFy, sum.AFz) * way;
            _axx += way * sum.Axx;
            _ayy += way * sum.Ayy;
            _azz += way * sum.Azz;
            _axy += way * sum.Axy;
            _axz += way * sum.Axz;
            _ayz += way * sum.Ayz;
        }
    }

    // The span [lo, hi] by both orders, halved where they disagree past the target
    private void Integrate(Span span, double lo, double hi, double target, int depth, ref Sums sum)
    {
        Sums low = Rule(span, lo, hi, LowRule), high = Rule(span, lo, hi, HighRule);
        double differs = _forArea ? Math.Abs(high.Area - low.Area) : Math.Abs(high.Mass - low.Mass);
        if (differs > target && depth < MaxDepth)
        {
            double mid = 0.5 * (lo + hi);
            Integrate(span, lo, mid, 0.5 * target, depth + 1, ref sum);
            Integrate(span, mid, hi, 0.5 * target, depth + 1, ref sum);
            return;
        }

        sum.Add(high);
        sum.Doubt += differs;
    }

    private Sums Rule(Span span, double lo, double hi, (double[] X, double[] W) rule)
    {
        var sum = new Sums();
        double half = 0.5 * (hi - lo), mid = 0.5 * (hi + lo);
        for (int g = 0; g < rule.X.Length; g++)
        {
            double t = mid + half * rule.X[g], w = half * rule.W[g];
            span.At(t, out Point3D a, out Vector3D da, out Point3D b, out Vector3D db, out Vector3D normal);
            Vector3D r = a - _about, d = b - a, dd = db - da;
            // The strip r + s d, s from 0 (the face's boundary) to 1 (the edge's curve): the cone from the point over it has
            // (r + s d) · (d × (r' + s d')) = w0 + s w1, times λ² dλ, to its volume element
            double w0 = r.Dot(d.Cross(da)), w1 = r.Dot(d.Cross(dd));
            sum.Mass += w * (w0 + 0.5 * w1) / 3.0;
            // Across the boundary on the face's surface, outwards: r' × n
            double across = w * d.Dot(da.Cross(normal));
            sum.Area += across;
            if (!_moments)
            {
                continue;
            }

            // λ³ dλ for the first moments, λ⁴ dλ for the second, and across s as above
            double m0 = (w0 + 0.5 * w1) / 4.0, m1 = (0.5 * w0 + w1 / 3.0) / 4.0;
            sum.Fx += w * (r.X * m0 + d.X * m1);
            sum.Fy += w * (r.Y * m0 + d.Y * m1);
            sum.Fz += w * (r.Z * m0 + d.Z * m1);
            double q0 = (w0 + 0.5 * w1) / 5.0, q1 = (0.5 * w0 + w1 / 3.0) / 5.0, q2 = (w0 / 3.0 + 0.25 * w1) / 5.0;
            sum.Sxx += w * (r.X * r.X * q0 + 2 * r.X * d.X * q1 + d.X * d.X * q2);
            sum.Syy += w * (r.Y * r.Y * q0 + 2 * r.Y * d.Y * q1 + d.Y * d.Y * q2);
            sum.Szz += w * (r.Z * r.Z * q0 + 2 * r.Z * d.Z * q1 + d.Z * d.Z * q2);
            sum.Sxy += w * (r.X * r.Y * q0 + (r.X * d.Y + d.X * r.Y) * q1 + d.X * d.Y * q2);
            sum.Sxz += w * (r.X * r.Z * q0 + (r.X * d.Z + d.X * r.Z) * q1 + d.X * d.Z * q2);
            sum.Syz += w * (r.Y * r.Z * q0 + (r.Y * d.Z + d.Y * r.Z) * q1 + d.Y * d.Z * q2);
            // The area's at the strip's middle: it is as wide as the tolerance, which is as near as the area is known
            double ox = r.X + 0.5 * d.X, oy = r.Y + 0.5 * d.Y, oz = r.Z + 0.5 * d.Z;
            sum.AFx += across * ox;
            sum.AFy += across * oy;
            sum.AFz += across * oz;
            sum.Axx += across * ox * ox;
            sum.Ayy += across * oy * oy;
            sum.Azz += across * oz * oz;
            sum.Axy += across * ox * oy;
            sum.Axz += across * ox * oz;
            sum.Ayz += across * oy * oz;
        }

        return sum;
    }

    // The cone from the point over the triangle (v, x, y): a tetrahedron
    private void Tetrahedron(in Point3D v, in Point3D x, in Point3D y, ref Sums sum)
    {
        Vector3D r1 = v - _about, r2 = x - _about, r3 = y - _about;
        double mass = r1.Dot(r2.Cross(r3)) / 6.0;
        sum.Mass += mass;
        if (!_moments)
        {
            return;
        }

        double sx = r1.X + r2.X + r3.X, sy = r1.Y + r2.Y + r3.Y, sz = r1.Z + r2.Z + r3.Z;
        sum.Fx += mass * sx / 4.0;
        sum.Fy += mass * sy / 4.0;
        sum.Fz += mass * sz / 4.0;
        double k = mass / 20.0;
        sum.Sxx += k * (r1.X * r1.X + r2.X * r2.X + r3.X * r3.X + sx * sx);
        sum.Syy += k * (r1.Y * r1.Y + r2.Y * r2.Y + r3.Y * r3.Y + sy * sy);
        sum.Szz += k * (r1.Z * r1.Z + r2.Z * r2.Z + r3.Z * r3.Z + sz * sz);
        sum.Sxy += k * (r1.X * r1.Y + r2.X * r2.Y + r3.X * r3.Y + sx * sy);
        sum.Sxz += k * (r1.X * r1.Z + r2.X * r2.Z + r3.X * r3.Z + sx * sz);
        sum.Syz += k * (r1.Y * r1.Z + r2.Y * r2.Z + r3.Y * r3.Z + sy * sz);
    }

    // Half the integral of r × dr along a free edge, as many times as it's used more one way than the other
    private void AddOpening(in Edge edge, int count)
    {
        Curve3D? curve = Tool.Curve(edge, out Placement placement, out double c0, out double c1);
        if (curve is null || !(c1 > c0))
        {
            return;
        }

        double[] breaks = IntegrationSpans.OfCurve(curve, c0, c1);
        double x = 0, y = 0, z = 0;
        for (int i = 0; i + 1 < breaks.Length; i++)
        {
            double half = 0.5 * (breaks[i + 1] - breaks[i]), mid = 0.5 * (breaks[i + 1] + breaks[i]);
            for (int g = 0; g < HighRule.X.Length; g++)
            {
                curve.D1(mid + half * HighRule.X[g], out Point3D p, out Vector3D dp);
                if (!placement.IsIdentity)
                {
                    p = p.Transformed(placement.Transform);
                    dp = dp.Transformed(placement.Transform);
                }

                Vector3D c = (p - _about).Cross(dp);
                double w = half * HighRule.W[g];
                x += w * c.X;
                y += w * c.Y;
                z += w * c.Z;
            }
        }

        _opening = _opening + new Xyz(x, y, z) * (0.5 * count);
    }

    private static (double[] X, double[] W) Rule(int order)
    {
        var points = new math_Vector(1, order);
        var weights = new math_Vector(1, order);
        NumericTables.GaussPoints(order, points);
        NumericTables.GaussWeights(order, weights);
        double[] x = new double[order], w = new double[order];
        for (int i = 0; i < order; i++)
        {
            x[i] = points[i + 1];
            w[i] = weights[i + 1];
        }

        return (x, w);
    }

    // An edge as a face uses it: the face, forward, its surface, and the edge as the forward face holds it
    private readonly record struct Use(Face Face, Face Forward, Surface Surface, Placement Placement, Edge Edge, bool Reversed);

    // A face's boundary along an edge and the edge's 3D curve, at a parameter of the edge's curve on the face
    private sealed class Span(Surface surface, Placement surfacePlacement, Curve2D onFace, Curve3D curve, Placement curvePlacement,
                              double t0, double t1, double c0, double c1)
    {
        private readonly double _scale = (c1 - c0) / (t1 - t0);

        // Under a mirror the surface's own normal, carried as a vector, points the other way from the placed surface's
        // (T su × T sv = -T (su × sv)), where the face's boundary runs round its material: turned back, so the strips' area
        // is taken away from the faces' where they overlap, as unmirrored (decision 3408)
        private readonly bool _mirrored = !surfacePlacement.IsIdentity && surfacePlacement.Transform.IsNegative;

        public void At(double t, out Point3D a, out Vector3D da, out Point3D b, out Vector3D db, out Vector3D normal)
        {
            onFace.D1(t, out Point2D uv, out Vector2D duv);
            surface.D1(uv.X, uv.Y, out a, out Vector3D su, out Vector3D sv);
            da = su * duv.X + sv * duv.Y;
            Vector3D n = su.Cross(sv);
            double length = n.Magnitude;
            normal = length > 0 ? n / length : n;
            if (!surfacePlacement.IsIdentity)
            {
                a = a.Transformed(surfacePlacement.Transform);
                da = da.Transformed(surfacePlacement.Transform);
                normal = normal.Transformed(surfacePlacement.Transform);
                if (_mirrored)
                {
                    normal = -normal;
                }
            }

            curve.D1(c0 + (t - t0) * _scale, out b, out db);
            db *= _scale;
            if (!curvePlacement.IsIdentity)
            {
                b = b.Transformed(curvePlacement.Transform);
                db = db.Transformed(curvePlacement.Transform);
            }
        }
    }

    private struct Sums
    {
        public double Mass, Area, Doubt;
        public double Fx, Fy, Fz, Sxx, Syy, Szz, Sxy, Sxz, Syz;
        public double AFx, AFy, AFz, Axx, Ayy, Azz, Axy, Axz, Ayz;

        public void Add(in Sums other)
        {
            Mass += other.Mass;
            Area += other.Area;
            Doubt += other.Doubt;
            Fx += other.Fx;
            Fy += other.Fy;
            Fz += other.Fz;
            Sxx += other.Sxx;
            Syy += other.Syy;
            Szz += other.Szz;
            Sxy += other.Sxy;
            Sxz += other.Sxz;
            Syz += other.Syz;
            AFx += other.AFx;
            AFy += other.AFy;
            AFz += other.AFz;
            Axx += other.Axx;
            Ayy += other.Ayy;
            Azz += other.Azz;
            Axy += other.Axy;
            Axz += other.Axz;
            Ayz += other.Ayz;
        }
    }
}

/// <summary>
/// The closure of a shape's faces across their edges' tolerances, gathered set by set as <see cref="MassPropertiesBuilder"/>
/// takes them (decision 3407): how close the strips are integrated, whether their moments are wanted, and what
/// was found.
/// </summary>
internal sealed class EdgeClosure(double target, bool moments)
{
    // The sets with free edges
    private readonly List<EdgeStrips> _open = [];

    /// <summary>How far all the strips of a set together may be out.</summary>
    public double Target { get; } = target;

    /// <summary>Whether the centre and moments are wanted, besides the volume.</summary>
    public bool Moments { get; } = moments;

    /// <summary>The sum of the sets' <see cref="EdgeStrips.OpeningSpread"/>.</summary>
    public double Spread { get; private set; }

    /// <summary>The free edges found.</summary>
    public int FreeEdges { get; private set; }

    /// <summary>The sum of the sets' <see cref="EdgeStrips.HoleSpread"/>.</summary>
    public double HoleSpread(double allowed, double figure)
    {
        double sum = 0.0;
        foreach (EdgeStrips open in _open)
        {
            sum += open.HoleSpread(allowed, figure);
        }

        return sum;
    }

    /// <summary>The edge uses joined by a strip.</summary>
    public int Joined { get; private set; }

    /// <summary>The strips' doubt.</summary>
    public double Doubt { get; private set; }

    /// <summary>The strips' figures' sizes, added.</summary>
    public double Parts { get; private set; }

    /// <summary>The largest diagonal of a set's vertices' box.</summary>
    public double Extent { get; private set; }

    /// <summary>Adds a set's strips to <paramref name="into"/> and what was found to this.</summary>
    public void Add(EdgeStrips strips, Properties into)
    {
        strips.AddVolumeTo(into);
        Spread += strips.OpeningSpread;
        FreeEdges += strips.FreeEdges;
        if (strips.FreeEdges > 0)
        {
            _open.Add(strips);
        }

        Joined += strips.Joined;
        Doubt += strips.Doubt;
        Parts += strips.Parts;
        Extent = Math.Max(Extent, strips.Extent);
    }
}
