// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Features;

/// <summary>
/// Whether two faces cross anywhere but on the lines known, from their surfaces alone (decision 189504): the crossing itself is made from
/// meshes of the faces, and can miss a loop whole.
/// </summary>
/// <remarks>
/// <para>
/// Both faces are cells, broken at their surfaces' knots. Two cells are clear of each other where their boxes are, where along either's
/// normal they are further apart than they bend, or where the gap from one to the other, measured square to it, keeps its sign. A closed
/// loop of crossing goes round a place on each face at which the two normals are parallel; so two cells whose normals can't be parallel
/// hold no loop, nor do two between which the gap grows one way all over; those are looked at point by point, each settled on both surfaces. Any others are divided and asked again, so a loop is
/// followed down to its own size and not to a grid's.
/// </para>
/// <para>
/// How far a cell bends is taken from 25 points of it with a margin, not proved. Cells whose normals may still be parallel at a 2,000th
/// of the smaller face's size touch or all but do: what of a crossing is seen there is asked for, and nothing smaller. The work is counted in points measured.
/// </para>
/// </remarks>
internal sealed class CrossingSearch
{
    private const int Side = 5;
    private const int MostLines = 64;

    private readonly Dictionary<Shape, Net> _nets = new(ShapeComparer.Same);
    private readonly bool _fine;
    private long _left;

    /// <summary>A search with the work it may do, in points measured.</summary>
    /// <param name="work">The points.</param>
    /// <param name="fine">Whether nothing is known of the crossing, so that a place counts as on an outline only right beside it, and a
    /// seam isn't one, as a place on it is inside the face: else no place on a pin thinner than the margin could be told from its seam.</param>
    internal CrossingSearch(long work, bool fine = false) => (_left, _fine) = (work, fine);

    /// <summary>How much of the work allowed is left; less than 0 where it ran out.</summary>
    internal long Left => _left;

    /// <summary>
    /// The first place found where the faces cross, inside both and on neither's outline, that isn't <paramref name="known"/>; or null, which
    /// says there is none only while <see cref="Left"/> isn't less than 0.
    /// </summary>
    /// <param name="one">A face.</param>
    /// <param name="other">Another.</param>
    /// <param name="known">Whether a place is on a crossing known, to within the distance given.</param>
    internal Point3D? Unknown(Face one, Face other, Func<Point3D, double, bool> known)
    {
        Net a = NetOf(one), b = NetOf(other);
        if (a.Root is null || b.Root is null)
        {
            return null;
        }
        double size = Math.Min(a.Size, b.Size), most = size / 16, least = size / 2000;
        double lying = 1e-5 + one.Tolerance + other.Tolerance;
        var pairs = new Stack<(Cell A, Cell B)>();
        pairs.Push((a.Root, b.Root));
        while (pairs.Count > 0)
        {
            if ((_left -= 2) < 0)
            {
                return null;
            }
            (Cell x, Cell y) = pairs.Pop();
            if (!x.Box.Intersects(y.Box))
            {
                continue;
            }
            if (x.IsGroup || y.IsGroup)
            {
                (Cell first, Cell second) = x.IsGroup && (!y.IsGroup || x.Reach >= y.Reach) ? (x, y) : (y, x);
                foreach (Cell kid in first.Kids!)
                {
                    pairs.Push(first == x ? (kid, second) : (second, kid));
                }
                continue;
            }
            if (Apart(x, y))
            {
                continue;
            }
            double turn = Math.Acos(Math.Min(1, Math.Abs(x.Axis.Dot(y.Axis))));
            bool parallel = !(x.Cone < 0.6 && y.Cone < 0.6 && turn > 1.1 * (x.Cone + y.Cone) + 1e-9);
            bool small = Math.Max(x.Reach, y.Reach) <= least;
            if (parallel && !small && x.Cone < 0.6 && y.Cone < 0.6)
            {
                bool arcs = Math.Max(x.Reach, y.Reach) <= most;
                (Gap gap, Point3D? at) = Between(a, x, b, y, lying, arcs, size, known);
                if (gap == Gap.Open && at is null)
                {
                    (gap, at) = Between(b, y, a, x, lying, arcs, size, known);
                }
                if (at is not null)
                {
                    return at;
                }
                if (gap != Gap.Open)
                {
                    continue;
                }
            }
            if (small || (!parallel && Math.Max(x.Reach, y.Reach) <= most))
            {
                if (Look(a, x, b, y, size, known) is { } found)
                {
                    return found;
                }
                continue;
            }
            // The one that is longer the way it turns, or leans on the other
            (double u, double v) = (x.LengthU * (x.TurnU + turn + 1e-3), x.LengthV * (x.TurnV + turn + 1e-3));
            (double s, double t) = (y.LengthU * (y.TurnU + turn + 1e-3), y.LengthV * (y.TurnV + turn + 1e-3));
            double floor = parallel ? least : most;
            bool first1 = x.Reach > floor && (y.Reach <= floor || Math.Max(u, v) >= Math.Max(s, t));
            if (first1)
            {
                bool inU = x.LengthU > floor && (x.LengthV <= floor || u >= v);
                (Cell low, Cell high) = Halves(a, x, inU);
                pairs.Push((low, y));
                pairs.Push((high, y));
            }
            else
            {
                bool inU = y.LengthU > floor && (y.LengthV <= floor || s >= t);
                (Cell low, Cell high) = Halves(b, y, inU);
                pairs.Push((x, low));
                pairs.Push((x, high));
            }
        }
        return null;
    }

    private Net NetOf(Face face) => _nets.TryGetValue(face, out Net? net) ? net : _nets[face] = new Net(face, _fine, ref _left);

    private (Cell, Cell) Halves(Net net, Cell cell, bool inU)
    {
        if ((inU ? cell.HalvesU : cell.HalvesV) is { } made)
        {
            return made;
        }
        _left -= 2 * Side * Side;
        double u = (cell.U0 + cell.U1) / 2, v = (cell.V0 + cell.V1) / 2;
        made = inU ? (new Cell(net.Surface, cell.U0, u, cell.V0, cell.V1), new Cell(net.Surface, u, cell.U1, cell.V0, cell.V1))
            : (new Cell(net.Surface, cell.U0, cell.U1, cell.V0, v), new Cell(net.Surface, cell.U0, cell.U1, v, cell.V1));
        if (inU)
        {
            cell.HalvesU = made;
        }
        else
        {
            cell.HalvesV = made;
        }
        return made;
    }

    // Whether along the normal of one of them all of the one is over all of the other
    private static bool Apart(Cell x, Cell y)
    {
        return (x.Cone < 1.5 && Along(x.Axis)) || (y.Cone < 1.5 && Along(y.Axis));

        bool Along(Vector3D way)
        {
            Point3D origin = x.Points[0];
            (double a0, double a1) = x.Span(way, origin);
            (double b0, double b1) = y.Span(way, origin);
            double off = x.Bend + y.Bend;
            return a0 - b1 > off || b0 - a1 > off;
        }
    }

    private enum Gap
    {
        // It may still close anywhere
        Open,

        // Nothing crosses there: it keeps its sign, or is nothing all over
        Clear,

        // It grows one way all over, so what crosses there is an arc, and every place of it found is known
        Known,
    }

    // The gap from one cell to the other's surface, square to that, by the first one's points; and a crossing found there that isn't known.
    // It tells two faces that all but follow each other apart where their normals don't
    private (Gap Gap, Point3D? At) Between(Net a, Cell x, Net b, Cell y, double lying, bool arcs, double size, Func<Point3D, double, bool> known)
    {
        Span<double> gaps = stackalloc double[Side * Side];
        Span<Point2D> feet = stackalloc Point2D[Side * Side];
        int asked = 0, beyond = 0;
        double low = double.MaxValue, high = double.MinValue;
        for (int i = 0; i < Side * Side; i++)
        {
            gaps[i] = double.NaN;
            if (Foot(b, y, x.Points[i], out feet[i], out bool outside) is { } gap)
            {
                gaps[i] = gap;
                asked++;
                (low, high) = (Math.Min(low, gap), Math.Max(high, gap));
            }
            beyond += outside ? 1 : 0;
        }
        // Points past the other surface's end meet nothing of it
        if (asked < 3 || asked + beyond < Side * Side)
        {
            return (Gap.Open, null);
        }
        if (Math.Max(Math.Abs(low), Math.Abs(high)) <= lying)
        {
            return (Gap.Clear, null);
        }
        double bend = 0, step = 0;
        int bends = 0;
        for (int i = 0; i < Side; i++)
        {
            for (int j = 0; j + 1 < Side; j++)
            {
                (double u0, double u1, double v0, double v1) = (gaps[j * Side + i], gaps[(j + 1) * Side + i], gaps[i * Side + j], gaps[i * Side + j + 1]);
                step = Most(step, u1 - u0);
                step = Most(step, v1 - v0);
                if (j > 0)
                {
                    bend = Most(bend, gaps[(j - 1) * Side + i] - 2 * u0 + u1);
                    bend = Most(bend, gaps[i * Side + j - 1] - 2 * v0 + v1);
                    bends++;
                }
            }
        }
        if (low * high > 0 && (asked == Side * Side || bends > 4) && Math.Min(Math.Abs(low), Math.Abs(high)) > bend + (asked < Side * Side ? 2 * step : 0) + 1e-9)
        {
            return (Gap.Clear, null);
        }
        if (asked < Side * Side || !arcs)
        {
            return (Gap.Open, null);
        }
        // Which way it grows, in each square of points
        double su = 0, sv = 0;
        for (int i = 0; i + 1 < Side; i++)
        {
            for (int j = 0; j + 1 < Side; j++)
            {
                (double u, double v) = Slope(gaps, i, j);
                (su, sv) = (su + u, sv + v);
            }
        }
        double all = Math.Sqrt(su * su + sv * sv);
        for (int i = 0; i + 1 < Side; i++)
        {
            for (int j = 0; j + 1 < Side; j++)
            {
                (double u, double v) = Slope(gaps, i, j);
                double own = Math.Sqrt(u * u + v * v);
                if (!(own > 1e-8) || u * su + v * sv < 0.6 * own * all)
                {
                    return (Gap.Open, null);
                }
            }
        }
        for (int i = 0; i < Side; i++)
        {
            for (int j = 0; j < Side; j++)
            {
                for (int way = 0; way < 2; way++)
                {
                    int k = i * Side + j, l = way == 0 ? k + Side : k + 1;
                    if ((way == 0 ? i : j) + 1 >= Side || gaps[k] > 0 == gaps[l] > 0)
                    {
                        continue;
                    }
                    double part = gaps[k] / (gaps[k] - gaps[l]);
                    Point2D on = way == 0 ? x.At(i + part, j) : x.At(i, j + part);
                    Point3D? found = Ask(a, on, b, feet[k] + (feet[l] - feet[k]) * part, 4 * Math.Max(x.Reach, y.Reach), size, known, out bool settled);
                    if (found is not null || !settled)
                    {
                        return (Gap.Open, found);
                    }
                }
            }
        }
        return (Gap.Known, null);

        static double Most(double most, double next) => double.IsNaN(next) ? most : Math.Max(most, Math.Abs(next));

        static (double U, double V) Slope(ReadOnlySpan<double> gaps, int i, int j)
        {
            (double p, double q, double r, double s) = (gaps[i * Side + j], gaps[(i + 1) * Side + j], gaps[i * Side + j + 1], gaps[(i + 1) * Side + j + 1]);
            return ((q - p + s - r) / 2, (r - p + s - q) / 2);
        }
    }

    // How far a point is off a surface, square to it, at the foot reached from the cell's nearest point; null where none is inside the surface
    private double? Foot(Net net, Cell cell, Point3D p, out Point2D at, out bool outside)
    {
        (at, outside) = (default, false);
        int nearest = 0;
        double least = double.MaxValue;
        for (int i = 0; i < Side * Side; i++)
        {
            double far = (cell.Points[i] - p).MagnitudeSquared;
            if (far < least)
            {
                (nearest, least) = (i, far);
            }
        }
        double u = cell.U0 + (cell.U1 - cell.U0) * (nearest / Side) / (Side - 1), v = cell.V0 + (cell.V1 - cell.V0) * (nearest % Side) / (Side - 1);
        double limit = 4 * cell.Reach + Math.Sqrt(least);
        for (int n = 0; n < 10; n++)
        {
            _left--;
            SurfaceDerivatives d = net.Surface.Derivatives(u, v, 1);
            Vector3D gap = p - d.Point;
            double a = d.DerivativeU.Dot(d.DerivativeU), b = d.DerivativeU.Dot(d.DerivativeV), c = d.DerivativeV.Dot(d.DerivativeV), det = a * c - b * b;
            if (!(det > 1e-16 * a * c))
            {
                return null;
            }
            double f = d.DerivativeU.Dot(gap), g = d.DerivativeV.Dot(gap), du = (f * c - g * b) / det, dv = (g * a - f * b) / det;
            double step = Math.Sqrt(Math.Max(0, du * du * a + 2 * du * dv * b + dv * dv * c));
            if (step > limit)
            {
                return null;
            }
            if (step < 1e-7 * (1e-3 + cell.Reach) || step < 1e-10)
            {
                Vector3D normal = d.DerivativeU.Cross(d.DerivativeV);
                at = new Point2D(u, v);
                return gap.Dot(normal) / normal.Magnitude;
            }
            if (!net.IsStep(du, dv))
            {
                return null;
            }
            u += du;
            v += dv;
            if (!net.Has(u, v))
            {
                outside = true;
                return null;
            }
        }
        return null;
    }

    // Where the cells' own meshes cross, settled on both surfaces, and what of that isn't known
    private Point3D? Look(Net a, Cell x, Net b, Cell y, double size, Func<Point3D, double, bool> known)
    {
        _left -= 50;
        BoundingBox common = x.Box, others = y.Box;
        Span<Point3D> seen = stackalloc Point3D[16];
        int count = 0;
        // How near a place is one already asked: on a pin much longer than it is thick, by the way round it and not its length, else the rest of a small loop
        // would go for its first place
        double cell = size / 64, same = _fine ? Math.Min(cell / 8, Math.Min(Math.Min(x.LengthU, x.LengthV), Math.Min(y.LengthU, y.LengthV)) / 16) : cell / 8;
        for (int turn = 0; turn < 2; turn++)
        {
            (Cell lines, Cell sheet, BoundingBox box) = turn == 0 ? (x, y, others) : (y, x, common);
            for (int i = 0; i < Side; i++)
            {
                for (int j = 0; j < Side; j++)
                {
                    for (int way = 0; way < 3; way++)
                    {
                        (int m, int n) = way switch { 0 => (i + 1, j), 1 => (i, j + 1), _ => (i + 1, j + 1) };
                        if (m >= Side || n >= Side)
                        {
                            continue;
                        }
                        Point3D p = lines.Points[i * Side + j], q = lines.Points[m * Side + n];
                        if (!Meets(box, p, q))
                        {
                            continue;
                        }
                        for (int k = 0; k + 1 < Side; k++)
                        {
                            for (int l = 0; l + 1 < Side; l++)
                            {
                                for (int half = 0; half < 2; half++)
                                {
                                    (int k1, int l1, int k2, int l2) = half == 0 ? (k + 1, l, k + 1, l + 1) : (k + 1, l + 1, k, l + 1);
                                    if (Through(p, q, sheet.Points[k * Side + l], sheet.Points[k1 * Side + l1], sheet.Points[k2 * Side + l2]) is not { } hit)
                                    {
                                        continue;
                                    }
                                    Point3D about = p + (q - p) * hit.Along;
                                    bool again = false;
                                    for (int z = 0; z < count; z++)
                                    {
                                        again |= seen[z].DistanceTo(about) < same;
                                    }
                                    if (again)
                                    {
                                        continue;
                                    }
                                    if (count < seen.Length)
                                    {
                                        seen[count++] = about;
                                    }
                                    Point2D onLines = lines.At(i + (m - i) * hit.Along, j + (n - j) * hit.Along);
                                    Point2D onSheet = sheet.At(k + (k1 - k) * hit.First + (k2 - k) * hit.Second, l + (l1 - l) * hit.First + (l2 - l) * hit.Second);
                                    (Point2D onA, Point2D onB) = turn == 0 ? (onLines, onSheet) : (onSheet, onLines);
                                    if (Ask(a, onA, b, onB, 4 * Math.Max(x.Reach, y.Reach), size, known, out _) is { } found)
                                    {
                                        return found;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        return null;
    }

    // A place near where two surfaces seem to cross, settled on both, if it is inside both faces and isn't known
    private Point3D? Ask(Net a, Point2D onA, Net b, Point2D onB, double reach, double size, Func<Point3D, double, bool> known, out bool settled)
    {
        settled = false;
        if (Settled(a, onA, b, onB, reach) is not { } met)
        {
            return null;
        }
        settled = true;
        if (met.Sine < 2e-3)
        {
            return null;
        }
        // A crossing at a small angle is known that much more roughly along the faces
        double cell = size / 64, within = _fine ? Math.Max(2e-6, 1e-6 / met.Sine) : Math.Min(cell / 2, Math.Max(Math.Max(2e-6, Math.Min(1e-3, cell / 4)), 1e-6 / met.Sine));
        _left -= 20;
        return !known(met.Point, within) && a.IsInside(met.A) && b.IsInside(met.B) && !a.IsOnEdge(met.Point, within) && !b.IsOnEdge(met.Point, within) ? met.Point : null;
    }

    private static bool Meets(BoundingBox box, Point3D p, Point3D q) =>
        Math.Min(p.X, q.X) <= box.Maximum.X && Math.Max(p.X, q.X) >= box.Minimum.X && Math.Min(p.Y, q.Y) <= box.Maximum.Y && Math.Max(p.Y, q.Y) >= box.Minimum.Y
        && Math.Min(p.Z, q.Z) <= box.Maximum.Z && Math.Max(p.Z, q.Z) >= box.Minimum.Z;

    // Where a segment goes through a triangle, a little beyond its sides counted in
    private static (double Along, double First, double Second)? Through(Point3D p, Point3D q, Point3D a, Point3D b, Point3D c)
    {
        const double over = 1e-3;
        Vector3D way = q - p, e = b - a, f = c - a, h = way.Cross(f);
        double det = e.Dot(h);
        if (Math.Abs(det) < 1e-300)
        {
            return null;
        }
        Vector3D s = p - a;
        double first = s.Dot(h) / det;
        if (first < -over || first > 1 + over)
        {
            return null;
        }
        Vector3D w = s.Cross(e);
        double second = way.Dot(w) / det, along = f.Dot(w) / det;
        return second < -over || first + second > 1 + over || along < -over || along > 1 + over ? null : (along, first, second);
    }

    // The nearest place both surfaces go through, by steps that move both; null where they don't come together
    private (Point3D Point, Point2D A, Point2D B, double Sine)? Settled(Net a, Point2D onA, Net b, Point2D onB, double reach)
    {
        Point3D? start = null;
        for (int n = 0; n < 20; n++)
        {
            _left -= 2;
            SurfaceDerivatives p = a.Surface.Derivatives(onA.X, onA.Y, 1), q = b.Surface.Derivatives(onB.X, onB.Y, 1);
            start ??= p.Point;
            Vector3D gap = q.Point - p.Point;
            double pu = p.DerivativeU.Magnitude, pv = p.DerivativeV.Magnitude, qu = q.DerivativeU.Magnitude, qv = q.DerivativeV.Magnitude;
            if (!(pu > 0 && pv > 0 && qu > 0 && qv > 0) || p.Point.DistanceTo(start.Value) > reach)
            {
                return null;
            }
            if (gap.Magnitude < 1e-9)
            {
                Vector3D one = p.DerivativeU.Cross(p.DerivativeV), other = q.DerivativeU.Cross(q.DerivativeV);
                double sine = one.Cross(other).Magnitude / (one.Magnitude * other.Magnitude);
                return double.IsNaN(sine) ? null : (p.Point, onA, onB, sine);
            }
            // The least move, each parameter counted by the length it goes
            Vector3D c1 = p.DerivativeU / pu, c2 = p.DerivativeV / pv, c3 = q.DerivativeU / -qu, c4 = q.DerivativeV / -qv;
            double xx = Sum(static v => v.X * v.X), yy = Sum(static v => v.Y * v.Y), zz = Sum(static v => v.Z * v.Z),
                   xy = Sum(static v => v.X * v.Y), xz = Sum(static v => v.X * v.Z), yz = Sum(static v => v.Y * v.Z);
            double k1 = yy * zz - yz * yz, k2 = xz * yz - xy * zz, k3 = xy * yz - xz * yy, det = xx * k1 + xy * k2 + xz * k3;
            if (!(det > 1e-12))
            {
                return null;
            }
            var y = new Vector3D((k1 * gap.X + k2 * gap.Y + k3 * gap.Z) / det,
                                 (k2 * gap.X + (xx * zz - xz * xz) * gap.Y + (xy * xz - xx * yz) * gap.Z) / det,
                                 (k3 * gap.X + (xy * xz - xx * yz) * gap.Y + (xx * yy - xy * xy) * gap.Z) / det);
            (double au, double av, double bu, double bv) = (c1.Dot(y) / pu, c2.Dot(y) / pv, c3.Dot(y) / qu, c4.Dot(y) / qv);
            if (!a.IsStep(au, av) || !b.IsStep(bu, bv))
            {
                return null;
            }
            onA = a.Within(onA.X + au, onA.Y + av);
            onB = b.Within(onB.X + bu, onB.Y + bv);

            double Sum(Func<Vector3D, double> of) => of(c1) + of(c2) + of(c3) + of(c4);
        }
        return null;
    }

    // A face's surface in cells over the face's outline
    private sealed class Net
    {
        private readonly bool _fine;
        private readonly Face _face;
        private readonly FaceParameterClassifier _classifier;
        private readonly (Edge Edge, BoundingBox Box)[] _edges;
        private readonly Interval _u, _v;
        private readonly bool _periodicU, _periodicV;
        private readonly double _startU, _startV;

        internal Net(Face face, bool fine, ref long left)
        {
            _fine = fine;
            _face = FaceLoops.Forward(face);
            _face.TryGetSurface(out Surface? surface);
            Surface = surface!;
            Size = face.BoundsOrThrow(optimal: false).Size.Magnitude;
            _classifier = _face.ParameterClassifier();
            Edge[] seams = fine ? FaceSplits.Seams(face) : [];
            _edges = [.. face.AllEdges().Where(e => !e.IsDegenerate && !seams.Any(s => s.IsSame(e))).Select(static e => (e, e.BoundsOrThrow(optimal: false).Enlarged(e.Tolerance + 1e-6)))];
            (_u, _v) = Surface.Bounds;
            (_periodicU, _periodicV) = (Surface.IsUPeriodic, Surface.IsVPeriodic);
            Point2D[] outline = [.. FaceLoops.Loops(_face).SelectMany(w => FaceLoops.Walk(w, _face)).SelectMany(e => FaceLoops.Sampled(e, _face, 32) ?? [])];
            if (outline.Length == 0)
            {
                return;
            }
            (_startU, _startV) = (outline.Min(static p => p.X), outline.Min(static p => p.Y));
            double[] us = Lines(true, _startU, outline.Max(static p => p.X)), vs = Lines(false, _startV, outline.Max(static p => p.Y));
            if (us.Length < 2 || vs.Length < 2)
            {
                return;
            }
            left -= (us.Length - 1L) * (vs.Length - 1) * Side * Side;
            if (left >= 0)
            {
                Root = Group(us, vs, 0, us.Length - 1, 0, vs.Length - 1);
            }
        }

        internal Surface Surface { get; }

        internal double Size { get; }

        internal Cell? Root { get; }

        // Whether a step is no more than a turn, as beside a pole, where a parameter moves the point by nothing, it can be any
        internal bool IsStep(double u, double v) => double.IsFinite(u + v) && (!_periodicU || Math.Abs(u) <= Surface.UPeriod) && (!_periodicV || Math.Abs(v) <= Surface.VPeriod);

        internal bool Has(double u, double v) => (_periodicU || (u >= _u.Minimum && u <= _u.Maximum)) && (_periodicV || (v >= _v.Minimum && v <= _v.Maximum));

        internal Point2D Within(double u, double v) => new(_periodicU ? Turned(u, _startU, Surface.UPeriod) : Math.Clamp(u, _u.Minimum, _u.Maximum), _periodicV ? Turned(v, _startV, Surface.VPeriod) : Math.Clamp(v, _v.Minimum, _v.Maximum));

        // In the turn the face's outline starts in
        private static double Turned(double at, double from, double period) => at - period * Math.Floor((at - from) / period + 1e-9);

        // On a seam a place is on the outline in the parameters, and inside the face: where seams are left out, the face's edges tell that from its real outline
        internal bool IsInside(Point2D at) => _classifier.Classify(at).TryGetValue(out Containment where) && (where == Containment.In || (_fine && where == Containment.On));

        internal bool IsOnEdge(Point3D p, double within) => _edges.Any(e => e.Box.Enlarged(within).Contains(p)
            && e.Edge.Distance(Vertex.VertexAt(p)).TryGetValue(out DistanceResult? far) && far.Value <= within + e.Edge.Tolerance);

        // Where the surface's pieces begin, and between them so that none turns by much: no more than so many, whatever the surface has
        private double[] Lines(bool inU, double from, double to)
        {
            if (!(to > from))
            {
                return [];
            }
            double little = 1e-9 * (to - from);
            double[] knots = [.. FaceSplits.Knots(Surface, inU).Where(k => k > from + little && k < to - little).Order()];
            int parts = Surface is ElementarySurface ? 4 : 1;
            var lines = new List<double> { from };
            int each = knots.Length / MostLines + 1;
            for (int k = each - 1; k < knots.Length; k += each)
            {
                if (knots[k] > lines[^1] + little)
                {
                    lines.Add(knots[k]);
                }
            }
            lines.Add(to);
            return parts == 1 ? [.. lines] : [.. Enumerable.Range(0, parts + 1).Select(k => from + (to - from) * k / parts)];
        }

        private Cell Group(double[] us, double[] vs, int i0, int i1, int j0, int j1)
        {
            if (i1 - i0 == 1 && j1 - j0 == 1)
            {
                return new Cell(Surface, us[i0], us[i1], vs[j0], vs[j1]);
            }
            var kids = new List<Cell>();
            int im = (i0 + i1) / 2, jm = (j0 + j1) / 2;
            foreach ((int a, int b) in im > i0 ? new[] { (i0, im), (im, i1) } : [(i0, i1)])
            {
                foreach ((int c, int d) in jm > j0 ? new[] { (j0, jm), (jm, j1) } : [(j0, j1)])
                {
                    kids.Add(Group(us, vs, a, b, c, d));
                }
            }
            return new Cell([.. kids]);
        }
    }

    // A piece of a surface between lines of its parameters, by 25 points of it; or several beside each other
    private sealed class Cell
    {
        internal double U0 { get; }

        internal double U1 { get; }

        internal double V0 { get; }

        internal double V1 { get; }

        internal Point3D[] Points { get; } = [];

        // The middle of its normals, and how far from that any of them may be, both ways round
        internal Vector3D Axis { get; }

        internal double Cone { get; } = Math.PI;

        // How far off its points' own mesh it may lie
        internal double Bend { get; }

        // How long it is each way, and how far its normal turns along it
        internal double LengthU { get; }

        internal double LengthV { get; }

        internal double TurnU { get; }

        internal double TurnV { get; }

        internal BoundingBox Box { get; }

        internal Cell[]? Kids { get; }

        internal (Cell, Cell)? HalvesU { get; set; }

        internal (Cell, Cell)? HalvesV { get; set; }

        internal Cell(Cell[] kids)
        {
            Kids = kids;
            Box = kids[0].Box;
            foreach (Cell kid in kids.AsSpan(1))
            {
                Box = Box.Union(kid.Box);
            }
            LengthU = LengthV = Box.Size.Magnitude;
        }

        internal Cell(Surface surface, double u0, double u1, double v0, double v1)
        {
            (U0, U1, V0, V1) = (u0, u1, v0, v1);
            Points = new Point3D[Side * Side];
            var normals = new Vector3D[Side * Side];
            bool whole = true;
            for (int i = 0; i < Side; i++)
            {
                for (int j = 0; j < Side; j++)
                {
                    // Just inside, as a surface can have a corner along the line
                    double u = u0 + (u1 - u0) * i / (Side - 1), v = v0 + (v1 - v0) * j / (Side - 1);
                    Points[i * Side + j] = surface.Evaluate(u, v);
                    SurfaceDerivatives d = surface.Derivatives(i == 0 ? u + 1e-6 * (u1 - u0) : i == Side - 1 ? u - 1e-6 * (u1 - u0) : u,
                                                               j == 0 ? v + 1e-6 * (v1 - v0) : j == Side - 1 ? v - 1e-6 * (v1 - v0) : v, 1);
                    Vector3D normal = d.DerivativeU.Cross(d.DerivativeV);
                    double length = normal.Magnitude;
                    whole &= length > 1e-9 * d.DerivativeU.Magnitude * d.DerivativeV.Magnitude && length > 0;
                    normals[i * Side + j] = whole ? normal / length : default;
                }
            }
            for (int i = 0; i < Side; i++)
            {
                double u = 0, v = 0;
                for (int j = 1; j < Side; j++)
                {
                    u += Points[j * Side + i].DistanceTo(Points[(j - 1) * Side + i]);
                    v += Points[i * Side + j].DistanceTo(Points[i * Side + j - 1]);
                    if (j + 1 < Side)
                    {
                        Bend = Math.Max(Bend, Math.Max(Second(j * Side + i, Side), Second(i * Side + j, 1)));
                    }
                }
                (LengthU, LengthV) = (Math.Max(LengthU, u), Math.Max(LengthV, v));
            }
            // A quarter of the greatest second difference: twice what a parabola is off its chord, each way
            Bend = Bend / 4 + 1e-12;
            Box = BoundingBox.Of(Points).Enlarged(2 * Bend);
            if (whole)
            {
                Vector3D sum = default;
                foreach (Vector3D normal in normals)
                {
                    sum += normal;
                }
                if (sum.Magnitude > 1)
                {
                    Axis = sum / sum.Magnitude;
                    double widest = 0, step = 0;
                    for (int i = 0; i < Side * Side; i++)
                    {
                        widest = Math.Max(widest, Angle(Axis, normals[i]));
                    }
                    for (int i = 0; i < Side; i++)
                    {
                        for (int j = 1; j < Side; j++)
                        {
                            double u = Angle(normals[j * Side + i], normals[(j - 1) * Side + i]), v = Angle(normals[i * Side + j], normals[i * Side + j - 1]);
                            step = Math.Max(step, Math.Max(u, v));
                            (TurnU, TurnV) = (Math.Max(TurnU, 4 * u), Math.Max(TurnV, 4 * v));
                        }
                    }
                    Cone = Math.Min(Math.PI, widest + step / 2);
                }
            }
            if (Cone >= Math.PI)
            {
                (TurnU, TurnV) = (1, 1);
            }

            double Second(int at, int by) => ((Points[at - by] - Points[at]) + (Points[at + by] - Points[at])).Magnitude;
        }

        internal bool IsGroup => Kids is not null;

        internal double Reach => Math.Max(LengthU, LengthV);

        internal Point2D At(double i, double j) => new(U0 + (U1 - U0) * i / (Side - 1), V0 + (V1 - V0) * j / (Side - 1));

        internal (double Low, double High) Span(Vector3D way, Point3D origin)
        {
            double low = double.MaxValue, high = double.MinValue;
            foreach (Point3D p in Points)
            {
                double at = (p - origin).Dot(way);
                (low, high) = (Math.Min(low, at), Math.Max(high, at));
            }
            return (low, high);
        }

        private static double Angle(Vector3D a, Vector3D b) => 2 * Math.Asin(Math.Min(1, (a - b).Magnitude / 2));
    }
}
