// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Cuts away the part of an offset that folded over itself (decision 87502). A face moved past the radius of a hollow bend turns
/// back on itself in a swallow's tail; the true offset there is a crease, where the two sides of the bend meet. The crease is the
/// curve along which the moved face passes through itself.
/// </summary>
/// <remarks>
/// <para><b>The crease</b> is followed on the face as the engine made it, as pairs of its points, half of δ either side of a
/// middle m along a direction e of its parameters, whose positions agree: (S(m + δe/2) − S(m − δe/2)) / δ = 0, three
/// equations in four unknowns, followed by its arc length. Divided by δ they hold where the crease ends inside the face, at the point the
/// two sides come together (δ = 0), where a plain intersection of the two sides is tangent. It ends so, or at an edge of the
/// face both sides reach together, and goes on from there in the face beyond (from a wall to the round join over its edge).</para>
/// <para><b>The surgery</b> cuts the edges the crease reaches, drops the part of each between its two sides, and builds each face
/// anew from the loops its edges left and the crease's two sides make in its parameters. The surfaces are as they were, and
/// neighbours share their edges, so nothing is sewn or fitted but the crease itself.</para>
/// <para>Where one side of the crease reaches an edge before the other, it goes on between two faces (OffsetCreases.Between.cs).
/// </para>
/// <para>It gives null, never a guess, where the crease isn't such a one: it meets a vertex or a seam, two creases cross, or a
/// loop doesn't close. What it gives is checked as any offset is.</para>
/// </remarks>
internal sealed partial class OffsetCreases
{
    private readonly Shape _result;
    private readonly double _tolerance;

    // What a crease's edge says of itself: no less than a Boolean's own section curves miss it by, which are fitted looser than it is.
    // At its own 5e-7, 9 cuts in 60 of a trimmed solid by a slab found no way round
    private readonly double _edges;
    private readonly Func<Point3D, double> _away;
    private readonly double _distance;
    private readonly BrepBuilder _builder = new();
    private readonly Dictionary<Shape, List<Face>> _facesOf = new(ShapeComparer.Same);
    private readonly Dictionary<Shape, Sheet> _sheets = new(ShapeComparer.Same);
    private readonly List<Cut> _cuts = [];
    private readonly List<Crease> _creases = [];
    private readonly List<Parting> _partings = [];

    private OffsetCreases(Shape result, double distance, double tolerance, Func<Point3D, double> away)
    {
        (_result, _distance, _tolerance, _away) = (result, Math.Abs(distance), tolerance, away);
        _edges = Math.Max(tolerance, Math.Min(2e-5, 1e-5 * _distance));
        foreach (Face face in result.AllFaces())
        {
            Face forward = (Face)face.Oriented(Orientation.Forward);
            foreach (Edge edge in forward.AllEdges())
            {
                if (!_facesOf.TryGetValue(edge, out var of))
                {
                    _facesOf[edge] = of = [];
                }
                if (!of.Any(f => f.IsSame(forward)))
                {
                    of.Add(forward);
                }
            }
        }
    }

    /// <summary>
    /// The solid, or the shell a face or shell was offset to, <paramref name="result"/>, with the fold cut away along its crease and what became of its faces, edges and
    /// vertices, or null where it can't be.
    /// </summary>
    /// <param name="result">The offset, one solid or shell.</param>
    /// <param name="fold">A fold it holds.</param>
    /// <param name="known">What was offset, how far, and its bends.</param>
    /// <param name="tolerance">How near the crease is fitted.</param>
    internal static (Shape Shape, ShapeHistory History)? Trim(Shape result, in OffsetFolds.Fold fold, OffsetFolds.Known known, double tolerance)
    {
        if (result.Type is not (ShapeKind.Solid or ShapeKind.Shell))
        {
            return null;
        }
        OffsetNearest[] near = known.Near(fold.Source);
        var creases = new OffsetCreases(result, known.Distance, tolerance, p => near.Min(f => f.To(p)));
        return creases.Follow(fold) && creases.Parted() ? creases.Rebuilt() : null;
    }

    // ---- a face's parameters, scaled to lengths ----

    private sealed class Sheet
    {
        public readonly Face Face;
        public readonly FaceSurfaceAdaptor Surface;
        public readonly double ScaleU, ScaleV, U0, U1, V0, V1;
        public readonly double Way;
        private readonly FClass2d _within;

        public Sheet(Face forward, Func<Point3D, double> away, double distance)
        {
            Face = forward;
            Surface = new FaceSurfaceAdaptor(forward, false);
            BrepTools.UVBounds(forward, out U0, out U1, out V0, out V1);
            double u = 0, v = 0;
            const int n = 7;
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++)
                {
                    Surface.D1(U0 + (U1 - U0) * (i + 0.5) / n, V0 + (V1 - V0) * (j + 0.5) / n, out _, out Vector3D du, out Vector3D dv);
                    (u, v) = (u + du.Magnitude / (n * n), v + dv.Magnitude / (n * n));
                }
            }
            (ScaleU, ScaleV) = (Math.Max(u, 1e-12), Math.Max(v, 1e-12));
            _within = new FClass2d(forward, Math.Max(Tolerances.Linear, Tool.Tolerance(forward)));
            // The way the face was moved along its surface's normal, from the points on its edges, which are right
            double with = 0, against = 0;
            foreach (Edge edge in forward.AllEdges())
            {
                if (Tool.CurveOnSurface(edge, forward, out double a, out double b) is { } curve)
                {
                    Point2D at = curve.Value(a + 0.03 * (b - a));
                    if (Normal(new P(at.X * ScaleU, at.Y * ScaleV)) is { } normal)
                    {
                        Point3D p = Surface.Value(at.X, at.Y);
                        double back = away(p.Translated(normal * -distance)), on = away(p.Translated(normal * distance));
                        if (back < on)
                        {
                            with += on - back;
                        }
                        else
                        {
                            against += back - on;
                        }
                    }
                }
            }
            Way = with >= against ? 1 : -1;
        }

        // Within its own bounds: a closed surface's point a turn away is the same place, but past the seam's edge
        public bool In(P p)
        {
            return Bounded(p) && _within.Perform(new Point2D(p.X / ScaleU, p.Y / ScaleV)) != Containment.Out;
        }

        // In the box of its parameters, which its trimming may leave out
        public bool Bounded(P p)
        {
            double u = p.X / ScaleU, v = p.Y / ScaleV, slackU = 1e-9 * (U1 - U0), slackV = 1e-9 * (V1 - V0);
            return u >= U0 - slackU && u <= U1 + slackU && v >= V0 - slackV && v <= V1 + slackV;
        }

        public Point3D At(P p) => Surface.Value(p.X / ScaleU, p.Y / ScaleV);

        public void D1(P p, out Point3D at, out Vector3D dx, out Vector3D dy)
        {
            Surface.D1(p.X / ScaleU, p.Y / ScaleV, out at, out dx, out dy);
            (dx, dy) = (dx / ScaleU, dy / ScaleV);
        }

        public Vector3D? Normal(P p)
        {
            D1(p, out _, out Vector3D dx, out Vector3D dy);
            Vector3D n = dx.Cross(dy);
            return n.Magnitude > 1e-12 ? n / n.Magnitude : null;
        }

        public Point2D Uv(P p) => new(p.X / ScaleU, p.Y / ScaleV);
    }

    // A point of a sheet's scaled parameters
    private readonly record struct P(double X, double Y)
    {
        public static P operator +(P a, P b) => new(a.X + b.X, a.Y + b.Y);

        public static P operator -(P a, P b) => new(a.X - b.X, a.Y - b.Y);

        public static P operator *(P a, double k) => new(a.X * k, a.Y * k);

        public double Length => Math.Sqrt(X * X + Y * Y);
    }

    // A pair of points of a sheet: δ/2 either side of the middle, along e at an angle, which is scaled to a length
    private readonly record struct Pair(double Mx, double My, double Turn, double Apart)
    {
        public double this[int i] => i switch { 0 => Mx, 1 => My, 2 => Turn, _ => Apart };

        public Pair Moved(double[] way, double h) => new(Mx + h * way[0], My + h * way[1], Turn + h * way[2], Apart + h * way[3]);
    }

    // A point along a crease: how far along, where, and each side's parameters, with the rates of all three along it
    private sealed record Station(double S, Point3D At, Vector3D Tangent, Point2D A, Vector2D DA, Point2D B, Vector2D DB)
    {
        // How far the curves are from each other on the way here, where that is more than the tolerance
        public double Loose { get; init; }
    }

    // Where a crease reaches an edge: the edge's two parameters that meet there, and the vertex
    private sealed class Cut(Edge edge, double first, double second, Point3D at, double tolerance)
    {
        public Edge Edge { get; } = edge;

        public double First { get; } = first;

        public double Second { get; } = second;

        public Point3D At { get; } = at;

        public double Tolerance { get; private set; } = tolerance;

        // The crease's own end is on the edge only to the edge's tolerance, which its vertex covers
        public void Cover(Point3D end) => Tolerance = Math.Max(Tolerance, 1.01 * At.DistanceTo(end) + Tolerances.Linear);

        public void Raise(double tolerance) => Tolerance = Math.Max(Tolerance, tolerance);

        // Whether one side of a crease comes to the edge here, which goes on across it from one of its faces to the other
        public bool One { get; set; }

        // There, whether the edge keeps what comes before, or what comes after
        public bool? KeepsBefore { get; set; }

        // Where both sides of a crease come to edges of their own at once, as at the end of an extrusion, side B's cut, at the same
        // vertex as this one, side A's
        public Cut? Twin { get; set; }

        // The curve of the edge on the face it was reached in: an earlier crease has two on one face
        public Curve2D? On { get; init; }

        public Vertex Vertex;
    }

    // A crease followed to its end, and which side reached an edge there: 1 or 2 for one
    // alone, 3 for each its own, 0 for both the same or none
    private sealed record Walked(List<Station> Stations, Cut? End, int Exit);

    private sealed class Crease(Face face, Face other, List<Station> stations, Cut? start, Cut? end)
    {
        // The face side A is in, and the one side B is in
        public Face Face { get; } = face;

        public Face Other { get; } = other;

        public bool Between => !Face.IsSame(Other);

        // Which side alone came to the edge at each end
        public int StartExit, EndExit;

        public List<Station> Stations { get; } = stations;

        public Cut? Start { get; } = start;

        public Cut? End { get; } = end;

        // Whether side A keeps what lies left of it, going along the crease
        public bool KeepsLeftOfA, KeepsLeftOfB;

        public Edge Edge;

        // The vertices of its ends inside the face
        public Vertex StartTip, EndTip;
    }

    // Where a crease ends inside its face, the face is parted from there to its boundary: an edge a face has on both sides, ending
    // at a vertex no other edge has, isn't a boundary the checks take
    private sealed record Parting(Crease Crease, bool AtStart, List<Station> Stations, Cut End)
    {
        public Edge Edge;
    }

    private Sheet SheetOf(Face face)
    {
        if (!_sheets.TryGetValue(face, out var sheet))
        {
            _sheets[face] = sheet = new Sheet(face, _away, _distance);
        }
        return sheet;
    }

    // ---- following ----

    private bool Follow(in OffsetFolds.Fold fold)
    {
        Face first = (Face)fold.Holds.Oriented(Orientation.Forward);
        (Sheet On, Sheet Off, Two? Two, Pair? Pair, double Unit)? found = null;
        foreach (Point3D at in fold.Others.Prepend(fold.At))
        {
            found ??= Seed(SheetOf(first), at) is { } inside ? (inside.Sheet, inside.Sheet, null, inside.Pair, inside.Pair.Apart) : null;
        }
        foreach (Point3D at in fold.Others.Prepend(fold.At).Take(8))
        {
            found ??= SeedAcross(SheetOf(first), at);
        }
        if (found is not { } seed)
        {
            return false;
        }
        double scale = seed.Unit;
        Walked? Go(int sense) => seed.Pair is { } pair ? Walk(seed.On, pair, scale, sense, false) : Walk(seed.On, seed.Off, seed.Two!.Value, scale, sense, false);
        if (Go(+1) is not { } on || Go(-1) is not { } back)
        {
            return false;
        }
        // The way back turned round, then the way on, as one
        double length = back.Stations[^1].S;
        List<Station> all = [];
        for (int i = back.Stations.Count - 1; i > 0; i--)
        {
            Station s = back.Stations[i];
            all.Add(s with { S = length - s.S, Tangent = s.Tangent * -1, DA = s.DA * -1, DB = s.DB * -1 });
        }
        all.AddRange(on.Stations.Select(s => s with { S = s.S + length }));
        Add(seed.On.Face, seed.Off.Face, on with { Stations = all }, back.End, back.Exit);
        // On from each edge reached, into the faces beyond
        for (int c = 0; c < _creases.Count; c++)
        {
            if (_creases.Count > 64)
            {
                return false;
            }
            if (_creases[c].StartExit != 0 && !Onward(_creases[c], true, scale) || _creases[c].EndExit != 0 && !Onward(_creases[c], false, scale))
            {
                return false;
            }
            foreach (Cut cut in new[] { _creases[c].Start, _creases[c].End }.OfType<Cut>().Where(static c => !c.One))
            {
                foreach (Face face in _facesOf[cut.Edge])
                {
                    foreach (Curve2D curve in Sides(cut.Edge, face))
                    {
                        Sheet sheet = SheetOf(face);
                        Point2D a = curve.Value(cut.First), b = curve.Value(cut.Second);
                        P pa = new(a.X * sheet.ScaleU, a.Y * sheet.ScaleV), pb = new(b.X * sheet.ScaleU, b.Y * sheet.ScaleV);
                        double apart = (pa - pb).Length;
                        // One place in the face: it is cut by the folded one, not folded itself
                        if (apart <= 1e-3 * _distance * 1e-3 || apart <= 1e-4 * scale || Reached(face, a, b, 1e-3 * apart / Math.Max(sheet.ScaleU, sheet.ScaleV)))
                        {
                            continue;
                        }
                        P way = pa - pb, middle = (pa + pb) * 0.5;
                        double unit = scale;
                        var start = new Pair(middle.X, middle.Y, Math.Atan2(way.Y, way.X) * unit, apart);
                        if (Walk(sheet, start, unit, 0, true) is not { } beyond)
                        {
                            return false;
                        }
                        cut.Cover(beyond.Stations[0].At);
                        Add(face, face, beyond, cut, 0);
                    }
                }
            }
        }
        return true;
    }

    // Whether a crease of the face ends at these two points of its parameters already
    private bool Reached(Face face, Point2D a, Point2D b, double near)
    {
        foreach (Crease crease in _creases)
        {
            if (crease.Between || !crease.Face.IsSame(face))
            {
                continue;
            }
            foreach (var (at, end) in new[] { (crease.Stations[0], crease.Start), (crease.Stations[^1], crease.End) })
            {
                if (end is not null && (Near(at.A, a) && Near(at.B, b) || Near(at.A, b) && Near(at.B, a)))
                {
                    return true;
                }
            }
        }
        return false;

        bool Near(Point2D p, Point2D q) => p.DistanceTo(q) <= 1e3 * near;
    }

    private void Add(Face face, Face other, Walked walked, Cut? start, int startExit)
    {
        List<Station> stations = walked.Stations;
        var crease = new Crease(face, other, stations, start, walked.End) { StartExit = startExit, EndExit = walked.Exit };
        // Side A keeps the part on the far side of B's sheet: outwards what is outside the other, inwards what is inside it
        Sheet on = SheetOf(face), off = SheetOf(other);
        Station middle = stations[stations.Count / 2];
        if (on.Normal(Of(on, middle.A)) is { } na && off.Normal(Of(off, middle.B)) is { } nb)
        {
            crease.KeepsLeftOfA = na.Cross(middle.Tangent).Dot(nb * off.Way) > 0;
            crease.KeepsLeftOfB = crease.Between ? nb.Cross(middle.Tangent).Dot(na * on.Way) > 0 : !crease.KeepsLeftOfA;
        }
        _creases.Add(crease);
        Keep(start, crease, true, startExit);
        Keep(walked.End, crease, false, walked.Exit);
    }

    // The two curves of a seam on its face, or the one of any other edge
    private static List<Curve2D> Sides(Edge edge, Face face)
    {
        var sides = new List<Curve2D>();
        Edge forward = (Edge)edge.Oriented(Orientation.Forward);
        if (Tool.CurveOnSurface(forward, face, out _, out _) is { } one)
        {
            sides.Add(one);
        }
        if (Tool.IsClosed(forward, face) && Tool.CurveOnSurface((Edge)forward.Oriented(Orientation.Reversed), face, out _, out _) is { } other)
        {
            sides.Add(other);
        }
        return sides;
    }

    // Where a point is on a face, the way in the parameters the face bends most there, and in space that point, that way and the
    // normal
    private static (P Middle, P Along, Point3D Centre, Vector3D Across, Vector3D Way)? Bent(Sheet sheet, Point3D folded)
    {
        if (Tool.Surface(sheet.Face) is not { } surface || !surface.TryProjectNearest(folded, out var foot))
        {
            return null;
        }
        double u = foot.U, v = foot.V;
        sheet.Surface.D2(u, v, out Point3D centre, out Vector3D du, out Vector3D dv, out Vector3D duu, out Vector3D dvv, out Vector3D duv);
        (du, dv, duu, dvv, duv) = (du / sheet.ScaleU, dv / sheet.ScaleV, duu / (sheet.ScaleU * sheet.ScaleU), dvv / (sheet.ScaleV * sheet.ScaleV), duv / (sheet.ScaleU * sheet.ScaleV));
        Vector3D way = du.Cross(dv);
        if (!(way.Magnitude > 0))
        {
            return null;
        }
        way /= way.Magnitude;
        double e = du.Dot(du), f = du.Dot(dv), g = dv.Dot(dv), l = duu.Dot(way), m = duv.Dot(way), n = dvv.Dot(way), whole = e * g - f * f;
        if (!(whole > 1e-14 * e * g))
        {
            return null;
        }
        double mean = (e * n - 2 * f * m + g * l) / (2 * whole), root = Math.Sqrt(Math.Max(0, mean * mean - (l * n - m * m) / whole));
        double k = Math.Abs(mean - root) > Math.Abs(mean + root) ? mean - root : mean + root;
        double ax = m - k * f, ay = -(l - k * e), bx = n - k * g, by = -(m - k * f);
        P along = Math.Abs(ax) + Math.Abs(ay) > Math.Abs(bx) + Math.Abs(by) ? new P(ax, ay) : new P(bx, by);
        if (!(along.Length > 0))
        {
            return null;
        }
        along *= 1 / along.Length;
        Vector3D across = du * along.X + dv * along.Y;
        across /= across.Magnitude;
        return (new P(u * sheet.ScaleU, v * sheet.ScaleV), along, centre, across, way);
    }

    // A pair of points on the crease near the fold: where a line of the parameters through it, along the direction the face
    // bends most in, crosses itself, seen square to that bend; Newton's steps bring that to the crease
    private (Sheet Sheet, Pair Pair)? Seed(Sheet sheet, Point3D folded)
    {
        if (Bent(sheet, folded) is not { } bent)
        {
            return null;
        }
        var (middle, along, centre, across, way) = bent;
        double d = _distance;
        // The line's points, closer together near the fold
        List<(double T, double X, double Y)> on = [];
        for (int side = -1; side <= 1; side += 2)
        {
            for (double t = side < 0 ? 1e-4 * d : 0; t < 50 * d; t = Math.Max(1e-4 * d, t * 1.05))
            {
                P at = middle + along * (side * t);
                if (!sheet.Bounded(at))
                {
                    break;
                }
                Vector3D gap = new(centre, sheet.At(at));
                on.Add((side * t, gap.Dot(across), gap.Dot(way)));
            }
        }
        on.Sort(static (a, b) => a.T.CompareTo(b.T));
        var crossings = new List<(double From, double To)>();
        for (int i = 0; i + 1 < on.Count; i++)
        {
            var (t0, x0, y0) = on[i];
            double dx = on[i + 1].X - x0, dy = on[i + 1].Y - y0;
            for (int j = i + 2; j + 1 < on.Count; j++)
            {
                double ex = on[j + 1].X - on[j].X, ey = on[j + 1].Y - on[j].Y, det = dx * ey - dy * ex, gx = on[j].X - x0, gy = on[j].Y - y0;
                double p = (gx * ey - gy * ex) / det, q = (gx * dy - gy * dx) / det;
                if (p is >= 0 and <= 1 && q is >= 0 and <= 1)
                {
                    crossings.Add((t0 + p * (on[i + 1].T - t0), on[j].T + q * (on[j + 1].T - on[j].T)));
                }
            }
        }
        crossings.Sort(static (a, b) => (a.To - a.From).CompareTo(b.To - b.From));
        foreach (var (from, to) in crossings.Take(16))
        {
            double apart = to - from;
            P half = middle + along * ((from + to) / 2);
            // Across the bend only: its place along the crease is held
            var guess = new Pair(half.X, half.Y, Math.Atan2(along.Y, along.X) * apart, apart);
            if (Settled(sheet, guess, apart, [-along.Y, along.X, 0, 0]) is { } settled && settled.Apart > 0.2 * apart && settled.Apart < 5 * apart)
            {
                Split(settled, apart, out P a, out P b, out _);
                // A crossing nearer the input than the distance is inside another fold, whose own crease is wanted
                if (sheet.In(a) && sheet.In(b) && _away(sheet.At(a)) >= d - 1e-3 * d)
                {
                    // The turn is scaled by the pair's own distance from here
                    return (sheet, settled with { Turn = settled.Turn / apart * settled.Apart });
                }
            }
        }
        return null;
    }

    private static void Split(Pair pair, double unit, out P a, out P b, out P along)
    {
        double angle = pair.Turn / unit;
        along = new P(Math.Cos(angle), Math.Sin(angle));
        P middle = new(pair.Mx, pair.My);
        (a, b) = (middle + along * (pair.Apart / 2), middle - along * (pair.Apart / 2));
    }

    // The three equations at a pair, and their rates by its four numbers
    private static void Equations(Sheet sheet, Pair pair, double unit, double[] value, double[,] rate)
    {
        Split(pair, unit, out P a, out P b, out P e);
        sheet.D1(a, out Point3D pa, out Vector3D ax, out Vector3D ay);
        sheet.D1(b, out Point3D pb, out Vector3D bx, out Vector3D by);
        double d = pair.Apart;
        Vector3D f = new Vector3D(pb, pa) / d;
        Vector3D x = (ax - bx) / d, y = (ay - by) / d;
        Vector3D turn = ((ax + bx) * -e.Y + (ay + by) * e.X) * (0.5 / unit);
        Vector3D apart = (((ax + bx) * e.X + (ay + by) * e.Y) * 0.5 - f) / d;
        for (int i = 0; i < 3; i++)
        {
            value[i] = Part(f, i);
            (rate[i, 0], rate[i, 1], rate[i, 2], rate[i, 3]) = (Part(x, i), Part(y, i), Part(turn, i), Part(apart, i));
        }

        static double Part(Vector3D v, int i) => i == 0 ? v.X : i == 1 ? v.Y : v.Z;
    }

    // Newton's steps to the crease from a pair near it, along the plane across the way held
    private static Pair? Settled(Sheet sheet, Pair pair, double unit, double[] held)
    {
        var value = new double[3];
        var rate = new double[3, 4];
        Pair at = pair;
        double before = double.PositiveInfinity;
        for (int k = 0; k < 25; k++)
        {
            Equations(sheet, at, unit, value, rate);
            var m = new double[4, 5];
            for (int i = 0; i < 3; i++)
            {
                double row = 0;
                for (int j = 0; j < 4; j++)
                {
                    row = Math.Max(row, Math.Abs(rate[i, j]));
                }
                for (int j = 0; j < 4; j++)
                {
                    m[i, j] = rate[i, j];
                }
                m[i, 4] = -value[i];
            }
            for (int j = 0; j < 4; j++)
            {
                m[3, j] = held[j] / unit;
                m[3, 4] -= held[j] / unit * (at[j] - pair[j]);
            }
            if (Solved(m) is not { } step)
            {
                return null;
            }
            double size = Math.Sqrt(step.Sum(static s => s * s));
            double most = 0.3 * Math.Abs(at.Apart) + 1e-3 * unit;
            at = at.Moved(step, size > most ? most / size : 1);
            if (!double.IsFinite(at.Mx + at.My + at.Turn + at.Apart) || !(at.Apart > 0))
            {
                return null;
            }
            if (size <= 1e-12 * unit || size <= 1e-8 * unit && size >= 0.5 * before)
            {
                return at;
            }
            before = size;
        }
        return before <= 1e-7 * unit ? at : null;
    }

    private static double[]? Solved(double[,] m)
    {
        const int n = 4;
        for (int c = 0; c < n; c++)
        {
            int best = c;
            for (int r = c + 1; r < n; r++)
            {
                best = Math.Abs(m[r, c]) > Math.Abs(m[best, c]) ? r : best;
            }
            if (!(Math.Abs(m[best, c]) > 1e-280))
            {
                return null;
            }
            for (int j = 0; j <= n; j++)
            {
                (m[c, j], m[best, j]) = (m[best, j], m[c, j]);
            }
            for (int r = 0; r < n; r++)
            {
                if (r != c)
                {
                    double by = m[r, c] / m[c, c];
                    for (int j = c; j <= n; j++)
                    {
                        m[r, j] -= by * m[c, j];
                    }
                }
            }
        }
        var x = new double[n];
        for (int i = 0; i < n; i++)
        {
            x[i] = m[i, n] / m[i, i];
        }
        return x;
    }

    // The way along the crease from a pair on it: what the three equations leave free, one long
    private static double[]? Way(Sheet sheet, Pair pair, double unit, double[]? before)
    {
        var value = new double[3];
        var rate = new double[3, 4];
        Equations(sheet, pair, unit, value, rate);
        return Free(rate, before);
    }

    // What three equations leave free of four numbers, one long, the way it went before
    private static double[]? Free(double[,] rate, double[]? before)
    {
        var way = new double[4];
        for (int c = 0; c < 4; c++)
        {
            int[] o = [.. Enumerable.Range(0, 4).Where(j => j != c)];
            double det = rate[0, o[0]] * (rate[1, o[1]] * rate[2, o[2]] - rate[1, o[2]] * rate[2, o[1]])
                         - rate[0, o[1]] * (rate[1, o[0]] * rate[2, o[2]] - rate[1, o[2]] * rate[2, o[0]])
                         + rate[0, o[2]] * (rate[1, o[0]] * rate[2, o[1]] - rate[1, o[1]] * rate[2, o[0]]);
            way[c] = c % 2 == 0 ? det : -det;
        }
        double size = Math.Sqrt(way.Sum(static w => w * w));
        if (!(size > 0) || !double.IsFinite(size))
        {
            return null;
        }
        double sign = before is null || way.Zip(before, static (a, b) => a * b).Sum() >= 0 ? 1 : -1;
        return [.. way.Select(w => w * sign / size)];
    }

    private const double Finest = 1e-9;

    // How deep the last of a fold may be where its crease turns back: what a fitted offset is out by at a sharp bend, a few 1e-5
    private const double Shallow = 1e-4;

    // Along the crease from a pair on it until it ends: at an edge, or where its sides come together. Way +1 or -1 of the
    // crease's own, or 0 for whichever leads into the face from its edge
    private Walked? Walk(Sheet sheet, Pair start, double unit, int sense, bool fromEdge)
    {
        if (fromEdge)
        {
            // The pair of an edge's points is on the crease only to the edge's tolerance
            if (Way(sheet, start, unit, null) is not { } across || Settled(sheet, start, unit, across) is not { } settled)
            {
                return null;
            }
            start = settled;
        }
        if (Way(sheet, start, unit, null) is not { } way)
        {
            return null;
        }
        double h = 0.05 * unit;
        if (sense == 0)
        {
            sense = Inside(+1) ? 1 : Inside(-1) ? -1 : 0;
            if (sense == 0)
            {
                return null;
            }
        }
        way = [.. way.Select(w => w * sense)];
        var stations = new List<Station>();
        Pair at = start;
        if (StationAt(sheet, at, unit, way, 0) is not { } begin)
        {
            return null;
        }
        stations.Add(begin);
        double widest = start.Apart, length = 0;
        for (int k = 0; k < 4000; k++)
        {
            // Where what lies between the sides is shallower than the tolerance, or they are near together, it ends there: the rest
            // is one step
            if (Pinched(sheet, stations[^1], at, unit, way, _tolerance) is { } pinched)
            {
                stations.Add(pinched);
                return new Walked(stations, null, 0);
            }
            if (at.Apart < 0.2 * widest && Closed(sheet, stations[^1], at, unit, way) is { } closing)
            {
                stations.Add(closing);
                return new Walked(stations, null, 0);
            }
            if (h < Finest * unit || at.Apart < 1e-5 * widest)
            {
                return null;
            }
            h = Math.Min(h, 0.45 * at.Apart / Math.Max(1e-3, Math.Abs(Math.Min(0, way[3]))));
            if (Next(at, way, h) is not { } next)
            {
                h /= 2;
                continue;
            }
            Split(next.Pair, unit, out P a, out P b, out _);
            if (!sheet.In(a) || !sheet.In(b))
            {
                // Past an edge: back to where it is reached
                double low = 0, high = h;
                Pair inside = at, outside = next.Pair;
                for (int i = 0; i < 40 && high - low > 1e-7 * unit; i++)
                {
                    double middle = (low + high) / 2;
                    if (Next(at, way, middle) is not { } tried)
                    {
                        return null;
                    }
                    Split(tried.Pair, unit, out P ta, out P tb, out _);
                    (low, high, inside, outside) = sheet.In(ta) && sheet.In(tb) ? (middle, high, tried.Pair, outside) : (low, middle, inside, tried.Pair);
                }
                Split(inside, unit, out a, out b, out _);
                int exit = 0;
                Cut? cutAt = CutAt(sheet, a, b);
                if (cutAt is null)
                {
                    // One side alone is past an edge
                    Split(outside, unit, out P oa, out P ob, out _);
                    if (Next(at, way, high + Together * unit) is { } further)
                    {
                        Split(further.Pair, unit, out oa, out ob, out _);
                    }
                    (exit, cutAt) = Reach(sheet, a, !sheet.In(oa), sheet, b, !sheet.In(ob));
                }
                if (cutAt is not { } reached)
                {
                    return null;
                }
                if (low <= 1e-6 * unit && (stations.Count > 1 || !fromEdge))
                {
                    reached.Cover(stations[^1].At);
                    return new Walked(stations, reached, exit);
                }
                if (Way(sheet, inside, unit, way) is not { } arriving || StationAt(sheet, inside, unit, arriving, 0) is not { } end)
                {
                    return null;
                }
                end = end with { S = length + Between(stations[^1], end) };
                // A last stretch that is long is walked in two, as any is
                if (!Fits(sheet, stations[^1], end, at, way, low, unit))
                {
                    h = low / 2;
                    if (Next(at, way, h) is not { } half)
                    {
                        return null;
                    }
                    Take(half);
                    continue;
                }
                stations.Add(end);
                reached.Cover(end.At);
                return new Walked(stations, reached, exit);
            }
            if (StationAt(sheet, next.Pair, unit, next.Way, 0) is not { } station)
            {
                return null;
            }
            station = station with { S = length + Between(stations[^1], station) };
            if (!Fits(sheet, stations[^1], station, at, way, h, unit))
            {
                h /= 2;
                continue;
            }
            if (stations[^1].Tangent.Dot(station.Tangent) < 0)
            {
                // Turned back before its sides met: fitted surfaces follow the last of a fold only to their own tolerance. It ends here
                // if the fold is shallower than that
                double depth = 2.1 * Depth(sheet, stations[^1], at, unit);
                if (depth <= Math.Max(_tolerance, Math.Min(1e-3 * _distance, Math.Max(Shallow, 1e-5 * _distance))) && Pinched(sheet, stations[^1], at, unit, way, depth) is { } shallow)
                {
                    stations.Add(shallow);
                    return new Walked(stations, null, 0);
                }
                return null;
            }
            Take(next);
            h *= 1.6;

            void Take((Pair Pair, double[] Way) to)
            {
                Station s = StationAt(sheet, to.Pair, unit, to.Way, 0)!;
                s = s with { S = length + Between(stations[^1], s) };
                stations.Add(s);
                (at, way, length) = (to.Pair, to.Way, s.S);
                widest = Math.Max(widest, at.Apart);
            }
        }
        return null;

        bool Inside(int sign)
        {
            for (double step = 1e-2 * unit; step > 1e-5 * unit; step /= 4)
            {
                Split(start.Moved(way, sign * step), unit, out P a, out P b, out _);
                if (sheet.In(a) && sheet.In(b))
                {
                    Split(start.Moved(way, -sign * step), unit, out P c, out P d, out _);
                    return !sheet.In(c) || !sheet.In(d);
                }
            }
            return false;
        }

        (Pair Pair, double[] Way)? Next(Pair from, double[] along, double step)
        {
            if (Settled(sheet, from.Moved(along, step), unit, along) is not { } to || Way(sheet, to, unit, along) is not { } onward
                || onward.Zip(along, static (x, y) => x * y).Sum() < 0.9)
            {
                return null;
            }
            return (to, onward);
        }
    }

    // The crease's own point and rates at a pair: by its length, from the rates by the pair's
    private static Station? StationAt(Sheet sheet, Pair pair, double unit, double[] way, double s)
    {
        Split(pair, unit, out P a, out P b, out P e);
        P middle = new(way[0], way[1]), half = new P(-e.Y, e.X) * (pair.Apart / 2 * way[2] / unit) + e * (way[3] / 2);
        P da = middle + half, db = middle - half;
        sheet.D1(a, out Point3D at, out Vector3D dx, out Vector3D dy);
        Vector3D moved = dx * da.X + dy * da.Y;
        double speed = moved.Magnitude;
        if (!(speed > 1e-14))
        {
            return null;
        }
        return new Station(s, at, moved / speed, sheet.Uv(a), new Vector2D(da.X / speed / sheet.ScaleU, da.Y / speed / sheet.ScaleV),
                           sheet.Uv(b), new Vector2D(db.X / speed / sheet.ScaleU, db.Y / speed / sheet.ScaleV));
    }

    // The length between two stations: of the cubic their points and tangents make, near enough
    private static double Between(Station from, Station to)
    {
        double chord = from.At.DistanceTo(to.At);
        double turn = Math.Acos(Math.Clamp(from.Tangent.Dot(to.Tangent), -1, 1));
        return chord * (1 + turn * turn / 24);
    }

    // Whether the three curves' cubics between two stations agree with each other, and with the crease halfway, to the tolerance
    private bool Fits(Sheet sheet, Station from, Station to, Pair at, double[] way, double h, double unit)
    {
        if (!Agree(sheet, from, to))
        {
            return false;
        }
        if (Settled(sheet, at.Moved(way, h / 2), unit, way) is not { } half)
        {
            return false;
        }
        Split(half, unit, out P a, out _, out _);
        return Near(from, to, sheet.At(a));
    }

    // Whether the cubic between two stations passes a point to the tolerance
    private bool Near(Station from, Station to, Point3D p)
    {
        // The nearest of the cubic to the crease's point, from its middle
        double best = double.PositiveInfinity, t = 0.5;
        for (int k = 0; k < 6; k++)
        {
            Point3D c = Cubic(from, to, t);
            Vector3D slope = new Vector3D(Cubic(from, to, t - 1e-4), Cubic(from, to, t + 1e-4)) / 2e-4;
            best = c.DistanceTo(p);
            t = Math.Clamp(t + new Vector3D(c, p).Dot(slope) / Math.Max(1e-300, slope.MagnitudeSquared), 0, 1);
        }
        return best <= _tolerance;
    }

    private bool Agree(Sheet sheet, Station from, Station to, double tolerance = 0, Sheet? other = null)
    {
        tolerance = Math.Max(tolerance, _tolerance);
        foreach (double t in new[] { 0.1, 0.25, 0.5, 0.75, 0.9 })
        {
            Point3D p = Cubic(from, to, t);
            Point2D a = Cubic(from.A, from.DA, to.A, to.DA, to.S - from.S, t), b = Cubic(from.B, from.DB, to.B, to.DB, to.S - from.S, t);
            if (sheet.Surface.Value(a.X, a.Y).DistanceTo(p) > tolerance || (other ?? sheet).Surface.Value(b.X, b.Y).DistanceTo(p) > tolerance)
            {
                return false;
            }
        }
        return true;
    }

    private static Point3D Cubic(Station from, Station to, double t)
    {
        double h = to.S - from.S;
        var (a, b, c, d) = Hermite(t);
        return new Point3D(a * from.At.X + b * to.At.X + h * (c * from.Tangent.X + d * to.Tangent.X), a * from.At.Y + b * to.At.Y + h * (c * from.Tangent.Y + d * to.Tangent.Y),
                           a * from.At.Z + b * to.At.Z + h * (c * from.Tangent.Z + d * to.Tangent.Z));
    }

    private static Point2D Cubic(Point2D p, Vector2D dp, Point2D q, Vector2D dq, double h, double t)
    {
        var (a, b, c, d) = Hermite(t);
        return new Point2D(a * p.X + b * q.X + h * (c * dp.X + d * dq.X), a * p.Y + b * q.Y + h * (c * dp.Y + d * dq.Y));
    }

    private static (double, double, double, double) Hermite(double t)
    {
        double s = 1 - t;
        return (s * s * (1 + 2 * t), t * t * (1 + 2 * s), t * s * s, -s * t * t);
    }

    // A station a little further on where both sides meet, if all the face between them here is within half a depth of the
    // crease, or null
    private Station? Pinched(Sheet sheet, Station last, Pair at, double unit, double[] way, double shallow)
    {
        Split(at, unit, out P a, out P b, out P e);
        P middle = (a + b) * 0.5, on = new(way[0], way[1]);
        if (Depth(sheet, last, at, unit) > shallow / 2)
        {
            return null;
        }
        if (!(on.Length > 0.05 * Math.Abs(way[3])))
        {
            return null;
        }
        on *= 1 / on.Length;
        foreach (double part in new[] { 0.5, 1, 0.25, 2, 0.1 })
        {
            P tip = middle + on * (part * at.Apart);
            if (!sheet.In(tip))
            {
                continue;
            }
            sheet.D1(tip, out Point3D point, out Vector3D dx, out Vector3D dy);
            Vector3D moved = dx * on.X + dy * on.Y;
            double speed = moved.Magnitude;
            if (!(speed > 1e-6))
            {
                continue;
            }
            double length = Between(last, new Station(0, point, moved / speed, default, default, default, default));
            P da = on * (1 / speed) - e * (at.Apart / 2 / length), db = on * (1 / speed) + e * (at.Apart / 2 / length);
            var station = new Station(last.S + length, point, moved / speed, sheet.Uv(tip), new Vector2D(da.X / sheet.ScaleU, da.Y / sheet.ScaleV),
                                      sheet.Uv(tip), new Vector2D(db.X / sheet.ScaleU, db.Y / sheet.ScaleV));
            if (length > 1e-6 * _distance && Agree(sheet, last, station, shallow))
            {
                return station with { Loose = shallow };
            }
        }
        return null;
    }

    // How far the face between a pair's two points is from the crease there
    private static double Depth(Sheet sheet, Station station, Pair at, double unit)
    {
        Split(at, unit, out P a, out P b, out _);
        double most = 0;
        for (int i = 1; i < 8; i++)
        {
            most = Math.Max(most, sheet.At(a + (b - a) * (i / 8.0)).DistanceTo(station.At));
        }
        return most;
    }

    // The station where the crease's sides come together, one step past a pair near it, or null where that step is too long: the
    // middle and the turn go as the square of the distance apart, and the sides as the root of the length left
    private Station? Closed(Sheet sheet, Station last, Pair at, double unit, double[] way)
    {
        if (!(way[3] < 0))
        {
            return null;
        }
        // d(m) / d(δ²) from the way at this pair
        double by = -at.Apart / (2 * way[3]);
        P middle = new(at.Mx, at.My), end = middle + new P(way[0], way[1]) * by;
        // m = c + kδ²; dm/dδ = 2kδ, so c = m - δ/2 dm/dδ
        end = new P(at.Mx - at.Apart / 2 * way[0] / way[3], at.My - at.Apart / 2 * way[1] / way[3]);
        Point3D tip = sheet.At(end);
        double chord = last.At.DistanceTo(tip);
        if (!(chord > 0))
        {
            return null;
        }
        Vector3D straight = new Vector3D(last.At, tip) / chord, arriving = straight * 2 - last.Tangent;
        arriving /= arriving.Magnitude;
        Split(at, unit, out P a, out P b, out _);
        P odd = (a - b) * 0.5, even = middle - end;
        var station = new Station(last.S, tip, arriving, sheet.Uv(end), default, sheet.Uv(end), default);
        double length = Between(last, station);
        P da = (odd * 2.4 + even) * (-1 / length), db = (odd * -2.4 + even) * (-1 / length);
        station = station with
        {
            S = last.S + length,
            DA = new Vector2D(da.X / sheet.ScaleU, da.Y / sheet.ScaleV),
            DB = new Vector2D(db.X / sheet.ScaleU, db.Y / sheet.ScaleV),
        };
        return Agree(sheet, last, station) ? station : null;
    }

    // The edge both points of a pair at the face's boundary are on, with its two parameters that meet there
    private Cut? CutAt(Sheet sheet, P a, P b)
    {
        (Edge Edge, double Ta, double Tb, double Off)? best = null;
        foreach (Edge edge in sheet.Face.AllEdges())
        {
            if (Tool.Degenerated(edge) || Tool.CurveOnSurface(edge, sheet.Face, out double first, out double last) is null)
            {
                continue;
            }
            foreach (Curve2D curve in Sides(edge, sheet.Face))
            {
                var (ta, offA) = Foot(sheet, curve, first, last, a);
                var (tb, offB) = Foot(sheet, curve, first, last, b);
                double off = Math.Max(offA, offB);
                if (best is not { } known || off < known.Off)
                {
                    best = (edge, ta, tb, off);
                }
            }
        }
        double apart = (a - b).Length;
        if (best is not { } found || found.Off > 1e-3 * apart + 10 * Tool.Tolerance(found.Edge))
        {
            return null;
        }
        if (Tool.Curve(found.Edge, out double from, out double to) is not { } space)
        {
            return null;
        }
        // The edge's own two points that meet, by least squares: it may not pass through itself exactly
        double t1 = found.Ta, t2 = found.Tb;
        for (int k = 0; k < 20; k++)
        {
            space.D1(t1, out Point3D p, out Vector3D dp);
            space.D1(t2, out Point3D q, out Vector3D dq);
            Vector3D gap = new(p, q);
            double e = dp.Dot(dp), f = -dp.Dot(dq), g = dq.Dot(dq), r = dp.Dot(gap), s = -dq.Dot(gap), det = e * g - f * f;
            if (!(det > 1e-14 * e * g))
            {
                break;
            }
            double d1 = (r * g - s * f) / det, d2 = (s * e - r * f) / det;
            (t1, t2) = (Math.Clamp(t1 + d1, from, to), Math.Clamp(t2 + d2, from, to));
            if (Math.Abs(d1) + Math.Abs(d2) <= 1e-15 * (Math.Abs(to) + Math.Abs(from)))
            {
                break;
            }
        }
        Point3D one = space.Value(t1), other = space.Value(t2);
        double tolerance = Tool.Tolerance(found.Edge), left = one.DistanceTo(other);
        if (left > 20 * Math.Max(tolerance, _tolerance) || Math.Abs(t1 - t2) <= 1e-9 * (to - from))
        {
            return null;
        }
        foreach (Cut known in _cuts)
        {
            if (known.Edge.IsSame(found.Edge) && Math.Abs(known.First - Math.Min(t1, t2)) + Math.Abs(known.Second - Math.Max(t1, t2)) <= 1e-6 * (to - from))
            {
                return known;
            }
        }
        var middle = new Point3D((one.X + other.X) / 2, (one.Y + other.Y) / 2, (one.Z + other.Z) / 2);
        var cut = new Cut((Edge)found.Edge.Oriented(Orientation.Forward), Math.Min(t1, t2), Math.Max(t1, t2), middle, Math.Max(tolerance, left) + _tolerance);
        _cuts.Add(cut);
        return cut;
    }

    // The nearest point of a curve of the face's parameters to one of them, scaled
    private static (double T, double Off) Foot(Sheet sheet, Curve2D curve, double first, double last, P p)
    {
        const int n = 64;
        double t = first, off = double.PositiveInfinity;
        for (int i = 0; i <= n; i++)
        {
            double at = first + (last - first) * i / n, away = Off(at);
            (t, off) = away < off ? (at, away) : (t, off);
        }
        for (double step = (last - first) / n; step > 1e-14 * (last - first); step /= 2)
        {
            double low = Math.Max(first, t - step), high = Math.Min(last, t + step), below = Off(low), above = Off(high);
            (t, off) = below < off && below <= above ? (low, below) : above < off ? (high, above) : (t, off);
        }
        return (t, off);

        double Off(double at)
        {
            Point2D c = curve.Value(at);
            return (new P(c.X * sheet.ScaleU, c.Y * sheet.ScaleV) - p).Length;
        }
    }

    // ---- parting ----

    // The faces whose creases end inside them, each parted from the end on, along the parameter nearest the way the crease was going
    private bool Parted()
    {
        foreach (Crease crease in _creases)
        {
            foreach (bool atStart in new[] { true, false })
            {
                if ((atStart ? crease.Start : crease.End) is not null)
                {
                    continue;
                }
                Sheet sheet = SheetOf(crease.Face);
                Station tip = atStart ? crease.Stations[0] : crease.Stations[^1];
                P from = Of(sheet, tip.A);
                List<(P From, P To)> made = Drawn(crease.Face, sheet);
                // Of the ways along the parameters, the one clearest of the crease's two sides; turned a little where all four meet
                // something
                if ((Clearest([0, Math.PI / 2, Math.PI, -Math.PI / 2]) ?? Clearest([0.4, 1.2, 2, 2.7, -2.7, -2, -1.2, -0.4])) is not { } part)
                {
                    return false;
                }

                (List<Station> Line, Cut End)? Clearest(double[] angles)
                {
                    (List<Station> Line, Cut End)? best = null;
                    double most = 0.1;
                    foreach (double angle in angles)
                    {
                        P way = new(Math.Cos(angle), Math.Sin(angle));
                        double clear = Clear(from, way, made);
                        if (clear > most && Part(sheet, from, way) is { } line && !Crosses(from, Of(sheet, line.Line[^1].A), made)
                            && !_cuts.Any(c => c.Edge.IsSame(line.End.Edge) && (c.One ? line.End.First <= c.First != c.KeepsBefore : line.End.First >= c.First - 1e-9 && line.End.First <= c.Second + 1e-9)))
                        {
                            (best, most) = (line, clear);
                        }
                    }
                    return best;
                }

                part.End.Cover(part.Line[^1].At);
                _cuts.Add(part.End);
                _partings.Add(new Parting(crease, atStart, part.Line, part.End));
            }
        }
        return true;
    }

    // The creases and partings of a face as lines in its parameters
    private List<(P From, P To)> Drawn(Face face, Sheet sheet)
    {
        const int n = 6;
        var lines = new List<(P, P)>();
        foreach (var (along, onA, onB) in _creases.Select(c => (c.Stations, c.Face.IsSame(face), c.Other.IsSame(face))).Concat(_partings.Select(p => (p.Stations, p.Crease.Face.IsSame(face), false))))
        {
            for (int i = 1; i < along.Count; i++)
            {
                Station a = along[i - 1], b = along[i];
                for (int k = 0; k < n; k++)
                {
                    double t = (double)k / n, u = (k + 1.0) / n, h = b.S - a.S;
                    if (onA)
                    {
                        lines.Add((Of(sheet, Cubic(a.A, a.DA, b.A, b.DA, h, t)), Of(sheet, Cubic(a.A, a.DA, b.A, b.DA, h, u))));
                    }
                    if (onB)
                    {
                        lines.Add((Of(sheet, Cubic(a.B, a.DB, b.B, b.DB, h, t)), Of(sheet, Cubic(a.B, a.DB, b.B, b.DB, h, u))));
                    }
                }
            }
        }
        return lines;
    }

    // The least angle between a way out of a point and the lines near it that end there or start there
    private double Clear(P at, P way, List<(P From, P To)> lines)
    {
        double least = Math.PI;
        foreach (var (a, b) in lines)
        {
            foreach (P end in new[] { a, b })
            {
                P on = end - at;
                if (on.Length < 0.05 * _distance && on.Length > 1e-7 * _distance)
                {
                    least = Math.Min(least, Math.Abs(Math.Atan2(way.X * on.Y - way.Y * on.X, way.X * on.X + way.Y * on.Y)));
                }
            }
        }
        return least;
    }

    // Whether a line crosses any of the others, past where it starts
    private static bool Crosses(P from, P to, List<(P From, P To)> lines)
    {
        P way = to - from;
        foreach (var (a, b) in lines)
        {
            P on = b - a, gap = a - from;
            double det = way.X * on.Y - way.Y * on.X, t = (gap.X * on.Y - gap.Y * on.X) / det, s = (gap.X * way.Y - gap.Y * way.X) / det;
            if (t is > 1e-4 and < 1 && s is >= 0 and <= 1)
            {
                return true;
            }
        }
        return false;
    }

    // A way out of the face from a point inside, or null where it meets a vertex or another crease
    private (List<Station> Line, Cut End)? Part(Sheet sheet, P from, P way)
    {
        double low = 0, high = 1e-2 * _distance;
        for (int k = 0; sheet.In(from + way * high); k++, high *= 1.2)
        {
            low = high;
            if (k > 120)
            {
                return null;
            }
        }
        for (int k = 0; k < 60; k++)
        {
            double half = (low + high) / 2;
            (low, high) = sheet.In(from + way * half) ? (half, high) : (low, half);
        }
        return low > 1e-6 * _distance && PointOn(sheet, from + way * low) is { } end && Lined(sheet, from, from + way * low) is { } line ? (line, end) : null;
    }

    private static P Of(Sheet sheet, Point2D uv) => new(uv.X * sheet.ScaleU, uv.Y * sheet.ScaleV);

    // The edge a point of the boundary is on, cut there
    private Cut? PointOn(Sheet sheet, P p)
    {
        (Edge Edge, Curve2D On, double At, double Off, double First, double Last)? best = null;
        foreach (Edge edge in sheet.Face.AllEdges())
        {
            if (Tool.Degenerated(edge) || Tool.CurveOnSurface(edge, sheet.Face, out double first, out double last) is null)
            {
                continue;
            }
            foreach (Curve2D curve in Sides(edge, sheet.Face))
            {
                if (Foot(sheet, curve, first, last, p) is var (at, off) && (best is not { } known || off < known.Off))
                {
                    best = (edge, curve, at, off, first, last);
                }
            }
        }
        if (best is not { } found || found.Off > 1e-3 * _distance || Tool.Curve(found.Edge, out _, out _) is not { } space
            || Math.Min(found.At - found.First, found.Last - found.At) < 1e-6 * (found.Last - found.First))
        {
            return null;
        }
        return new Cut((Edge)found.Edge.Oriented(Orientation.Forward), found.At, found.At, space.Value(found.At), Tool.Tolerance(found.Edge)) { On = found.On };
    }

    // What lies over an edge from where a face reached it: the other face there, or the same one at the edge's other curve
    private (Sheet Sheet, P At)? Over(Cut cut, Face from)
    {
        if (_facesOf[cut.Edge].Where(f => !f.IsSame(from)).ToList() is [var beyond, ..] others)
        {
            return others.Count == 1 && Tool.CurveOnSurface(cut.Edge, beyond, out _, out _) is { } curve
                ? (SheetOf(beyond), Of(SheetOf(beyond), curve.Value(cut.First)))
                : null;
        }
        // Of the two curves, the one it wasn't reached at
        Point2D here = cut.On!.Value(cut.First);
        return Sides(cut.Edge, from) is [var one, var other]
            ? (SheetOf(from), Of(SheetOf(from), (one.Value(cut.First).DistanceTo(here) > other.Value(cut.First).DistanceTo(here) ? one : other).Value(cut.First)))
            : null;
    }

    // A line of the face's parameters as stations its cubics fit to the tolerance
    private List<Station>? Lined(Sheet sheet, P from, P to)
    {
        P way = to - from;
        double length = way.Length;
        way *= 1 / length;
        var line = new List<Station> { At(0) };
        double step = length / 4;
        while (line[^1].S < length)
        {
            if (line.Count > 2000 || step < 1e-9 * length)
            {
                return null;
            }
            Station next = At(line[^1].S + step >= length * (1 - 1e-9) ? length : line[^1].S + step);
            if (!Agree(sheet, line[^1], next))
            {
                step /= 2;
                continue;
            }
            line.Add(next);
            step *= 1.5;
        }
        return line;

        Station At(double s)
        {
            sheet.D1(from + way * s, out Point3D at, out Vector3D dx, out Vector3D dy);
            Point2D uv = sheet.Uv(from + way * s);
            Vector2D rate = new(way.X / sheet.ScaleU, way.Y / sheet.ScaleV);
            return new Station(s, at, dx * way.X + dy * way.Y, uv, rate, uv, rate);
        }
    }

    // ---- surgery ----

    // A directed side of a loop: its edge as the face uses it, and its two ends in the face's parameters
    private sealed record Side(Edge Edge, Curve2D Curve, double First, double Last, bool Backwards)
    {
        public Vertex Start { get; } = Exploration.FirstVertex(Edge, true);

        public Vertex End { get; } = Exploration.LastVertex(Edge, true);

        public Point2D From => Curve.Value(Backwards ? Last : First);

        public Point2D To => Curve.Value(Backwards ? First : Last);

        public Point2D At(double part) => Curve.Value(Backwards ? Last + (First - Last) * part : First + (Last - First) * part);
    }

    private (Shape Shape, ShapeHistory History)? Rebuilt()
    {
        var entries = new List<ShapeHistoryEntry>();
        foreach (Crease crease in _creases)
        {
            // A vertex's tolerance is no less than its edges'
            crease.Start?.Raise(Math.Max(_edges, crease.Stations.Max(static s => s.Loose)));
            crease.End?.Raise(Math.Max(_edges, crease.Stations.Max(static s => s.Loose)));
        }
        // A cut before its twin, which has its vertex
        foreach (Cut cut in _cuts.OrderBy(c => _cuts.Any(o => o.Twin == c)))
        {
            if (cut.Vertex.IsDefault)
            {
                cut.Raise(cut.Twin?.Tolerance ?? 0);
                _builder.MakeVertex(ref cut.Vertex, cut.At, cut.Tolerance);
            }
            if (cut.Twin is { } twin)
            {
                twin.Vertex = cut.Vertex;
            }
        }
        // The edges cut: each piece kept, on every face the edge was on
        var pieces = new Dictionary<Shape, List<Edge>>(ShapeComparer.Same);
        var gone = new HashSet<Shape>(ShapeComparer.Same);
        var held = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var of in _cuts.GroupBy(c => (Shape)c.Edge, ShapeComparer.Same))
        {
            Edge edge = (Edge)of.Key;
            if (Pieces(edge, [.. of.OrderBy(static c => c.First)], gone, held) is not { } made)
            {
                return null;
            }
            pieces[edge] = made;
            entries.Add(new ShapeHistoryEntry(edge, ShapeHistoryKind.Modified, [.. made.Select(static e => (Shape)e)]));
        }
        // What lies in the fold whole goes: the edges from a vertex in it, and on from those
        for (bool more = gone.Count > 0; more;)
        {
            more = false;
            foreach (Edge edge in _facesOf.Keys.Where(e => !pieces.ContainsKey(e)).Select(static e => (Edge)e).ToList())
            {
                Exploration.Vertices(edge, out Vertex start, out Vertex end);
                if (gone.Contains(start) || gone.Contains(end))
                {
                    gone.Add(start);
                    gone.Add(end);
                    pieces[edge] = [];
                    entries.Add(new ShapeHistoryEntry(edge, ShapeHistoryKind.Removed, []));
                    more = true;
                }
            }
        }
        if (gone.Overlaps(held))
        {
            return null;
        }
        foreach (Crease crease in _creases)
        {
            Make(crease);
        }
        foreach (Parting parting in _partings)
        {
            parting.Edge = Made(parting.Crease.Face, parting.Stations, true, parting.AtStart ? parting.Crease.StartTip : parting.Crease.EndTip, parting.End.Vertex);
        }
        var faces = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        foreach (Face face in _creases.SelectMany(static c => new[] { c.Face, c.Other }).Concat(pieces.Keys.SelectMany(e => _facesOf[e])))
        {
            if (faces.ContainsKey(face))
            {
                continue;
            }
            if (Remade(face, pieces) is not { } made || made.Count == 0 && face.AllEdges().Any(e => !pieces.TryGetValue(e, out var left) || left.Count > 0))
            {
                return null;
            }
            faces[face] = made;
            entries.Add(new ShapeHistoryEntry(face, made.Count == 0 ? ShapeHistoryKind.Removed : ShapeHistoryKind.Modified, [.. made.Select(static f => (Shape)f)]));
        }
        // The solid or shell again, its other faces as they were
        if (_result.Type == ShapeKind.Shell)
        {
            return (Again(_result).AsShape().Oriented(_result.Orientation), ShapeHistory.Create(entries));
        }
        var solid = new Solid();
        _builder.MakeSolid(ref solid);
        for (var shells = new Iterator(_result, cumOri: false, cumLoc: false); shells.More(); shells.Next())
        {
            if (shells.Value().Type != ShapeKind.Shell)
            {
                return null;
            }
            _builder.Add(solid, Again(shells.Value()).AsShape().Oriented(shells.Value().Orientation));
        }
        return (solid.AsShape().Oriented(_result.Orientation), ShapeHistory.Create(entries));

        Shell Again(Shape before)
        {
            var shell = new Shell();
            _builder.MakeShell(ref shell);
            for (var each = new Iterator(before, cumOri: false, cumLoc: true); each.More(); each.Next())
            {
                if (faces.TryGetValue(each.Value(), out var made))
                {
                    foreach (Face face in made)
                    {
                        _builder.Add(shell, face.Oriented(each.Value().Orientation));
                    }
                }
                else
                {
                    _builder.Add(shell, each.Value());
                }
            }
            shell.AsShape().Closed(_result.Type == ShapeKind.Solid || Tool.IsClosed(before));
            return shell;
        }
    }

    // The pieces of an edge its cuts leave: not what lies between the two parameters that meet, nor on the fold's side of a cut one
    // side of a crease makes. The ends it loses are among the gone, those it keeps among the held
    private List<Edge>? Pieces(Edge edge, List<Cut> cuts, HashSet<Shape> gone, HashSet<Shape> held)
    {
        if (Tool.Curve(edge, out double first, out double last) is not { } curve)
        {
            return null;
        }
        Exploration.Vertices(edge, out Vertex start, out Vertex end);
        var kept = new List<(double From, Vertex A, double To, Vertex B)>();
        double from = first;
        Vertex at = start;
        // Whether the stretch from there on is kept, where the cut before says
        bool? keeps = null;
        foreach (Cut cut in cuts)
        {
            bool before = !cut.One || cut.KeepsBefore == true;
            if (cut.First < from || cut.One && cut.KeepsBefore is null || keeps is { } said && said != before)
            {
                // Two folds across each other
                return null;
            }
            if (before)
            {
                kept.Add((from, at, cut.First, cut.Vertex));
            }
            if (keeps is null)
            {
                (before ? held : gone).Add(start);
            }
            (from, at, keeps) = (cut.Second, cut.Vertex, !cut.One || !before);
        }
        if (keeps != false)
        {
            kept.Add((from, at, last, end));
        }
        (keeps != false ? held : gone).Add(end);
        var made = new List<Edge>();
        double tolerance = Tool.Tolerance(edge);
        foreach (var (a, va, b, vb) in kept)
        {
            if (!(b - a > 1e-9 * (last - first)))
            {
                return null;
            }
            var piece = new Edge();
            // A curve of its own, which doesn't cross itself: a reader that finds a piece's ends by its vertices, as of a STEP
            // file, finds two places for one on the whole curve
            Curve3D own = curve;
            if (curve is BSplineCurve3D whole)
            {
                var part = (BSplineCurve3D)whole.Copy();
                part.Segment(a, b);
                own = part;
            }
            _builder.MakeEdge(ref piece, own, tolerance);
            foreach (Face face in _facesOf[edge])
            {
                var sides = Sides(edge, face);
                if (sides.Count == 2)
                {
                    _builder.UpdateEdge(piece, sides[0], sides[1], face, tolerance);
                }
                else if (sides.Count == 1)
                {
                    _builder.UpdateEdge(piece, sides[0], face, tolerance);
                }
            }
            _builder.Range(piece, a, b);
            _builder.SameParameter(piece, true);
            _builder.SameRange(piece, true);
            _builder.Add(piece, va.AsShape().Oriented(Orientation.Forward));
            _builder.Add(piece, vb.AsShape().Oriented(Orientation.Reversed));
            made.Add(piece);
        }
        return made;
    }

    // The crease's edge, with its two curves on the face: the one kept to the left of it going forwards first
    private void Make(Crease crease)
    {
        (crease.StartTip, crease.EndTip) = (crease.Start?.Vertex ?? Tip(crease.Stations[0]), crease.End?.Vertex ?? Tip(crease.Stations[^1]));
        crease.Edge = Made(crease.Face, crease.Stations, crease.KeepsLeftOfA, crease.StartTip, crease.EndTip, crease.Between ? crease.Other : default);

        Vertex Tip(Station at)
        {
            var tip = new Vertex();
            _builder.MakeVertex(ref tip, at.At, Math.Max(_edges, at.Loose));
            return tip;
        }
    }

    private Edge Made(Face face, List<Station> s, bool leftIsA, Vertex start, Vertex end, Face other = default)
    {
        int n = s.Count;
        var space = new Point3D[2 * n];
        var a = new Point2D[2 * n];
        var b = new Point2D[2 * n];
        var knots = new double[n];
        var times = new int[n];
        for (int i = 0; i < n; i++)
        {
            knots[i] = s[i].S;
            times[i] = i == 0 || i == n - 1 ? 4 : 2;
            double before = i == 0 ? 0 : (s[i].S - s[i - 1].S) / 3, after = i == n - 1 ? 0 : (s[i + 1].S - s[i].S) / 3;
            (space[2 * i], space[2 * i + 1]) = (s[i].At.Translated(s[i].Tangent * -before), s[i].At.Translated(s[i].Tangent * after));
            (a[2 * i], a[2 * i + 1]) = (On(s[i].A, s[i].DA, -before), On(s[i].A, s[i].DA, after));
            (b[2 * i], b[2 * i + 1]) = (On(s[i].B, s[i].DB, -before), On(s[i].B, s[i].DB, after));
        }
        var edge = new Edge();
        double tolerance = Math.Max(_edges, s.Max(static at => at.Loose));
        _builder.MakeEdge(ref edge, new BSplineCurve3D(space, knots, times, 3), tolerance);
        Curve2D onA = new BSplineCurve2D(a, knots, times, 3), onB = new BSplineCurve2D(b, knots, times, 3);
        if (other.IsDefault)
        {
            (Curve2D left, Curve2D right) = leftIsA ? (onA, onB) : (onB, onA);
            _builder.UpdateEdge(edge, left, right, face, tolerance);
        }
        else
        {
            _builder.UpdateEdge(edge, onA, face, tolerance);
            _builder.UpdateEdge(edge, onB, other, tolerance);
        }
        _builder.Range(edge, knots[0], knots[^1]);
        _builder.SameParameter(edge, true);
        _builder.SameRange(edge, true);
        _builder.Add(edge, start.AsShape().Oriented(Orientation.Forward));
        _builder.Add(edge, end.AsShape().Oriented(Orientation.Reversed));
        return edge;

        static Point2D On(Point2D p, Vector2D d, double h) => new(p.X + d.X * h, p.Y + d.Y * h);
    }

    private static readonly Orientation[] Both = [Orientation.Forward, Orientation.Reversed];

    private static Orientation[] One(bool forward) => [forward ? Orientation.Forward : Orientation.Reversed];

    // A face again from the loops its edges left and its creases make in its parameters: one, or more where a crease crosses it
    private List<Face>? Remade(Face face, Dictionary<Shape, List<Edge>> pieces)
    {
        var sides = new List<Side>();
        // Each use of an edge, a seam's both
        for (var uses = new Explorer(face, ShapeKind.Edge); uses.More(); uses.Next())
        {
            Edge edge = (Edge)uses.Current();
            foreach (Edge part in pieces.TryGetValue(edge, out var cut) ? cut : [edge])
            {
                Edge used = (Edge)part.Oriented(edge.Orientation);
                if (Tool.CurveOnSurface(used, face, out double first, out double last) is not { } curve)
                {
                    return null;
                }
                sides.Add(new Side(used, curve, first, last, edge.Orientation == Orientation.Reversed));
            }
        }
        foreach (var (made, ways) in _creases.Where(c => !c.Between && c.Face.IsSame(face)).Select(static c => (c.Edge, Both))
                                              .Concat(_partings.Where(p => p.Crease.Face.IsSame(face)).Select(static p => (p.Edge, Both)))
                                              .Concat(_creases.Where(c => c.Between && c.Face.IsSame(face)).Select(static c => (c.Edge, One(c.KeepsLeftOfA))))
                                              .Concat(_creases.Where(c => c.Between && c.Other.IsSame(face)).Select(static c => (c.Edge, One(c.KeepsLeftOfB)))))
        {
            foreach (Orientation way in ways)
            {
                Edge used = (Edge)made.Oriented(way);
                sides.Add(new Side(used, Tool.CurveOnSurface(used, face, out double first, out double last)!, first, last, way == Orientation.Reversed));
            }
        }
        Sheet sheet = SheetOf(face);
        double Gap(Point2D p, Point2D q) => Math.Sqrt(Math.Pow((p.X - q.X) * sheet.ScaleU, 2) + Math.Pow((p.Y - q.Y) * sheet.ScaleV, 2));
        var loops = new List<List<Side>>();
        while (sides.Count > 0)
        {
            var loop = new List<Side> { sides[^1] };
            sides.RemoveAt(sides.Count - 1);
            while (true)
            {
                Point2D end = loop[^1].To;
                // Sides meet at a vertex; which of those there, a seam or a crease using it twice, their parameters say. Those are
                // apart by little in the parameters, but not by nothing where the face is nearly folded
                bool back = loop[^1].End.IsSame(loop[0].Start);
                double near = back ? Gap(end, loop[0].From) : double.PositiveInfinity;
                foreach (Side side in sides)
                {
                    near = side.Start.IsSame(loop[^1].End) ? Math.Min(near, Gap(end, side.From)) : near;
                }
                if (near > 0.02 * _distance)
                {
                    return null;
                }
                near = 1.5 * near + 1e-5 * _distance;
                // Of the sides that go on from here, the one furthest round to the left, so each loop holds one face
                P arriving = Leaving(loop[^1], false);
                int next = -1;
                double turn = back && Gap(end, loop[0].From) <= near ? Turn(arriving, Leaving(loop[0], true)) : double.PositiveInfinity;
                for (int i = 0; i < sides.Count; i++)
                {
                    if (sides[i].Start.IsSame(loop[^1].End) && Gap(end, sides[i].From) <= near && Turn(arriving, Leaving(sides[i], true)) is var around && around < turn)
                    {
                        (next, turn) = (i, around);
                    }
                }
                if (next < 0)
                {
                    break;
                }
                loop.Add(sides[next]);
                sides.RemoveAt(next);
            }
            loops.Add(loop);
        }

        // The way a side leaves its start, or, backwards, its end
        P Leaving(Side side, bool start)
        {
            Point2D from = side.At(start ? 0 : 1);
            P way = default;
            // A curve can start with no rate, or bend away at once
            foreach (double part in new[] { 1e-3, 1e-2, 0.1, 0.5 })
            {
                way = Of(sheet, side.At(start ? part : 1 - part)) - Of(sheet, from);
                if (way.Length > 1e-7 * _distance)
                {
                    break;
                }
            }
            return way;
        }

        // How far round clockwise a way out is from the way back, over nought
        static double Turn(P back, P on)
        {
            double angle = Math.Atan2(back.Y, back.X) - Math.Atan2(on.Y, on.X);
            angle -= 2 * Math.PI * Math.Floor(angle / (2 * Math.PI));
            return angle < 1e-9 ? 2 * Math.PI : angle;
        }

        // The outer loops go round to the left, the holes to the right, each in the least outer loop that holds it
        var outer = new List<(Point2D[] Points, double Area, Face Face)>();
        var holes = new List<(Point2D[] Points, Wire Wire)>();
        double tolerance = Tool.Tolerance(face);
        Surface? surface = Tool.Surface(face, out Placement place);
        foreach (var loop in loops)
        {
            Point2D[] points = [.. loop.SelectMany(static s => Enumerable.Range(0, 32).Select(i => s.At(i / 32.0)))];
            double area = 0;
            for (int i = 0; i < points.Length; i++)
            {
                Point2D p = points[i], q = points[(i + 1) % points.Length];
                area += (p.X * q.Y - q.X * p.Y) / 2;
            }
            var wire = new Wire();
            _builder.MakeWire(ref wire);
            foreach (Side side in loop)
            {
                _builder.Add(wire, side.Edge);
            }
            wire.AsShape().Closed(true);
            if (area > 0)
            {
                var made = new Face();
                _builder.MakeFace(ref made, surface, place, tolerance);
                _builder.Add(made, wire);
                outer.Add((points, area, made));
            }
            else
            {
                holes.Add((points, wire));
            }
        }
        foreach (var (points, wire) in holes)
        {
            Face? into = outer.Where(o => Holds(o.Points, points[points.Length / 3])).OrderBy(static o => o.Area).Select(static o => (Face?)o.Face).FirstOrDefault();
            if (into is not { } holder)
            {
                return null;
            }
            _builder.Add(holder, wire);
        }
        return [.. outer.Select(static o => o.Face)];

        static bool Holds(Point2D[] loop, Point2D p)
        {
            bool inside = false;
            for (int i = 0, j = loop.Length - 1; i < loop.Length; j = i++)
            {
                if (loop[i].Y > p.Y != loop[j].Y > p.Y && p.X < (loop[j].X - loop[i].X) * (p.Y - loop[i].Y) / (loop[j].Y - loop[i].Y) + loop[i].X)
                {
                    inside = !inside;
                }
            }
            return inside;
        }
    }
}
