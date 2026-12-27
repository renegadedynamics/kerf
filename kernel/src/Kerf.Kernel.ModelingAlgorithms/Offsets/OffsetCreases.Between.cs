// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

// A crease between two faces: a bend beside an edge moves one side of the fold past the edge, into the round join over it or the
// face beyond, while the other is still in the face that bends. There the crease is where two surfaces cross, each at a point of
// its own, and it goes over to the next face wherever either side reaches an edge.
internal sealed partial class OffsetCreases
{
    // A point of each of two faces, at one place
    private readonly record struct Two(P A, P B)
    {
        public Two Moved(double[] way, double h) => new(A + new P(way[0], way[1]) * h, B + new P(way[2], way[3]) * h);
    }

    // The rates of S_A(a) - S_B(b) by its four numbers, and its value
    private static void Equations(Sheet on, Sheet off, Two at, double[] value, double[,] rate)
    {
        on.D1(at.A, out Point3D p, out Vector3D ax, out Vector3D ay);
        off.D1(at.B, out Point3D q, out Vector3D bx, out Vector3D by);
        Vector3D gap = new(q, p);
        (value[0], value[1], value[2]) = (gap.X, gap.Y, gap.Z);
        (rate[0, 0], rate[1, 0], rate[2, 0]) = (ax.X, ax.Y, ax.Z);
        (rate[0, 1], rate[1, 1], rate[2, 1]) = (ay.X, ay.Y, ay.Z);
        (rate[0, 2], rate[1, 2], rate[2, 2]) = (-bx.X, -bx.Y, -bx.Z);
        (rate[0, 3], rate[1, 3], rate[2, 3]) = (-by.X, -by.Y, -by.Z);
    }

    // Newton's steps to where the two meet, along the plane across the way held
    private Two? Settled(Sheet on, Sheet off, Two from, double[] held)
    {
        var value = new double[3];
        var rate = new double[3, 4];
        Two at = from;
        double before = double.PositiveInfinity;
        for (int k = 0; k < 25; k++)
        {
            Equations(on, off, at, value, rate);
            var m = new double[4, 5];
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 4; j++)
                {
                    m[i, j] = rate[i, j];
                }
                m[i, 4] = -value[i];
            }
            double[] moved = [at.A.X - from.A.X, at.A.Y - from.A.Y, at.B.X - from.B.X, at.B.Y - from.B.Y];
            for (int j = 0; j < 4; j++)
            {
                m[3, j] = held[j];
                m[3, 4] -= held[j] * moved[j];
            }
            if (Solved(m) is not { } step)
            {
                return null;
            }
            double size = Math.Sqrt(step.Sum(static s => s * s));
            if (!double.IsFinite(size) || size > 0.5 * _distance)
            {
                return null;
            }
            at = at.Moved(step, 1);
            if (size <= 1e-12 * _distance || size <= 1e-8 * _distance && size >= 0.5 * before)
            {
                return at;
            }
            before = size;
        }
        return before <= 1e-7 * _distance ? at : null;
    }

    private static double[]? Way(Sheet on, Sheet off, Two at, double[]? before)
    {
        var value = new double[3];
        var rate = new double[3, 4];
        Equations(on, off, at, value, rate);
        return Free(rate, before);
    }

    private static Station? StationAt(Sheet on, Sheet off, Two at, double[] way, double s)
    {
        on.D1(at.A, out Point3D p, out Vector3D dx, out Vector3D dy);
        Vector3D moved = dx * way[0] + dy * way[1];
        double speed = moved.Magnitude;
        return !(speed > 1e-12)
            ? null
            : new Station(s, p, moved / speed, on.Uv(at.A), new Vector2D(way[0] / speed / on.ScaleU, way[1] / speed / on.ScaleV),
                          off.Uv(at.B), new Vector2D(way[2] / speed / off.ScaleU, way[3] / speed / off.ScaleV));
    }

    // Along the crease between two faces until either of its sides reaches an edge. Way +1 or -1, or 0 for whichever leads side A
    // into its face from its edge
    private Walked? Walk(Sheet on, Sheet off, Two start, double unit, int sense, bool fromEdge)
    {
        if (Way(on, off, start, null) is not { } way)
        {
            return null;
        }
        if (fromEdge)
        {
            // On the crease only to the edge's tolerance
            if (Settled(on, off, start, way) is not { } settled || Way(on, off, settled, way) is not { } onward)
            {
                return null;
            }
            (start, way) = (settled, onward);
        }
        if (sense == 0)
        {
            sense = Leads(+1) ? 1 : Leads(-1) ? -1 : 0;
            if (sense == 0)
            {
                return null;
            }
        }
        way = [.. way.Select(w => w * sense)];
        if (StationAt(on, off, start, way, 0) is not { } begin)
        {
            return null;
        }
        var stations = new List<Station> { begin };
        Two at = start;
        double h = 0.02 * unit, length = 0;
        for (int k = 0; k < 4000; k++)
        {
            if (h < Finest * unit)
            {
                return null;
            }
            if (Next(at, way, h) is not { } next)
            {
                h /= 2;
                continue;
            }
            if (!on.In(next.At.A) || !off.In(next.At.B))
            {
                double low = 0, high = h;
                Two inside = at, outside = next.At;
                for (int i = 0; i < 40 && high - low > 1e-7 * unit; i++)
                {
                    double middle = (low + high) / 2;
                    if (Next(at, way, middle) is not { } tried)
                    {
                        return null;
                    }
                    if (on.In(tried.At.A) && off.In(tried.At.B))
                    {
                        (low, inside) = (middle, tried.At);
                    }
                    else
                    {
                        (high, outside) = (middle, tried.At);
                    }
                }
                outside = Next(at, way, high + Together * unit)?.At ?? outside;
                var (exit, cut) = Reach(on, inside.A, !on.In(outside.A), off, inside.B, !off.In(outside.B));
                if (cut is not { } reached)
                {
                    return null;
                }
                if (low <= 1e-6 * unit)
                {
                    if (stations.Count == 1)
                    {
                        return null;
                    }
                    reached.Cover(stations[^1].At);
                    return new Walked(stations, reached, exit);
                }
                if (Way(on, off, inside, way) is not { } arriving || StationAt(on, off, inside, arriving, 0) is not { } end)
                {
                    return null;
                }
                end = end with { S = length + Between(stations[^1], end) };
                if (!Fits(stations[^1], end, low))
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
            if (StationAt(on, off, next.At, next.Way, 0) is not { } station)
            {
                return null;
            }
            station = station with { S = length + Between(stations[^1], station) };
            if (stations[^1].Tangent.Dot(station.Tangent) < 0.5 || !Fits(stations[^1], station, h))
            {
                h /= 2;
                continue;
            }
            Take(next);
            h *= 1.6;
        }
        return null;

        void Take((Two At, double[] Way) to)
        {
            Station s = StationAt(on, off, to.At, to.Way, 0)!;
            s = s with { S = length + Between(stations[^1], s) };
            stations.Add(s);
            (at, way, length) = (to.At, to.Way, s.S);
        }

        bool Fits(Station from, Station to, double step)
        {
            return Agree(on, from, to, 0, off) && Settled(on, off, at.Moved(way, step / 2), way) is { } half && Near(from, to, on.At(half.A));
        }

        bool Leads(int sign)
        {
            for (double step = 1e-2 * unit; step > 1e-6 * unit; step /= 4)
            {
                if (on.In(start.Moved(way, sign * step).A))
                {
                    return !on.In(start.Moved(way, -sign * step).A);
                }
            }
            return false;
        }

        (Two At, double[] Way)? Next(Two from, double[] along, double step)
        {
            return Settled(on, off, from.Moved(along, step), along) is { } to && Way(on, off, to, along) is { } onward
                   && onward.Zip(along, static (x, y) => x * y).Sum() >= 0.9
                ? (to, onward)
                : null;
        }
    }

    // How near together two sides reach their edges for it to be at once, of a unit
    private const double Together = 1e-5;

    // The cuts where one side of a crease reaches an edge, or both an edge each at once, and which
    private (int Exit, Cut? Cut) Reach(Sheet on, P a, bool outA, Sheet off, P b, bool outB)
    {
        if (outA != outB)
        {
            return outA ? (1, CutOne(on, a)) : (2, CutOne(off, b));
        }
        if (!outA || CutOne(on, a) is not { } first || CutOne(off, b) is not { } second || first == second
            || first.At.DistanceTo(second.At) > 1e-4 * _distance)
        {
            return (0, null);
        }
        if (second.Twin == first)
        {
            return (3, second);
        }
        if (first.Twin is { } other ? other != second : _creases.Any(c => c.Start == first || c.End == first || c.Start == second || c.End == second))
        {
            return (0, null);
        }
        first.Twin = second;
        first.Cover(second.At);
        return (3, first);
    }

    // Where one side of a crease reaches an edge: one already cut there, or a new cut
    private Cut? CutOne(Sheet sheet, P p)
    {
        if (PointOn(sheet, p) is not { } cut || Tool.Curve(cut.Edge, out double first, out double last) is null)
        {
            return null;
        }
        foreach (Cut known in _cuts)
        {
            if (known.One && known.Edge.IsSame(cut.Edge) && Math.Abs(known.First - cut.First) <= 1e-5 * (last - first))
            {
                return known;
            }
        }
        cut.One = true;
        _cuts.Add(cut);
        return cut;
    }

    // On over the edge that one side of a crease ended at, the other side where it was
    private bool Onward(Crease crease, bool atStart, double unit)
    {
        Cut cut = (atStart ? crease.Start : crease.End)!;
        if (_creases.Sum(c => (c.Start == cut ? 1 : 0) + (c.End == cut ? 1 : 0)) > 1)
        {
            // Another crease has come to it: the two are one
            return true;
        }
        Station at = atStart ? crease.Stations[0] : crease.Stations[^1];
        int exit = atStart ? crease.StartExit : crease.EndExit;
        (Face left, Face other, Point2D stays) = exit != 2 ? (crease.Face, crease.Other, at.B) : (crease.Other, crease.Face, at.A);
        if (Over(cut, left) is not var (on, a))
        {
            return false;
        }
        Sheet off = SheetOf(other);
        P b = Of(off, stays);
        if (exit == 3)
        {
            if (Over(cut.Twin!, other) is not { } both)
            {
                return false;
            }
            (off, b) = both;
        }
        Walked? walked;
        if (on == off)
        {
            P way = a - b, middle = (a + b) * 0.5;
            walked = Walk(on, new Pair(middle.X, middle.Y, Math.Atan2(way.Y, way.X) * unit, way.Length), unit, 0, true);
        }
        else
        {
            walked = Walk(on, off, new Two(a, b), unit, 0, true);
        }
        if (walked is not { } made)
        {
            return false;
        }
        cut.Cover(made.Stations[0].At);
        Add(on.Face, off.Face, made, cut, 0);
        return true;
    }

    // Two points at one place found from a folded point by the section of the result through it, along the way the face bends most: the
    // section goes over the edges it meets, and passes through itself where the fold's sides cross
    private (Sheet On, Sheet Off, Two? Two, Pair? Pair, double Unit)? SeedAcross(Sheet first, Point3D folded)
    {
        if (Bent(first, folded) is not { } bent)
        {
            return null;
        }
        var (middle, along, centre, across, way) = bent;
        double d = _distance;
        // A point on an edge gives a section along it: one a little way in is taken
        P aside = new P(-along.Y, along.X) * (0.02 * d);
        if (!first.In(middle + aside) || !first.In(middle - aside))
        {
            P inwards = first.In(middle + aside * 2) ? middle + aside * 2 : middle - aside * 2;
            if (!first.In(inwards))
            {
                return null;
            }
            (middle, centre) = (inwards, first.At(inwards));
        }
        Vector3D square = across.Cross(way);
        List<(double T, Sheet Sheet, P At, double X, double Y)> on = [];
        for (int side = -1; side <= 1; side += 2)
        {
            Sheet sheet = first;
            P at = middle, heading = along * side;
            double t = 0;
            int over = 0;
            for (int k = 0; k < 2000 && t < 20 * d; k++)
            {
                if (side > 0 || k > 0)
                {
                    Vector3D gap = new(centre, sheet.At(at));
                    on.Add((side * t, sheet, at, gap.Dot(across), gap.Dot(way)));
                }
                double h = Math.Clamp(0.04 * t, 1e-4 * d, 0.05 * d);
                P next = Along(sheet, at, heading, h, out P onward);
                if (sheet.In(next))
                {
                    (at, heading, t) = (next, onward, t + h);
                    continue;
                }
                double low = 0, high = h;
                for (int i = 0; i < 40; i++)
                {
                    double half = (low + high) / 2;
                    (low, high) = sheet.In(Along(sheet, at, heading, half, out _)) ? (half, high) : (low, half);
                }
                if (++over > 6 || PointOn(sheet, Along(sheet, at, heading, low, out _)) is not { } cut
                    || Over(cut, sheet.Face) is not var (beyond, across1))
                {
                    break;
                }
                (sheet, at) = (beyond, across1);
                heading = Flat(sheet, at);
                bool leads = sheet.In(Along(sheet, at, heading, 1e-3 * d, out _));
                if (leads == sheet.In(Along(sheet, at, heading * -1, 1e-3 * d, out _)))
                {
                    break;
                }
                heading = leads ? heading : heading * -1;
                t += low;
            }
        }
        on.Sort(static (a, b) => a.T.CompareTo(b.T));
        var crossings = new List<(int I, double P, int J, double Q)>();
        for (int i = 0; i + 1 < on.Count; i++)
        {
            if (on[i].Sheet != on[i + 1].Sheet)
            {
                continue;
            }
            double dx = on[i + 1].X - on[i].X, dy = on[i + 1].Y - on[i].Y;
            for (int j = i + 2; j + 1 < on.Count; j++)
            {
                double ex = on[j + 1].X - on[j].X, ey = on[j + 1].Y - on[j].Y, det = dx * ey - dy * ex, gx = on[j].X - on[i].X, gy = on[j].Y - on[i].Y;
                double p = (gx * ey - gy * ex) / det, q = (gx * dy - gy * dx) / det;
                if (p is >= 0 and <= 1 && q is >= 0 and <= 1 && on[j].Sheet == on[j + 1].Sheet)
                {
                    crossings.Add((i, p, j, q));
                }
            }
        }
        foreach (var (i, p, j, q) in crossings.OrderBy(c => on[c.J].T - on[c.I].T).Take(16))
        {
            Sheet left = on[i].Sheet, right = on[j].Sheet;
            P a = on[i].At + (on[i + 1].At - on[i].At) * p, b = on[j].At + (on[j + 1].At - on[j].At) * q;
            if (left == right)
            {
                P gap = b - a, half = (a + b) * 0.5;
                double apart = gap.Length;
                if (Settled(left, new Pair(half.X, half.Y, Math.Atan2(gap.Y, gap.X) * apart, apart), apart, [-gap.Y / apart, gap.X / apart, 0, 0]) is { } pair
                    && pair.Apart > 0.2 * apart && pair.Apart < 5 * apart)
                {
                    Split(pair, apart, out a, out b, out _);
                    if (left.In(a) && left.In(b) && _away(left.At(a)) >= d - 1e-3 * d)
                    {
                        return (left, left, null, pair with { Turn = pair.Turn / apart * pair.Apart }, pair.Apart);
                    }
                }
                continue;
            }
            left.D1(a, out _, out Vector3D ax, out Vector3D ay);
            double x = ax.Dot(square), y = ay.Dot(square), size = Math.Sqrt(x * x + y * y);
            if (size > 0 && Settled(left, right, new Two(a, b), [x / size, y / size, 0, 0]) is { } two && left.In(two.A) && right.In(two.B)
                && (two.A - a).Length < 0.1 * d && (two.B - b).Length < 0.1 * d && _away(left.At(two.A)) >= d - 1e-3 * d)
            {
                return (left, right, two, null, on[j].T - on[i].T);
            }
        }
        return null;

        // The way in the parameters that stays in the section's plane
        P Flat(Sheet sheet, P at)
        {
            sheet.D1(at, out _, out Vector3D dx, out Vector3D dy);
            P flat = new(-dy.Dot(square), dx.Dot(square));
            return flat.Length > 1e-12 ? flat * (1 / flat.Length) : new P(1, 0);
        }

        P Along(Sheet sheet, P at, P heading, double h, out P onward)
        {
            P flat = Flat(sheet, at);
            flat = flat.X * heading.X + flat.Y * heading.Y < 0 ? flat * -1 : flat;
            P half = Flat(sheet, at + flat * (h / 2));
            onward = half.X * flat.X + half.Y * flat.Y < 0 ? half * -1 : half;
            P to = at + onward * h;
            sheet.D1(to, out Point3D p, out Vector3D dx, out Vector3D dy);
            double off = new Vector3D(centre, p).Dot(square), x = dx.Dot(square), y = dy.Dot(square), size = x * x + y * y;
            return size > 1e-6 ? to - new P(x, y) * (off / size) : to;
        }
    }

    // Which side of a cut its edge keeps, from the crease that came to it: what lies on the side of the crease its face keeps
    private void Keep(Cut? cut, Crease crease, bool atStart, int exit)
    {
        if (cut is not { One: true })
        {
            return;
        }
        Keep(cut, crease, atStart, exit != 2);
        if (exit == 3)
        {
            Keep(cut.Twin!, crease, atStart, false);
        }
    }

    private void Keep(Cut cut, Crease crease, bool atStart, bool sideA)
    {
        Face face = sideA ? crease.Face : crease.Other;
        Station at = atStart ? crease.Stations[0] : crease.Stations[^1];
        Sheet sheet = SheetOf(face);
        Vector2D along = sideA ? at.DA : at.DB;
        if (cut.KeepsBefore is not null || cut.On is not { } curve)
        {
            return;
        }
        curve.D1(cut.First, out _, out Vector2D on);
        double turn = along.X * sheet.ScaleU * on.Y * sheet.ScaleV - along.Y * sheet.ScaleV * on.X * sheet.ScaleU;
        cut.KeepsBefore = turn > 0 != (sideA ? crease.KeepsLeftOfA : crease.KeepsLeftOfB);
    }
}
