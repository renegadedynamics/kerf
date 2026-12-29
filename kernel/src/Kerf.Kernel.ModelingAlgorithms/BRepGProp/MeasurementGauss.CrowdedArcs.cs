// Kerf: the part of a face's figure that one boundary arc of very many knot spans gives (not a port of an OCCT file;
// decision 89217).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Numerics;
using Kerf.Geometry;

namespace Kerf.Engine.Measurement;

internal sealed partial class MeasurementGauss
{
    // The least intervals an arc has, all told and for each V span of the surface, to be taken in runs
    private const int CrowdedFrom = 256, CrowdedForEachSpan = 8;

    // The most intervals in a run, and how much of a U span a run may cover from its first point
    private const int LongestRun = 64;
    private const double RunReach = 0.25;

    // How often an interval that misses its share is halved
    private const int MostHalvings = 16;

    // How many more points a short line, and the arc, may have than the least
    private const int MostMorePoints = 3;

    // For the tests: arcs taken in runs on this thread (counted while s_counting is set), and whether none is
    [ThreadStatic]
    internal static int s_crowded;
    [ThreadStatic]
    internal static bool s_neverCrowded;

    /// <summary>
    /// The part of the figure the arc loaded gives, taken in runs of its intervals (decision 89217). The integral over the arc of
    /// F(u, v) dv, F being the integral along U from the face's first, is over a run that of F(u0, v) dv, which depends only on
    /// the run's ends, and that of F(u, v) - F(u0, v), whose lines reach only from u0 to the arc. So the lines over the whole
    /// face are drawn for each run, not for each interval, while every interval still has points of its own. Each part is
    /// taken at an order and at half as many points again, and the differences summed are the error: of the mass and of the
    /// moments, these against the face's reach. The orders differ from
    /// one precision to the next finer, so a confirming integration isn't the same points again. Not on a plane, cylinder, cone,
    /// sphere or torus: a point on one costs less than one on the arc, so runs gain nothing, and no finer integration confirms it.
    /// </summary>
    /// <returns>False where the precision isn't met, or not in three quarters of the evaluations the ordinary integration would take: nothing
    /// is to be taken from it.</returns>
    private bool TryCrowdedArc(FaceIntegrand surface, NCollection_Array1<double> lKnots, double l1, double l2, double[] uSpans,
                               double[] vSpans, double narrowU, int uOrder, int lOrder, double share, in Point3D location, double epsilon,
                               double least, ReadOnlySpan<double> coeff, bool isByPoint, out Inertia part, out double error)
    {
        part = default;
        error = 0.0;
        int intervals = lKnots.Length() - 1;
        if (_isInf || s_neverCrowded || surface.IsElementary || intervals < CrowdedFrom || intervals < CrowdedForEachSpan * (vSpans.Length - 1) || !surface.ArcIsSpline
            || lKnots.First() != l1 || lKnots.Last() != l2)
        {
            return false;
        }

        // What each way costs, in evaluations of the surface: the ordinary one at least its two orders on every interval that moves
        // in V, over as many U spans as its lines cross; first by a few points of the arc
        int odd = RealToInt(Math.Ceiling(-Math.Log10(epsilon) - 1e-9)) % 2, order = uOrder + 2 + odd;
        int along = Math.Max(2, surface.ArcDegree + odd), near = 2;
        double perSpan = (lOrder + RealToInt(Math.Ceiling(ERROR_ALGEBR_RATIO * lOrder))) * (double)(uOrder + RealToInt(Math.Ceiling(ERROR_ALGEBR_RATIO * uOrder)));
        double perLine = order * (double)order + Half(order) * (double)Half(order);
        if (Half(order) > Gpm || Half(along + MostMorePoints) > Gpm || !surface.ArcIsPlain() || !WorthRuns(surface, lKnots, uSpans, perSpan, PerInterval(along, near), perLine))
        {
            return false;
        }

        var runs = new Runs(surface, lKnots, uSpans, vSpans, narrowU, location, isByPoint, coeff,
                            GaussRule.Of(along), GaussRule.Of(Half(along)), GaussRule.Of(near), GaussRule.Of(Half(near)));
        if (runs.Strays)
        {
            return false;
        }

        List<(int From, int To, double U0)> ends = runs.Ends();

        double ordinary = 0.0, longSpans = 0.0;
        for (int i = 1; i <= intervals; i++)
        {
            ordinary += runs.Moves(i) ? perSpan * runs.SpansTo(runs.Knots[i - 1].X) : 0.0;
        }

        foreach ((int _, int _, double u0) in ends)
        {
            longSpans += runs.SpansTo(u0);
        }

        double room = 0.75 * ordinary, spent = longSpans * perLine;
        if (intervals * PerInterval(along, near) + spent > 0.5 * ordinary)
        {
            return false;
        }

        // How large the figure is, by a few points of the long lines; and by a few of the intervals, how few points do for the short
        // lines, which every interval has: where it would take too many that is found out here, for little
        Inertia lines = default;
        foreach ((int From, int To, double U0) run in ends)
        {
            AddAndRestoreInertia(OfItsLine(runs, GaussRule.Of(3), run), ref lines);
        }

        double enough = 0.25 * share * Math.Max(least, Math.Abs(lines.Mass) * epsilon);
        int samples = Math.Min(32, intervals / 16);
        for (int more = 0; !Sampled(runs, ends, samples, enough);)
        {
            spent += samples * PerInterval(along, near);
            (along, near) = more % 2 == 0 ? (along, near + 1) : (along + 1, near);
            if (++more > 2 * MostMorePoints || spent + intervals * PerInterval(along, near) > 0.5 * ordinary)
            {
                return false;
            }

            runs = runs.With(GaussRule.Of(along), GaussRule.Of(Half(along)), GaussRule.Of(near), GaussRule.Of(Half(near)));
        }

        long before = _taken;
        double perInterval = PerInterval(along, near);
        spent += (samples + intervals) * perInterval;
        var pieces = new List<(double From, double To, double U0, int Halved, Inertia Part, double Error)>(intervals);
        foreach ((int from, int to, double u0) in ends)
        {
            for (int i = from; i < to; i++)
            {
                Inertia piece = FromItsLine(runs, lKnots[i], lKnots[i + 1], u0, out double off);
                if (_taken - before > room)
                {
                    return false;
                }

                pieces.Add((lKnots[i], lKnots[i + 1], u0, 0, piece, off));
            }
        }

        // The long lines, a few for each run, of half as many points again until each run meets its share
        var last = new Inertia[ends.Count];
        var misses = new double[ends.Count];
        Array.Fill(misses, double.PositiveInfinity);
        double fair = 0.0;
        for (int i = 0; i < ends.Count; i++)
        {
            last[i] = OfItsLine(runs, GaussRule.Of(order), ends[i]);
        }

        while (true)
        {
            order = Half(order);
            GaussRule rule = GaussRule.Of(order);
            double far = 0.0, close = 0.0;
            Inertia whole = default;
            for (int i = 0; i < ends.Count; i++)
            {
                if (misses[i] > fair)
                {
                    Inertia run = OfItsLine(runs, rule, ends[i]);
                    misses[i] = Off(run, last[i], runs.Reach);
                    last[i] = run;
                }

                far += misses[i];
                AddAndRestoreInertia(last[i], ref whole);
            }

            foreach ((double _, double _, double _, int _, Inertia piece, double off) in pieces)
            {
                AddAndRestoreInertia(piece, ref whole);
                close += off;
            }

            double allowed = share * Math.Max(least, Math.Abs(whole.Mass) * epsilon);
            if (!double.IsFinite(far + close))
            {
                return false;
            }

            // An interval long beside the rest, or a bend in the arc, in halves: the furthest off first, no more than need be
            while (close > 0.8 * allowed)
            {
                pieces.Sort((x, y) => y.Error.CompareTo(x.Error));
                int halve = 0;
                double left = close;
                for (; halve < pieces.Count && left > 0.4 * allowed; halve++)
                {
                    left -= pieces[halve].Error;
                }

                spent += 2 * halve * perInterval;
                if (spent > room)
                {
                    return false;
                }

                for (int i = 0; i < halve; i++)
                {
                    (double from, double to, double u0, int halvings, _, _) = pieces[i];
                    if (halvings == MostHalvings)
                    {
                        return false;
                    }

                    if (_taken - before > room)
                    {
                        return false;
                    }

                    double middle = 0.5 * (from + to);
                    Inertia first = FromItsLine(runs, from, middle, u0, out double e1), second = FromItsLine(runs, middle, to, u0, out double e2);
                    pieces[i] = (from, middle, u0, halvings + 1, first, e1);
                    pieces.Add((middle, to, u0, halvings + 1, second, e2));
                }

                close = 0.0;
                foreach (var piece in pieces)
                {
                    close += piece.Error;
                }
            }

            if (far + close <= allowed)
            {
                error = far + close;
                break;
            }

            fair = 0.5 * allowed / ends.Count;
            for (int i = 0; i < ends.Count; i++)
            {
                spent += misses[i] > fair ? runs.SpansTo(ends[i].U0) * (double)Half(order) * Half(order) : 0.0;
            }

            if (Half(order) > Gpm || spent > room)
            {
                return false;
            }
        }

        foreach (Inertia run in last)
        {
            AddAndRestoreInertia(run, ref part);
        }

        foreach ((double _, double _, double _, int _, Inertia piece, double _) in pieces)
        {
            AddAndRestoreInertia(piece, ref part);
        }

        if (s_counting)
        {
            s_crowded++;
        }

        return true;
    }

    // The surface's points the lines have taken, as a short line may go over several U spans
    private long _taken;

    // Whether runs would take under half the evaluations of the ordinary integration, by a few points along the arc: most arcs that
    // aren't worth it are told here, for less than the arc's own points cost
    private static bool WorthRuns(FaceIntegrand surface, NCollection_Array1<double> lKnots, double[] uSpans, double perSpan, double perInterval, double perLine)
    {
        const int Samples = 32;
        int intervals = lKnots.Length() - 1, step = intervals / Samples;
        surface.Bounds(out double u1, out double u2, out _, out _);
        double ordinary = 0.0, lines = 0.0, travel = 0.0, before = double.NaN;
        for (int i = 1; i <= Samples; i++)
        {
            int at = 1 + (i - 1) * step;
            surface.D12d(0.5 * (lKnots[at] + lKnots[at + 1]), out Point2D p, out Vector2D d);
            double u = Math.Clamp(p.X, u1, u2);
            int spans = Runs.Cell(uSpans, u) - Runs.Cell(uSpans, u1) + 1;
            ordinary += Math.Abs(d.Y) > Runs.Still ? spans * perSpan : 0.0;
            lines += spans * perLine;
            int cell = Runs.Cell(uSpans, u);
            travel += double.IsNaN(before) ? 0.0 : Math.Abs(u - before) / (RunReach * (uSpans[cell + 1] - uSpans[cell]));
            before = u;
        }

        double runs = Math.Max(travel, intervals / (double)LongestRun);
        return intervals * perInterval + runs * lines / Samples <= 0.5 * intervals * ordinary / Samples;
    }

    // Whether the short lines miss no more than that, by so many of the intervals; four times that with the few worst, as those are halved
    private bool Sampled(in Runs runs, List<(int From, int To, double U0)> ends, int samples, double enough)
    {
        var misses = new double[samples];
        int intervals = runs.L.Length() - 1, run = 0;
        for (int k = 0; k < samples; k++)
        {
            int i = 1 + (int)((k + 0.5) * intervals / samples);
            while (i >= ends[run].To)
            {
                run++;
            }

            FromItsLine(runs, runs.L[i], runs.L[i + 1], ends[run].U0, out misses[k]);
        }

        Array.Sort(misses);
        double each = enough * samples / intervals;
        return misses.Take(samples - samples / 16).Sum() <= each && misses.Sum() <= 4 * each;
    }

    // The evaluations of the surface an interval's short lines take, at both orders
    private static double PerInterval(int along, int near) => along * near + Half(along) * (double)Half(near);

    // Half as many points again
    private static int Half(int order) => (3 * order + 1) / 2;

    // How far one figure is from another: its mass, and its moments against the reach they are taken over
    private static double Off(in Inertia a, in Inertia b, double reach)
    {
        double first = Math.Max(Math.Abs(a.Ix - b.Ix), Math.Max(Math.Abs(a.Iy - b.Iy), Math.Abs(a.Iz - b.Iz)));
        double second = Math.Max(Math.Max(Math.Abs(a.Ixx - b.Ixx), Math.Max(Math.Abs(a.Iyy - b.Iyy), Math.Abs(a.Izz - b.Izz))),
                                 Math.Max(Math.Abs(a.Ixy - b.Ixy), Math.Max(Math.Abs(a.Ixz - b.Ixz), Math.Abs(a.Iyz - b.Iyz))));
        double mass = Math.Abs(a.Mass - b.Mass);
        return reach > 0 ? Math.Max(mass, Math.Max(first / reach, second / reach / reach)) : mass;
    }

    /// <summary>
    /// Adds what a face integrated across gets where one arc of its boundary doesn't quite start at the last one's end (decision
    /// 89216): the line at the step between them, by its length, which the integration along takes as nothing. Its error.
    /// </summary>
    private double Joined(FaceIntegrand surface, double[] uSpans, int order, in Point3D location, ReadOnlySpan<double> coeff, bool isByPoint, ref Inertia inertia)
    {
        double error = 0.0;
        surface.Bounds(out double u1, out double u2, out double v1, out double v2);
        foreach ((Point2D middle, double step) in surface.Joins)
        {
            double u = Math.Clamp(middle.X, u1, u2), v = Math.Clamp(middle.Y, v1, v2);
            Inertia line = Line(surface, uSpans, location, isByPoint, coeff, GaussRule.Of(Math.Min(Half(order), Gpm)), u1, u, v);
            error += Math.Abs(step * (line.Mass - Line(surface, uSpans, location, isByPoint, coeff, GaussRule.Of(order), u1, u, v).Mass));
            MultAndRestoreInertia(step, ref line);
            AddAndRestoreInertia(line, ref inertia);
        }

        return error;
    }

    // Points and weights from -1 to 1
    private readonly record struct GaussRule(double[] Points, double[] Weights)
    {
        private static readonly GaussRule[] s_rules = new GaussRule[NumericTables.GaussPointsMax() + 1];

        public int Order => Points.Length;

        public static GaussRule Of(int order)
        {
            lock (s_rules)
            {
                if (s_rules[order].Points is null)
                {
                    var points = new math_Vector(1, order);
                    var weights = new math_Vector(1, order);
                    NumericTables.GaussPoints(order, points);
                    NumericTables.GaussWeights(order, weights);
                    s_rules[order] = new GaussRule([.. Enumerable.Range(1, order).Select(i => points.Value(i))],
                                                   [.. Enumerable.Range(1, order).Select(i => weights.Value(i))]);
                }

                return s_rules[order];
            }
        }
    }

    // What every run of an arc needs
    private readonly ref struct Runs
    {
        // An arc slower than this in V is left out by the ordinary integration as nought (EPS_PARAM)
        public const double Still = 1e-12;

        public readonly FaceIntegrand Surface;
        public readonly NCollection_Array1<double> L;
        public readonly double[] USpans, VSpans;
        public readonly double NarrowU, U1, U2, V1, V2, Reach;
        public readonly Point3D Location;
        public readonly bool IsByPoint;
        public readonly ReadOnlySpan<double> Coeff;
        public readonly GaussRule Along, AlongMore, Near, NearMore;

        // The arc's points at its knots and between them, within the face's bounds
        public readonly Point2D[] Knots, Middles;
        public readonly bool Strays;
        private readonly bool[] _moves;

        public Runs(FaceIntegrand surface, NCollection_Array1<double> l, double[] uSpans, double[] vSpans, double narrowU, in Point3D location,
                    bool isByPoint, ReadOnlySpan<double> coeff, GaussRule along, GaussRule alongMore, GaussRule near, GaussRule nearMore)
        {
            (Surface, L, USpans, VSpans, NarrowU, Location, IsByPoint) = (surface, l, uSpans, vSpans, narrowU, location, isByPoint);
            Coeff = coeff;
            (Along, AlongMore, Near, NearMore) = (along, alongMore, near, nearMore);
            surface.Bounds(out U1, out U2, out V1, out V2);
            int intervals = l.Length() - 1;
            Knots = new Point2D[intervals + 1];
            Middles = new Point2D[intervals];
            _moves = new bool[intervals];
            for (int i = 0; i <= intervals; i++)
            {
                Kerf.Cancellation.ThrowIfRequested();
                Knots[i] = Inside(l[i + 1], out Vector2D d, out bool strays);
                Strays |= strays;
                bool moves = Math.Abs(d.Y) > Still;
                if (i < intervals)
                {
                    Middles[i] = Inside(0.5 * (l[i + 1] + l[i + 2]), out d, out strays);
                    Strays |= strays;
                    _moves[i] = moves || Math.Abs(d.Y) > Still;
                }
            }

            // How far the face goes from the point its moments are about
            Reach = 0.0;
            for (int i = 0; i <= intervals; i += Math.Max(1, intervals / 16))
            {
                for (int k = 0; k <= 2; k++)
                {
                    surface.Normal(U1 + 0.5 * k * (Knots[i].X - U1), Knots[i].Y, out Point3D p, out _);
                    Reach = Math.Max(Reach, p.DistanceTo(location));
                }
            }
        }

        private Runs(Runs from, GaussRule along, GaussRule alongMore, GaussRule near, GaussRule nearMore)
        {
            this = from;
            (Along, AlongMore, Near, NearMore) = (along, alongMore, near, nearMore);
        }

        // The same with other orders on the short lines
        public Runs With(GaussRule along, GaussRule alongMore, GaussRule near, GaussRule nearMore) => new(this, along, alongMore, near, nearMore);

        public Point2D Inside(double l, out Vector2D d) => Inside(l, out d, out _);

        // And whether it is past them by more than rounding
        private Point2D Inside(double l, out Vector2D d, out bool strays)
        {
            Surface.D12d(l, out Point2D p, out d);
            var inside = new Point2D(Math.Clamp(p.X, U1, U2), Math.Clamp(p.Y, V1, V2));
            strays = Math.Abs(p.X - inside.X) > FaceIntegrand.Rounding * (U2 - U1) || Math.Abs(p.Y - inside.Y) > FaceIntegrand.Rounding * (V2 - V1);
            return inside;
        }

        // Whether the interval from knot i, counted from 1, moves in V
        public bool Moves(int i) => _moves[i - 1];

        // The U spans a line from the face's first U to u goes over
        public int SpansTo(double u) => u - U1 < NarrowU ? 0 : Cell(USpans, u) - Cell(USpans, U1) + 1;

        // The runs, by their first and last knots counted from 1, and the line of each: within one V span, and near their first point
        // in U
        public List<(int From, int To, double U0)> Ends()
        {
            var ends = new List<(int, int, double)>();
            int intervals = Middles.Length;
            for (int from = 0; from < intervals;)
            {
                double u = Knots[from].X;
                int span = Cell(USpans, u), cell = Cell(VSpans, Middles[from].Y), to = from + 1;
                double reach = RunReach * (USpans[span + 1] - USpans[span]);
                while (to < intervals && to - from < LongestRun && Math.Abs(Knots[to].X - u) <= reach && Math.Abs(Knots[to + 1].X - u) <= reach
                       && Cell(VSpans, Middles[to].Y) == cell)
                {
                    to++;
                }

                ends.Add((from + 1, to + 1, Knots[(from + to) / 2].X));
                from = to;
            }

            return ends;
        }

        public static int Cell(double[] spans, double at)
        {
            int found = Array.BinarySearch(spans, at);
            return Math.Clamp(found >= 0 ? found : ~found - 1, 0, spans.Length - 2);
        }
    }

    // An interval's part from its run's line u0 to the arc
    private Inertia FromItsLine(in Runs runs, double from, double to, double u0, out double error)
    {
        Kerf.Cancellation.ThrowIfRequested();
        Inertia less = Taken(runs, runs.Along, runs.Near), more = Taken(runs, runs.AlongMore, runs.NearMore);
        error = Off(more, less, runs.Reach);
        return more;

        Inertia Taken(in Runs runs, in GaussRule along, in GaussRule near)
        {
            Inertia part = default;
            double middle = 0.5 * (from + to), half = 0.5 * (to - from);
            for (int g = 0; g < along.Order; g++)
            {
                Point2D p = runs.Inside(middle + half * along.Points[g], out Vector2D d);
                double w = d.Y * half * along.Weights[g];
                if (w == 0.0)
                {
                    continue;
                }

                Inertia line = Line(runs.Surface, runs.USpans, runs.Location, runs.IsByPoint, runs.Coeff, near, u0, p.X, p.Y);
                MultAndRestoreInertia(w, ref line);
                AddAndRestoreInertia(line, ref part);
            }

            return part;
        }
    }

    // A run's part from the face's first U to its line
    private Inertia OfItsLine(in Runs runs, in GaussRule rule, (int From, int To, double U0) run)
    {
        Inertia part = default;
        double va = runs.Knots[run.From - 1].Y, vb = runs.Knots[run.To - 1].Y;
        if (va == vb || run.U0 - runs.U1 < runs.NarrowU)
        {
            return part;
        }

        // Across, D12d gives the boundary's step the other way round, as its loop runs in the parameters changed over
        double middle = 0.5 * (va + vb), half = 0.5 * (vb - va), way = runs.Surface.Across ? -half : half;
        for (int g = 0; g < rule.Order; g++)
        {
            Kerf.Cancellation.ThrowIfRequested();
            Inertia line = Line(runs.Surface, runs.USpans, runs.Location, runs.IsByPoint, runs.Coeff, rule, runs.U1, run.U0, middle + half * rule.Points[g]);
            MultAndRestoreInertia(way * rule.Weights[g], ref line);
            AddAndRestoreInertia(line, ref part);
        }

        return part;
    }

    // The integral along U from ua to ub at v, broken at the surface's U spans
    private Inertia Line(FaceIntegrand surface, double[] uSpans, in Point3D location, bool isByPoint, ReadOnlySpan<double> coeff, in GaussRule rule,
                         double ua, double ub, double v)
    {
        Inertia line = default;
        double lo = Math.Min(ua, ub), hi = Math.Max(ua, ub), a = lo;
        int next = Array.BinarySearch(uSpans, lo);
        next = next >= 0 ? next + 1 : ~next;
        while (a < hi)
        {
            double b = next < uSpans.Length ? Math.Min(uSpans[next++], hi) : hi;
            double middle = 0.5 * (a + b), half = 0.5 * (b - a), signed = ub < ua ? -half : half;
            _taken += rule.Order;
            for (int g = 0; g < rule.Order; g++)
            {
                surface.Normal(middle + half * rule.Points[g], v, out Point3D point, out Vector3D normal);
                double w = signed * rule.Weights[g];
                if (_type == BRepGProp_GaussType.Vinert)
                {
                    ComputeVInertiaOfElementaryPart(point, normal, location, w, coeff, isByPoint, ref line);
                }
                else
                {
                    ComputeSInertiaOfElementaryPart(point, normal, location, w, ref line);
                }
            }

            a = b;
        }

        return line;
    }
}
