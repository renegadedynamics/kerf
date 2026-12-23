// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Geometry;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decisions 83202 to 83204): what a sweep does between its sections and past them, and where its rail turns it over,
/// measured on the sweep's own laws before it is built (<see cref="Sweeps.Measure"/>).
/// </summary>
internal static class SweepBetween
{
    // The samples along each stretch between two breaks (a section's place, or a knot of the surface through the sections),
    // the points across each of its spans across the sections, and the golden-section steps about each peak
    private const int Along = 8;
    private const int Across = 8;

    // The least points across a section with a curve in it: a circle's width read from as many is 0.03% short
    private const int LeastAcross = 128;
    private const int GoldenSteps = 24;

    // A sample's share under this isn't refined: a fifth of the least a caller warns of
    private const double Worth = 2e-3;

    /// <summary>What the sweep does through its sections; null for one section, or where its sections' law isn't made.</summary>
    public static SweepThrough? Through(MakePipeShell pipe, LocationLaw location, bool square, bool mitered)
    {
        if (pipe.ThroughSections is not var (law, given))
        {
            return null;
        }

        IReadOnlyList<double> places = law.Places;
        location.CurvilinearBounds(location.LawCount, out _, out double length);
        bool closed = location.IsClosed();
        double before = closed ? 0 : Math.Max(0, places[0]), after = closed ? 0 : Math.Max(0, length - places[^1]);
        if (!law.IsUClosed)
        {
            // Open sections bound nothing: only how far they run on is told
            return new SweepThrough(before, after, [], Angle.FromRadians(0), Origin(location, places[0]));
        }

        BSplineSurface surface = law.Carried;
        double[] across = Samples(surface);
        double[] knots = [.. surface.VKnots.Where(k => k > places[0] && k < places[^1])];
        Slice At(double v)
        {
            Vector3D along = square ? new Vector3D(0, 0, 1) : LocalTangent(location, v);
            return new Slice(surface, across, v, along);
        }

        var spans = ImmutableArray.CreateBuilder<SweepSpan>(places.Count - 1);
        double lean = 0;
        double leanAt = places[0];
        Slice start = At(places[0]);
        for (int k = 0; k + 1 < places.Count; k++)
        {
            Slice end = At(places[k + 1]);
            var (swell, swellAt) = (0.0, places[k]);
            var (pinch, pinchAt) = (0.0, places[k]);
            double[] breaks = [places[k], .. knots.Where(x => x > places[k] && x < places[k + 1]), places[k + 1]];
            var at = new List<double>();
            for (int b = 0; b + 1 < breaks.Length; b++)
            {
                for (int i = 0; i < Along; i++)
                {
                    at.Add(breaks[b] + (breaks[b + 1] - breaks[b]) * i / Along);
                }
            }

            at.Add(places[k + 1]);
            Slice[] slices = [.. at.Select((v, i) => i == 0 ? start : i == at.Count - 1 ? end : At(v))];
            // In a frame that turns by itself, two outlines alike are meant to stay as they are
            bool alike = !square && start.Alike(end);
            Peak(v => At(v).Swell(start, end, alike), i => slices[i].Swell(start, end, alike), ref swell, ref swellAt);
            Peak(v => At(v).Pinch(start, end), i => slices[i].Pinch(start, end), ref pinch, ref pinchAt);
            if (!square)
            {
                // Past the more tilted of the two sections as they were given
                double own = Math.Max(start.Lean, end.Lean);
                Peak(v => Math.Max(0, At(v).Lean - own), i => Math.Max(0, slices[i].Lean - own), ref lean, ref leanAt);
            }

            spans.Add(new SweepSpan(given[k], given[k + 1], Stray(swell, swellAt, true), Stray(pinch, pinchAt, false),
                                    Angle.FromRadians(Math.Abs(start.TurnTo(end)))));
            start = end;
            continue;

            void Peak(Func<double, double> share, Func<int, double> sampled, ref double largest, ref double place)
            {
                for (int i = 1; i + 1 < at.Count; i++)
                {
                    double here = sampled(i);
                    if (here > largest)
                    {
                        (largest, place) = (here, at[i]);
                    }

                    if (here > Worth && here >= sampled(i - 1) && here >= sampled(i + 1))
                    {
                        var (found, where) = Golden(share, at[i - 1], at[i + 1]);
                        if (found > largest)
                        {
                            (largest, place) = (found, where);
                        }
                    }
                }
            }

            SweepStray Stray(double share, double v, bool swells)
            {
                Slice first = slices[0], made = At(v), last = slices[^1];
                bool width = swells ? made.WidthSwell(first, last) >= share * (1 - 1e-6) : made.WidthPinch(first, last) >= share * (1 - 1e-6);
                return width
                    ? new SweepStray(share, SweepSize.Width, swells ? made.Widest : made.Narrowest, swells ? first.Widest : first.Narrowest,
                                     swells ? last.Widest : last.Narrowest, v, Origin(location, v))
                    : new SweepStray(share, SweepSize.Area, made.Area, first.Area, last.Area, v, Origin(location, v));
            }
        }

        return new SweepThrough(before, after, spans.MoveToImmutable(), Angle.FromRadians(lean), Origin(location, leanAt))
        {
            Crease = closed ? Crease(location, surface, across, places[0], places[^1], length) : null,
            Carried = new SweepCarried(surface, [.. places], given, location, mitered, length),
        };
    }

    // How far the outline's points turn, along the path, from the sweep's end to its start. A point p of the frame goes
    // along by the frame's own motion, the same on both sides, and by the outline's changing, which isn't
    private static SweepCrease Crease(LocationLaw location, BSplineSurface surface, double[] across, double first, double last, double length)
    {
        double step = 1e-4 * length;
        Transform3D frame = At(0), next = At(step), after = At(2 * step);
        double largest = 0;
        Point3D where = Point3D.Origin;
        foreach (double u in across)
        {
            // A hair inside each end: the surface is marked periodic, so at its end it answers for its start
            var starting = surface.EvalD1(u, first + 1e-9 * length);
            Vector3D ending = surface.EvalD1(u, last - 1e-9 * length).D1V;
            Point3D p = starting.Point;
            Point3D here = p.Transformed(frame);
            Vector3D carried = (new Vector3D(here, p.Transformed(next)) * 4 - new Vector3D(here, p.Transformed(after))) / (2 * step);
            Vector3D leaving = carried + Turned(starting.D1V), arriving = carried + Turned(ending);
            double angle = Math.Atan2(arriving.Cross(leaving).Magnitude, arriving.Dot(leaving));
            if (angle > largest)
            {
                (largest, where) = (angle, here);
            }
        }

        return new SweepCrease(Angle.FromRadians(largest), where);

        Transform3D At(double s)
        {
            double u = 0;
            location.Parameter(s, out int index, ref u);
            return location.Frame(index, u);
        }

        Vector3D Turned(Vector3D v) => Column(frame, 1) * v.X + Column(frame, 2) * v.Y + Column(frame, 3) * v.Z;
    }

    internal static (double Value, double At) Golden(Func<double, double> f, double a, double b, int steps = GoldenSteps)
    {
        double ratio = (Math.Sqrt(5) - 1) / 2;
        double c = b - ratio * (b - a), d = a + ratio * (b - a), fc = f(c), fd = f(d);
        for (int i = 0; i < steps; i++)
        {
            if (fc > fd)
            {
                (b, d, fd) = (d, c, fc);
                c = b - ratio * (b - a);
                fc = f(c);
            }
            else
            {
                (a, c, fc) = (c, d, fd);
                d = a + ratio * (b - a);
                fd = f(d);
            }
        }

        return fc > fd ? (fc, c) : (fd, d);
    }

    // The parameters across the sections: every knot, and points between, so that no span is passed over
    internal static double[] Samples(BSplineSurface surface)
    {
        double[] knots = [.. surface.UKnots];
        int each = surface.UDegree < 2 ? 1 : Math.Max(Across, (LeastAcross + knots.Length - 2) / (knots.Length - 1));
        var samples = new List<double>((knots.Length - 1) * each);
        for (int i = 0; i + 1 < knots.Length; i++)
        {
            for (int j = 0; j < each; j++)
            {
                samples.Add(knots[i] + (knots[i + 1] - knots[i]) * j / each);
            }
        }

        return [.. samples];
    }

    internal static Vector3D LocalTangent(LocationLaw location, double abscissa)
    {
        double u = 0;
        location.Parameter(abscissa, out int index, ref u);
        if (index == 0 || location.Tangent(index, u) is not { Magnitude: > 0 } tangent)
        {
            return new Vector3D(0, 0, 1);
        }

        Transform3D frame = location.Frame(index, u);
        tangent = tangent.Normalized();
        return new Vector3D(tangent.Dot(Column(frame, 1)), tangent.Dot(Column(frame, 2)), tangent.Dot(Column(frame, 3)));
    }

    internal static Point3D Origin(LocationLaw location, double abscissa)
    {
        double u = 0;
        location.Parameter(abscissa, out int index, ref u);
        if (index == 0)
        {
            index = location.LawCount;
            location.Law(index).GetDomain(out _, out u);
        }

        Transform3D frame = location.Frame(index, u);
        return new Point3D(frame.Value(1, 4), frame.Value(2, 4), frame.Value(3, 4));
    }

    private static Vector3D Column(in Transform3D frame, int column) => new(frame.Value(1, column), frame.Value(2, column), frame.Value(3, column));

    // The sweep's outline at one place along the path, seen along the path
    private sealed class Slice
    {
        private readonly (double X, double Y)[] _points;
        private readonly (double X, double Y)[] _hull;
        private readonly (double X, double Y) _narrow;

        public Slice(BSplineSurface surface, double[] across, double v, Vector3D along)
        {
            // Two axes square to the path, the frame's own where the path runs along its third
            Vector3D x = Math.Abs(along.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
            x = (x - along * x.Dot(along)).Normalized();
            Vector3D y = along.Cross(x);
            var outline = (BSplineCurve3D)surface.VIsoCurve(v);
            _points = new (double, double)[across.Length];
            Vector3D normal = default;
            Vector3D first = default, previous = default;
            for (int i = 0; i < across.Length; i++)
            {
                Vector3D p = new(Point3D.Origin, outline.Value(across[i]));
                _points[i] = (p.Dot(x), p.Dot(y));
                if (i == 0)
                {
                    first = p;
                }
                else
                {
                    normal += (previous - first).Cross(p - first);
                }

                previous = p;
            }

            Area = Math.Abs(normal.Dot(along)) / 2;
            Lean = normal.Magnitude > 0 ? Math.Atan2(normal.Cross(along).Magnitude, Math.Abs(normal.Dot(along))) : 0;
            _hull = Hull(_points);
            (Narrowest, Widest, _narrow) = Widths(_hull);
        }

        public double Area { get; }

        public double Narrowest { get; }

        public double Widest { get; }

        // The angle between the outline's own normal and the path
        public double Lean { get; }

        // The same size as another, in area and across
        public bool Alike(Slice other)
        {
            const double same = 1e-3;
            return Math.Abs(Area - other.Area) <= same * Area && Math.Abs(Widest - other.Widest) <= same * Widest
                   && Math.Abs(Narrowest - other.Narrowest) <= same * Widest;
        }

        // How far past the larger of its two sections it is, across or as the side of a square of its area. Not where no
        // width in any one direction passes both sections' there: a wide section turning tall is bigger half-way by nature;
        // unless the two are the same outline, <paramref name="alike"/>, which only the frame turns
        public double Swell(Slice first, Slice last, bool alike)
        {
            double area = Math.Max(first.Area, last.Area);
            double share = Math.Max(area > 0 ? Math.Sqrt(Area / area) - 1 : 0, WidthSwell(first, last));
            if (!(share > 0) || alike)
            {
                return Math.Max(0, share);
            }

            const int directions = 18;
            double most = 0;
            for (int i = 0; i < directions + 2; i++)
            {
                (double X, double Y) d = i < directions ? (Math.Cos(Math.PI * i / directions), Math.Sin(Math.PI * i / directions))
                    : i == directions ? first._narrow : last._narrow;
                double widest = Math.Max(first.Width(d), last.Width(d));
                most = Math.Max(most, widest > 0 ? Width(d) / widest - 1 : 0);
            }

            return most >= share / 4 ? share : 0;
        }

        public double Pinch(Slice first, Slice last)
        {
            double area = Math.Min(first.Area, last.Area);
            return Math.Max(0, Math.Max(area > 0 ? 1 - Math.Sqrt(Area / area) : 0, WidthPinch(first, last)));
        }

        public double WidthSwell(Slice first, Slice last)
        {
            double widest = Math.Max(first.Widest, last.Widest);
            return widest > 0 ? Widest / widest - 1 : 0;
        }

        public double WidthPinch(Slice first, Slice last)
        {
            double narrowest = Math.Min(first.Narrowest, last.Narrowest);
            return narrowest > 0 ? 1 - Narrowest / narrowest : 0;
        }

        // The turn that carries this outline's points nearest the other's, each about its middle
        public double TurnTo(Slice other)
        {
            var (ax, ay) = Middle(_points);
            var (bx, by) = Middle(other._points);
            double cross = 0, dot = 0;
            for (int i = 0; i < _points.Length; i++)
            {
                double x0 = _points[i].X - ax, y0 = _points[i].Y - ay, x1 = other._points[i].X - bx, y1 = other._points[i].Y - by;
                cross += x0 * y1 - y0 * x1;
                dot += x0 * x1 + y0 * y1;
            }

            return cross == 0 && dot == 0 ? 0 : Math.Atan2(cross, dot);
        }

        private double Width((double X, double Y) d)
        {
            double low = double.PositiveInfinity, high = double.NegativeInfinity;
            foreach (var (x, y) in _hull)
            {
                double t = x * d.X + y * d.Y;
                low = Math.Min(low, t);
                high = Math.Max(high, t);
            }

            return high - low;
        }

        private static (double X, double Y) Middle((double X, double Y)[] points) => (points.Average(static p => p.X), points.Average(static p => p.Y));

        // The convex hull, counter-clockwise (a monotone chain)
        private static (double X, double Y)[] Hull((double X, double Y)[] points)
        {
            (double X, double Y)[] sorted = [.. points.Distinct().Order()];
            if (sorted.Length < 3)
            {
                return sorted;
            }

            var hull = new List<(double X, double Y)>(sorted.Length + 1);
            for (int pass = 0; pass < 2; pass++)
            {
                int floor = hull.Count;
                foreach (var p in pass == 0 ? sorted : sorted.Reverse())
                {
                    while (hull.Count >= floor + 2 && Turn(hull[^2], hull[^1], p) <= 0)
                    {
                        hull.RemoveAt(hull.Count - 1);
                    }

                    hull.Add(p);
                }

                hull.RemoveAt(hull.Count - 1);
            }

            return [.. hull];
        }

        private static double Turn((double X, double Y) a, (double X, double Y) b, (double X, double Y) c) =>
            (b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X);

        // The least width, square to one of the hull's sides, its direction, and the greatest, between two of its corners
        private static (double Least, double Most, (double X, double Y) Direction) Widths((double X, double Y)[] hull)
        {
            int n = hull.Length;
            double least = double.PositiveInfinity, most = 0;
            (double X, double Y) direction = (1, 0);
            if (n < 3)
            {
                return (0, n == 2 ? Math.Sqrt(Square(hull[0], hull[1])) : 0, direction);
            }

            int far = 1;
            for (int i = 0; i < n; i++)
            {
                var (a, b) = (hull[i], hull[(i + 1) % n]);
                for (int steps = 0; steps < n && Turn(a, b, hull[(far + 1) % n]) > Turn(a, b, hull[far]); steps++)
                {
                    far = (far + 1) % n;
                }

                double side = Math.Sqrt(Square(a, b));
                double width = Turn(a, b, hull[far]) / side;
                if (width < least)
                {
                    (least, direction) = (width, ((a.Y - b.Y) / side, (b.X - a.X) / side));
                }

                // The furthest two corners are ends of a side and the corner furthest from it, or that corner's neighbor
                most = Math.Max(most, Math.Max(Square(a, hull[far]), Square(b, hull[far])));
                most = Math.Max(most, Math.Max(Square(a, hull[(far + 1) % n]), Square(b, hull[(far + 1) % n])));
            }

            return (least, Math.Sqrt(most), direction);
        }

        private static double Square((double X, double Y) a, (double X, double Y) b) => (a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y);
    }

    // ---- a rail passing near the path ----

    // A section turned over: by a quarter turn or more, within its own reach along the path. Where a quarter turn takes the
    // reach, the section's furthest point moves π/2 times as fast round the path as along it
    private const double TurnedOver = Math.PI / 2;
    private const double WithinReach = 1;

    // The turn between two edges of the path past which their join is a corner, a sweep's own where it's given none
    private const double Corner = 1e-2;

    // An edge of the path with its rail
    private sealed record RailEdge(int Index, LocationGuide Law, PathLength Path, double First, double Last, double From, double To)
    {
        public double Parameter(double s) =>
            s <= From ? First : s >= To ? Last : ParameterAt(Path, First, Last, (s - From) / (To - From));
    }

    /// <summary>
    /// Where the rail passes so near the path that the section turns over: by 90° or more within its reach, the rail there
    /// nearer the path than half its furthest; null for nowhere. Edges that meet without a corner are followed as one, round a
    /// closed path too. The rail's point moves at most as fast, for each length of the path, as the rail is long to it, and
    /// the path's by one, so between two samples the distance has a least, and a stretch is halved until that least is too
    /// much to turn the section so, or it is a quarter of the reach.
    /// </summary>
    public static SweepRailPass? RailPass(LocationLaw location, double reach, double railLength)
    {
        location.CurvilinearBounds(location.LawCount, out _, out double length);
        if (!(reach > 0) || !(length > 0) || !(railLength > 0))
        {
            return null;
        }

        int count = location.LawCount;
        var edges = new RailEdge[count];
        for (int i = 1; i <= count; i++)
        {
            if (location.Law(i) is not LocationGuide law || law.GetCurve() is not { } curve)
            {
                return null;
            }

            location.CurvilinearBounds(i, out double from, out double to);
            law.GetDomain(out double first, out double last);
            edges[i - 1] = new RailEdge(i, law, new PathLength(curve, first, last), first, last, from, to);
        }

        // Runs of edges with no corner between them; round a closed path without a corner where it starts, the run ending
        // there goes on through the run starting there
        bool Smooth(RailEdge a, RailEdge b) =>
            location.Tangent(a.Index, a.Last) is { Magnitude: > 0 } arriving && location.Tangent(b.Index, b.First) is { Magnitude: > 0 } leaving
            && Math.Atan2(arriving.Cross(leaving).Magnitude, arriving.Dot(leaving)) < Corner;
        var runs = new List<List<(RailEdge Edge, double Shift)>> { new() { (edges[0], 0) } };
        for (int i = 1; i < count; i++)
        {
            if (Smooth(edges[i - 1], edges[i]))
            {
                runs[^1].Add((edges[i], 0));
            }
            else
            {
                runs.Add([(edges[i], 0)]);
            }
        }

        if (location.IsClosed() && Smooth(edges[^1], edges[0]))
        {
            var starting = runs[0].Select(e => (e.Edge, length)).ToList();
            runs[^1].AddRange(starting);
            if (runs.Count > 1)
            {
                runs.RemoveAt(0);
            }
        }

        // Turning at most as fast as the rail's point goes round at its distance, a quarter turn within the window needs this
        double speed = 1 + railLength / length, window = WithinReach * reach, near = speed * window / TurnedOver;
        SweepRailPass? sharpest = null;
        foreach (var run in runs)
        {
            sharpest = Passing(location, run, speed, window, near, length, sharpest);
        }

        return sharpest;
    }

    private static SweepRailPass? Passing(LocationLaw location, List<(RailEdge Edge, double Shift)> run, double speed, double window, double near,
                                          double length, SweepRailPass? sharpest)
    {
        double start = run[0].Edge.From + run[0].Shift, end = run[^1].Edge.To + run[^1].Shift;
        (RailEdge Edge, double U) At(double s)
        {
            var (edge, shift) = run.First(e => s <= e.Edge.To + e.Shift || ReferenceEquals(e.Edge, run[^1].Edge) && e.Shift == run[^1].Shift);
            return (edge, edge.Parameter(s - shift));
        }

        static Point3D On(in Transform3D frame) => new(frame.Value(1, 4), frame.Value(2, 4), frame.Value(3, 4));
        double OffAt(RailEdge edge, double u)
        {
            Transform3D frame = location.Frame(edge.Index, u);
            return edge.Law.FacedPoint.DistanceTo(On(frame));
        }

        double Off(double s)
        {
            var (edge, u) = At(s);
            return OffAt(edge, u);
        }

        const int samples = 64;
        var at = new List<(double S, double Off)>(run.Count * samples + 1);
        foreach (var (edge, shift) in run)
        {
            for (int j = at.Count == 0 ? 0 : 1; j <= samples; j++)
            {
                double u = edge.First + (edge.Last - edge.First) * j / samples;
                at.Add((shift + (j == samples ? edge.To : edge.From + edge.Path.At(u) / edge.Path.Total * (edge.To - edge.From)), OffAt(edge, u)));
            }
        }

        double half = at.Max(static a => a.Off) / 2, limit = Math.Min(near, half);
        var places = new List<(double S, double Off)>();
        var stack = new Stack<((double S, double Off) A, (double S, double Off) B)>();
        for (int j = at.Count - 1; j > 0; j--)
        {
            stack.Push((at[j - 1], at[j]));
        }

        while (stack.Count > 0)
        {
            var (a, b) = stack.Pop();
            double least = (a.Off + b.Off - speed * (b.S - a.S)) / 2;
            if (least >= limit)
            {
                continue;
            }

            if (b.S - a.S > window / 4)
            {
                double s = (a.S + b.S) / 2;
                var middle = (s, Off(s));
                stack.Push((middle, b));
                stack.Push((a, middle));
                continue;
            }

            if (places.Count == 0 || places[^1].S < a.S)
            {
                places.Add(a);
            }

            places.Add(b);
        }

        for (int j = 0; j < places.Count; j++)
        {
            double low = j > 0 ? places[j - 1].S : places[j].S, high = j + 1 < places.Count ? places[j + 1].S : places[j].S;
            if ((j > 0 && places[j - 1].Off < places[j].Off) || (j + 1 < places.Count && places[j + 1].Off < places[j].Off)
                || high - low > window)
            {
                continue;
            }

            var (closest, s) = high > low ? Golden(x => -Off(x), low, high) : (-places[j].Off, places[j].S);
            if (-closest > places[j].Off)
            {
                (closest, s) = (-places[j].Off, places[j].S);
            }

            // The places are only those the bound didn't rule out: a rail going round at one distance passes nowhere
            if (-closest < half && Turned(s) is { } turned && (sharpest is null || turned.Within < sharpest.Within * (1 - 1e-9)))
            {
                var (edge, u) = At(s);
                sharpest = new SweepRailPass(Angle.FromRadians(turned.Turn), turned.Within, -closest, s > length ? s - length : s,
                                             On(location.Frame(edge.Index, u)));
            }
        }

        return sharpest;

        // The turn about the closest point against the least the path's bending makes: places nearer and nearer it, so
        // that a turn however sudden is followed round; and the least stretch about it that holds a quarter turn
        (double Turn, double Within)? Turned(double center)
        {
            const int halvings = 24;
            var steps = new List<double>();
            for (int k = 0; k <= halvings; k++)
            {
                steps.Add(-window / 2 * Math.Pow(2, -k));
            }

            for (int k = halvings; k >= 0; k--)
            {
                steps.Add(window / 2 * Math.Pow(2, -k));
            }

            var turns = new double[steps.Count];
            double total = 0;
            Vector3D normal = default, tangent = default;
            Point3D point = default;
            bool started = false;
            for (int k = 0; k < steps.Count; k++)
            {
                var (edge, u) = At(Math.Clamp(center + steps[k], start, end));
                Transform3D frame = location.Frame(edge.Index, u);
                Point3D here = On(frame);
                Vector3D along = (location.Tangent(edge.Index, u) ?? Column(frame, 3)).Normalized();
                Vector3D facing = Column(frame, 1);
                facing -= along * along.Dot(facing);
                // The rail on the path there: it faces nowhere
                if (!(facing.Magnitude > 1e-9))
                {
                    turns[k] = total;
                    continue;
                }

                if (started)
                {
                    total += MinimalTwist.Angle(along, MinimalTwist.Reflected(point, tangent, normal, here, along), facing.Normalized());
                }

                (normal, tangent, point, started) = (facing.Normalized(), along, here, true);
                turns[k] = total;
            }

            (double, double)? least = null;
            for (int k = 0; k <= halvings; k++)
            {
                double turn = Math.Abs(turns[^(k + 1)] - turns[k]);
                if (turn < TurnedOver)
                {
                    break;
                }

                least = (turn, Math.Min(center + steps[^(k + 1)], end) - Math.Max(center + steps[k], start));
            }

            return least;
        }
    }

    private static double ParameterAt(PathLength path, double first, double last, double share)
    {
        double low = first, high = last, wanted = share * path.Total;
        for (int i = 0; i < 60 && high - low > 1e-15 * Math.Max(Math.Abs(low), Math.Abs(high)); i++)
        {
            double middle = (low + high) / 2;
            if (path.At(middle) < wanted)
            {
                low = middle;
            }
            else
            {
                high = middle;
            }
        }

        return (low + high) / 2;
    }
}
