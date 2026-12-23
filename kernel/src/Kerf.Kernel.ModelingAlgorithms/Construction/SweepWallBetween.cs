// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using System.Collections.Immutable;
using Kerf.Engine.Foundation;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Meshing.Tools;
using Kerf.Geometry;

namespace Kerf.Construction;

/// <summary>What a sweep carries along its spine, kept with its measure so that two carried alike can be compared.</summary>
/// <param name="Surface">The surface through the sections in the frame, by the length along the spine.</param>
/// <param name="Places">Where the sections stand along the spine.</param>
/// <param name="Given">Each one's place among the sections given, or -1.</param>
/// <param name="Location">The frames.</param>
/// <param name="Mitered">Whether the sweep is carried straight on past the spine's corners, to be cut where its legs meet.</param>
/// <param name="Length">The spine's length.</param>
internal sealed record SweepCarried(BSplineSurface Surface, IReadOnlyList<double> Places, int[] Given, LocationLaw Location, bool Mitered, double Length)
{
    private readonly Lazy<SweepWallTrack?> _track = new(() => SweepWallPatch.Pieces(Surface));

    /// <summary>The surface in Bezier pieces; null where its first section lies in no plane.</summary>
    internal SweepWallTrack? Track => _track.Value;
}

/// <summary>A carried surface in Bezier pieces, over each of its spans along the spine, in the plane its outlines lie in.</summary>
/// <param name="Pieces">The pieces across the outline, for each span.</param>
/// <param name="Knots">Where the spans start and end.</param>
/// <param name="Normal">The plane's normal, and <paramref name="X"/> and <paramref name="Y"/> its axes.</param>
/// <param name="X">The first axis.</param>
/// <param name="Y">The second.</param>
/// <param name="Level">How far along the normal the plane lies.</param>
/// <param name="Off">The furthest a pole lies off it.</param>
/// <param name="Extent">The furthest a pole lies from the spine.</param>
internal sealed record SweepWallTrack(SweepWallPatch[][] Pieces, double[] Knots, Vector3D Normal, Vector3D X, Vector3D Y, double Level, double Off, double Extent)
{
    private readonly ConcurrentDictionary<(double, double, int), SweepWallPatch[]> _stretches = new();

    /// <summary>The fastest a pole moves along the spine.</summary>
    internal double Speed { get; } = Pieces.Max(static span => span.Max(static p => p.Speed));

    /// <summary>The poles along the spine of each piece.</summary>
    internal int Columns => Pieces[0][0].Columns;

    /// <summary>The pieces over a stretch within one span, or past the ends, where the end spans run on; with as many poles
    /// along it as another's, <paramref name="columns"/>, where that has more.</summary>
    internal SweepWallPatch[] Over(double from, double to, int columns = 0) => _stretches.GetOrAdd((from, to, columns), at =>
    {
        double middle = (at.Item1 + at.Item2) / 2;
        int span = 0;
        while (span + 1 < Pieces.Length && Knots[span + 1] <= middle)
        {
            span++;
        }

        return [.. Pieces[span].Select(p => p.Restricted(at.Item1, at.Item2).Raised(at.Item3))];
    });

    /// <summary>The furthest a point of the outline lies from the spine at one place.</summary>
    internal double Reach(double v) => Over(v, v).Max(static p => Math.Max(Math.Max(Math.Abs(p.Left), Math.Abs(p.Right)), Math.Max(Math.Abs(p.Low), Math.Abs(p.High)))) * Math.Sqrt(2);
}

/// <summary>
/// Kerf (decision 83205): the wall between what two sweeps along one spine in one frame carry, an outline and a hole in it, or
/// two holes. At one place along the spine both outlines lie in one plane of the frame, and a sweep proved not to fold holds
/// each of that plane's points once, so sweeps whose outlines keep apart in every such plane keep apart in space. That they do
/// is proved, not sampled: each two of their Bezier pieces are parted by a line all along the stretch they share, or halved,
/// across the outline or along the spine, until they are.
/// </summary>
internal static class SweepWallBetween
{
    // A wall isn't followed further where it is proved to keep this share of the thinner end's, less than any caller says,
    // or this share of the thinnest found
    private const double Kept = 0.96;
    private const double Told = 0.995;

    // Two outlines nearer than this share of their reach meet
    private const double Meeting = 1e-7;

    // The furthest off one plane two outlines may lie, by their reach; and how many times over what they do is taken off
    private const double Plane = 1e-7;
    private const double PlaneMargin = 10;

    // The poles of the pairs of pieces tried before giving up a proof, as that is what a pair costs: 400,000 pairs of a line
    // and an arc, a second or two
    private const int Most = 8_000_000;

    /// <summary>The walls between two, or a failure where they can't be compared or the spine can't be measured.</summary>
    public static Result<SweepWalls> Between(SweepCarried? a, SweepCarried? b)
    {
        try
        {
            string? why = a is null || b is null ? "one of them has open sections" : Differ(a, b);
            return why is null
                ? Result<SweepWalls>.Success(Walls(a!, a!.Track!, b!.Track!))
                : Result<SweepWalls>.Failure(Diagnostic.Error(ConstructionDiagnostics.SweepFailed, $"The two sweeps can't be compared along the path: {why}."));
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return Result<SweepWalls>.Failure(FailureDiagnostics.ToDiagnostic(e));
        }
    }

    private static string? Differ(SweepCarried a, SweepCarried b)
    {
        if (a.Places.Count != b.Places.Count || Math.Abs(a.Length - b.Length) > 1e-6 * a.Length
            || a.Places.Zip(b.Places).Any(p => Math.Abs(p.First - p.Second) > 1e-6 * a.Length))
        {
            return "their sections stand at different places along it";
        }

        return a.Track is not { } one || b.Track is not { } other || Off(one, other) > Plane * Math.Max(one.Extent, other.Extent)
            ? "their sections don't lie in one plane of the frame that carries them" : null;
    }

    // How far off one plane the two lie, or their planes' axes apart
    private static double Off(SweepWallTrack a, SweepWallTrack b) =>
        a.Off + b.Off + Math.Abs(a.Level - b.Level) + ((a.X - b.X).Magnitude + (a.Y - b.Y).Magnitude + (a.Normal - b.Normal).Magnitude) * Math.Max(a.Extent, b.Extent);

    private static SweepWalls Walls(SweepCarried carried, SweepWallTrack a, SweepWallTrack b)
    {
        Cancellation.ThrowIfRequested();
        double length = carried.Length, meeting = Meeting * Math.Max(a.Extent, b.Extent);
        IReadOnlyList<double> places = carried.Places;
        double[] knots = [.. a.Knots.Concat(b.Knots).Concat(places).Distinct().Order()];
        // Sections alike are carried at a lower degree than others
        int left = Most, tried = 0, columns = Math.Max(a.Columns, b.Columns);
        SweepWallPatch[] One(double from, double to) => a.Over(from, to, columns);
        SweepWallPatch[] Other(double from, double to) => b.Over(from, to, columns);
        double least = double.PositiveInfinity, leastAt = places[0], proved = double.PositiveInfinity;
        double[] at = [.. places.Select(v => Search([(One(v, v), Other(v, v))], double.PositiveInfinity).Found)];
        // The sections' own walls first: between two that meet at one nothing thicker is followed
        for (int k = 0; k < at.Length; k++)
        {
            if (at[k] < least)
            {
                (least, leastAt) = (at[k], places[k]);
            }
        }

        var met = new List<(double From, double To)>();
        var spans = ImmutableArray.CreateBuilder<SweepWall>(places.Count - 1);
        for (int k = 0; k + 1 < places.Count; k++)
        {
            double thinner = Math.Min(at[k], at[k + 1]);
            var (found, where) = Between(places[k], places[k + 1], thinner);
            if (found >= thinner)
            {
                (found, where) = (thinner, at[k] <= at[k + 1] ? places[k] : places[k + 1]);
            }

            spans.Add(new SweepWall(carried.Given[k], carried.Given[k + 1], thinner > 0 ? Math.Clamp(1 - found / thinner, 0, 1) : 0, found, at[k], at[k + 1],
                                    where, Origin(where)));
        }

        // Where the sweep runs on past its sections
        if (places[0] > 0)
        {
            Between(0, places[0], at[0]);
        }

        if (length > places[^1])
        {
            Between(places[^1], length, at[^1]);
        }

        foreach (var (v, end, tangent, steady) in carried.Mitered ? Legs(carried.Location) : [])
        {
            Carried(v, end, tangent, steady);
        }

        // Of outlines not quite in one plane the one moves on while the other comes to its height
        proved -= PlaneMargin * Off(a, b) * (1 + a.Speed + b.Speed);
        if (least <= 0)
        {
            (least, leastAt) = Deepest();
            proved = least;
        }

        return new SweepWalls(least, proved, leastAt, Origin(leastAt), spans.MoveToImmutable());

        (double Found, double At) Between(double from, double to, double thinner)
        {
            var stretches = new List<(SweepWallPatch[], SweepWallPatch[])>();
            double start = from;
            foreach (double k in knots.Where(k => k > from && k < to).Append(to))
            {
                stretches.Add((One(start, k), Other(start, k)));
                start = k;
            }

            var (found, where) = Search(stretches, thinner);
            if (Math.Min(found, thinner) <= 0)
            {
                met.Add((from, to));
            }

            if (found < least)
            {
                (least, leastAt) = (found, where);
            }

            return (found, where);
        }

        // Past a corner the sweep's leg is carried straight on, to where the inside of the miter ends
        void Carried(double v, bool end, double tangent, bool steady)
        {
            double beside = end ? knots.LastOrDefault(k => k < v, 0) : knots.FirstOrDefault(k => k > v, length);
            SweepWallPatch[] one = end ? One(beside, v) : One(v, beside), other = end ? Other(beside, v) : Other(v, beside);
            double speed = Math.Max(one.Max(static p => p.Speed), other.Max(static p => p.Speed));
            if (speed <= 1e-9)
            {
                // What doesn't change is carried on as it is
                return;
            }

            double growing = 1 - tangent * speed * Math.Sqrt(2), on = tangent * Math.Max(a.Reach(v), b.Reach(v)) / growing;
            if (!steady || !(growing > 0.1))
            {
                proved = double.NegativeInfinity;
                return;
            }

            SweepWallPatch?[] first = [.. one.Select(p => p.CarriedOn(end, on))], second = [.. other.Select(p => p.CarriedOn(end, on))];
            if (first.Contains(null) || second.Contains(null))
            {
                proved = double.NegativeInfinity;
                return;
            }

            // Only apart is told: where they cross may be on the inside of the corner, which the miter cuts away
            Search([([.. first.OfType<SweepWallPatch>()], [.. second.OfType<SweepWallPatch>()])], double.PositiveInfinity);
        }

        // The nearest the pieces come, to within the share told, unless they keep nearly what the ends have
        (double Found, double At) Search(List<(SweepWallPatch[] First, SweepWallPatch[] Second)> stretches, double thinner)
        {
            double found = double.PositiveInfinity, where = stretches[0].First[0].From;
            // By the bound, to prove; and by how near they were found, to come down on a crossing that runs all along two
            // outlines, a tube's, whose pieces are all alike to the bound
            var queue = new PriorityQueue<Pair, double>();
            var near = new PriorityQueue<Pair, double>();
            foreach (var (first, second) in stretches)
            {
                foreach (SweepWallPatch p in first)
                {
                    foreach (SweepWallPatch q in second)
                    {
                        double clear = p.Clear(q);
                        if (clear >= Enough())
                        {
                            proved = Math.Min(proved, clear);
                            continue;
                        }

                        Try(p, q);
                    }
                }
            }

            while (queue.TryPeek(out Pair? pair, out double bound))
            {
                if (pair.Halved)
                {
                    queue.Dequeue();
                    continue;
                }

                if (bound >= Enough() || found <= meeting || left <= 0)
                {
                    proved = Math.Min(proved, bound);
                    break;
                }

                if (tried % 256 < 2)
                {
                    Cancellation.ThrowIfRequested();
                }

                while ((tried & 1) == 0 && near.TryDequeue(out Pair? nearest, out _))
                {
                    if (!nearest.Halved)
                    {
                        pair = nearest;
                        break;
                    }
                }

                pair.Halved = true;
                var (p, q, halve) = (pair.First, pair.Second, pair.Next);
                if (halve == SweepWallPatch.Halve.Stretch)
                {
                    Try(p.Along.First, q.Along.First);
                    Try(p.Along.Second, q.Along.Second);
                }
                else if (halve == SweepWallPatch.Halve.This)
                {
                    Try(p.Across.First, q);
                    Try(p.Across.Second, q);
                }
                else
                {
                    Try(p, q.Across.First);
                    Try(p, q.Across.Second);
                }
            }

            return (found <= meeting ? 0 : found, where);

            double Enough() => Math.Min(Kept * thinner, Told * found);

            void Try(SweepWallPatch p, SweepWallPatch q)
            {
                tried++;
                left -= p.Poles + q.Poles;
                var (sure, come, place, halve) = p.Apart(q, Enough());
                if (come < found)
                {
                    (found, where) = (come, place);
                }

                if (sure >= Enough())
                {
                    proved = Math.Min(proved, sure);
                }
                else
                {
                    var pair = new Pair(p, q, halve);
                    queue.Enqueue(pair, sure);
                    near.Enqueue(pair, come);
                }
            }
        }

        Point3D Origin(double v)
        {
            // The laws keep what they last evaluated
            lock (carried.Location)
            {
                return SweepBetween.Origin(carried.Location, v);
            }
        }

        // How far the one goes through the other in the stretches they were found to meet in, below 0; 0 where they only touch
        (double, double) Deepest()
        {
            const int along = 32;
            const int coarse = 300, fine = 1600;
            int points = coarse;
            // Which holds which, where they stand furthest apart: one may lie across the other where a closed spine closes
            double level = Relation(places[Array.IndexOf(at, at.Max())]);
            var (depth, deepest, low, high) = (Depth(leastAt), leastAt, leastAt, leastAt);
            foreach (var (from, to) in met)
            {
                double step = (to - from) / along;
                for (int i = 0; i <= along; i++)
                {
                    double v = i == along ? to : from + i * step;
                    double here = Depth(v);
                    if (here > depth)
                    {
                        (depth, deepest, low, high) = (here, v, Math.Max(from, v - step), Math.Min(to, v + step));
                    }
                }
            }

            if (low < high)
            {
                var (peak, where) = SweepBetween.Golden(Depth, low, high, 16);
                deepest = peak > depth ? where : deepest;
            }

            points = fine;
            depth = Depth(deepest);
            return depth > 0 ? (-depth, deepest) : (0, leastAt);

            double Relation(double v)
            {
                var (one, other) = Outlines(v);
                return one.Holds(other) ? 1 : other.Holds(one) ? -1 : 0;
            }

            double Depth(double v)
            {
                var (one, other) = Outlines(v);
                return Math.Max(one.Past(other, level == 1), other.Past(one, level == -1));
            }

            (SweepWallOutline, SweepWallOutline) Outlines(double v) => (new SweepWallOutline(One(v, v), points), new SweepWallOutline(Other(v, v), points));
        }
    }

    private sealed class Pair(SweepWallPatch first, SweepWallPatch second, SweepWallPatch.Halve next)
    {
        public SweepWallPatch First { get; } = first;

        public SweepWallPatch Second { get; } = second;

        public SweepWallPatch.Halve Next { get; } = next;

        public bool Halved { get; set; }
    }

    // The corners a mitered sweep is carried on past: each leg's end or start, the tangent of half the turn, and whether the
    // leg is straight and its frame doesn't turn, so that the outline is carried on as it changes in the frame
    private static List<(double At, bool End, double Tangent, bool Steady)> Legs(LocationLaw location)
    {
        var legs = new List<(double, bool, double, bool)>();
        lock (location)
        {
            int count = location.LawCount;
            for (int i = 1; i <= (location.IsClosed() ? count : count - 1); i++)
            {
                int next = i == count ? 1 : i + 1;
                location.Law(i).GetDomain(out _, out double last);
                location.Law(next).GetDomain(out double first, out _);
                double turn = Along(i, last).AngleRadiansTo(Along(next, first));
                if (!(turn > 1e-7))
                {
                    continue;
                }

                location.CurvilinearBounds(i, out _, out double end);
                location.CurvilinearBounds(next, out double start, out _);
                double tangent = turn < 3 ? Math.Tan(turn / 2) : double.PositiveInfinity;
                legs.Add((end, true, tangent, Steady(i)));
                legs.Add((next == 1 ? 0 : start, false, tangent, Steady(next)));
            }
        }

        return legs;

        Vector3D Along(int law, double u) => Column(location.Frame(law, u), 3);

        bool Steady(int law)
        {
            if (location.Law(law).GetCurve()?.GetType() != CurveKind.Line)
            {
                return false;
            }

            location.Law(law).GetDomain(out double first, out double last);
            Transform3D start = location.Frame(law, first);
            return new[] { 0.37, 1.0 }.All(t => location.Frame(law, first + t * (last - first)) is var there
                                               && Enumerable.Range(1, 3).All(c => (Column(start, c) - Column(there, c)).Magnitude < 1e-9));
        }

        static Vector3D Column(in Transform3D frame, int column) => new(frame.Value(1, column), frame.Value(2, column), frame.Value(3, column));
    }
}

/// <summary>An outline at one place along the spine as points close along it, to say how far another goes through it: only for
/// what a refusal says, never for whether they cross.</summary>
internal sealed class SweepWallOutline
{
    private readonly List<(double X, double Y)> _points = [];

    public SweepWallOutline(SweepWallPatch[] pieces, int points)
    {
        int halvings = Math.Clamp((int)Math.Ceiling(Math.Log2((double)points / pieces.Length)), 0, 10);
        foreach (SweepWallPatch piece in pieces)
        {
            Add(piece, piece.Bulge(false) > 0 ? halvings : 0);
        }

        void Add(SweepWallPatch piece, int more)
        {
            if (more == 0)
            {
                _points.Add(piece.Corner(false));
                return;
            }

            Add(piece.Across.First, more - 1);
            Add(piece.Across.Second, more - 1);
        }
    }

    public bool Holds(SweepWallOutline other) => other._points.Count(p => Away(p).Inside) * 2 > other._points.Count;

    /// <summary>The furthest a point of the other lies on the wrong side of this one: outside where it is held.</summary>
    public double Past(SweepWallOutline other, bool held)
    {
        double most = 0;
        foreach (var p in other._points)
        {
            var (distance, inside) = Away(p);
            most = inside != held ? Math.Max(most, distance) : most;
        }

        return most;
    }

    private (double Distance, bool Inside) Away((double X, double Y) p)
    {
        double least = double.PositiveInfinity;
        bool inside = false;
        for (int i = 0; i < _points.Count; i++)
        {
            var (a, b) = (_points[i], _points[i + 1 == _points.Count ? 0 : i + 1]);
            if (a.Y > p.Y != b.Y > p.Y && p.X - a.X < (b.X - a.X) * (p.Y - a.Y) / (b.Y - a.Y))
            {
                inside = !inside;
            }

            least = Math.Min(least, SweepWallPatch.ToSegment(p.X, p.Y, a.X, a.Y, b.X, b.Y).Distance);
        }

        return (least, inside);
    }
}
