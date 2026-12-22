// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Geometry;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decisions 83202, 83204): what a sweep does past its sections, and where its rail turns it over,
/// measured on the sweep's own laws before it is built (<see cref="Sweeps.Measure"/>).
/// </summary>
internal static class SweepBetween
{
    private const int GoldenSteps = 24;

    /// <summary>What the sweep does past its sections; null for one section, or where its sections' law isn't made.</summary>
    public static SweepThrough? Through(MakePipeShell pipe, LocationLaw location)
    {
        if (pipe.ThroughSections is not var (law, _))
        {
            return null;
        }

        IReadOnlyList<double> places = law.Places;
        location.CurvilinearBounds(location.LawCount, out _, out double length);
        bool closed = location.IsClosed();
        double before = closed ? 0 : Math.Max(0, places[0]), after = closed ? 0 : Math.Max(0, length - places[^1]);
        return new SweepThrough(before, after);
    }

    private static (double Value, double At) Golden(Func<double, double> f, double a, double b)
    {
        double ratio = (Math.Sqrt(5) - 1) / 2;
        double c = b - ratio * (b - a), d = a + ratio * (b - a), fc = f(c), fd = f(d);
        for (int i = 0; i < GoldenSteps; i++)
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

    private static Vector3D Column(in Transform3D frame, int column) => new(frame.Value(1, column), frame.Value(2, column), frame.Value(3, column));

    // ---- a rail passing near the path ----

    // A section turned over: by a quarter turn or more, within a quarter of its reach along the path. Where a quarter turn
    // takes a quarter of the reach, the section's furthest point moves 2π times as fast round the path as along it
    private const double TurnedOver = Math.PI / 2;
    private const double WithinReach = 0.25;

    /// <summary>
    /// Where the rail passes so near the path that the section turns over: by 90° or more within a quarter of its reach,
    /// the rail there nearer the path than half its furthest; null for nowhere. The rail's point moves at most as fast, for
    /// each length of the path, as the rail is long to it, and the path's by one, so between two samples the distance has a
    /// least, and a stretch is halved until that least is too much to turn the section so, or it is a sixteenth of the reach.
    /// </summary>
    public static SweepRailPass? RailPass(LocationLaw location, double reach, double railLength)
    {
        location.CurvilinearBounds(location.LawCount, out _, out double length);
        if (!(reach > 0) || !(length > 0) || !(railLength > 0))
        {
            return null;
        }

        double speed = 1 + railLength / length, window = WithinReach * reach;
        // Turning at most as fast as the rail's point goes round at its distance, a quarter turn within the window needs this
        double near = speed * window / TurnedOver;
        SweepRailPass? sharpest = null;
        for (int i = 1; i <= location.LawCount; i++)
        {
            if (location.Law(i) is not LocationGuide law || law.GetCurve() is not { } curve)
            {
                return null;
            }

            const int samples = 64;
            location.CurvilinearBounds(i, out double from, out double to);
            law.GetDomain(out double first, out double last);
            var path = new PathLength(curve, first, last);
            double Parameter(double s) => s <= from ? first : s >= to ? last : ParameterAt(path, first, last, (s - from) / (to - from));
            double Off(double u)
            {
                Transform3D frame = location.Frame(i, u);
                return law.FacedPoint.DistanceTo(new Point3D(frame.Value(1, 4), frame.Value(2, 4), frame.Value(3, 4)));
            }

            var at = new List<(double S, double Off)>(samples + 1);
            for (int j = 0; j <= samples; j++)
            {
                double u = first + (last - first) * j / samples;
                at.Add((j == samples ? to : from + path.At(u) / path.Total * (to - from), Off(u)));
            }

            double half = at.Max(static a => a.Off) / 2, limit = Math.Min(near, half);
            var places = new List<(double S, double Off)>();
            var stack = new Stack<((double S, double Off) A, (double S, double Off) B)>();
            for (int j = samples; j > 0; j--)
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
                    var middle = (s, Off(Parameter(s)));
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

                var (closest, s) = high > low ? Golden(x => -Off(Parameter(x)), low, high) : (-places[j].Off, places[j].S);
                if (-closest > places[j].Off)
                {
                    (closest, s) = (-places[j].Off, places[j].S);
                }

                // The places are only those the bound didn't rule out: a rail going round at one distance passes nowhere
                if (-closest < half && Turned(s) is { } turned && (sharpest is null || turned.Within < sharpest.Within))
                {
                    double u = Parameter(s);
                    Transform3D frame = location.Frame(i, u);
                    sharpest = new SweepRailPass(Angle.FromRadians(turned.Turn), turned.Within, -closest, s,
                                                 new Point3D(frame.Value(1, 4), frame.Value(2, 4), frame.Value(3, 4)));
                }
            }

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
                    double u = Parameter(center + steps[k]);
                    Transform3D frame = location.Frame(i, u);
                    Point3D here = new(frame.Value(1, 4), frame.Value(2, 4), frame.Value(3, 4));
                    Vector3D along = (location.Tangent(i, u) ?? Column(frame, 3)).Normalized();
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

                    least = (turn, Math.Min(center + steps[^(k + 1)], to) - Math.Max(center + steps[k], from));
                }

                return least;
            }
        }

        return sharpest;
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
