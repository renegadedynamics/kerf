// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// How far a finished round is from the surface its ball sweeps (lane VRF): the balls solved again on the faces beside the
/// chain (<see cref="RollingChain"/>), apart from the round's construction, and at each point of the round's faces the
/// distance to the boundary of the balls' union: the least over the stations of |x − c(w)| − r(w), which is nothing on it.
/// </summary>
/// <remarks>Measured, not proved: on every knot span of each face both ways, nine points a span along the chain and seven across, every
/// local peak refined but those under a hundredth of the largest.</remarks>
internal sealed class RollingFigure
{
    private const int Along = 8, Across = 6;
    private const double Share = 0.01; // of the largest: a peak under it is not refined

    private readonly RollingChain _chain;
    private readonly Func<double, (double Radius, double Slope)> _law;
    private readonly List<(double Station, Part Part, RollingChain.Ball Ball, double Radius)> _table = [];

    // A part of one edge along which the law is smooth: the balls' path has no corner inside it
    private sealed record Part(RollingChain.Link Link, double First, double Last);

    /// <param name="chain">The chain.</param>
    /// <param name="law">The radius at each station, and its slope.</param>
    /// <param name="cuts">The stations where the law isn't smooth.</param>
    /// <param name="positions">How many balls to keep along the chain, at the least four for each part between cuts.</param>
    public RollingFigure(RollingChain chain, Func<double, (double Radius, double Slope)> law, IEnumerable<double> cuts, int positions)
    {
        _chain = chain;
        _law = law;
        double hair = 1e-9 * chain.Length;
        double[] at = [.. cuts.Order()];
        foreach (RollingChain.Link link in chain.Links)
        {
            double from = link.First;
            RollingChain.Ball? near = null;
            foreach (double to in at.Where(c => c > link.First + hair && c < link.Last - hair).Append(link.Last))
            {
                var part = new Part(link, from, to);
                int count = Math.Max((int)Math.Ceiling(positions * (to - from) / chain.Length), 4);
                for (int i = 0; i <= count; i++)
                {
                    double station = i == count ? to : from + (to - from) * i / count;
                    if (Ball(part, station, near, out double radius, out _) is { } ball)
                    {
                        _table.Add((station, part, ball, radius));
                        near = ball;
                    }
                }
                from = to;
            }
        }
    }

    /// <summary>Whether the balls could be solved all along.</summary>
    public bool IsReady => _table.Count > 0;

    // The ball at a station of a part, the law read on the part's side of its ends
    private RollingChain.Ball? Ball(Part part, double station, RollingChain.Ball? near, out double r, out double slope)
    {
        double hair = 1e-9 * (part.Last - part.First);
        double inside = Math.Abs(station - part.First) <= hair ? part.First + hair : Math.Abs(station - part.Last) <= hair ? part.Last - hair : station;
        r = _law(station).Radius;
        slope = _law(inside).Slope;
        if (r <= 1e-12 * _chain.Length)
        {
            // Run down to nothing: a point of the edge
            RollingChain.Frame(part.Link, station, out Point3D point, out Vector3D way, out _);
            return new RollingChain.Ball(point, point, point, default, default, default, default, way, way);
        }
        return RollingChain.Solve(part.Link, station, r, slope, near is { } b && b.Normal1 != default ? near : null);
    }

    /// <summary>The largest distance found of the faces from the balls' union, infinite where a ball couldn't be solved at a point of
    /// them; and the largest coordinate read, which its rounding goes with.</summary>
    /// <param name="faces">The round's faces.</param>
    public (double Largest, double Scale, Point3D At) Measure(IEnumerable<Face> faces)
    {
        double largest = 0, scale = 0;
        Point3D worst = Point3D.Origin;
        foreach (Face face in faces)
        {
            Cancellation.ThrowIfRequested();
            var surface = new FaceSurfaceAdaptor(face);
            BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
            double[] us = Knots(surface, true, u1, u2, Across), vs = Knots(surface, false, v1, v2, Along);
            var off = new double[us.Length, vs.Length];
            for (int j = 0; j < vs.Length; j++)
            {
                Cancellation.ThrowIfRequested();
                for (int i = 0; i < us.Length; i++)
                {
                    Point3D p = surface.Value(us[i], vs[j]);
                    scale = Math.Max(scale, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
                    off[i, j] = Off(p);
                }
            }
            // Only the face counts: its surface goes on past its boundary, and leaves the balls there past a crease. A point is a peak
            // where none of its neighbours on the face is further off; whether one is on the face is asked only where that decides it
            var within = new bool?[us.Length, vs.Length];
            bool On(int i, int j) => within[i, j] ??= Within(face, new Point2D(us[i], vs[j]));
            bool Peak(int i, int j)
            {
                Span<(double Off, int I, int J)> higher = stackalloc (double, int, int)[8];
                int count = 0;
                for (int a = Math.Max(i - 1, 0); a <= Math.Min(i + 1, us.Length - 1); a++)
                {
                    for (int b = Math.Max(j - 1, 0); b <= Math.Min(j + 1, vs.Length - 1); b++)
                    {
                        if (off[a, b] > off[i, j])
                        {
                            higher[count++] = (off[a, b], a, b);
                        }
                    }
                }
                higher = higher[..count];
                higher.Sort(static (x, y) => y.Off.CompareTo(x.Off));
                foreach ((_, int a, int b) in higher)
                {
                    if (On(a, b))
                    {
                        return false;
                    }
                }
                return On(i, j);
            }
            // What rounding alone puts there has no peak to refine
            double rounding = 1e-13 * Math.Max(scale, _chain.Length), most = 0;
            var peaks = new List<(double Off, double U, double V)>();
            foreach ((int i, int j) in Enumerable.Range(0, us.Length).SelectMany(i => Enumerable.Range(0, vs.Length).Select(j => (i, j))).OrderByDescending(at => off[at.i, at.j]))
            {
                double here = off[i, j];
                if (here < Share * most)
                {
                    break;
                }
                if (here <= rounding)
                {
                    peaks.Add((here, us[i], vs[j]));
                    break;
                }
                if (Peak(i, j))
                {
                    most = Math.Max(most, here);
                    peaks.Add(Refined(face, surface, us, vs, i, j, here));
                }
            }
            foreach ((double d, double u, double v) in peaks)
            {
                if (d > largest)
                {
                    largest = d;
                    worst = surface.Value(u, v);
                }
            }
        }
        return (largest, scale, worst);
    }

    private static bool Within(Face face, in Point2D uv) =>
        new Kerf.Engine.Classification.FaceClassifier(face, uv, 1e-9).State() is Containment.In or Containment.On;

    // A peak followed up: steps halved about it, on the face, to a 64th of the way between two points, which leaves a smooth peak
    // about a 4000th of its rise short
    private (double Off, double U, double V) Refined(Face face, FaceSurfaceAdaptor surface, double[] us, double[] vs, int i, int j, double here)
    {
        double u = us[i], v = vs[j], du = Step(us, i), dv = Step(vs, j);
        for (int k = 0, halved = 0; k < 24 && halved < 6; k++)
        {
            bool moved = false;
            foreach ((double a, double b) in (ReadOnlySpan<(double, double)>)[(-1, 0), (1, 0), (0, -1), (0, 1)])
            {
                double nu = Math.Clamp(u + a * du, us[0], us[^1]), nv = Math.Clamp(v + b * dv, vs[0], vs[^1]);
                double d = Off(surface.Value(nu, nv));
                if (d > here && Within(face, new Point2D(nu, nv)))
                {
                    (here, u, v, moved) = (d, nu, nv, true);
                }
            }
            if (!moved)
            {
                (du, dv) = (du / 2, dv / 2);
                halved++;
            }
        }
        return (here, u, v);

        static double Step(double[] at, int i) => Math.Max(i > 0 ? at[i] - at[i - 1] : 0, i + 1 < at.Length ? at[i + 1] - at[i] : 0) / 2;
    }

    // The surface's knots over the face, and points between them
    private static double[] Knots(FaceSurfaceAdaptor surface, bool alongU, double from, double to, int between)
    {
        int count = alongU ? surface.NbUIntervals(Continuity.CN) : surface.NbVIntervals(Continuity.CN);
        var spans = new List<double> { from };
        if (count > 1)
        {
            NCollection_Array1<double> knots = new(1, count + 1);
            if (alongU)
            {
                surface.UIntervals(knots, Continuity.CN);
            }
            else
            {
                surface.VIntervals(knots, Continuity.CN);
            }
            double hair = 1e-9 * (to - from);
            spans.AddRange(knots.Where(k => k > from + hair && k < to - hair).Order());
        }
        spans.Add(to);
        // An analytic surface has no knots: as many spans as a fitted one of its size would
        int each = count > 1 ? between : 4 * between;
        var all = new List<double>();
        for (int i = 0; i + 1 < spans.Count; i++)
        {
            for (int k = 0; k < each; k++)
            {
                all.Add(spans[i] + (spans[i + 1] - spans[i]) * k / each);
            }
        }
        all.Add(to);
        return [.. all];
    }

    // How far a point is from the boundary of the balls' union: the least of |x - c| - r over the stations. Beside a corner of the
    // balls' path there are two places it is least at, one on each side, so every one of the table's lows that may be it is followed
    private double Off(in Point3D p)
    {
        Span<double> gaps = _table.Count <= 1024 ? stackalloc double[_table.Count] : new double[_table.Count];
        double least = double.PositiveInfinity;
        for (int i = 0; i < gaps.Length; i++)
        {
            gaps[i] = Gap(p, i);
            least = Math.Min(least, gaps[i]);
        }
        for (int i = 0; i < gaps.Length; i++)
        {
            double before = i > 0 ? gaps[i - 1] - gaps[i] : 0, after = i + 1 < gaps.Length ? gaps[i + 1] - gaps[i] : 0;
            // Between its neighbours a low goes down by no more than a quarter of the greater rise to one of them. Where one part gives way
            // to the next the table has the one ball twice, equal but for rounding
            double hair = 1e-9 * _table[i].Radius;
            if (before >= -hair && after >= -hair && gaps[i] - Math.Max(before, after) <= least)
            {
                least = Math.Min(least, Low(p, i));
            }
        }
        return Math.Abs(least);
    }

    // The gap where it is least about the table's place i: where g = ((|x - c|^2 - r^2) / 2)' = 0, a step as if the ball's path were
    // straight, then by the line through the last two, kept between the place's neighbours on its part and halving that where it is slow
    private double Low(in Point3D p, int i)
    {
        (double w, Part part, RollingChain.Ball ball, double r) = _table[i];
        bool begins = i == 0 || !ReferenceEquals(_table[i - 1].Part, part), ends = i + 1 == _table.Count || !ReferenceEquals(_table[i + 1].Part, part);
        // Past an open chain's ends the balls go on
        double low = !begins ? _table[i - 1].Station : i == 0 && part.Link.OpensStart ? double.NegativeInfinity : w;
        double high = !ends ? _table[i + 1].Station : i + 1 == _table.Count && part.Link.OpensEnd ? double.PositiveInfinity : w;
        double least = double.PositiveInfinity, lastW = double.NaN, lastG = double.NaN, width = double.PositiveInfinity;
        (_, double slope) = _law(w);
        for (int k = 0; k < 80; k++)
        {
            if (k > 0 || begins || ends)
            {
                if (Ball(part, w, ball, out r, out slope) is not { } next)
                {
                    break;
                }
                ball = next;
            }
            Vector3D to = new(ball.Center, p);
            least = Math.Min(least, to.Magnitude - r);
            double g = -to.Dot(ball.Speed) - r * slope, h = ball.Speed.MagnitudeSquared - slope * slope;
            if (g > 0)
            {
                high = w;
            }
            else
            {
                low = w;
            }
            double secant = (g - lastG) / (w - lastW);
            double rate = secant > 0 ? secant : h > 1e-12 * ball.Speed.MagnitudeSquared ? h : double.NaN;
            double step = double.IsNaN(rate) ? -Math.Sign(g) * 0.1 * _chain.Length / _table.Count : -g / rate;
            // A change of the gap too small to say: about g step / (2 r)
            if (g == 0 || Math.Abs(g * step) <= 1e-12 * r * r || Math.Abs(step) <= 1e-13 * _chain.Length || high - low <= 1e-13 * _chain.Length)
            {
                break;
            }
            (lastW, lastG) = (w, g);
            bool bracketed = double.IsFinite(low) && double.IsFinite(high), slow = bracketed && k % 3 == 2 && high - low > 0.5 * width;
            if (bracketed && k % 3 == 2)
            {
                width = high - low;
            }
            double ahead = w + step;
            w = ahead > low && ahead < high && !slow ? ahead : bracketed ? (low + high) / 2 : w + step / 2;
        }
        return least;
    }

    private double Gap(in Point3D p, int i) => p.DistanceTo(_table[i].Ball.Center) - _table[i].Radius;
}
