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
/// <remarks>Measured, not proved: on every knot span of each face both ways, five points a span along the chain and seven across, every
/// local peak within half of the largest refined.</remarks>
internal sealed class RollingFigure
{
    private const int Along = 4, Across = 6;

    private readonly RollingChain _chain;
    private readonly Func<double, (double Radius, double Slope)> _law;
    private readonly List<(double Station, RollingChain.Link Link, RollingChain.Ball Ball, double Radius)> _table = [];

    public RollingFigure(RollingChain chain, Func<double, (double Radius, double Slope)> law, int positions)
    {
        _chain = chain;
        _law = law;
        foreach (RollingChain.Link link in chain.Links)
        {
            int count = Math.Clamp((int)Math.Ceiling(positions * link.Length / chain.Length), 8, 512);
            RollingChain.Ball? near = null;
            for (int i = 0; i <= count; i++)
            {
                double station = link.First + link.Length * i / count;
                if (Ball(link, station, near) is { } ball)
                {
                    _table.Add((station, link, ball, law(station).Radius));
                    near = ball;
                }
            }
        }
    }

    /// <summary>Whether the balls could be solved all along.</summary>
    public bool IsReady => _table.Count > 0;

    private RollingChain.Ball? Ball(RollingChain.Link link, double station, RollingChain.Ball? near)
    {
        (double r, double slope) = _law(station);
        return RollingChain.Solve(link, station, r, slope, near);
    }

    /// <summary>The largest distance found of the faces from the balls' union, infinite where a ball couldn't be solved at a point of
    /// them; and the largest coordinate read, which its rounding goes with.</summary>
    /// <param name="faces">The round's faces.</param>
    /// <param name="limit">What a point off a face's own boundary is asked about past: a surface goes on past its face there.</param>
    public (double Largest, double Scale, Point3D At) Measure(IEnumerable<Face> faces, double limit)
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
            var at = new int[us.Length, vs.Length];
            for (int j = 0; j < vs.Length; j++)
            {
                Cancellation.ThrowIfRequested();
                for (int i = 0; i < us.Length; i++)
                {
                    Point3D p = surface.Value(us[i], vs[j]);
                    scale = Math.Max(scale, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
                    off[i, j] = Off(p, i > 0 ? at[i - 1, j] : j > 0 ? at[i, j - 1] : -1, out at[i, j]);
                }
            }
            double most = 0;
            for (int i = 0; i < us.Length; i++)
            {
                for (int j = 0; j < vs.Length; j++)
                {
                    // Past the limit, only where the face is: its surface goes on past its boundary, and may leave the balls there
                    if (off[i, j] > limit && !Within(face, new Point2D(us[i], vs[j])))
                    {
                        off[i, j] = 0;
                    }
                    most = Math.Max(most, off[i, j]);
                }
            }
            var peaks = new List<(double Off, double U, double V)>();
            for (int i = 0; i < us.Length; i++)
            {
                for (int j = 0; j < vs.Length; j++)
                {
                    double here = off[i, j];
                    bool peak = here >= 0.5 * most && here > 0;
                    for (int a = Math.Max(i - 1, 0); a <= Math.Min(i + 1, us.Length - 1) && peak; a++)
                    {
                        for (int b = Math.Max(j - 1, 0); b <= Math.Min(j + 1, vs.Length - 1) && peak; b++)
                        {
                            peak = off[a, b] <= here;
                        }
                    }
                    if (peak)
                    {
                        peaks.Add(Refined(surface, us, vs, i, j, here, at[i, j]));
                    }
                }
            }
            foreach ((double d, double u, double v) in peaks.OrderByDescending(static p => p.Off))
            {
                if (d <= largest)
                {
                    break;
                }
                if (d <= limit || Within(face, new Point2D(u, v)))
                {
                    largest = d;
                    worst = surface.Value(u, v);
                    break;
                }
            }
        }
        return (largest, scale, worst);
    }

    private static bool Within(Face face, in Point2D uv) =>
        new Kerf.Engine.Classification.FaceClassifier(face, uv, 1e-9).State() is Containment.In or Containment.On;

    // A peak followed up: steps halved about it
    private (double Off, double U, double V) Refined(FaceSurfaceAdaptor surface, double[] us, double[] vs, int i, int j, double here, int near)
    {
        double u = us[i], v = vs[j], du = Step(us, i), dv = Step(vs, j);
        for (int k = 0; k < 24; k++)
        {
            bool moved = false;
            foreach ((double a, double b) in (ReadOnlySpan<(double, double)>)[(-1, 0), (1, 0), (0, -1), (0, 1)])
            {
                double nu = Math.Clamp(u + a * du, us[0], us[^1]), nv = Math.Clamp(v + b * dv, vs[0], vs[^1]);
                double d = Off(surface.Value(nu, nv), near, out int at);
                if (d > here)
                {
                    (here, u, v, near, moved) = (d, nu, nv, at, true);
                }
            }
            if (!moved)
            {
                (du, dv) = (du / 2, dv / 2);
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

    // How far a point is from the boundary of the balls' union: the least of |x - c| - r over the stations about where the
    // table's is least. hint: the table's place for the point before
    private double Off(in Point3D p, int hint, out int at)
    {
        at = 0;
        double least = double.PositiveInfinity;
        if (hint >= 0)
        {
            // Downhill along the table from the last point's place
            at = hint;
            least = Gap(p, at);
            foreach (int way in (ReadOnlySpan<int>)[-1, 1])
            {
                for (int i = at + way, stuck = 0; i >= 0 && i < _table.Count && stuck < 3; i += way)
                {
                    double d = Gap(p, i);
                    if (d < least)
                    {
                        (least, at, stuck) = (d, i, 0);
                    }
                    else
                    {
                        stuck++;
                    }
                }
            }
        }
        if (hint < 0 || Math.Abs(least) > 0.2 * _table[at].Radius)
        {
            for (int i = 0; i < _table.Count; i++)
            {
                double d = Gap(p, i);
                if (d < least)
                {
                    (least, at) = (d, i);
                }
            }
        }
        // The station where the gap is least: g = (|x - c|^2 - r^2)' = 0, by Newton's method kept inside a bracket
        (double w, RollingChain.Link link, RollingChain.Ball ball, _) = _table[at];
        double low = double.NegativeInfinity, high = double.PositiveInfinity, best = Math.Abs(least), bestGap = least;
        for (int k = 0; k < 60; k++)
        {
            (double r, double slope) = _law(w);
            if (k > 0)
            {
                RollingChain.Link now = _chain.At(w);
                double station = _chain.IsClosed ? _chain.Wrapped(w) : w;
                if (RollingChain.Solve(now, station, r, slope, ReferenceEquals(now, link) ? ball : null) is not { } next)
                {
                    break;
                }
                (ball, link) = (next, now);
            }
            Vector3D to = new(ball.Center, p);
            double gap = to.Magnitude - r;
            if (gap < bestGap)
            {
                (bestGap, best) = (gap, Math.Abs(gap));
            }
            double g = -to.Dot(ball.Speed) - r * slope, h = ball.Speed.MagnitudeSquared - slope * slope;
            if (g > 0)
            {
                high = w;
            }
            else
            {
                low = w;
            }
            double step = h > 1e-12 * ball.Speed.MagnitudeSquared ? -g / h : -Math.Sign(g) * 0.1 * _chain.Length / _table.Count;
            // A change of the gap too small to say: about g step / (2 r)
            if (Math.Abs(g * step) <= 1e-13 * r * (r + 1e-300) || Math.Abs(step) <= 1e-13 * _chain.Length || high - low <= 1e-13 * _chain.Length)
            {
                break;
            }
            double to1 = w + step;
            w = to1 <= low || to1 >= high ? (double.IsFinite(low) && double.IsFinite(high) ? (low + high) / 2 : w + step / 2) : to1;
        }
        return best;
    }

    private double Gap(in Point3D p, int i) => p.DistanceTo(_table[i].Ball.Center) - _table[i].Radius;
}
