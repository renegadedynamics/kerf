// Kerf: the tube of any edge curve with an exact rational form, by pairs of hulls (decision 89604).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>
/// The curve's points within a distance of an edge whose curve is not a line or a circle: the curve piece against the
/// pieces of the edge, each pair set aside where their pole hulls (which hold them, the weights being positive) are
/// further apart than the lower level on a separating direction; the edge's pieces halved as the curve's are, down to a
/// sixteenth of the lower level, so both shrink together and the separation is second order (review 1's S1: they
/// stopped at the lower level, and every place near the level failed unsettled). A curve piece is in where a point of the
/// edge is within the upper level less the piece's reach from its middle, or by a witness track: the edge's span between
/// the feet of the piece's two ends, matched to it linearly, keeps within max(|f(0)|, |f(1)|) + sup|f″|/8 of it, f the
/// difference, so a run along the edge (its own edge, or one shared) is in at pieces of the order √(T/κ), not T.
/// Coordinates are taken from a point of the edge, so their rounding is that of the edge's size, not its distance from
/// the origin.
/// </summary>
internal sealed class CurveTubeBand : BandTest<CurveTubeBand.State>
{
    private readonly double _lower, _upper;
    private readonly IReadOnlyList<Piece> _edge;
    private readonly Vec _ref;
    private readonly Work _work;

    internal CurveTubeBand(double lower, double upper, IReadOnlyList<Piece> edge, Work work)
    {
        _lower = lower;
        _upper = upper;
        _edge = edge;
        _ref = edge[0].Anchor;
        _work = work;
        Vec min = edge[0].Box().Min, max = edge[0].Box().Max;
        foreach (Piece p in edge)
        {
            var (a, b) = p.Box();
            min = Vec.Min(min, a);
            max = Vec.Max(max, b);
        }

        var pad = new Vec(upper, upper, upper);
        Reach = (min - pad, max + pad);
    }

    /// <summary>A box outside which nothing is in.</summary>
    internal (Vec Min, Vec Max) Reach { get; }

    /// <summary>A piece of the edge near the curve's: which span of the edge it is from, and its range there.</summary>
    internal readonly record struct Near(Piece Piece, Hull Hull, int Span, double S0, double S1);

    internal sealed record State(Piece Curve, Hull Hull, List<Near> Near);

    /// <summary>The poles' box, centroid and radius about it, and the poles, taken from the band's reference point.</summary>
    internal readonly record struct Hull(Vec Min, Vec Max, Vec Center, double Radius, Vec[] Points)
    {
        internal static Hull Of(Piece p, Vec origin)
        {
            Vec shift = p.Anchor - origin;
            var points = new Vec[p.Poles.Length];
            var min = new Vec(double.MaxValue, double.MaxValue, double.MaxValue);
            var max = new Vec(double.MinValue, double.MinValue, double.MinValue);
            var sum = new Vec(0, 0, 0);
            for (int k = 0; k < points.Length; k++)
            {
                Vec q = shift + p.Poles[k];
                points[k] = q;
                min = Vec.Min(min, q);
                max = Vec.Max(max, q);
                sum += q;
            }

            Vec center = sum * (1.0 / points.Length);
            double radius = points.Max(q => (q - center).Length);
            return new Hull(min, max, center, radius, points);
        }

        /// <summary>A lower bound on the distance between any point of one hull and any of the other.</summary>
        internal double Gap(Hull other)
        {
            double dx = Math.Max(0, Math.Max(other.Min.X - Max.X, Min.X - other.Max.X));
            double dy = Math.Max(0, Math.Max(other.Min.Y - Max.Y, Min.Y - other.Max.Y));
            double dz = Math.Max(0, Math.Max(other.Min.Z - Max.Z, Min.Z - other.Max.Z));
            double box = Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
            // Along the line between the centroids: the gap of the projections of the two pole sets
            Vec d = other.Center - Center;
            double length = d.Length;
            if (length > 0)
            {
                d *= 1 / length;
                double mineMax = double.MinValue, theirsMin = double.MaxValue;
                foreach (Vec q in Points)
                {
                    mineMax = Math.Max(mineMax, q.Dot(d));
                }

                foreach (Vec q in other.Points)
                {
                    theirsMin = Math.Min(theirsMin, q.Dot(d));
                }

                box = Math.Max(box, theirsMin - mineMax);
            }

            return box;
        }
    }

    // Rounding of the gaps: coordinates' size times a few units, and the cut of the piece from its whole
    private static double Slack(Hull h, Piece p) => 64 * Bernstein.Unit * (h.Max.Size + h.Min.Size + p.Scale);

    internal override State Root(Piece piece) =>
        new(piece, Hull.Of(piece, _ref), [.. _edge.Select((e, i) => new Near(e, Hull.Of(e, _ref), i, 0, 1))]);

    internal override Piece PieceOf(State state) => state.Curve;

    internal override Decision Decide(State state, int depth)
    {
        var near = new List<Near>();
        // The rounding of the curve's own making counts against both levels
        double slack = Slack(state.Hull, state.Curve) + state.Curve.Blur;
        double finest = _lower / 16;
        var queue = new Stack<Near>(state.Near);
        while (queue.Count > 0)
        {
            Near e = queue.Pop();
            if (state.Hull.Gap(e.Hull) - slack - Slack(e.Hull, e.Piece) - e.Piece.Blur > _lower)
            {
                continue;
            }

            // Halve the edge's piece while it is much larger than the curve's, down to a fraction of the level
            if (e.Hull.Radius > 2 * state.Hull.Radius && e.Hull.Radius > finest)
            {
                double m = (e.S0 + e.S1) / 2;
                Piece a = e.Piece.Restricted(0, 0.5), b = e.Piece.Restricted(0.5, 1);
                queue.Push(new Near(b, Hull.Of(b, _ref), e.Span, m, e.S1));
                queue.Push(new Near(a, Hull.Of(a, _ref), e.Span, e.S0, m));
                _work.Glance(_work.At);
            }
            else
            {
                near.Add(e);
            }
        }

        _work.Spend(_work.At, near.Count / 16);
        state.Near.Clear();
        state.Near.AddRange(near);
        if (near.Count == 0)
        {
            return Decision.Out;
        }

        // In: some point of the edge within the upper level less the curve piece's reach from its middle
        Vec middle = Relative(state.Curve, 0.5);
        double reach = state.Curve.Poles.Max(q => (q - state.Curve.LocalAt(0.5)).Length);
        if (reach + slack < _upper)
        {
            double best = double.MaxValue;
            foreach (Near e in near)
            {
                best = Math.Min(best, Nearest(e.Piece, middle).Distance);
                if (best + reach + slack <= _upper)
                {
                    return Decision.Inside;
                }
            }
        }

        return Witness(state, near, slack) ? Decision.Inside : Decision.Halve;
    }

    // The witness track: the feet of the piece's ends on one span of the edge, and the bound of decision 89604's freeform
    // inclusion between them; each span near both ends tried (at a joint of two spans both ends' feet may lie on either)
    private bool Witness(State state, List<Near> near, double slack)
    {
        Vec c0 = Relative(state.Curve, 0), c1 = Relative(state.Curve, 1);
        double curveBend = double.NaN;
        foreach (int span in near.Select(e => e.Span).Distinct())
        {
            var (ua, fa) = Foot(c0, near, span);
            var (ub, fb) = Foot(c1, near, span);
            double lo = Math.Min(ua, ub), hi = Math.Max(ua, ub);
            if (Math.Max(fa, fb) + slack >= _upper || !(hi > lo))
            {
                continue;
            }

            _work.Spend(_work.At, 2);
            if (double.IsNaN(curveBend))
            {
                curveBend = state.Curve.SecondDerivativeBound();
            }

            Piece track = _edge[span].Restricted(lo, hi);
            if (Matched(state.Curve, track, reversed: ua > ub) is { } within && within + slack + track.Blur <= _upper)
            {
                return true;
            }

            // f(s) = C(s) − E(p(s)), p linear from the one foot to the other: its ends' lengths are the feet's distances
            double bend = (curveBend + track.SecondDerivativeBound()) / 8;
            if (Math.Max(fa, fb) + bend + slack + track.Blur <= _upper)
            {
                return true;
            }
        }

        return false;
    }

    // Where the curve's piece and the track have one degree and the same weights (up to a factor; the track's reversed
    // where it runs the other way), f = C − E∘p is itself a rational Bézier on the same weights, its poles the differences,
    // so it lies in their hull: the largest difference bounds it. An edge's own curve, or an edge shared with the face, is
    // in at once, whatever its length
    private double? Matched(Piece curve, Piece track, bool reversed)
    {
        int n = curve.Poles.Length;
        if (track.Poles.Length != n)
        {
            return null;
        }

        double ratio = track.Weights[reversed ? n - 1 : 0] / curve.Weights[0], largest = 0;
        Vec shift = track.Anchor - curve.Anchor;
        for (int k = 0; k < n; k++)
        {
            int j = reversed ? n - 1 - k : k;
            if (Math.Abs((track.Weights[j] / curve.Weights[k]) - ratio) > 1e-12 * ratio)
            {
                return null;
            }

            largest = Math.Max(largest, (curve.Poles[k] - (shift + track.Poles[j])).Length);
        }

        // The weights' own mismatch moves the curve by at most that fraction of the poles' spread
        return largest + (4e-12 * curve.Scale);
    }

    // The nearest point found on the near pieces of one span: its parameter on the span and its distance from the span there
    private (double U, double Distance) Foot(Vec p, List<Near> near, int span)
    {
        (double U, double Distance) best = (0, double.MaxValue);
        foreach (Near e in near)
        {
            if (e.Span != span)
            {
                continue;
            }

            var (s, d) = Nearest(e.Piece, p);
            if (d < best.Distance)
            {
                best = (e.S0 + (s * (e.S1 - e.S0)), d);
            }
        }

        // The distance from the span itself at that parameter, as the track will use it
        return (best.U, (Relative(_edge[span], best.U) - p).Length);
    }

    // A piece's point, from the band's reference point
    private Vec Relative(Piece piece, double s) => (piece.Anchor - _ref) + piece.LocalAt(s);

    internal override State Restrict(State state, double a, double b)
    {
        Piece piece = state.Curve.Restricted(a, b);
        return new State(piece, Hull.Of(piece, _ref), [.. state.Near]);
    }

    /// <summary>The nearest point found on the piece to <paramref name="p"/> (from the band's reference point): its
    /// parameter and distance (a point of it, so an upper bound on the piece's distance).</summary>
    private (double S, double Distance) Nearest(Piece piece, Vec p)
    {
        Vec target = p - (piece.Anchor - _ref);
        double bestS = 0, best = double.MaxValue;
        for (int k = 0; k <= 8; k++)
        {
            double d = (piece.LocalAt(k / 8.0) - target).Length;
            if (d < best)
            {
                best = d;
                bestS = k / 8.0;
            }
        }

        double lo = Math.Max(0, bestS - 0.125), hi = Math.Min(1, bestS + 0.125);
        for (int i = 0; i < 60 && hi - lo > 1e-15; i++)
        {
            double m1 = lo + ((hi - lo) * 0.381966), m2 = lo + ((hi - lo) * 0.618034);
            if ((piece.LocalAt(m1) - target).Length < (piece.LocalAt(m2) - target).Length)
            {
                hi = m2;
            }
            else
            {
                lo = m1;
            }
        }

        double sm = (lo + hi) / 2, dm = (piece.LocalAt(sm) - target).Length;
        return dm < best ? (sm, dm) : (bestS, best);
    }

    /// <summary>The distance from a point to the edge (to a point found on it: exact where the search finds the nearest),
    /// the pieces tried nearest box first and those whose box is further than the best found skipped.</summary>
    internal double Distance(Vec point)
    {
        Vec p = point - _ref;
        var order = new List<(double Bound, int Index)>(_edge.Count);
        for (int i = 0; i < _edge.Count; i++)
        {
            var (min, max) = _edge[i].Box();
            min -= _ref;
            max -= _ref;
            double dx = Math.Max(0, Math.Max(min.X - p.X, p.X - max.X));
            double dy = Math.Max(0, Math.Max(min.Y - p.Y, p.Y - max.Y));
            double dz = Math.Max(0, Math.Max(min.Z - p.Z, p.Z - max.Z));
            order.Add((Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz)), i));
        }

        order.Sort();
        double best = double.MaxValue;
        foreach (var (bound, i) in order)
        {
            if (bound > best)
            {
                break;
            }

            var (s, d) = Nearest(_edge[i], p);
            if (_edge[i].Approx > 0)
            {
                // An approximation's nearest point, taken on the curve itself (decision 89609)
                d = (_edge[i].ExactAt(s) - _ref - p).Length;
            }

            best = Math.Min(best, d);
        }

        return best;
    }
}
