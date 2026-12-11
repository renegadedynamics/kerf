// Kerf: the tube of any edge curve with an exact rational form, by pairs of hulls (decision 89604).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>
/// The curve's points within a distance of an edge whose curve is not a line or a circle: the curve piece against the
/// pieces of the edge, each pair set aside where their pole hulls (which hold them, the weights being positive) are
/// further apart than the lower level on a separating direction; the edge's pieces halved as the curve's are, so both
/// shrink together and the separation is second order. A curve piece is in where a point of the edge is within the upper
/// level less the piece's radius about its middle (first order: a long run along such an edge costs work in proportion
/// to its length and may meet the work limit, which is loud).
/// </summary>
internal sealed class CurveTubeBand(double lower, double upper, IReadOnlyList<Piece> edge) : BandTest<CurveTubeBand.State>
{
    internal sealed record State(Piece Curve, Hull Hull, List<(Piece Piece, Hull Hull)> Near);

    /// <summary>A box and the poles' centroid and radius about it.</summary>
    internal readonly record struct Hull(Vec Min, Vec Max, Vec Centre, double Radius)
    {
        internal static Hull Of(Piece p)
        {
            var min = new Vec(double.MaxValue, double.MaxValue, double.MaxValue);
            var max = new Vec(double.MinValue, double.MinValue, double.MinValue);
            var sum = new Vec(0, 0, 0);
            foreach (Vec q in p.Poles)
            {
                min = new Vec(Math.Min(min.X, q.X), Math.Min(min.Y, q.Y), Math.Min(min.Z, q.Z));
                max = new Vec(Math.Max(max.X, q.X), Math.Max(max.Y, q.Y), Math.Max(max.Z, q.Z));
                sum += q;
            }

            Vec centre = sum * (1.0 / p.Poles.Length);
            double radius = p.Poles.Max(q => (q - centre).Length);
            return new Hull(min, max, centre, radius);
        }

        /// <summary>A lower bound on the distance between any point of one hull and any of the other.</summary>
        internal double Gap(Hull other, Piece mine, Piece theirs)
        {
            double dx = Math.Max(0, Math.Max(other.Min.X - Max.X, Min.X - other.Max.X));
            double dy = Math.Max(0, Math.Max(other.Min.Y - Max.Y, Min.Y - other.Max.Y));
            double dz = Math.Max(0, Math.Max(other.Min.Z - Max.Z, Min.Z - other.Max.Z));
            double box = Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
            // Along the line between the centroids: the gap of the projections of the two pole sets
            Vec d = other.Centre - Centre;
            double length = d.Length;
            if (length > 0)
            {
                d *= 1 / length;
                double mineMax = mine.Poles.Max(q => q.Dot(d)), theirsMin = theirs.Poles.Min(q => q.Dot(d));
                box = Math.Max(box, theirsMin - mineMax);
            }

            return box;
        }
    }

    // Rounding of the gaps: coordinates' size times a few units
    private static double Slack(Hull h) => 64 * Bernstein.Unit * (h.Max.Size + h.Min.Size);

    internal override State Root(Piece piece) =>
        new(piece, Hull.Of(piece), [.. edge.Select(e => (e, Hull.Of(e)))]);

    internal override Verdict Decide(State state, int depth)
    {
        var near = new List<(Piece, Hull)>();
        double slack = Slack(state.Hull);
        foreach (var (piece, hull) in state.Near)
        {
            if (state.Hull.Gap(hull, state.Curve, piece) - slack > lower)
            {
                continue;
            }

            // Halve the edge's piece while it is much larger than the curve's, so the two shrink together
            if (hull.Radius > 2 * state.Hull.Radius && hull.Radius > lower)
            {
                Piece a = piece.Restricted(0, 0.5), b = piece.Restricted(0.5, 1);
                foreach (Piece half in new[] { a, b })
                {
                    Hull h = Hull.Of(half);
                    if (state.Hull.Gap(h, state.Curve, half) - slack <= lower)
                    {
                        near.Add((half, h));
                    }
                }
            }
            else
            {
                near.Add((piece, hull));
            }
        }

        state.Near.Clear();
        state.Near.AddRange(near);
        if (near.Count == 0)
        {
            return Verdict.Out;
        }

        // In: some point of the edge within the upper level less the curve piece's reach from its middle
        Vec middle = state.Curve.At(0.5);
        double reach = state.Curve.Poles.Max(q => (q - middle).Length);
        if (reach + slack < upper)
        {
            double best = double.MaxValue;
            foreach (var (piece, _) in near)
            {
                best = Math.Min(best, Nearest(piece, middle));
                if (best + reach + slack <= upper)
                {
                    return Verdict.In;
                }
            }
        }

        return Verdict.Split;
    }

    internal override (State Left, State Right) Split(State state)
    {
        Piece a = state.Curve.Restricted(0, 0.5), b = state.Curve.Restricted(0.5, 1);
        return (new State(a, Hull.Of(a), [.. state.Near]), new State(b, Hull.Of(b), [.. state.Near]));
    }

    /// <summary>The distance to a point of the piece found near <paramref name="p"/> (a point of it, so an upper bound on
    /// the piece's distance).</summary>
    internal static double Nearest(Piece piece, Vec p)
    {
        double bestS = 0, best = double.MaxValue;
        for (int k = 0; k <= 8; k++)
        {
            double d = (piece.At(k / 8.0) - p).Length;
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
            if ((piece.At(m1) - p).Length < (piece.At(m2) - p).Length)
            {
                hi = m2;
            }
            else
            {
                lo = m1;
            }
        }

        return Math.Min(best, (piece.At((lo + hi) / 2) - p).Length);
    }

    /// <summary>The distance from a point to the edge (to a point found on it: exact where the search finds the nearest).</summary>
    internal double Distance(Vec p) => edge.Min(e => Nearest(e, p));
}
