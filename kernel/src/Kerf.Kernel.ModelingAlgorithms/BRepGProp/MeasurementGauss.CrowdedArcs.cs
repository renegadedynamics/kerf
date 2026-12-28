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

    // The most intervals in a run; how many points the lines over the whole face have past the face's own order, and gain at each
    // try; and how much of a U span a run may cover from its first point
    private const int LongestRun = 64, MorePoints = 3;
    private const double RunReach = 0.25;

    // For the tests: arcs taken in runs on this thread (counted while s_counting is set), and whether none is
    [ThreadStatic]
    internal static int s_crowded;
    [ThreadStatic]
    internal static bool s_neverCrowded;

    /// <summary>
    /// The part of the figure the arc loaded gives, taken in runs of its intervals (decision 89217). The integral over the arc of
    /// F(u, v) dv, F being the integral along U from the face's first, is over a run that of F(u0, v) dv, which depends only on
    /// the run's ends, and that of F(u, v) - F(u0, v), whose lines reach only from u0 to the arc. So the lines over the whole
    /// face are drawn for each run, not for each interval, while every interval still has points of its own. Each integral is
    /// taken at two orders, and the differences summed are the error; both orders rise with the precision asked, so a finer
    /// integration is never the same points again.
    /// </summary>
    /// <returns>False where the precision isn't met: nothing is to be taken from it.</returns>
    private bool TryCrowdedArc(FaceIntegrand surface, NCollection_Array1<double> lKnots, double l1, double l2, double[] uSpans,
                               double[] vSpans, double narrowU, int uOrder, in Point3D location, double epsilon, double least,
                               ReadOnlySpan<double> coeff, bool isByPoint, out Inertia part, out double error)
    {
        part = default;
        error = 0.0;
        int intervals = lKnots.Length() - 1;
        if (_isInf || s_neverCrowded || intervals < CrowdedFrom || intervals < CrowdedForEachSpan * (vSpans.Length - 1) || !surface.ArcIsSpline
            || lKnots.First() != l1 || lKnots.Last() != l2)
        {
            return false;
        }

        // From 1e-6 one point more for each figure asked
        int finer = Math.Clamp(RealToInt(Math.Ceiling(-Math.Log10(epsilon) - 1e-9)) - 5, 0, 7);
        surface.Bounds(out double u1, out double u2, out double v1, out double v2);
        var runs = new Runs
        {
            Surface = surface, L = lKnots, USpans = uSpans, VSpans = vSpans, NarrowU = narrowU, Location = location, IsByPoint = isByPoint,
            U1 = u1, U2 = u2, V1 = v1, V2 = v2,
            Along = GaussRule.Pair(surface.ArcDegree + finer - 1, surface.ArcDegree + finer),
            Short = GaussRule.Pair(2 + finer, 3 + finer),
        };

        // The short lines, which every interval has
        var ends = new List<(int From, int To, double U0)>();
        double close = 0.0;
        for (int i = 1; i <= intervals;)
        {
            int to = runs.End(i, Math.Min(intervals + 1, i + LongestRun));
            double u0 = runs.At((i + to) / 2).X;
            ends.Add((i, to, u0));
            close += FromItsLine(runs, i, to, u0, coeff, ref part);
            i = to;
        }

        // The long ones, a few for each run: of more points until the precision is met
        for (int order = uOrder + MorePoints + finer; ; order += MorePoints)
        {
            if (order + 2 > Gpm)
            {
                return false;
            }

            GaussRule[] rules = GaussRule.Pair(order, order + 2);
            Inertia lines = default;
            error = close;
            foreach ((int From, int To, double U0) run in ends)
            {
                error += OfItsLine(runs, rules, run.From, run.To, run.U0, coeff, ref lines);
            }

            double sum = part.Mass + lines.Mass;
            double allowed = 0.9 * Math.Max(least, Math.Abs(sum) * epsilon);
            if (!double.IsFinite(error) || close > allowed)
            {
                return false;
            }

            if (error <= allowed)
            {
                AddAndRestoreInertia(lines, ref part);
                break;
            }
        }

        if (s_counting)
        {
            s_crowded++;
        }

        return true;
    }

    // Two Gauss rules, the second of more points
    private readonly record struct GaussRule(math_Vector Points, math_Vector Weights, int Order)
    {
        public static GaussRule[] Pair(int first, int second) => [Of(first), Of(second)];

        private static GaussRule Of(int order)
        {
            var rule = new GaussRule(new math_Vector(1, order), new math_Vector(1, order), order);
            NumericTables.GaussPoints(order, rule.Points);
            NumericTables.GaussWeights(order, rule.Weights);
            return rule;
        }
    }

    // What every run of an arc needs
    private sealed class Runs
    {
        public required FaceIntegrand Surface;
        public required NCollection_Array1<double> L;
        public required double[] USpans, VSpans;
        public required GaussRule[] Along, Short;
        public double NarrowU, U1, U2, V1, V2;
        public Point3D Location;
        public bool IsByPoint;

        public Point2D At(int knot)
        {
            Surface.D12d(L[knot], out Point2D p, out _);
            return new Point2D(Math.Clamp(p.X, U1, U2), Math.Clamp(p.Y, V1, V2));
        }

        // Where the run from a knot ends, at most `most`: within one V span, and near its first point in U
        public int End(int from, int most)
        {
            double u = At(from).X, reach = RunReach * Span(USpans, u);
            int cell = Cell(VSpans, At(from, from + 1).Y);
            for (int to = from + 1; to < most; to++)
            {
                if (Math.Abs(At(to).X - u) > reach || Cell(VSpans, At(to, to + 1).Y) != cell)
                {
                    return to;
                }
            }

            return most;
        }

        private Point2D At(int knot, int next)
        {
            Surface.D12d(0.5 * (L[knot] + L[next]), out Point2D p, out _);
            return p;
        }

        private static double Span(double[] spans, double at)
        {
            int cell = Cell(spans, at);
            return spans[cell + 1] - spans[cell];
        }

        private static int Cell(double[] spans, double at)
        {
            int found = Array.BinarySearch(spans, at);
            return Math.Clamp(found >= 0 ? found : ~found - 1, 0, spans.Length - 2);
        }
    }

    // Adds one run's part from its line u0 to the arc; its error
    private double FromItsLine(Runs runs, int from, int to, double u0, ReadOnlySpan<double> coeff, ref Inertia part)
    {
        double error = 0.0;
        for (int i = from; i < to; i++)
        {
            Kerf.Cancellation.ThrowIfRequested();
            double middle = 0.5 * (runs.L[i + 1] + runs.L[i]), half = 0.5 * (runs.L[i + 1] - runs.L[i]), coarse = 0.0, fine = 0.0, within = 0.0;
            for (int k = 0; k < 2; k++)
            {
                GaussRule rule = runs.Along[k];
                for (int g = 1; g <= rule.Order; g++)
                {
                    runs.Surface.D12d(middle + half * rule.Points.Value(g), out Point2D p, out Vector2D d);
                    double w = d.Y * half * rule.Weights.Value(g);
                    double u = Math.Clamp(p.X, runs.U1, runs.U2), v = Math.Clamp(p.Y, runs.V1, runs.V2);
                    if (k == 0)
                    {
                        coarse += Line(runs, runs.Short[1], u0, u, v, coeff).Mass * w;
                        continue;
                    }

                    Inertia line = Line(runs, runs.Short[1], u0, u, v, coeff);
                    within += Math.Abs(w * (line.Mass - Line(runs, runs.Short[0], u0, u, v, coeff).Mass));
                    fine += line.Mass * w;
                    MultAndRestoreInertia(w, ref line);
                    AddAndRestoreInertia(line, ref part);
                }
            }

            error += Math.Abs(fine - coarse) + within;
        }

        return error;
    }

    // Adds one run's part from the face's first U to its line u0; its error
    private double OfItsLine(Runs runs, GaussRule[] rules, int from, int to, double u0, ReadOnlySpan<double> coeff, ref Inertia part)
    {
        double va = runs.At(from).Y, vb = runs.At(to).Y;
        if (va == vb || u0 - runs.U1 < runs.NarrowU)
        {
            return 0.0;
        }

        // Across, D12d gives the boundary's step the other way round, as its loop runs in the parameters changed over
        double way = runs.Surface.Across ? -1.0 : 1.0;
        double middle = 0.5 * (va + vb), half = 0.5 * (vb - va), coarse = 0.0, fine = 0.0, within = 0.0;
        for (int k = 0; k < 2; k++)
        {
            GaussRule rule = rules[k];
            for (int g = 1; g <= rule.Order; g++)
            {
                double v = middle + half * rule.Points.Value(g), w = way * half * rule.Weights.Value(g);
                Inertia line = Line(runs, rules[1], runs.U1, u0, v, coeff);
                if (k == 0)
                {
                    coarse += line.Mass * w;
                    continue;
                }

                within += Math.Abs(w * (line.Mass - Line(runs, rules[0], runs.U1, u0, v, coeff).Mass));
                fine += line.Mass * w;
                MultAndRestoreInertia(w, ref line);
                AddAndRestoreInertia(line, ref part);
            }
        }

        return Math.Abs(fine - coarse) + within;
    }

    // The integral along U from ua to ub at v, broken at the surface's U spans
    private Inertia Line(Runs runs, in GaussRule rule, double ua, double ub, double v, ReadOnlySpan<double> coeff)
    {
        Inertia line = default;
        double lo = Math.Min(ua, ub), hi = Math.Max(ua, ub), a = lo;
        int next = Array.BinarySearch(runs.USpans, lo);
        next = next >= 0 ? next + 1 : ~next;
        while (a < hi)
        {
            double b = next < runs.USpans.Length ? Math.Min(runs.USpans[next++], hi) : hi;
            double middle = 0.5 * (a + b), half = 0.5 * (b - a), signed = ub < ua ? -half : half;
            for (int g = 1; g <= rule.Order; g++)
            {
                runs.Surface.Normal(middle + half * rule.Points.Value(g), v, out Point3D point, out Vector3D normal);
                double w = signed * rule.Weights.Value(g);
                if (_type == BRepGProp_GaussType.Vinert)
                {
                    ComputeVInertiaOfElementaryPart(point, normal, runs.Location, w, coeff, runs.IsByPoint, ref line);
                }
                else
                {
                    ComputeSInertiaOfElementaryPart(point, normal, runs.Location, w, ref line);
                }
            }

            a = b;
        }

        return line;
    }
}
