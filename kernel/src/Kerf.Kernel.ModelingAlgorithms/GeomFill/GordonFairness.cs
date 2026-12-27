// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Splines;
using Kerf.Engine.Numerics;
using Kerf.Geometry;

namespace Kerf.Engine.Construction.Surfaces;

/// <summary>
/// How a Gordon surface made by a smooth law compares with the creased one it would replace (decision 84107): whether its
/// normal is turned over anywhere, and how many times that one's are its largest curvature (<c>Sharper</c>), its bending
/// energy (<c>Energy</c>, the squares of the principal curvatures over the area) and, at the worst place, its curvature
/// beside that one's largest near there (<c>Nearby</c>).
/// </summary>
internal readonly record struct GordonFairness(bool TurnsOver, double Sharper, double Energy, double Nearby)
{
    /// <summary>The most each may be for the smooth surface to be kept.</summary>
    public const double MostSharper = 2, MostEnergy = 1.25, MostNearby = 2;

    // A bend of a radius of twenty times the network's size is too slight to be a ratio: a flat network's rounding is
    // never one. How near is near: this fraction of the way across the cell between curves
    internal const double SlightBend = 0.05, Near = 0.25;

    // Gauss's nine points on [-1, 1]: a law nearly stops at a crossing, and the curvature peaks beside it, where they lie closest
    private static readonly double[] Points = [-0.9681602395076261, -0.8360311073266358, -0.6133714327005904, -0.3242534234038089, 0,
                                               0.3242534234038089, 0.6133714327005904, 0.8360311073266358, 0.9681602395076261];
    private static readonly double[] Shares = [0.0812743883615744, 0.1806481606948574, 0.2606106964029354, 0.3123470770400029, 0.3302393550012598,
                                               0.3123470770400029, 0.2606106964029354, 0.1806481606948574, 0.0812743883615744];

    public bool IsFair => !TurnsOver && Sharper <= MostSharper && Energy <= MostEnergy && Nearby <= MostNearby;

    /// <summary>
    /// Compares them at nine points each way of every span of the smooth one, the creased one at the same parameters.
    /// <paramref name="guideU"/> and <paramref name="profileV"/> are the curves' parameters, the cells' sides.
    /// </summary>
    public static GordonFairness Of(BSplineSurface smooth, BSplineSurface creased, IReadOnlyList<double> guideU, IReadOnlyList<double> profileV, double slight = SlightBend, double near = Near)
    {
        var (u, shareU) = Sites(smooth, true);
        var (v, shareV) = Sites(smooth, false);
        Bends now = new(smooth, u, v), before = new(creased, u, v);
        bool turnsOver = false;
        double area = 0, sharpNow = 0, sharpBefore = 0, energyNow = 0, energyBefore = 0;
        for (int a = 0; a < u.Length; a++)
            for (int b = 0; b < v.Length; b++)
            {
                double share = shareU[a] * shareV[b];
                turnsOver |= now.Normal[a, b].Dot(before.Normal[a, b]) < 0;
                area += share * before.Normal[a, b].Magnitude;
                (sharpNow, sharpBefore) = (Math.Max(sharpNow, now.Sharpest[a, b]), Math.Max(sharpBefore, before.Sharpest[a, b]));
                energyNow += share * now.Normal[a, b].Magnitude * now.Squares[a, b];
                energyBefore += share * before.Normal[a, b].Magnitude * before.Squares[a, b];
            }
        double floor = slight / Math.Sqrt(area), nearby = 0;
        // The creased surface's largest near each point: along u, then along v
        var (reachU, reachV) = (Reach(u, guideU, near), Reach(v, profileV, near));
        var along = new double[u.Length, v.Length];
        for (int b = 0; b < v.Length; b++)
            for (int a = 0; a < u.Length; a++)
                for (int k = reachU[a].From; k <= reachU[a].To; k++)
                    along[a, b] = Math.Max(along[a, b], before.Sharpest[k, b]);
        for (int a = 0; a < u.Length; a++)
            for (int b = 0; b < v.Length; b++)
            {
                if (!(now.Sharpest[a, b] > floor))
                    continue;
                double there = floor;
                for (int k = reachV[b].From; k <= reachV[b].To; k++)
                    there = Math.Max(there, along[a, k]);
                nearby = Math.Max(nearby, now.Sharpest[a, b] / there);
            }
        return new GordonFairness(turnsOver, Math.Max(sharpNow, floor) / Math.Max(sharpBefore, floor),
                                  Math.Max(energyNow, slight * slight) / Math.Max(energyBefore, slight * slight), Math.Max(1, nearby));
    }

    // The points on every span along u or v, and the share of the integral each takes
    private static (double[] At, double[] Share) Sites(BSplineSurface s, bool isU)
    {
        int spans = (isU ? s.UKnotCount : s.VKnotCount) - 1;
        double[] at = new double[spans * Points.Length], share = new double[at.Length];
        for (int k = 0; k < spans; k++)
        {
            double low = isU ? s.UKnot(k + 1) : s.VKnot(k + 1), half = 0.5 * ((isU ? s.UKnot(k + 2) : s.VKnot(k + 2)) - low);
            for (int g = 0; g < Points.Length; g++)
                (at[k * Points.Length + g], share[k * Points.Length + g]) = (low + half * (1 + Points[g]), half * Shares[g]);
        }
        return (at, share);
    }

    // The points near each: within a fraction of the width of its cell
    private static (int From, int To)[] Reach(double[] at, IReadOnlyList<double> curves, double near)
    {
        double[] sides = [at[0], .. curves.Where(c => c > at[0] && c < at[^1]).Order(), at[^1]];
        var reach = new (int, int)[at.Length];
        for (int k = 0, cell = 0; k < at.Length; k++)
        {
            while (cell + 2 < sides.Length && at[k] > sides[cell + 1])
                cell++;
            double by = near * (sides[cell + 1] - sides[cell]);
            int from = k, to = k;
            while (from > 0 && at[k] - at[from - 1] <= by)
                from--;
            while (to + 1 < at.Length && at[to + 1] - at[k] <= by)
                to++;
            reach[k] = (from, to);
        }
        return reach;
    }

    /// <summary>A surface's normals (the cross products of its derivatives), the larger principal curvature and the sum of
    /// the squares of both, on a grid: the poles are summed along u once for each row of it, so a point costs little.</summary>
    private sealed class Bends
    {
        public readonly Vector3D[,] Normal;
        public readonly double[,] Sharpest, Squares;

        public Bends(BSplineSurface s, double[] u, double[] v)
        {
            (Normal, Sharpest, Squares) = (new Vector3D[u.Length, v.Length], new double[u.Length, v.Length], new double[u.Length, v.Length]);
            int columns = s.VControlPointCount, pu = s.UDegree, pv = s.VDegree;
            bool isRational = s.IsURational || s.IsVRational;
            // Relative to the first pole, so a surface far from the origin rounds with its size; weighted
            Point3D origin = s.Pole(1, 1);
            var poles = new double[4 * s.UControlPointCount * columns];
            for (int i = 0, to = 0; i < s.UControlPointCount; i++)
                for (int j = 0; j < columns; j++, to += 4)
                {
                    double w = isRational ? s.Weight(i + 1, j + 1) : 1;
                    Vector3D p = s.Pole(i + 1, j + 1) - origin;
                    (poles[to], poles[to + 1], poles[to + 2], poles[to + 3]) = (p.X * w, p.Y * w, p.Z * w, w);
                }
            var (firstU, basisU) = Basis(s.InternalUKnotSequence(), pu, u);
            var (firstV, basisV) = Basis(s.InternalVKnotSequence(), pv, v);
            var rows = new double[3 * 4 * columns];     // the value and two derivatives along u of each column's sum
            Span<double> d = stackalloc double[6 * 4];  // S, Su, Suu, Sv, Suv, Svv
            for (int a = 0; a < u.Length; a++)
            {
                Cancellation.ThrowIfRequested();
                Array.Clear(rows);
                for (int i = 0; i <= pu; i++)
                {
                    int from = 4 * columns * (firstU[a] + i);
                    for (int order = 0; order < 3; order++)
                    {
                        double n = basisU[a, order, i];
                        int to = 4 * columns * order;
                        for (int c = 0; c < 4 * columns; c++)
                            rows[to + c] += n * poles[from + c];
                    }
                }
                for (int b = 0; b < v.Length; b++)
                {
                    d.Clear();
                    for (int j = 0; j <= pv; j++)
                    {
                        int column = 4 * (firstV[b] + j);
                        double n0 = basisV[b, 0, j], n1 = basisV[b, 1, j], n2 = basisV[b, 2, j];
                        for (int c = 0; c < 4; c++)
                        {
                            double s0 = rows[column + c], s1 = rows[4 * columns + column + c], s2 = rows[8 * columns + column + c];
                            d[c] += n0 * s0;
                            d[4 + c] += n0 * s1;
                            d[8 + c] += n0 * s2;
                            d[12 + c] += n1 * s0;
                            d[16 + c] += n1 * s1;
                            d[20 + c] += n2 * s0;
                        }
                    }
                    Set(a, b, d, isRational);
                }
            }
        }

        private void Set(int a, int b, ReadOnlySpan<double> d, bool isRational)
        {
            static Vector3D At(ReadOnlySpan<double> d, int k) => new(d[4 * k], d[4 * k + 1], d[4 * k + 2]);
            Vector3D point = At(d, 0), u = At(d, 1), uu = At(d, 2), v = At(d, 3), uv = At(d, 4), vv = At(d, 5);
            if (isRational)
            {
                double w = d[3], wu = d[7], wuu = d[11], wv = d[15], wuv = d[19], wvv = d[23];
                point /= w;
                u = (u - wu * point) / w;
                v = (v - wv * point) / w;
                uu = (uu - 2 * wu * u - wuu * point) / w;
                uv = (uv - wu * v - wv * u - wuv * point) / w;
                vv = (vv - 2 * wv * v - wvv * point) / w;
            }
            var normal = u.Cross(v);
            double size = normal.Magnitude;
            Normal[a, b] = normal;
            if (!(size > 0))
                return;
            normal /= size;
            double e = u.Dot(u), f = u.Dot(v), g = v.Dot(v), l = uu.Dot(normal), m = uv.Dot(normal), n = vv.Dot(normal), under = size * size;
            // The principal curvatures' sum and product, so the sum of their squares and the larger
            double sum = (e * n - 2 * f * m + g * l) / under, product = (l * n - m * m) / under;
            Sharpest[a, b] = 0.5 * (Math.Abs(sum) + Math.Sqrt(Math.Max(0, sum * sum - 4 * product)));
            Squares[a, b] = Math.Max(0, sum * sum - 2 * product);
        }

        // At each parameter the first basis function that isn't 0 (from 0), and the value and two derivatives of each
        private static (int[] First, double[,,] Values) Basis(NCollection_Array1<double> knots, int degree, double[] at)
        {
            var first = new int[at.Length];
            var values = new double[at.Length, 3, degree + 1];
            var made = new Matrix(1, 3, 1, degree + 1);
            for (int k = 0; k < at.Length; k++)
            {
                BSplCLib.EvalBsplineBasis(Math.Min(2, degree), degree + 1, knots, at[k], out int from, made);
                first[k] = from - 1;
                for (int order = 0; order <= Math.Min(2, degree); order++)
                    for (int i = 0; i <= degree; i++)
                        values[k, order, i] = made[order + 1, i + 1];
            }
            return (first, values);
        }
    }
}
