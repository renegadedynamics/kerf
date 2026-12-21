// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// What a ball of changing radius takes off a straight edge between two planes, worked out apart from the kernel (lane VRF).
/// Along the edge, x from 0 to L; the faces meet at the angle α (the material's, or on a concave edge the space's). The ball
/// at s touches both faces: its centre is r(s)/sin(α/2) from the edge on the bisector. In the plane x, the ray from the edge
/// at β from the bisector enters the union of the balls at ρ(x, β), the least root over s of
/// ρ² − 2ρ p r(s) + (d² − 1) r(s)² + (x − s)² = 0, with p = cos β / sin(α/2), d = 1/sin(α/2).
/// </summary>
/// <remarks>
/// <para><b>Linear law, r = a + ks:</b> the balls are similar about the cone's apex, so ρ(x, β) = r(x) h(β). Putting s's
/// quadratic's discriminant to nothing (the envelope), with m = d² − 1 = cot²(α/2) and q = p² − m:
/// h = (p − √(q (1 + m k²))) / (1 − k² q). So the volume is ∫r² dx · ½∫h² dβ, and the round's area
/// ∫r dx · ∫√(h² + h'² + k² h⁴) dβ: closed forms but for one integral each in β, which is smooth.</para>
/// <para><b>Any law:</b> ρ by minimizing over s, the law carried on past the ends along its end slopes, both integrals by Gauss.</para>
/// </remarks>
internal static class VariableRound
{
    /// <summary>The volume taken off, the round's area, the width it takes off each face (∫r cot(α/2)) and the area it takes off the
    /// plane at each end, for the radius running straight from a to b over a length.</summary>
    public static (double Volume, double Area, double Strip, double Start, double End) Linear(double a, double b, double length, double alpha)
    {
        double k = (b - a) / length, sin = Math.Sin(alpha / 2), cot = 1 / Math.Tan(alpha / 2), m = cot * cot;
        double H(double beta)
        {
            double p = Math.Cos(beta) / sin, q = Math.Max(p * p - m, 0);
            return (p - Math.Sqrt(q * (1 + m * k * k))) / (1 - k * k * q);
        }
        // β = (α/2) sin(πu/2), so that h's square root at the contacts is smooth in u
        double sector = 0, arc = 0;
        foreach ((double u, double w) in Gauss(-1, 1, 200))
        {
            double beta = alpha / 2 * Math.Sin(Math.PI * u / 2), dBeta = alpha / 2 * Math.PI / 2 * Math.Cos(Math.PI * u / 2);
            double h = H(beta), e = 1e-5;
            double lo = Math.Max(u - e, -1), hi = Math.Min(u + e, 1);
            double dh = (H(alpha / 2 * Math.Sin(Math.PI * hi / 2)) - H(alpha / 2 * Math.Sin(Math.PI * lo / 2))) / (hi - lo);
            sector += w * dBeta * h * h / 2;
            arc += w * Math.Sqrt(dh * dh + dBeta * dBeta * (h * h + k * k * h * h * h * h));
        }
        double r2 = (a * a + a * b + b * b) / 3 * length, r1 = (a + b) / 2 * length;
        return (r2 * sector, r1 * arc, r1 * cot, a * a * sector, b * b * sector);
    }

    /// <summary>The volume taken off by any law r with its slope dr on [0, length], smooth on each of the pieces.</summary>
    public static double Volume(Func<double, double> r, Func<double, double> dr, double[] pieces, double alpha, int nodes = 24)
    {
        double total = 0;
        for (int i = 0; i + 1 < pieces.Length; i++)
        {
            foreach ((double x, double w) in Gauss(pieces[i], pieces[i + 1], nodes))
            {
                total += w * Section(r, dr, pieces[^1], alpha, x, nodes);
            }
        }
        return total;
    }

    /// <summary>The area taken off the plane x.</summary>
    public static double Section(Func<double, double> r, Func<double, double> dr, double length, double alpha, double x, int nodes = 24)
    {
        double sin = Math.Sin(alpha / 2), m = 1 / (sin * sin) - 1, r0 = r(0), r1 = r(length), d0 = dr(0), d1 = dr(length);
        double R(double s) => s < 0 ? r0 + d0 * s : s > length ? r1 + d1 * (s - length) : r(s);
        double rx = R(x);
        if (rx <= 0)
        {
            return 0;
        }
        double area = 0;
        foreach ((double u, double w) in Gauss(0, 1, nodes))
        {
            double beta = alpha / 2 * Math.Sin(Math.PI * u / 2), dBeta = alpha / 2 * Math.PI / 2 * Math.Cos(Math.PI * u / 2);
            double p = Math.Cos(beta) / sin;
            double Entry(double s)
            {
                double rs = R(s);
                if (rs <= 0)
                {
                    return double.PositiveInfinity;
                }
                double disc = (p * p - m) * rs * rs - (x - s) * (x - s);
                return disc < 0 ? double.PositiveInfinity : p * rs - Math.Sqrt(disc);
            }
            // The balls the ray enters about ball x are within about the greatest radius of it
            double best = Entry(x), at = x, reach = 0.02 * rx;
            for (double span = reach; span < 40 * rx && span < 2 * length; span *= 1.15)
            {
                foreach (double s in (ReadOnlySpan<double>)[x - span, x + span])
                {
                    double e = Entry(s);
                    if (e < best)
                    {
                        (best, at) = (e, s);
                    }
                }
            }
            double lo = at - Math.Max(0.02 * rx, 0.2 * Math.Abs(at - x)), hi = at + Math.Max(0.02 * rx, 0.2 * Math.Abs(at - x)), g = (Math.Sqrt(5) - 1) / 2;
            for (int i = 0; i < 80; i++)
            {
                double c = hi - g * (hi - lo), d = lo + g * (hi - lo);
                if (Entry(c) < Entry(d))
                {
                    hi = d;
                }
                else
                {
                    lo = c;
                }
            }
            best = Math.Min(best, Entry((lo + hi) / 2));
            area += 2 * w * dBeta * best * best / 2;
        }
        return area;
    }

    /// <summary>Gauss-Legendre's points and weights on [a, b].</summary>
    public static IEnumerable<(double X, double Weight)> Gauss(double a, double b, int n)
    {
        for (int i = 0; i < n; i++)
        {
            double x = Math.Cos(Math.PI * (i + 0.75) / (n + 0.5)), dp = 0;
            for (int iter = 0; iter < 100; iter++)
            {
                double p0 = 1.0, p1 = x;
                for (int j = 2; j <= n; j++)
                {
                    (p0, p1) = (p1, ((2 * j - 1) * x * p1 - (j - 1) * p0) / j);
                }
                dp = n * (x * p1 - p0) / (x * x - 1);
                double dx = p1 / dp;
                x -= dx;
                if (Math.Abs(dx) < 1e-15)
                {
                    break;
                }
            }
            yield return ((a + b) / 2 + (b - a) / 2 * x, (b - a) / ((1 - x * x) * dp * dp));
        }
    }
}
