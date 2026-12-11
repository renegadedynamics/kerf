// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
// Kerf's own (decision 89001); OCCT's Plate_Plate has no such measure.

using Kerf.Engine.Geometry;

namespace Kerf.Engine.Construction.Plate;

/// <summary>
/// How far a plate's free polynomial can move its surface while every constraint stays within its tolerance
/// (decision 89001).
/// </summary>
/// <remarks>
/// <para>
/// A plate of order m minimises a bending energy that every polynomial of degree m-1 or less leaves unchanged: adding
/// such a polynomial q to a plate changes neither its energy nor anything but how well it meets its constraints. If q
/// changes each constraint by no more than that constraint's tolerance, the plate with q added is exactly as good a
/// solution, and the two differ by q inside. When the constraints' points lie on or near a curve on which some such
/// polynomial vanishes (a conic for order 3, a line for order 2), q can be large inside while nearly zero at the
/// constraints, and the plate's middle is set by rounding.
/// </para>
/// <para>
/// <see cref="Spread"/> is a witness, a lower bound: a polynomial q is found (the generalised eigenvector below) and
/// scaled until its largest constraint change, each divided by its tolerance, is 1; <see cref="Spread"/> is then the
/// largest |q| over the domain's samples. So some plate of the same energy, meeting every constraint within
/// tolerance, lies <see cref="Spread"/> from this one there: the surface isn't determined more closely than that.
/// <see cref="SpreadBound"/> bounds it from above, as a root mean square over the domain: no such q has a larger
/// mean-square size over it. Both are lengths, in the plate's value units.
/// </para>
/// <para>
/// The domain is the convex hull of the constraints' points (the box of them where the hull has no area), where the
/// surface is used; the measure is unchanged by the polynomial basis chosen and by moving, turning or scaling the
/// parameter plane (it is a ratio of polynomial sizes), so it doesn't depend on the plate's scale or placement.
/// </para>
/// </remarks>
/// <param name="Spread">The witness: some equally good plate is this far from the solved one somewhere in the domain.</param>
/// <param name="SpreadBound">The root mean square over the domain of the largest such move: an upper bound in that
/// sense; infinite when the constraints don't determine the polynomial part at all.</param>
/// <param name="At">Where in the parameter plane the witness moves the surface most.</param>
/// <param name="Realized">How far the solved plate itself lies along the directions the constraints don't settle (those
/// whose spread passes the length asked for): the largest, over the domain, of its polynomial part's components along
/// them. 0 when not asked; a plate whose data don't pull it that way (a flat loop, a symmetric one) has none.</param>
internal readonly record struct PlateIndeterminacy(double Spread, double SpreadBound, Xy At, double Realized = 0)
{
    /// <summary>The measure of a plate with no free polynomial to move (or nothing solved).</summary>
    public static PlateIndeterminacy None { get; } = new(0, 0, new Xy(0, 0));

    /// <summary>Measures the free polynomial of a plate of order <paramref name="order"/> under its constraints.</summary>
    /// <param name="order">The plate's order (OCCT's "degree"), 2 to 9.</param>
    /// <param name="rows">The constraints as linear functionals of the plate's deformation (see <see cref="Row"/>).</param>
    /// <param name="points">Every point of the constraints, which give the domain.</param>
    /// <param name="polynomial">The solved plate's polynomial part, for <see cref="Realized"/>; null to skip it.</param>
    /// <param name="sensitiveLength">The spread past which a direction counts as unsettled for <see cref="Realized"/>.</param>
    internal static PlateIndeterminacy Measure(int order, IReadOnlyList<Row> rows, IReadOnlyList<Xy> points,
                                              Func<Xy, Xyz>? polynomial = null, double sensitiveLength = double.PositiveInfinity)
    {
        if (order < 2 || order > 9 || rows.Count == 0 || points.Count == 0)
        {
            return None;
        }
        int m = order * (order + 1) / 2; // monomials of degree < order
        int nUnknown = 3 * m;

        // The parameter plane centred on the points' box and scaled by each of its half sides: the basis's choice doesn't
        // change the measure, only the rounding (a long box's short side, scaled by the long one, puts its v^2 and v^4
        // below rounding, and the Gram matrix's Cholesky fails).
        double uMin = double.MaxValue, uMax = double.MinValue, vMin = double.MaxValue, vMax = double.MinValue;
        foreach (Xy p in points)
        {
            uMin = Math.Min(uMin, p.X());
            uMax = Math.Max(uMax, p.X());
            vMin = Math.Min(vMin, p.Y());
            vMax = Math.Max(vMax, p.Y());
        }
        double uc = 0.5 * (uMin + uMax), vc = 0.5 * (vMin + vMax);
        double h = 0.5 * Math.Max(uMax - uMin, vMax - vMin);
        if (!(h > 0) || !double.IsFinite(h))
        {
            return new PlateIndeterminacy(double.PositiveInfinity, double.PositiveInfinity, new Xy(uc, vc), double.PositiveInfinity);
        }
        // a side with no width is scaled by the other (its samples then span the plate's own 1e-3, below)
        double hu = 0.5 * (uMax - uMin) > 1e-9 * h ? 0.5 * (uMax - uMin) : h;
        double hv = 0.5 * (vMax - vMin) > 1e-9 * h ? 0.5 * (vMax - vMin) : h;

        List<(double U, double V)> samples = DomainSamples(points, uc, vc, hu, hv);

        // The basis at each sample, and the domain's Gram matrix of it (the mean of p p^T over the samples), the same for
        // each coordinate.
        double[][] sampleBasis = new double[samples.Count][];
        double[,] gram = new double[m, m];
        for (int si = 0; si < samples.Count; si++)
        {
            double[] basis = sampleBasis[si] = new double[m];
            Monomials(samples[si].U, samples[si].V, order, basis);
            for (int i = 0; i < m; i++)
            {
                for (int j = 0; j <= i; j++)
                {
                    gram[i, j] += basis[i] * basis[j];
                }
            }
        }
        for (int i = 0; i < m; i++)
        {
            for (int j = 0; j <= i; j++)
            {
                gram[i, j] /= samples.Count;
                gram[j, i] = gram[i, j];
            }
        }
        double[,]? chol = Cholesky(gram, m);
        if (chol is null)
        {
            return new PlateIndeterminacy(double.PositiveInfinity, double.PositiveInfinity, new Xy(uc, vc), double.PositiveInfinity);
        }

        // The constraints' matrix: each row, divided by its tolerance, applied to the basis; its mean of r r^T.
        double[][] rowVectors = new double[rows.Count][];
        double[,] gx = new double[nUnknown, nUnknown];
        double[] deriv = new double[m];
        for (int r = 0; r < rows.Count; r++)
        {
            Row row = rows[r];
            double[] vec = new double[nUnknown];
            for (int t = 0; t < row.Terms.Length; t++)
            {
                Term term = row.Terms[t];
                Derivatives((term.Point.X() - uc) / hu, (term.Point.Y() - vc) / hv, order, term.Du, term.Dv, deriv);
                double scale = Math.Pow(hu, -term.Du) * Math.Pow(hv, -term.Dv) / row.Tolerance;
                for (int d = 0; d < 3; d++)
                {
                    double c = term.Coefficient.Coord(d + 1) * scale;
                    if (c == 0)
                    {
                        continue;
                    }
                    for (int j = 0; j < m; j++)
                    {
                        vec[d * m + j] += c * deriv[j];
                    }
                }
            }
            rowVectors[r] = vec;
            for (int i = 0; i < nUnknown; i++)
            {
                if (vec[i] == 0)
                {
                    continue;
                }
                for (int j = 0; j <= i; j++)
                {
                    gx[i, j] += vec[i] * vec[j];
                }
            }
        }
        for (int i = 0; i < nUnknown; i++)
        {
            for (int j = 0; j <= i; j++)
            {
                gx[i, j] /= rows.Count;
                gx[j, i] = gx[i, j];
            }
        }

        // A = L^-1 Gx L^-T, block by block (L is the same for each coordinate); its least eigenvalue mu gives the
        // largest mean-square size 1/mu of a polynomial whose constraint changes are within tolerance on average.
        double[,] a = new double[nUnknown, nUnknown];
        double[,] tmp = new double[nUnknown, nUnknown];
        for (int bi = 0; bi < 3; bi++)
        {
            for (int bj = 0; bj < 3; bj++)
            {
                // tmp block = L^-1 * Gx block
                for (int col = 0; col < m; col++)
                {
                    for (int i = 0; i < m; i++)
                    {
                        double s = gx[bi * m + i, bj * m + col];
                        for (int k = 0; k < i; k++)
                        {
                            s -= chol[i, k] * tmp[bi * m + k, bj * m + col];
                        }
                        tmp[bi * m + i, bj * m + col] = s / chol[i, i];
                    }
                }
                // a block = tmp block * L^-T, i.e. (L^-1 * tmp block^T)^T
                for (int row = 0; row < m; row++)
                {
                    for (int i = 0; i < m; i++)
                    {
                        double s = tmp[bi * m + row, bj * m + i];
                        for (int k = 0; k < i; k++)
                        {
                            s -= chol[i, k] * a[bi * m + row, bj * m + k];
                        }
                        a[bi * m + row, bj * m + i] = s / chol[i, i];
                    }
                }
            }
        }
        SymmetricEigen(a, nUnknown, out double[] values, out double[,] vectors);
        int least = 0;
        double largest = 0;
        for (int i = 0; i < nUnknown; i++)
        {
            if (values[i] < values[least])
            {
                least = i;
            }
            largest = Math.Max(largest, values[i]);
        }
        double mu = values[least];
        // Below rounding of the largest, the least is zero: the polynomial part isn't determined at all.
        double spreadBound = mu > 1e-15 * largest && mu > 0 ? 1 / Math.Sqrt(mu) : double.PositiveInfinity;

        // The witness: v = L^-T w for the least eigenvector w, scaled so its largest constraint change is 1.
        double[] coef = new double[nUnknown];
        for (int b = 0; b < 3; b++)
        {
            for (int i = m - 1; i >= 0; i--)
            {
                double s = vectors[b * m + i, least];
                for (int k = i + 1; k < m; k++)
                {
                    s -= chol[k, i] * coef[b * m + k];
                }
                coef[b * m + i] = s / chol[i, i];
            }
        }
        double worstRow = 0;
        foreach (double[] vec in rowVectors)
        {
            double s = 0;
            for (int i = 0; i < nUnknown; i++)
            {
                s += vec[i] * coef[i];
            }
            worstRow = Math.Max(worstRow, Math.Abs(s));
        }
        double spread = 0;
        Xy at = new(uc, vc);
        for (int si = 0; si < samples.Count; si++)
        {
            double[] basis = sampleBasis[si];
            double sq = 0;
            for (int d = 0; d < 3; d++)
            {
                double s = 0;
                for (int j = 0; j < m; j++)
                {
                    s += coef[d * m + j] * basis[j];
                }
                sq += s * s;
            }
            double size = Math.Sqrt(sq);
            if (size > spread)
            {
                spread = size;
                at = new Xy(uc + hu * samples[si].U, vc + hv * samples[si].V);
            }
        }
        spread = worstRow > 0 ? spread / worstRow : double.PositiveInfinity;

        // What the solved plate owes to the directions the constraints don't settle: its polynomial part's components
        // along the eigenvectors (orthonormal over the domain) whose own witness spread, as Spread's (largest size over
        // the domain over largest constraint change), passes sensitiveLength, summed, at its largest over the domain.
        double realized = 0;
        if (polynomial is not null)
        {
            var sensitive = new List<double[]>();
            for (int k = 0; k < nUnknown; k++)
            {
                double[] ck = new double[nUnknown];
                for (int b = 0; b < 3; b++)
                {
                    for (int i = m - 1; i >= 0; i--)
                    {
                        double s = vectors[b * m + i, k];
                        for (int j = i + 1; j < m; j++)
                        {
                            s -= chol[j, i] * ck[b * m + j];
                        }
                        ck[b * m + i] = s / chol[i, i];
                    }
                }
                if (WitnessSpread(ck, rowVectors, sampleBasis, m) > sensitiveLength)
                {
                    sensitive.Add(ck);
                }
            }
            if (sensitive.Count > 0)
            {
                var pAt = new Xyz[samples.Count];
                double[][] bAt = sampleBasis;
                for (int si = 0; si < samples.Count; si++)
                {
                    pAt[si] = polynomial(new Xy(uc + hu * samples[si].U, vc + hv * samples[si].V));
                }
                var content = new double[sensitive.Count];
                for (int k = 0; k < sensitive.Count; k++)
                {
                    double s = 0;
                    for (int si = 0; si < samples.Count; si++)
                    {
                        for (int d = 0; d < 3; d++)
                        {
                            double q = 0;
                            for (int j = 0; j < m; j++)
                            {
                                q += sensitive[k][d * m + j] * bAt[si][j];
                            }
                            s += pAt[si].Coord(d + 1) * q;
                        }
                    }
                    content[k] = s / samples.Count;
                }
                for (int si = 0; si < samples.Count; si++)
                {
                    double sq = 0;
                    for (int d = 0; d < 3; d++)
                    {
                        double v = 0;
                        for (int k = 0; k < sensitive.Count; k++)
                        {
                            double q = 0;
                            for (int j = 0; j < m; j++)
                            {
                                q += sensitive[k][d * m + j] * bAt[si][j];
                            }
                            v += content[k] * q;
                        }
                        sq += v * v;
                    }
                    realized = Math.Max(realized, Math.Sqrt(sq));
                }
            }
        }
        return new PlateIndeterminacy(spread, spreadBound, at, realized);
    }

    // A polynomial's largest size over the samples over its largest constraint change, each over its tolerance.
    private static double WitnessSpread(double[] coef, double[][] rowVectors, double[][] sampleBasis, int m)
    {
        double worstRow = 0;
        foreach (double[] vec in rowVectors)
        {
            double s = 0;
            for (int i = 0; i < coef.Length; i++)
            {
                s += vec[i] * coef[i];
            }
            worstRow = Math.Max(worstRow, Math.Abs(s));
        }
        double size = 0;
        foreach (double[] basis in sampleBasis)
        {
            double sq = 0;
            for (int d = 0; d < 3; d++)
            {
                double s = 0;
                for (int j = 0; j < m; j++)
                {
                    s += coef[d * m + j] * basis[j];
                }
                sq += s * s;
            }
            size = Math.Max(size, Math.Sqrt(sq));
        }
        return worstRow > 0 ? size / worstRow : double.PositiveInfinity;
    }

    /// <summary>
    /// One constraint as a linear functional of the plate's deformation f: the sum over its terms of
    /// Coefficient . (d^(Du+Dv) f / du^Du dv^Dv)(Point), met within <see cref="Tolerance"/>.
    /// </summary>
    internal readonly record struct Row(Term[] Terms, double Tolerance);

    /// <summary>A term of a <see cref="Row"/>.</summary>
    internal readonly record struct Term(Xy Point, int Du, int Dv, Xyz Coefficient);

    // Samples of the domain in the scaled plane: a 41 x 41 grid of the box kept inside the points' convex hull, with
    // the hull's corners; the box's grid where the hull has no area.
    private static List<(double U, double V)> DomainSamples(IReadOnlyList<Xy> points, double uc, double vc, double hu, double hv)
    {
        var scaled = new List<(double U, double V)>(points.Count);
        foreach (Xy p in points)
        {
            scaled.Add(((p.X() - uc) / hu, (p.Y() - vc) / hv));
        }
        List<(double U, double V)> hull = ConvexHull(scaled);
        double area = 0;
        for (int i = 0; i < hull.Count; i++)
        {
            (double U, double V) p = hull[i], q = hull[(i + 1) % hull.Count];
            area += p.U * q.V - q.U * p.V;
        }
        area = 0.5 * Math.Abs(area);
        double halfU = 0, halfV = 0;
        foreach ((double U, double V) p in scaled)
        {
            halfU = Math.Max(halfU, Math.Abs(p.U));
            halfV = Math.Max(halfV, Math.Abs(p.V));
        }
        bool useHull = hull.Count >= 3 && area > 1e-9;
        const int n = 40;
        var samples = new List<(double U, double V)>((n + 1) * (n + 1) + hull.Count);
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                double u = -halfU + 2 * halfU * i / n, v = -halfV + 2 * halfV * j / n;
                if (!useHull || InsideHull(hull, u, v))
                {
                    samples.Add((u, v));
                }
            }
        }
        if (useHull)
        {
            samples.AddRange(hull);
        }
        if (!useHull && halfV < 1e-12)
        {
            // A box with no width: still sample across it as the plate's own box does (Plate_Plate::UVBox's 1e-3).
            samples.Clear();
            for (int i = 0; i <= n; i++)
            {
                for (int j = 0; j <= n; j++)
                {
                    samples.Add((-halfU + 2 * halfU * i / n, -1e-3 / hv + 2e-3 / hv * j / n));
                }
            }
        }
        return samples;
    }

    // Andrew's monotone chain, counter-clockwise, no repeated corner.
    private static List<(double U, double V)> ConvexHull(List<(double U, double V)> pts)
    {
        var sorted = new List<(double U, double V)>(pts);
        sorted.Sort((a, b) => a.U != b.U ? a.U.CompareTo(b.U) : a.V.CompareTo(b.V));
        var hull = new List<(double U, double V)>(2 * sorted.Count);
        for (int pass = 0; pass < 2; pass++)
        {
            int start = hull.Count;
            for (int k = 0; k < sorted.Count; k++)
            {
                (double U, double V) p = pass == 0 ? sorted[k] : sorted[sorted.Count - 1 - k];
                while (hull.Count >= start + 2 && Cross(hull[^2], hull[^1], p) <= 0)
                {
                    hull.RemoveAt(hull.Count - 1);
                }
                hull.Add(p);
            }
            hull.RemoveAt(hull.Count - 1);
        }
        return hull;
    }

    private static double Cross((double U, double V) o, (double U, double V) a, (double U, double V) b)
        => (a.U - o.U) * (b.V - o.V) - (a.V - o.V) * (b.U - o.U);

    private static bool InsideHull(List<(double U, double V)> hull, double u, double v)
    {
        for (int i = 0; i < hull.Count; i++)
        {
            if (Cross(hull[i], hull[(i + 1) % hull.Count], (u, v)) < 0)
            {
                return false;
            }
        }
        return true;
    }

    // The monomials u^i v^k with i + k < order, in Plate_Plate's order (by i, then k).
    private static void Monomials(double u, double v, int order, double[] into)
    {
        int idx = 0;
        for (int i = 0; i < order; i++)
        {
            for (int k = 0; i + k < order; k++)
            {
                into[idx++] = Math.Pow(u, i) * Math.Pow(v, k);
            }
        }
    }

    // The monomials' derivatives d^(du+dv) / du^du dv^dv at (u, v), in the scaled plane.
    private static void Derivatives(double u, double v, int order, int du, int dv, double[] into)
    {
        int idx = 0;
        for (int i = 0; i < order; i++)
        {
            for (int k = 0; i + k < order; k++)
            {
                into[idx++] = Falling(i, du) * Math.Pow(u, Math.Max(i - du, 0)) * Falling(k, dv) * Math.Pow(v, Math.Max(k - dv, 0));
            }
        }
    }

    private static double Falling(int n, int k)
    {
        if (k > n)
        {
            return 0;
        }
        double r = 1;
        for (int i = 0; i < k; i++)
        {
            r *= n - i;
        }
        return r;
    }

    // The lower Cholesky factor of a symmetric positive definite matrix, or null if it isn't (numerically).
    private static double[,]? Cholesky(double[,] g, int n)
    {
        double[,] l = new double[n, n];
        double diagScale = 0;
        for (int i = 0; i < n; i++)
        {
            diagScale = Math.Max(diagScale, g[i, i]);
        }
        for (int j = 0; j < n; j++)
        {
            double s = g[j, j];
            for (int k = 0; k < j; k++)
            {
                s -= l[j, k] * l[j, k];
            }
            if (!(s > 1e-14 * diagScale))
            {
                return null;
            }
            l[j, j] = Math.Sqrt(s);
            for (int i = j + 1; i < n; i++)
            {
                double t = g[i, j];
                for (int k = 0; k < j; k++)
                {
                    t -= l[i, k] * l[j, k];
                }
                l[i, j] = t / l[j, j];
            }
        }
        return l;
    }

    // Cyclic Jacobi on a small symmetric matrix: at most 60 sweeps (it converges quadratically, in under 15 here).
    private static void SymmetricEigen(double[,] a, int n, out double[] values, out double[,] vectors)
    {
        double[,] m = (double[,])a.Clone();
        vectors = new double[n, n];
        for (int i = 0; i < n; i++)
        {
            vectors[i, i] = 1;
        }
        for (int sweep = 0; sweep < 60; sweep++)
        {
            double off = 0, diag = 0;
            for (int i = 0; i < n; i++)
            {
                diag += m[i, i] * m[i, i];
                for (int j = i + 1; j < n; j++)
                {
                    off += m[i, j] * m[i, j];
                }
            }
            if (off <= 1e-32 * diag || off == 0)
            {
                break;
            }
            for (int p = 0; p < n - 1; p++)
            {
                for (int q = p + 1; q < n; q++)
                {
                    double apq = m[p, q];
                    if (apq == 0)
                    {
                        continue;
                    }
                    double theta = (m[q, q] - m[p, p]) / (2 * apq);
                    double t = Math.Sign(theta) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                    if (theta == 0)
                    {
                        t = 1;
                    }
                    double c = 1 / Math.Sqrt(t * t + 1), s = t * c;
                    for (int k = 0; k < n; k++)
                    {
                        double mkp = m[k, p], mkq = m[k, q];
                        m[k, p] = c * mkp - s * mkq;
                        m[k, q] = s * mkp + c * mkq;
                    }
                    for (int k = 0; k < n; k++)
                    {
                        double mpk = m[p, k], mqk = m[q, k];
                        m[p, k] = c * mpk - s * mqk;
                        m[q, k] = s * mpk + c * mqk;
                    }
                    for (int k = 0; k < n; k++)
                    {
                        double vkp = vectors[k, p], vkq = vectors[k, q];
                        vectors[k, p] = c * vkp - s * vkq;
                        vectors[k, q] = s * vkp + c * vkq;
                    }
                }
            }
        }
        values = new double[n];
        for (int i = 0; i < n; i++)
        {
            values[i] = m[i, i];
        }
    }
}
