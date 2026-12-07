// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;

namespace Kerf.Fillets;

/// <summary>
/// The tightest curvature of a B-spline or Bézier curve in a plane, towards one side of it, found where it can't be missed
/// (decision 6101): each knot span is taken as its Bézier arc, its curvature κ = F/G^{3/2} written with F and G polynomials
/// in Bernstein form (F = x′y″ − y′x″ and G = x′² + y′², or for a rational arc F = det(H, H′, H″)·W³ and G = |W·P′ − W′·P|²
/// of its homogeneous form H = (P, W)), and every root of dκ/dt's numerator, 2F′G − 3FG′, isolated by subdividing that
/// polynomial's Bernstein coefficients, which bound it (the convex hull property): an interval whose coefficients all have one
/// sign has no root. So every local extreme of κ is among the candidates, with the arcs' ends, and the largest κ there is the
/// arc's largest, however sharp its peak. Sampling could step over a peak narrower than its step.
/// </summary>
internal static class PlanarCurvature
{
    /// <summary>A point of the curve where its curvature towards the side asked is positive and may be largest.</summary>
    /// <param name="Parameter">Its parameter on the curve.</param>
    /// <param name="Curvature">Its curvature there, positive towards the side asked.</param>
    public readonly record struct Peak(double Parameter, double Curvature);

    // Past this many subdivisions in one arc, every interval left is kept whole as a candidate: never reached by a curve of
    // sensible degree, it keeps a pathological polynomial from taking time without losing a root (a candidate too many costs nothing)
    private const int Budget = 4096;

    /// <summary>
    /// The candidates for the largest curvature towards the left of the curve as it runs (seen from <paramref name="normal"/>'s
    /// side) over [<paramref name="first"/>, <paramref name="last"/>]: every critical point of the curvature and every span's ends
    /// where it's positive there. Null where the curve isn't a B-spline or a Bézier curve; empty where it doesn't bend that way.
    /// </summary>
    public static List<Peak>? Peaks(CurveAdaptorBase curve, double first, double last, Direction3D normal)
    {
        var arcs = new List<(BezierCurve3D Arc, double Start, double End)>();
        switch (curve.GetType())
        {
            case CurveKind.BSplineCurve:
            {
                if (last - first <= Precision.PConfusion())
                {
                    return [];
                }
                var converter = new BSplineCurveToBezierCurve(curve.BSpline(), first, last, Precision.PConfusion());
                var knots = new NCollection_Array1<double>(1, converter.ArcCount + 1);
                converter.Knots(knots);
                for (int i = 1; i <= converter.ArcCount; i++)
                {
                    arcs.Add((converter.Arc(i), knots[i], knots[i + 1]));
                }
                break;
            }
            case CurveKind.BezierCurve:
            {
                BezierCurve3D bezier = curve.Bezier();
                if (last - first <= Precision.PConfusion())
                {
                    return [];
                }
                arcs.Add((first > 0 || last < 1 ? bezier.Segmented(first, last) : bezier, first, last));
                break;
            }
            default:
                return null;
        }
        Direction3D x = Perpendicular(normal);
        Direction3D y = normal.Crossed(x);
        var peaks = new List<Peak>();
        foreach ((BezierCurve3D arc, double start, double end) in arcs)
        {
            foreach ((double t, double kappa) in ArcPeaks(arc, x, y))
            {
                if (kappa > 0)
                {
                    peaks.Add(new Peak(start + t * (end - start), kappa));
                }
            }
        }
        return peaks;
    }

    // Any direction square to the normal
    private static Direction3D Perpendicular(Direction3D normal)
    {
        Vector3D n = new(normal);
        Vector3D other = Math.Abs(n.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        return new Direction3D(n.Crossed(other));
    }

    /// <summary>The curvature of one arc at each candidate on [0, 1], positive towards the left of (x, y).</summary>
    internal static List<(double T, double Kappa)> ArcPeaks(BezierCurve3D arc, Direction3D x, Direction3D y)
    {
        IReadOnlyList<Point3D> poles = arc.Poles;
        IReadOnlyList<double> weights = arc.Weights;
        int p = poles.Count - 1;
        var found = new List<(double, double)>();
        if (p < 2)
        {
            return found; // a line has none
        }

        // The plane's coordinates, from the first pole, as curvature doesn't depend on where the curve is
        Vector3D vx = new(x), vy = new(y);
        var px = new double[p + 1];
        var py = new double[p + 1];
        var pw = new double[p + 1];
        bool rational = arc.IsRational;
        for (int i = 0; i <= p; i++)
        {
            Vector3D d = new(poles[0], poles[i]);
            double w = rational ? weights[i] : 1.0;
            (px[i], py[i], pw[i]) = (w * d.Dot(vx), w * d.Dot(vy), w);
        }
        Bernstein f, g;
        var bx = Bernstein.Of(px);
        var by = Bernstein.Of(py);
        if (!rational)
        {
            Bernstein x1 = bx.Derivative(), y1 = by.Derivative();
            Bernstein x2 = x1.Derivative(), y2 = y1.Derivative();
            f = x1 * y2 - y1 * x2;
            g = x1 * x1 + y1 * y1;
        }
        else
        {
            var bw = Bernstein.Of(pw);
            Bernstein x1 = bx.Derivative(), y1 = by.Derivative(), w1 = bw.Derivative();
            Bernstein x2 = x1.Derivative(), y2 = y1.Derivative(), w2 = w1.Derivative();
            Bernstein det = bx * (y1 * w2 - w1 * y2) - by * (x1 * w2 - w1 * x2) + bw * (x1 * y2 - y1 * x2);
            f = det * (bw * bw * bw);
            Bernstein qx = bw * x1 - w1 * bx, qy = bw * y1 - w1 * by;
            g = qx * qx + qy * qy;
        }
        Bernstein numerator = 2.0 * (f.Derivative() * g) - 3.0 * (f * g.Derivative());

        var candidates = new List<double> { 0.0, 1.0 };
        int budget = Budget;
        numerator.Roots(0, 1, candidates, ref budget, 0);
        double scale = g.Largest();
        foreach (double t in candidates)
        {
            if (Curvature(f, g, t, scale) is { } kappa)
            {
                found.Add((t, kappa));
            }
        }
        return found;
    }

    // κ = F / G^{3/2}. Where the arc's speed vanishes (two poles together at an end), from just inside: the curve's own limit
    private static double? Curvature(Bernstein f, Bernstein g, double t, double scale)
    {
        double gt = g.At(t);
        if (gt <= 1e-20 * scale)
        {
            for (double step = 1e-9; step <= 1e-3; step *= 10)
            {
                double inside = t < 0.5 ? t + step : t - step;
                gt = g.At(inside);
                if (gt > 1e-20 * scale)
                {
                    t = inside;
                    break;
                }
            }
            if (gt <= 1e-20 * scale)
            {
                return null;
            }
        }
        return f.At(t) / (gt * Math.Sqrt(gt));
    }

    /// <summary>
    /// A polynomial on [0, 1] in Bernstein form, with a bound on each coefficient's rounding error carried through every
    /// operation (each coefficient's error is under 1e-12 times the sum of the magnitudes it was made from), so that a
    /// coefficient within its bound of zero is taken as of either sign.
    /// </summary>
    internal readonly struct Bernstein
    {
        private readonly double[] _c;
        private readonly double[] _m;

        private Bernstein(double[] c, double[] m)
        {
            _c = c;
            _m = m;
        }

        public static Bernstein Of(double[] c) => new(c, [.. c.Select(Math.Abs)]);

        public int Degree => _c.Length - 1;

        public double Largest() => _m.Max();

        public Bernstein Derivative()
        {
            int n = Degree;
            if (n == 0)
            {
                return new Bernstein([0.0], [0.0]);
            }
            var c = new double[n];
            var m = new double[n];
            for (int i = 0; i < n; i++)
            {
                c[i] = n * (_c[i + 1] - _c[i]);
                m[i] = n * (_m[i + 1] + _m[i]);
            }
            return new Bernstein(c, m);
        }

        public static Bernstein operator *(Bernstein a, Bernstein b)
        {
            int m = a.Degree, n = b.Degree;
            var c = new double[m + n + 1];
            var e = new double[m + n + 1];
            for (int i = 0; i <= m; i++)
            {
                double ci = Binomial(m, i);
                for (int j = 0; j <= n; j++)
                {
                    double factor = ci * Binomial(n, j) / Binomial(m + n, i + j);
                    c[i + j] += factor * a._c[i] * b._c[j];
                    e[i + j] += factor * a._m[i] * b._m[j];
                }
            }
            return new Bernstein(c, e);
        }

        public static Bernstein operator *(double s, Bernstein a) =>
            new([.. a._c.Select(v => s * v)], [.. a._m.Select(v => Math.Abs(s) * v)]);

        public static Bernstein operator +(Bernstein a, Bernstein b) => Combine(a, b, 1);

        public static Bernstein operator -(Bernstein a, Bernstein b) => Combine(a, b, -1);

        private static Bernstein Combine(Bernstein a, Bernstein b, double sign)
        {
            int n = Math.Max(a.Degree, b.Degree);
            Bernstein x = a.Elevated(n), y = b.Elevated(n);
            var c = new double[n + 1];
            var m = new double[n + 1];
            for (int i = 0; i <= n; i++)
            {
                c[i] = x._c[i] + sign * y._c[i];
                m[i] = x._m[i] + y._m[i];
            }
            return new Bernstein(c, m);
        }

        // The same polynomial at a higher degree
        private Bernstein Elevated(int n)
        {
            Bernstein p = this;
            while (p.Degree < n)
            {
                int d = p.Degree;
                var c = new double[d + 2];
                var m = new double[d + 2];
                for (int i = 0; i <= d + 1; i++)
                {
                    double a = (double)i / (d + 1);
                    c[i] = (i > 0 ? a * p._c[i - 1] : 0) + (i <= d ? (1 - a) * p._c[i] : 0);
                    m[i] = (i > 0 ? a * p._m[i - 1] : 0) + (i <= d ? (1 - a) * p._m[i] : 0);
                }
                p = new Bernstein(c, m);
            }
            return p;
        }

        /// <summary>Its value at t, by de Casteljau.</summary>
        public double At(double t)
        {
            double[] b = (double[])_c.Clone();
            for (int r = 1; r < b.Length; r++)
            {
                for (int i = 0; i < b.Length - r; i++)
                {
                    b[i] = (1 - t) * b[i] + t * b[i + 1];
                }
            }
            return b[0];
        }

        // The two halves at the middle, by de Casteljau
        private (Bernstein Left, Bernstein Right) Halves()
        {
            int n = Degree;
            var lc = new double[n + 1];
            var rc = new double[n + 1];
            var lm = new double[n + 1];
            var rm = new double[n + 1];
            double[] c = (double[])_c.Clone(), m = (double[])_m.Clone();
            lc[0] = c[0];
            lm[0] = m[0];
            rc[n] = c[n];
            rm[n] = m[n];
            for (int r = 1; r <= n; r++)
            {
                for (int i = 0; i <= n - r; i++)
                {
                    c[i] = 0.5 * (c[i] + c[i + 1]);
                    m[i] = 0.5 * (m[i] + m[i + 1]);
                }
                lc[r] = c[0];
                lm[r] = m[0];
                rc[n - r] = c[n - r];
                rm[n - r] = m[n - r];
            }
            return (new Bernstein(lc, lm), new Bernstein(rc, rm));
        }

        /// <summary>
        /// Adds to <paramref name="roots"/> a point of every interval of [lo, hi] (this polynomial's [0, 1]) where it may vanish,
        /// and both ends of every interval where it may vanish throughout. An interval whose coefficients are all of one sign,
        /// beyond their rounding, has no root, and is dropped; one whose coefficients change sign once, and none is within its
        /// rounding of zero, has one, found by bisection; any other is halved.
        /// </summary>
        public void Roots(double lo, double hi, List<double> roots, ref int budget, int depth)
        {
            int n = Degree;
            bool positive = true, negative = true, small = true;
            int changes = 0, last = 0;
            for (int i = 0; i <= n; i++)
            {
                double noise = 1e-12 * _m[i];
                int sign = _c[i] > noise ? 1 : _c[i] < -noise ? -1 : 0;
                positive &= sign > 0;
                negative &= sign < 0;
                small &= sign == 0;
                if (sign != 0)
                {
                    changes += last != 0 && sign != last ? 1 : 0;
                    last = sign;
                }
                else
                {
                    changes += 2; // within its rounding: either way
                }
            }
            if (positive || negative)
            {
                return;
            }

            // Zero within its rounding throughout: the curvature is constant there, as a circle's is, so any point stands for it
            if (small || depth >= 60 || hi - lo <= 1e-13 || budget <= 0)
            {
                roots.Add(lo);
                roots.Add(0.5 * (lo + hi));
                roots.Add(hi);
                return;
            }
            budget--;
            if (changes == 1)
            {
                // One root, the ends of opposite signs: by bisection on the value, to the last bits
                double a = 0, b = 1, fa = _c[0];
                for (int k = 0; k < 64 && b - a > 1e-15; k++)
                {
                    double mid = 0.5 * (a + b), fm = At(mid);
                    if ((fm < 0) == (fa < 0) && fm != 0)
                    {
                        (a, fa) = (mid, fm);
                    }
                    else
                    {
                        b = mid;
                    }
                }
                roots.Add(lo + 0.5 * (a + b) * (hi - lo));
                return;
            }
            (Bernstein left, Bernstein right) = Halves();
            double middle = 0.5 * (lo + hi);
            left.Roots(lo, middle, roots, ref budget, depth + 1);
            right.Roots(middle, hi, roots, ref budget, depth + 1);
        }

        private static readonly List<double[]> Rows = [[1.0]];

        // C(n, k), by Pascal's triangle, kept
        private static double Binomial(int n, int k)
        {
            lock (Rows)
            {
                while (Rows.Count <= n)
                {
                    double[] previous = Rows[^1];
                    var row = new double[previous.Length + 1];
                    row[0] = row[^1] = 1.0;
                    for (int i = 1; i < previous.Length; i++)
                    {
                        row[i] = previous[i - 1] + previous[i];
                    }
                    Rows.Add(row);
                }
                return Rows[n][k];
            }
        }
    }
}
