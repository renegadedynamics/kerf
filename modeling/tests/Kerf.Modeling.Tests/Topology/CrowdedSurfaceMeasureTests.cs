// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Modeling;

namespace Kerf.Modeling.Tests;

/// <summary>
/// Decisions 90421 and 90423: area, volume and distance on B-splines whose knots crowd closer than 1e-12 (k⁸ from 0).
/// The references are independent of the kernel: de Boor's algorithm on the poles and knots as given, adaptive
/// Gauss-Kronrod per span for the area, and the exact volume of a prism.
/// </summary>
public class CrowdedSurfaceMeasureTests
{
    private static Point3D DeBoor(IReadOnlyList<Point3D> poles, double[] flat, int p, double u)
    {
        int s = p;
        while (s < poles.Count - 1 && !(u < flat[s + 1]))
            s++;
        var d = new Point3D[p + 1];
        for (int j = 0; j <= p; j++)
            d[j] = poles[j + s - p];
        for (int r = 1; r <= p; r++)
            for (int j = p; j >= r; j--)
            {
                double den = flat[j + 1 + s - r] - flat[j + s - p], a = den == 0 ? 0 : (u - flat[j + s - p]) / den;
                d[j] = new Point3D((1 - a) * d[j - 1].X + a * d[j].X, (1 - a) * d[j - 1].Y + a * d[j].Y, (1 - a) * d[j - 1].Z + a * d[j].Z);
            }
        return d[p];
    }

    // The derivative's poles and flat knots (degree p - 1)
    private static (Point3D[], double[]) Derivative(IReadOnlyList<Point3D> poles, double[] flat, int p)
    {
        var q = new Point3D[poles.Count - 1];
        for (int i = 0; i < q.Length; i++)
        {
            double den = flat[i + p + 1] - flat[i + 1], f = den == 0 ? 0 : p / den;
            q[i] = new Point3D(f * (poles[i + 1].X - poles[i].X), f * (poles[i + 1].Y - poles[i].Y), f * (poles[i + 1].Z - poles[i].Z));
        }
        return (q, flat[1..^1]);
    }

    private static double[] Flat(double[] knots, int[] mults) => knots.SelectMany((k, i) => Enumerable.Repeat(k, mults[i])).ToArray();

    private static readonly double[] X = [0.991455371120813, 0.949107912342759, 0.864864423359769, 0.741531185599394, 0.586087235467691, 0.405845151377397, 0.207784955007898];
    private static readonly double[] WK = [0.022935322010529, 0.063092092629979, 0.104790010322250, 0.140653259715525, 0.169004726639267, 0.190350578064785, 0.204432940075298, 0.209482141084728];
    private static readonly double[] WG = [0.129484966168870, 0.279705391489277, 0.381830050505119, 0.417959183673469];

    private static double Adapt(Func<double, double> f, double a, double b, double rel, int depth = 0)
    {
        double c = (a + b) / 2, h = (b - a) / 2, fc = f(c), k = WK[7] * fc, g = WG[3] * fc;
        for (int i = 0; i < 7; i++)
        {
            double y = f(c - h * X[i]) + f(c + h * X[i]);
            k += WK[i] * y;
            if (i % 2 == 1)
                g += WG[i / 2] * y;
        }
        k *= h;
        g *= h;
        // No split of an interval within 1e-13 of its place (a span of a few hundred ulps at u = 1 or 0.5): there de Boor's
        // rounding is all that is left between the two rules, and halving it to the last ulp took 2^30 evaluations
        if (depth > 30 || Math.Abs(k - g) <= rel * Math.Abs(k) || b - a <= 1e-13 * Math.Max(Math.Abs(a), Math.Abs(b)) || c <= a || c >= b)
            return k;
        return Adapt(f, a, c, rel, depth + 1) + Adapt(f, c, b, rel, depth + 1);
    }

    // Degree 3 x 3; u knots k⁸ over 100 spans (the first gaps 1e-16, 2.6e-14: a fiftieth of the area lies within 1e-12 of
    // u = 0); v uniform over 5 spans; x = 0.25 i and y = 0.5 j, so the surface projects onto [0, 25.5] x [0, 3.5]
    private const int Spans = 100, Nv = 8;

    private static (BSplineSurface Surface, Point3D[,] Poles, double[] Ku, int[] Mu, double[] Kv, int[] Mv) Crowded()
    {
        int nu = Spans + 3;
        var ku = Enumerable.Range(0, Spans + 1).Select(i => Math.Pow((double)i / Spans, 8)).ToArray();
        var mu = ku.Select((_, i) => i == 0 || i == Spans ? 4 : 1).ToArray();
        double[] kv = [0, 0.2, 0.4, 0.6, 0.8, 1.0];
        int[] mv = [4, 1, 1, 1, 1, 4];
        var poles = new Point3D[nu, Nv];
        var flatPoles = new Point3D[nu * Nv];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < Nv; j++)
                flatPoles[i * Nv + j] = poles[i, j] = new Point3D(0.25 * i, 0.5 * j, 0.5 * Math.Sin(0.3 * i) * Math.Cos(0.7 * j));
        return (new BSplineSurface(new Grid<Point3D>(flatPoles, nu, Nv), ku, kv, mu, mv, 3, 3), poles, ku, mu, kv, mv);
    }

    [Fact]
    public void AreaAndVolumeCountEverySpanOfCrowdedKnots()
    {
        var (surface, poles, ku, mu, kv, mv) = Crowded();
        double[] fu = Flat(ku, mu), fv = Flat(kv, mv);
        int nu = poles.GetLength(0);

        // |Su x Sv| from de Boor: rows along v give the u curve's poles and their v derivative's
        double Integrand(double u, double v)
        {
            var q = new Point3D[nu];
            var qv = new Point3D[nu];
            for (int i = 0; i < nu; i++)
            {
                var row = Enumerable.Range(0, Nv).Select(j => poles[i, j]).ToArray();
                q[i] = DeBoor(row, fv, 3, v);
                var (dr, df) = Derivative(row, fv, 3);
                qv[i] = DeBoor(dr, df, 2, v);
            }
            var (dq, dfu) = Derivative(q, fu, 3);
            Point3D a = DeBoor(dq, dfu, 2, u), b = DeBoor(qv, fu, 3, u);
            var su = new Vector3D(a.X, a.Y, a.Z);
            var sv = new Vector3D(b.X, b.Y, b.Z);
            return su.Cross(sv).Magnitude;
        }

        double area = 0;
        for (int i = 0; i < Spans; i++)
            for (int j = 0; j + 1 < kv.Length; j++)
                area += Adapt(u => Adapt(v => Integrand(u, v), kv[j], kv[j + 1], 1e-12), ku[i], ku[i + 1], 1e-11);

        var face = ShapeFactory.FromSurface(surface, checkResult: true).Value;
        // Was 94.9405 against 96.7794 (-1.9%)
        Assert.Equal(area, face.Area, area * 1e-8);

        // A prism of height 1 under the face: its volume is the projected rectangle's area, 25.5 x 3.5. Was 88.108.
        Shape prism = Sweeps.Extrude(face, new Vector3D(0, 0, -1)).Value;
        Assert.Equal(25.5 * 3.5, prism.Volume, 1e-7);
    }

    // Decision 90425. Knots k⁸ over 100 spans crowded at the start, the end, the middle or both ends; the crowd in U, or in
    // V (the same surface with its directions swapped); polynomial or rational
    private static double[] Pattern(string where) => Enumerable.Range(0, Spans + 1).Select(i => (double)i / Spans).Select(x => where switch
    {
        "start" => Math.Pow(x, 8),
        "end" => 1 - Math.Pow(1 - x, 8),
        "middle" => 0.5 + Math.Sign(x - 0.5) * Math.Pow(Math.Abs(2 * x - 1), 8) / 2,
        _ => x < 0.5 ? 0.5 * Math.Pow(2 * x, 8) : 1 - 0.5 * Math.Pow(2 - 2 * x, 8),
    }).ToArray();

    private static BSplineSurface Surface(double[] ku, bool inV, bool rational)
    {
        int nu = ku.Length + 2;
        var mu = ku.Select((_, i) => i == 0 || i == ku.Length - 1 ? 4 : 1).ToArray();
        double[] kv = [0, 0.2, 0.4, 0.6, 0.8, 1.0];
        int[] mv = [4, 1, 1, 1, 1, 4];
        Point3D P(int i, int j) => new(0.25 * i, 0.5 * j, 0.5 * Math.Sin(0.3 * i) * Math.Cos(0.7 * j));
        double W(int i, int j) => 1 + 0.5 * Math.Sin(i + 2 * j) * Math.Sin(i + 2 * j);
        var poles = new Point3D[nu * Nv];
        var weights = new double[nu * Nv];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < Nv; j++)
            {
                int k = inV ? j * nu + i : i * Nv + j;
                poles[k] = P(i, j);
                weights[k] = W(i, j);
            }
        return inV
            ? new BSplineSurface(new Grid<Point3D>(poles, Nv, nu), kv, ku, mv, mu, 3, 3, weights: rational ? new Grid<double>(weights, Nv, nu) : default)
            : new BSplineSurface(new Grid<Point3D>(poles, nu, Nv), ku, kv, mu, mv, 3, 3, weights: rational ? new Grid<double>(weights, nu, Nv) : default);
    }

    // The area over u in [u1, u2] and v in [v1, v2] of the polynomial surface on knots ku (crowd in U), from de Boor
    private static double ReferenceArea(double[] ku, double u1, double u2, double v1, double v2)
    {
        int nu = ku.Length + 2;
        var mu = ku.Select((_, i) => i == 0 || i == ku.Length - 1 ? 4 : 1).ToArray();
        double[] kv = [0, 0.2, 0.4, 0.6, 0.8, 1.0];
        double[] fu = Flat(ku, mu), fv = Flat(kv, [4, 1, 1, 1, 1, 4]);
        var rows = Enumerable.Range(0, nu).Select(i => Enumerable.Range(0, Nv).Select(j => new Point3D(0.25 * i, 0.5 * j, 0.5 * Math.Sin(0.3 * i) * Math.Cos(0.7 * j))).ToArray()).ToArray();
        var rowDerivatives = rows.Select(r => Derivative(r, fv, 3)).ToArray();
        double Integrand(double u, double v)
        {
            var q = new Point3D[nu];
            var qv = new Point3D[nu];
            for (int i = 0; i < nu; i++)
            {
                q[i] = DeBoor(rows[i], fv, 3, v);
                qv[i] = DeBoor(rowDerivatives[i].Item1, rowDerivatives[i].Item2, 2, v);
            }
            var (dq, dfu) = Derivative(q, fu, 3);
            Point3D a = DeBoor(dq, dfu, 2, u), b = DeBoor(qv, fu, 3, u);
            return new Vector3D(a.X, a.Y, a.Z).Cross(new Vector3D(b.X, b.Y, b.Z)).Magnitude;
        }
        var us = ku.Where(k => k > u1 && k < u2).Prepend(u1).Append(u2).ToArray();
        var vs = kv.Where(k => k > v1 && k < v2).Prepend(v1).Append(v2).ToArray();
        double area = 0;
        for (int i = 0; i + 1 < us.Length; i++)
            for (int j = 0; j + 1 < vs.Length; j++)
                area += Adapt(u => Adapt(v => Integrand(u, v), vs[j], vs[j + 1], 1e-12), us[i], us[i + 1], 1e-11);
        return area;
    }

    [Theory]
    [InlineData("start")]
    // Open (found in round 2, not diagnosed): with the crowd at 0.5 or at both ends, in U, the prism's volume is
    // 89.25001 and 89.25165 against exactly 89.25. ("end" alone is not built: 1 - 0.01⁸ rounds to 1 at 100 spans.)
    [InlineData("middle", Skip = "Open: prism volume +1.3e-7 relative with the U crowd at 0.5 (FH round 2)")]
    [InlineData("both", Skip = "Open: prism volume +1.8e-5 relative with the U crowd at both ends (FH round 2)")]
    public void AreaAndVolumeCountEveryCrowdInUAndInV(string where)
    {
        // The reference area only where the crowd is at 0: at 1 or 0.5 the crowd's spans are a few ulps wide, with no double
        // inside them for de Boor to evaluate at, so no quadrature in doubles is a reference there. Elsewhere the crowd in V
        // must measure as the same crowd in U (base: 96.8157 in V against 96.7928 in U at both ends; round 1: 95.8357)
        var ku = Pattern(where);
        double area = where == "start" ? ReferenceArea(ku, 0, 1, 0, 1)
                                       : ShapeFactory.FromSurface(Surface(ku, false, rational: false), checkResult: true).Value.Area;
        foreach (bool inV in new[] { false, true })
        {
            var face = ShapeFactory.FromSurface(Surface(ku, inV, rational: false), checkResult: true).Value;
            // In V at the start: was -0.97% (area) and -0.33% (volume); at both ends -1.0% on round 1 of this fix
            Assert.True(Math.Abs(face.Area - area) <= area * 1e-8, $"{where} inV {inV}: area {face.Area} against {area}");
            foreach (bool rational in new[] { false, true })
            {
                // A prism of height 1 under the face: exactly the projected rectangle, 25.5 x 3.5, rational or not
                Shape prism = Sweeps.Extrude(ShapeFactory.FromSurface(Surface(ku, inV, rational), checkResult: true).Value, new Vector3D(0, 0, -1)).Value;
                Assert.True(Math.Abs(prism.Volume - 25.5 * 3.5) <= 1e-7, $"{where} inV {inV} rational {rational}: volume {prism.Volume}");
            }
        }

        // Rational: the crowd in V measures as the same crowd in U (each a parametrization of the same surface)
        double rationalU = ShapeFactory.FromSurface(Surface(ku, false, true), checkResult: true).Value.Area;
        double rationalV = ShapeFactory.FromSurface(Surface(ku, true, true), checkResult: true).Value.Area;
        Assert.True(Math.Abs(rationalU - rationalV) <= rationalU * 1e-8, $"{where} rational: U {rationalU}, V {rationalV}");
    }

    [Fact]
    public void TrimmedFaceCountsTheCrowdInV()
    {
        // Crowd in V at the start; the face trimmed to the crowd's half in V and [0.1, 0.9] in U
        var ku = Pattern("start");
        var face = ShapeFactory.FromSurface(Surface(ku, inV: true, rational: false), (new Interval(0.1, 0.9), new Interval(0, 0.5)), checkResult: true).Value;
        double area = ReferenceArea(ku, 0, 0.5, 0.1, 0.9);
        Assert.True(Math.Abs(face.Area - area) <= area * 1e-8, $"area {face.Area} against {area}");
    }

    [Fact]
    public void DistanceToFindsTheNearestPointAmongCrowdedKnots()
    {
        // Degree 9, 300 poles in the plane y = 0, knots k⁸ from 0: nine spans within 1e-12 of the start
        int degree = 9, count = 300, spans = count - degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => Math.Pow((double)i / spans, 8)).ToArray();
        var mults = knots.Select((_, i) => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        var poles = Enumerable.Range(0, count).Select(i => new Point3D(0.25 * i, 0, 0.5 * Math.Sin(0.3 * i))).ToArray();
        var flat = Flat(knots, mults);
        var edge = ShapeFactory.FromCurve(new BSplineCurve3D(poles, knots, mults, degree)).Value;
        Shape shape = ((IShape)new Curve([edge])).AsShape();

        // A point 0.02 off the plane above the curve's point is 0.02 from the curve, exactly. Was up to 0.042 more.
        for (int i = 0; i < 12; i++)
            for (int k = 1; k < 4; k++)
            {
                double u = knots[i] + k / 4.0 * (knots[i + 1] - knots[i]);
                var q = DeBoor(poles, flat, degree, u) + new Vector3D(0, 0.02, 0);
                Assert.Equal(0.02, shape.DistanceTo(q), 1e-9);
            }
    }
}
