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
        if (depth > 30 || Math.Abs(k - g) <= rel * Math.Abs(k) || c <= a || c >= b)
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
