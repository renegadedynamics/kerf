// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Globalization;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;
/// <summary>
/// Decision 97001, from the review of lane SPM: random curves on planes, kinked and rational B-spline surfaces and
/// cylinders, whose change of parameter kinks at random cuts, at scales 1e-3..1e3, 1e5 from the origin, tolerances
/// 1e-7..1e-3, rational weights; every figure Approx_SameParameter states is checked against an independent dense measure
/// (200,000 even points, 2,000 a span of both curves' knots, the five highest peaks zoomed).
/// </summary>
public class SameParameterRandomAttackTests(ITestOutputHelper output)
{
    private static NCollection_Array1<T> A<T>(params T[] values) => NCollection_Array1<T>.From(values);

    // independent: 200,000 even points + 2,000 a span of both curves' knots + zoom on the 5 highest local maxima
    private static double Dense(Curve3D curve, Curve2D onSurface, Surface surface, double first, double last)
    {
        double pf = onSurface.FirstParameter, pl = onSurface.LastParameter;
        double D(double t)
        {
            Point2D uv = onSurface.Value(Math.Clamp(t, Math.Min(pf, pl), Math.Max(pf, pl)));
            return curve.Value(t).DistanceTo(surface.Value(uv.X, uv.Y));
        }
        var br = new List<double> { first, last };
        foreach (object c in new object[] { curve, onSurface })
        {
            IEnumerable<double> knots = c switch { BSplineCurve3D b => b.Knots, BSplineCurve2D b => b.Knots, _ => [] };
            br.AddRange(knots.Where(k => k > first && k < last));
        }
        br.Sort();
        var ts = new List<double>();
        for (int i = 0; i <= 200_000; i++) ts.Add(first + (last - first) * i / 200_000);
        for (int s = 0; s + 1 < br.Count; s++)
            for (int i = 0; i <= 2000; i++) ts.Add(br[s] + (br[s + 1] - br[s]) * i / 2000);
        ts.Sort();
        double[] d = ts.Select(D).ToArray();
        double best = d.Max();
        foreach (int i in Enumerable.Range(0, d.Length).OrderByDescending(i => d[i]).Take(5))
        {
            double a = ts[Math.Max(0, i - 1)], b = ts[Math.Min(ts.Count - 1, i + 1)];
            for (int j = 0; j <= 1000; j++) best = Math.Max(best, D(a + (b - a) * j / 1000));
        }
        return best;
    }

    private sealed record Case(string Name, Curve3D Curve, Curve2D OnSurface, Surface Surface, double Tolerance);

    private static Case Make(int seed)
    {
        var r = new Random(seed);
        double scale = new[] { 1e-3, 1.0, 1.0, 1e3 }[r.Next(4)];
        double shift = r.Next(4) == 0 ? 1e5 : 0.0;
        double tol = new[] { 1e-7, 1e-6, 1e-4, 1e-3 }[r.Next(4)];
        int kind = r.Next(4); // 0 plane, 1 kinked B-spline plane, 2 rational kinked B-spline plane, 3 cylinder
        Surface surface;
        Func<Point2D, Point3D> lift;
        double u0 = 0.05, u1 = 0.95;
        if (kind == 0)
        {
            surface = new PlaneSurface(new CoordinateSystem(new Point3D(shift, shift, shift), new Direction3D(0, 0, 1)));
            lift = p => surface.Value(p.X, p.Y);
            u0 = 0.05 * scale; u1 = 0.95 * scale;
        }
        else if (kind <= 2)
        {
            int nu = 2 + r.Next(5), nv = 2 + r.Next(5);
            double[] Kn(int n) { var k = new double[n + 1]; for (int i = 0; i <= n; i++) k[i] = i == 0 ? 0 : i == n ? 1 : (i + 0.6 * (r.NextDouble() - 0.5)) / n; return k; }
            double[] uk = Kn(nu), vk = Kn(nv);
            double[] X(double[] k) { var x = new double[k.Length]; for (int i = 1; i < k.Length; i++) x[i] = x[i - 1] + (k[i] - k[i - 1]) * (0.4 + 1.6 * r.NextDouble()); return x; }
            double[] xs = X(uk), ys = X(vk);
            var poles = new NCollection_Array2<Point3D>(1, nu + 1, 1, nv + 1);
            var weights = new NCollection_Array2<double>(1, nu + 1, 1, nv + 1);
            for (int i = 1; i <= nu + 1; i++)
                for (int j = 1; j <= nv + 1; j++)
                {
                    poles[i, j] = new Point3D(shift + scale * xs[i - 1], shift + scale * ys[j - 1], shift + scale * 0.05 * r.NextDouble());
                    weights[i, j] = kind == 2 ? Math.Exp(2 * (r.NextDouble() - 0.5)) : 1.0;
                }
            int[] M(int n) { var m = new int[n + 1]; for (int i = 0; i <= n; i++) m[i] = i == 0 || i == n ? 2 : 1; return m; }
            surface = kind == 2
                ? new BSplineSurface(poles, weights, A(uk), A(vk), A(M(nu)), A(M(nv)), 1, 1)
                : new BSplineSurface(poles, A(uk), A(vk), A(M(nu)), A(M(nv)), 1, 1);
            lift = p => surface.Value(p.X, p.Y);
        }
        else
        {
            surface = new CylindricalSurface(new CoordinateSystem(new Point3D(shift, shift, shift), new Direction3D(0, 0, 1)), scale);
            lift = p => surface.Value(p.X, p.Y);
            u0 = 0.0; u1 = 8.0; // crosses the seam
        }
        // the path in (u, v)
        int degree = 1 + r.Next(3), spans = 1 + r.Next(10);
        var gk = new List<double>(); var gm = new List<int>();
        for (int i = 0; i <= spans; i++)
        {
            gk.Add(i == 0 ? 0 : i == spans ? 1 : (i + 0.8 * (r.NextDouble() - 0.5)) / spans);
            gm.Add(i == 0 || i == spans ? degree + 1 : r.Next(3) == 0 ? degree : 1);
        }
        int np = gm.Sum() - degree - 1;
        var gp = new Point2D[np];
        double vlo = kind == 3 ? 0 : u0, vhi = kind == 3 ? scale : u1;
        for (int i = 0; i < np; i++)
        {
            double s = np == 1 ? 0 : (double)i / (np - 1);
            gp[i] = new Point2D(u0 + (u1 - u0) * Math.Clamp(s + 0.15 * (r.NextDouble() - 0.5), 0, 1),
                                vlo + (vhi - vlo) * (0.1 + 0.8 * r.NextDouble()));
        }
        var g = new BSplineCurve2D(gp, gk.ToArray(), gm.ToArray(), degree);
        // the pcurve: g on [0, 2]
        var pk = gk.Select(k => 2 * k).ToArray();
        var pcurve = new BSplineCurve2D(gp, pk, gm.ToArray(), degree);
        // the 3D curve: g cut into Bezier pieces at its knots and at random cuts, poles lifted, each piece given a random
        // length of parameter (kinks in the change of parameter), plus noise
        var bez = (BSplineCurve2D)g.Copy();
        int cuts = r.Next(6);
        for (int c = 0; c < cuts; c++) bez.InsertKnot(0.02 + 0.96 * r.NextDouble(), degree, 1e-9);
        for (int i = 2; i < bez.KnotCount; i++) bez.InsertKnot(bez.Knot(i), degree, 1e-12);
        int nk = bez.KnotCount;
        var lengths = Enumerable.Range(0, nk - 1).Select(_ => r.Next(3) == 0 ? 1.0 : 0.3 + 2.5 * r.NextDouble()).ToArray();
        double total = lengths.Sum();
        var ck = new double[nk]; for (int i = 1; i < nk; i++) ck[i] = ck[i - 1] + 2 * lengths[i - 1] / total;
        ck[nk - 1] = 2;
        var cm = new int[nk]; for (int i = 0; i < nk; i++) cm[i] = i == 0 || i == nk - 1 ? degree + 1 : degree;
        double noise = new[] { 0.0, 1e-6, 1e-4 }[r.Next(3)] * scale;
        var cp = new Point3D[bez.ControlPointCount];
        for (int i = 1; i <= bez.ControlPointCount; i++)
        {
            Point3D q = lift(bez.Pole(i));
            cp[i - 1] = new Point3D(q.X + noise * (r.NextDouble() - 0.5), q.Y + noise * (r.NextDouble() - 0.5), q.Z + noise * (r.NextDouble() - 0.5));
        }
        bool rational = r.Next(4) == 0;
        Curve3D curve = rational
            ? new BSplineCurve3D(A(cp), A(Enumerable.Range(0, cp.Length).Select(_ => Math.Exp(3 * (r.NextDouble() - 0.5))).ToArray()), A(ck), A(cm), degree)
            : new BSplineCurve3D(A(cp), A(ck), A(cm), degree);
        string name = string.Create(CultureInfo.InvariantCulture, $"seed {seed} kind {kind} deg {degree} spans {spans} pieces {nk - 1} scale {scale} shift {shift} tol {tol} noise {noise} rat {rational}");
        return new Case(name, curve, pcurve, surface, tol);
    }

    private void StatesAtLeastTheDenseDistance(int seed)
    {
        Case c = Make(seed);
        var sameParameter = new SameParameter(c.Curve, c.OnSurface, c.Surface, c.Tolerance);
        Curve2D result = sameParameter.Curve2d() ?? c.OnSurface;
        double dense = Dense(c.Curve, result, c.Surface, 0, 2);
        output.WriteLine($"{c.Name}: stated {sameParameter.TolReached():G6}, dense {dense:G6}");
        Assert.True(sameParameter.TolReached() >= dense, $"{c.Name}: stated {sameParameter.TolReached():G6}, the curve on the surface {dense:G6} from the curve");
    }

    // The review's seed 509: a plane 1e5 from the origin, a rational degree-1 3D curve, tolerance 1e-4, fitted by AdvApprox
    // at a high degree; with 4 samples a span the measure found 6.75e-5 and stated 7.41e-5 where the curve is 7.71e-5 off
    // (t = 0.6923), a hump of the degree-8..11 fit between samples; sampled at 2 (d3 + d2) + 2 points a span it is found
    [Fact]
    public void Seed_509_a_hump_of_a_high_degree_fit_is_stated() => StatesAtLeastTheDenseDistance(509);

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    public void Random_curves_state_at_least_their_distance(int block)
    {
        for (int seed = 100 * block; seed < 100 * block + 25; seed++)
        {
            StatesAtLeastTheDenseDistance(seed);
        }
    }
}
