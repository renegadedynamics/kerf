// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.InteropServices;

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decisions 3160, 3162: below the gate (span degree 14 and under, weights spread by less than
/// <c>BSplCLib.WeightSpreadGate</c> from degree 6) the evaluation of Bezier and B-spline curves and surfaces is OCCT's,
/// to the bit. Every value of D0 .. D3 and DN, by the geometry and by its adaptor (whose cache is OCCT's power basis
/// there), on random spans of degree 1 to 14, non-rational and with weights spread up to 2 and 3.55 (and 100 at
/// degree 5 and under), one span and several, is folded into one hash; the expected hash was taken on integration
/// aa9183011, before the stable path existed. A change to any bit of any value changes it.
/// </summary>
public class LowDegreeEvaluationBitsTests
{
    private ulong _hash = 14695981039346656037UL;
    private ulong _state = 0x9E3779B97F4A7C15UL;

    private double Next()
    {
        _state ^= _state << 13;
        _state ^= _state >> 7;
        _state ^= _state << 17;
        return (_state >> 11) * (1.0 / (1UL << 53));
    }

    private void Mix<T>(T value) where T : unmanaged
    {
        foreach (byte b in MemoryMarshal.AsBytes(MemoryMarshal.CreateReadOnlySpan(ref value, 1)))
        {
            _hash = (_hash ^ b) * 1099511628211UL;
        }
    }

    private (NCollection_Array1<double> Knots, NCollection_Array1<int> Mults) Knots(int degree, int spans)
    {
        var knots = new NCollection_Array1<double>(1, spans + 1);
        var mults = new NCollection_Array1<int>(1, spans + 1);
        double t = -0.3 + Next();
        for (int i = 1; i <= spans + 1; i++)
        {
            knots[i] = t;
            t += 0.2 + Next();
            mults[i] = i == 1 || i == spans + 1 ? degree + 1 : (Next() < 0.3 ? Math.Max(1, degree - 1) : 1);
        }
        return (knots, mults);
    }

    private static int PoleCount(NCollection_Array1<int> mults, int degree)
    {
        int n = 0;
        for (int i = mults.Lower(); i <= mults.Upper(); i++) n += mults[i];
        return n - degree - 1;
    }

    private Point3D P() => new(20 * Next() - 10, 20 * Next() - 10, 20 * Next() - 10);

    // 10^(spread * random), by square roots and products alone, which round alike on every platform: Math.Pow's last bit is
    // the C runtime's (kernel/docs/ci.md), and it gave Linux other weights, so another hash (decision 99702). (A spread of -1,
    // not rational, takes its random number too)
    private double W(double spread)
    {
        double exponent = spread * Next(), weight = 1;
        if (exponent < 0)
        {
            return 1;
        }
        for (; exponent >= 1; exponent -= 1) weight *= 10;
        for (double root = Math.Sqrt(10); exponent > 0 && root > 1; root = Math.Sqrt(root))
        {
            exponent *= 2;
            if (exponent >= 1)
            {
                weight *= root;
                exponent -= 1;
            }
        }
        return weight;
    }

    private IEnumerable<double> Params(double first, double last)
    {
        yield return first;
        yield return last;
        for (int i = 0; i < 9; i++) yield return first + (last - first) * Next();
        yield return first + 1e-9 * (last - first);
        yield return last - 1e-9 * (last - first);
    }

    private void Curve(Curve3D c)
    {
        var a = new CurveAdaptor(c);
        foreach (double u in Params(c.FirstParameter, c.LastParameter))
        {
            Mix(c.EvalD0(u)); Mix(c.EvalD1(u)); Mix(c.EvalD2(u)); Mix(c.EvalD3(u));
            for (int n = 1; n <= 6; n++) Mix(c.EvalDN(u, n));
            Mix(a.EvalD0(u)); Mix(a.EvalD1(u)); Mix(a.EvalD2(u)); Mix(a.EvalD3(u));
            for (int n = 1; n <= 4; n++) Mix(a.EvalDN(u, n));
        }
    }

    private void Curve(Curve2D c)
    {
        var a = new CurveAdaptor2D(c);
        foreach (double u in Params(c.FirstParameter, c.LastParameter))
        {
            Mix(c.EvalD0(u)); Mix(c.EvalD1(u)); Mix(c.EvalD2(u)); Mix(c.EvalD3(u));
            for (int n = 1; n <= 6; n++) Mix(c.EvalDN(u, n));
            Mix(a.EvalD0(u)); Mix(a.EvalD1(u)); Mix(a.EvalD2(u)); Mix(a.EvalD3(u));
            for (int n = 1; n <= 4; n++) Mix(a.EvalDN(u, n));
        }
    }

    private void Surface(Surface s)
    {
        var a = new SurfaceAdaptor(s);
        s.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        var us = Params(u1, u2).ToArray();
        var vs = Params(v1, v2).ToArray();
        for (int i = 0; i < us.Length; i++)
        {
            foreach (double v in new[] { vs[i], vs[(i + 5) % vs.Length] })
            {
                double u = us[i];
                Mix(s.EvalD0(u, v)); Mix(s.EvalD1(u, v)); Mix(s.EvalD2(u, v)); Mix(s.EvalD3(u, v));
                for (int nu = 0; nu <= 3; nu++)
                    for (int nv = 0; nv <= 3; nv++)
                        if (nu + nv > 0) Mix(s.EvalDN(u, v, nu, nv));
                Mix(a.EvalD0(u, v)); Mix(a.EvalD1(u, v)); Mix(a.EvalD2(u, v)); Mix(a.EvalD3(u, v));
                Mix(a.EvalDN(u, v, 1, 2));
            }
        }
    }

    private ulong Run()
    {
        for (int degree = 1; degree <= 14; degree++)
        {
            // -1: not rational; weights 10^(spread * random): spread 0.55 keeps them within 10^0.55 = 3.55 of each
            // other, under the weight gate (decision 3162), so OCCT's path at every degree here; spread 2 (weights
            // across 100) only at degree 5 and under, which stay OCCT's whatever the weights
            foreach (double spread in degree <= 5 // BSplCLib.WeightedDegreeGate
                         ? new[] { -1.0, 0.3, 0.55, 2.0 }
                         : new[] { -1.0, 0.3, 0.55 })
            {
                bool rational = spread >= 0;
                // Bezier curves, 3D and 2D
                var poles = new NCollection_Array1<Point3D>(1, degree + 1);
                var weights = new NCollection_Array1<double>(1, degree + 1);
                var poles2 = new NCollection_Array1<Point2D>(1, degree + 1);
                for (int i = 1; i <= degree + 1; i++)
                {
                    poles[i] = P(); weights[i] = W(spread); poles2[i] = new Point2D(poles[i].X, poles[i].Y);
                }
                Curve(rational ? new BezierCurve3D(poles, weights) : new BezierCurve3D(poles));
                Curve(rational ? new BezierCurve2D(poles2, weights) : new BezierCurve2D(poles2));

                // B-spline curves, one span and several
                foreach (int spans in new[] { 1, 4 })
                {
                    var (knots, mults) = Knots(degree, spans);
                    int n = PoleCount(mults, degree);
                    var bp = new NCollection_Array1<Point3D>(1, n);
                    var bw = new NCollection_Array1<double>(1, n);
                    var bp2 = new NCollection_Array1<Point2D>(1, n);
                    for (int i = 1; i <= n; i++)
                    {
                        bp[i] = P(); bw[i] = W(spread); bp2[i] = new Point2D(bp[i].Z, bp[i].X);
                    }
                    Curve(rational ? new BSplineCurve3D(bp, bw, knots, mults, degree) : new BSplineCurve3D(bp, knots, mults, degree));
                    Curve(rational ? new BSplineCurve2D(bp2, bw, knots, mults, degree) : new BSplineCurve2D(bp2, knots, mults, degree));
                }

                // surfaces: the other direction's degree from 1 to 5
                foreach (int vDegree in new[] { 1, 3, 14 })
                {
                    if (spread > 1 && vDegree > 5)
                    {
                        continue; // a patch of degree 6 or more with weights across 100 takes the stable path
                    }
                    var sp = new NCollection_Array2<Point3D>(1, degree + 1, 1, vDegree + 1);
                    var sw = new NCollection_Array2<double>(1, degree + 1, 1, vDegree + 1);
                    for (int i = 1; i <= degree + 1; i++)
                        for (int j = 1; j <= vDegree + 1; j++)
                        {
                            sp[i, j] = P(); sw[i, j] = W(spread);
                        }
                    Surface(rational ? new BezierSurface(sp, sw) : new BezierSurface(sp));

                    var (uk, um) = Knots(degree, 3);
                    var (vk, vm) = Knots(vDegree, 2);
                    int nu = PoleCount(um, degree), nv = PoleCount(vm, vDegree);
                    var bsp = new NCollection_Array2<Point3D>(1, nu, 1, nv);
                    var bsw = new NCollection_Array2<double>(1, nu, 1, nv);
                    for (int i = 1; i <= nu; i++)
                        for (int j = 1; j <= nv; j++)
                        {
                            bsp[i, j] = P(); bsw[i, j] = W(spread);
                        }
                    Surface(rational ? new BSplineSurface(bsp, bsw, uk, vk, um, vm, degree, vDegree)
                                     : new BSplineSurface(bsp, uk, vk, um, vm, degree, vDegree));
                }
            }
        }
        return _hash;
    }

    /// <summary>The hash of every value on integration aa9183011, before the stable path.</summary>
    private const ulong Expected = 0x05CAC879FD15E7E6UL;

    [Fact]
    public void Low_degree_values_are_OCCTs_to_the_bit()
    {
        ulong hash = Run();
        Assert.True(hash == Expected, $"hash 0x{hash:X16}, expected 0x{Expected:X16}");
    }

    // ---- decision 3167 (review 1's extra sections) ----

    private static NCollection_Array1<double> A(double[] x)
    {
        var a = new NCollection_Array1<double>(1, x.Length);
        for (int i = 0; i < x.Length; i++) a[i + 1] = x[i];
        return a;
    }

    private static NCollection_Array1<int> A(int[] x)
    {
        var a = new NCollection_Array1<int>(1, x.Length);
        for (int i = 0; i < x.Length; i++) a[i + 1] = x[i];
        return a;
    }

    /// <summary>A curve and its adaptor at 13 points over [f, l], every fourth one period (or one length) on.</summary>
    private void Curve(Curve3D c, double f, double l)
    {
        var a = new CurveAdaptor(c);
        for (int i = 0; i <= 12; i++)
        {
            double u = f + (l - f) * (i / 12.0 + 0.013 * Next()) + (i % 4 == 0 ? l - f : 0);
            Mix(c.EvalD0(u)); Mix(c.EvalD1(u)); Mix(c.EvalD2(u)); Mix(c.EvalD3(u)); Mix(c.EvalDN(u, 4));
            Mix(a.EvalD0(u)); Mix(a.EvalD1(u)); Mix(a.EvalD2(u)); Mix(a.EvalD3(u));
        }
    }

    /// <summary>
    /// The weights of the edge cases: 0, none (non-rational); 3.99 and 4, alternating with 1 (just under and exactly
    /// at the weight gate, which is "more than 4 times"); -2, all equal to 2 (rational, not unit).
    /// </summary>
    private static double EdgeWeight(double spread, int i) => spread == 0 ? 1 : spread < 0 ? 2.0 : i % 2 == 0 ? 1.0 : spread;

    private ulong RunEdges()
    {
        for (int degree = 2; degree <= 14; degree++)
        {
            foreach (double spread in new[] { 0.0, 3.99, 4.0, -2.0 })
            {
                bool rational = spread != 0;
                // a periodic curve: degree + 3 distinct knots of multiplicity 1, evaluated in and one period on
                int m = degree + 3;
                double[] knots = Enumerable.Range(0, m).Select(i => i * 0.3 + 0.05 * Next()).ToArray();
                int[] mults = Enumerable.Repeat(1, m).ToArray();
                int n = m - 1;
                var poles = new NCollection_Array1<Point3D>(1, n);
                var w = new double[n];
                for (int i = 0; i < n; i++)
                {
                    poles[i + 1] = P(); w[i] = EdgeWeight(spread, i);
                }
                Curve(rational ? new BSplineCurve3D(poles, A(w), A(knots), A(mults), degree, true)
                               : new BSplineCurve3D(poles, A(knots), A(mults), degree, true), knots[0], knots[^1]);

                // a Bezier curve's Segment, inside and reversed past its start: the piece's poles and weights, then its
                // values; a piece whose weights reach zero or below takes the stable path from degree 6 by rule
                // (decision 3165), so only its poles are OCCT's there
                var bp = new NCollection_Array1<Point3D>(1, degree + 1);
                var bw = new NCollection_Array1<double>(1, degree + 1);
                for (int i = 1; i <= degree + 1; i++)
                {
                    bp[i] = P(); bw[i] = EdgeWeight(spread, i);
                }
                foreach (var (u1, u2) in new[] { (0.2, 0.7), (0.9, -0.1) })
                {
                    var bz = rational ? new BezierCurve3D(bp, bw) : new BezierCurve3D(bp);
                    bz.Segment(u1, u2);
                    double least = double.MaxValue;
                    for (int i = 1; i <= degree + 1; i++)
                    {
                        Mix(bz.Pole(i)); Mix(bz.Weight(i));
                        least = Math.Min(least, bz.Weight(i));
                    }
                    if (degree <= 5 || least > 0) // 5: BSplCLib.WeightedDegreeGate (not on aa9183011)
                    {
                        Curve(bz, 0, 1);
                    }
                }

                // a Bezier surface (degree x 3), Segment inside and reversed in v: its poles, weights and values
                var sp = new NCollection_Array2<Point3D>(1, degree + 1, 1, 4);
                var sw = new NCollection_Array2<double>(1, degree + 1, 1, 4);
                for (int i = 1; i <= degree + 1; i++)
                    for (int j = 1; j <= 4; j++)
                    {
                        sp[i, j] = P(); sw[i, j] = EdgeWeight(spread, i + j);
                    }
                var bs = rational ? new BezierSurface(sp, sw) : new BezierSurface(sp);
                bs.Segment(0.1, 0.8, 0.95, 0.05);
                for (int i = 1; i <= degree + 1; i++)
                    for (int j = 1; j <= 4; j++)
                    {
                        Mix(bs.Pole(i, j)); Mix(bs.Weight(i, j));
                    }
                var sa = new SurfaceAdaptor(bs);
                for (int i = 0; i <= 6; i++)
                {
                    double u = i / 6.0 + 0.01 * Next(), v = 1 - i / 6.0;
                    Mix(bs.EvalD1(u, v)); Mix(bs.EvalD2(u, v)); Mix(bs.EvalD3(u, v)); Mix(bs.EvalDN(u, v, 1, 2));
                    Mix(sa.EvalD0(u, v)); Mix(sa.EvalD1(u, v)); Mix(sa.EvalD2(u, v));
                }

                // a surface periodic in u (degree x 2), in and one period on
                var ps = new NCollection_Array2<Point3D>(1, n, 1, 3);
                var pw = new NCollection_Array2<double>(1, n, 1, 3);
                for (int i = 1; i <= n; i++)
                    for (int j = 1; j <= 3; j++)
                    {
                        ps[i, j] = P(); pw[i, j] = EdgeWeight(spread, i);
                    }
                var vk = A(new[] { 0.0, 1.0 });
                var vm = A(new[] { 3, 3 });
                var bss = rational ? new BSplineSurface(ps, pw, A(knots), vk, A(mults), vm, degree, 2, true, false)
                                   : new BSplineSurface(ps, A(knots), vk, A(mults), vm, degree, 2, true, false);
                var bsa = new SurfaceAdaptor(bss);
                for (int i = 0; i <= 6; i++)
                {
                    double u = knots[0] + (knots[^1] - knots[0]) * (i / 6.0) + (i % 3 == 0 ? knots[^1] - knots[0] : 0), v = Next();
                    Mix(bss.EvalD1(u, v)); Mix(bss.EvalD2(u, v)); Mix(bss.EvalD3(u, v)); Mix(bss.EvalDN(u, v, 2, 1));
                    if (i % 6 == 0)
                    {
                        // The seam, one period on and two: OCCT's cache can be far off the surface there (decision 83104)
                        Assert.True(bsa.EvalD0(u, v).DistanceTo(bss.EvalD0(u, v)) < 1e-9);
                        continue;
                    }
                    Mix(bsa.EvalD0(u, v)); Mix(bsa.EvalD1(u, v)); Mix(bsa.EvalD2(u, v)); Mix(bsa.EvalD3(u, v));
                }
            }
        }
        return _hash;
    }

    /// <summary>The hash of every value of <see cref="RunEdges"/> before decision 83104, which leaves the seams out (62beaca62; with them it was aa9183011's, before the stable path).</summary>
    private const ulong ExpectedEdges = 0x9C02BA383B9F1492UL;

    /// <summary>
    /// Decision 3167 (review 1): degrees 2 to 14, the paths the first hash leaves out are OCCT's to the bit too:
    /// periodic curves and surfaces periodic in u (one period on included), Bezier curves' and surfaces' Segment (the
    /// piece's poles and weights, then its values; a range inside and one reversed past the start), weights spread
    /// by 3.99 and by exactly 4 (the weight gate is "more than 4 times"), and equal non-unit weights (all 2).
    /// </summary>
    [Fact]
    public void Periodic_segment_and_edge_weight_values_are_OCCTs_to_the_bit()
    {
        ulong hash = RunEdges();
        Assert.True(hash == ExpectedEdges, $"hash 0x{hash:X16}, expected 0x{ExpectedEdges:X16}");
    }
}
