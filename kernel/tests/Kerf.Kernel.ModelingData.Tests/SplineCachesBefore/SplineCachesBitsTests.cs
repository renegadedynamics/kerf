// Kerf: the spline evaluation of decisions 84207 and 84208 against copies of the code before them, side by side in one process,
// so that the comparison holds on any processor.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.InteropServices;
using Kerf.Engine.Collections;
using Kerf.Engine.Geometry.Splines;
using Kerf.Geometry;

using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Random curves and surfaces of every degree from 1 to 25: rational or not, with even or very uneven weights and knots, repeated
/// knots, periodic; evaluated in runs along either parameter and scattered, at knots, one rounding either side of them, past the
/// ends, far out, and at NaN and infinity. Every value of every derivative the caches give has the old code's bits (two NaN
/// count as the same, whatever they carry).
/// </summary>
[Collection(OcctPathSwitch.Name)]
public class SplineCachesBitsTests(ITestOutputHelper output)
{
    private const int SurfacesPerDegree = 24, CurvesPerDegree = 24;

    private static bool Same(double a, double b) =>
        BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b) || double.IsNaN(a) && double.IsNaN(b);

    private static void Same<T>(T before, T now, Func<string> where) where T : unmanaged
    {
        ReadOnlySpan<double> x = MemoryMarshal.Cast<T, double>(new ReadOnlySpan<T>(in before)), y = MemoryMarshal.Cast<T, double>(new ReadOnlySpan<T>(in now));
        for (int i = 0; i < x.Length; i++)
        {
            if (!Same(x[i], y[i]))
            {
                Assert.Fail($"{where()}: value {i} was {x[i]:R}, is {y[i]:R}");
            }
        }
    }

    public static TheoryData<int> Degrees => [.. Enumerable.Range(1, 25)];

    // A direction's knots, open or periodic, their gaps even or running over six orders of magnitude, some repeated
    private static (double[] Knots, int[] Mults, int Poles) Direction(Random random, int degree, bool periodic)
    {
        int spans = periodic ? degree + 2 + random.Next(3) : 1 + random.Next(6);
        bool uneven = random.Next(2) == 0;
        var knots = new double[spans + 1];
        knots[0] = random.Next(3) == 0 ? -3.7 : 0;
        for (int i = 1; i <= spans; i++)
        {
            knots[i] = knots[i - 1] + (uneven ? Math.Pow(10, -4 + 5 * random.NextDouble()) : 0.5 + random.NextDouble());
        }

        var mults = new int[spans + 1];
        for (int i = 0; i <= spans; i++)
        {
            mults[i] = periodic ? 1 : i == 0 || i == spans ? degree + 1 : random.Next(3) == 0 ? 1 + random.Next(degree) : 1;
        }

        return (knots, mults, periodic ? spans : mults.Sum() - degree - 1);
    }

    private static double Weight(Random random, int kind) => kind == 1 ? 0.5 + random.NextDouble() : Math.Pow(10, -4 + 8 * random.NextDouble());

    private static Point3D Pole(Random random, double i, double j) =>
        new(i + random.NextDouble(), j - random.NextDouble(), (random.NextDouble() - 0.5) * Math.Pow(10, random.Next(-3, 4)));

    // A parameter to ask at: inside, at a knot, one rounding off it, past an end, far out
    private static double Asked(Random random, double[] knots)
    {
        double first = knots[0], last = knots[^1], knot = knots[random.Next(knots.Length)];
        return random.Next(12) switch
        {
            0 => knot,
            1 => Math.BitIncrement(knot),
            2 => Math.BitDecrement(knot),
            3 => last + 0.1 * (last - first) * random.NextDouble(),
            4 => first - 0.1 * (last - first) * random.NextDouble(),
            5 when random.Next(4) == 0 => last + 1e3 * (last - first),
            5 when random.Next(3) == 0 => first - 1e12 * (last - first),
            _ => first + (last - first) * random.NextDouble(),
        };
    }

    private static BSplineSurface RandomSurface(Random random, int uDegree, int vDegree, out double[] uKnots, out double[] vKnots, out string what)
    {
        bool uPeriodic = random.Next(5) == 0, vPeriodic = random.Next(5) == 0;
        int weighted = random.Next(3);
        (uKnots, int[] uMults, int nu) = Direction(random, uDegree, uPeriodic);
        (vKnots, int[] vMults, int nv) = Direction(random, vDegree, vPeriodic);
        var poles = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        for (int i = 0; i < poles.Length; i++)
        {
            poles[i] = Pole(random, i / nv, i % nv);
            weights[i] = Weight(random, weighted);
        }

        what = $"degrees {uDegree} x {vDegree}, periodic {uPeriodic} {vPeriodic}, weights {weighted}, spans {uKnots.Length - 1} x {vKnots.Length - 1}";
        return new BSplineSurface(new Grid<Point3D>(poles, nu, nv), uKnots, vKnots, uMults, vMults, uDegree, vDegree, uPeriodic, vPeriodic,
                                  weighted > 0 ? new Grid<double>(weights, nu, nv) : default);
    }

    [Theory]
    [MemberData(nameof(Degrees))]
    public void A_surfaces_cache_gives_the_bits_it_gave(int degree)
    {
        int points = 0, refused = 0;
        for (int n = 0; n < SurfacesPerDegree; n++)
        {
            var random = new Random(84207 + 1000 * degree + n);
            int other = n % 4 == 0 ? degree : 1 + random.Next(25);
            BSplineSurface surface;
            double[] uKnots, vKnots;
            string what;
            try
            {
                surface = n % 2 == 0 ? RandomSurface(random, degree, other, out uKnots, out vKnots, out what)
                                     : RandomSurface(random, other, degree, out uKnots, out vKnots, out what);
            }
            catch (ArgumentException)
            {
                refused++;
                continue;
            }

            NCollection_Array1<double> flatU = surface.InternalUKnotSequence(), flatV = surface.InternalVKnotSequence();
            var before = new SurfaceCacheBefore(surface.UDegree, surface.IsUPeriodic, flatU, surface.VDegree, surface.IsVPeriodic, flatV, surface.InternalWeights());
            var now = new SurfaceCache(surface.UDegree, surface.IsUPeriodic, flatU, surface.VDegree, surface.IsVPeriodic, flatV, surface.InternalWeights());
            bool built = false;
            for (int run = 0; run < 14; run++)
            {
                double u = Asked(random, uKnots), v = Asked(random, vKnots);
                int fixedOne = random.Next(3), length = fixedOne == 2 ? 6 : 12;
                for (int i = 0; i < length; i++)
                {
                    if (fixedOne != 0)
                    {
                        u = Asked(random, uKnots);
                    }

                    if (fixedOne != 1)
                    {
                        v = Asked(random, vKnots);
                    }

                    Assert.Equal(!built || !before.IsCacheValid(u, v), !built || !now.IsCacheValid(u, v));
                    if (!built || !before.IsCacheValid(u, v))
                    {
                        before.BuildCache(u, v, flatU, flatV, surface.InternalPoles(), surface.InternalWeights());
                        now.BuildCache(u, v, flatU, flatV, surface.InternalPoles(), surface.InternalWeights());
                        built = true;
                    }

                    Compare(before, now, u, v, random.Next(4), () => $"{what} at ({u:R}, {v:R})");
                    points++;
                }

                // What no span holds, asked of the patch at hand
                foreach (double odd in (ReadOnlySpan<double>)[double.NaN, double.PositiveInfinity, double.NegativeInfinity])
                {
                    Compare(before, now, odd, v, 3, () => $"{what} at ({odd}, {v:R})");
                    Compare(before, now, u, odd, 3, () => $"{what} at ({u:R}, {odd})");
                    Compare(before, now, u, odd, 3, () => $"{what} at ({u:R}, {odd}) again");
                }
            }
        }

        output.WriteLine($"degree {degree}: {points} points on {SurfacesPerDegree - refused} surfaces");
        Assert.InRange(refused, 0, SurfacesPerDegree / 4);
    }

    // The value, the first derivatives, the second or all three, in turn
    private static void Compare(SurfaceCacheBefore before, SurfaceCache now, double u, double v, int order, Func<string> where)
    {
        if (order is 0 or 3)
        {
            before.D0(u, v, out Point3D p);
            now.D0(u, v, out Point3D q);
            Same(p, q, where);
        }

        if (order is 1 or 3)
        {
            before.D1(u, v, out Point3D p, out Vector3D pu, out Vector3D pv);
            now.D1(u, v, out Point3D q, out Vector3D qu, out Vector3D qv);
            Same((p, pu, pv), (q, qu, qv), where);
        }

        if (order is 2 or 3)
        {
            before.D2(u, v, out Point3D p, out Vector3D pu, out Vector3D pv, out Vector3D puu, out Vector3D pvv, out Vector3D puv);
            now.D2(u, v, out Point3D q, out Vector3D qu, out Vector3D qv, out Vector3D quu, out Vector3D qvv, out Vector3D quv);
            Same((p, pu, pv, puu, pvv, puv), (q, qu, qv, quu, qvv, quv), where);
        }
    }

    [Theory]
    [MemberData(nameof(Degrees))]
    public void A_curves_cache_gives_the_bits_it_gave_to_the_third_derivative(int degree)
    {
        for (int n = 0; n < CurvesPerDegree; n++)
        {
            var random = new Random(84307 + 1000 * degree + n);
            bool periodic = random.Next(4) == 0;
            int weighted = random.Next(3);
            var (knots, mults, count) = Direction(random, degree, periodic);
            Point3D[] poles = [.. Enumerable.Range(0, count).Select(i => Pole(random, i, 0))];
            double[] weights = [.. poles.Select(_ => Weight(random, weighted))];
            var curve = new BSplineCurve3D(poles, knots, mults, degree, periodic, weighted > 0 ? weights : null);
            var before = new CacheBefore(degree, periodic, curve.InternalKnotSequence(), curve.InternalPoles(), curve.InternalWeights());
            var now = new Cache(degree, periodic, curve.InternalKnotSequence(), curve.InternalPoles(), curve.InternalWeights());
            for (int i = 0; i < 120; i++)
            {
                double t = Asked(random, knots);
                if (i == 0 || !before.IsCacheValid(t))
                {
                    before.BuildCache(t, curve.InternalKnotSequence(), curve.InternalPoles(), curve.InternalWeights());
                    now.BuildCache(t, curve.InternalKnotSequence(), curve.InternalPoles(), curve.InternalWeights());
                }

                foreach (double at in (ReadOnlySpan<double>)[t, double.NaN, double.PositiveInfinity])
                {
                    string Where() => $"degree {degree}, periodic {periodic}, weights {weighted} at {at:R}";
                    before.D0(at, out Point3D p0);
                    now.D0(at, out Point3D q0);
                    Same(p0, q0, Where);
                    before.D1(at, out Point3D p1, out Vector3D pa);
                    now.D1(at, out Point3D q1, out Vector3D qa);
                    Same((p1, pa), (q1, qa), Where);
                    before.D2(at, out Point3D p2, out Vector3D pb, out Vector3D pc);
                    now.D2(at, out Point3D q2, out Vector3D qb, out Vector3D qc);
                    Same((p2, pb, pc), (q2, qb, qc), Where);
                    before.D3(at, out Point3D p3, out Vector3D pd, out Vector3D pe, out Vector3D pf);
                    now.D3(at, out Point3D q3, out Vector3D qd, out Vector3D qe, out Vector3D qf);
                    Same((p3, pd, pe, pf), (q3, qd, qe, qf), Where);
                }
            }
        }
    }

    // The evaluation itself, at every width from one value to past degree 25's row, with NaN and infinities among the poles
    [Theory]
    [MemberData(nameof(Degrees))]
    public void A_row_of_any_width_has_the_bits_it_had(int degree)
    {
        var random = new Random(84407 + degree);
        double[] odd = [double.NaN, double.PositiveInfinity, double.NegativeInfinity, -0.0, double.Epsilon, double.MaxValue];
        foreach (double t in (ReadOnlySpan<double>)[0, -0.0, 1e-300, 0.27, 0.5, Math.BitIncrement(0.5), 0.93, 1, 1.4, -2, 1e12, -1e200, double.NaN, double.PositiveInfinity])
        {
            for (int width = 1; width <= 110; width++)
            {
                var poles = new double[(degree + 1) * width];
                for (int i = 0; i < poles.Length; i++)
                {
                    poles[i] = random.Next(400) == 0 ? odd[random.Next(odd.Length)] : (random.NextDouble() - 0.5) * Math.Pow(10, random.Next(-6, 7));
                }

                double[] before = new double[width], now = new double[width];
                BernsteinFormBefore.Evaluate(t, 1 - t, degree, poles, width, before);
                BernsteinForm.Evaluate(t, 1 - t, degree, poles, width, now);
                for (int c = 0; c < width; c++)
                {
                    Assert.True(Same(before[c], now[c]), $"degree {degree}, width {width}, t {t:R}, value {c}: was {before[c]:R}, is {now[c]:R}");
                }
            }
        }
    }

    // One patch's cache read by several threads at once, as one Bezier surface's is once it is built: each at parameters of its
    // own and at ones they share, so the kept rows are replaced under one another
    [Theory]
    [InlineData(25, 25)]
    [InlineData(18, 21)]
    public void Several_threads_reading_one_patch_get_the_bits_it_gave(int uDegree, int vDegree)
    {
        var random = new Random(84507 + uDegree);
        Point3D[] poles = [.. Enumerable.Range(0, (uDegree + 1) * (vDegree + 1)).Select(i => Pole(random, i / (vDegree + 1), i % (vDegree + 1)))];
        var surface = new BSplineSurface(new Grid<Point3D>(poles, uDegree + 1, vDegree + 1), [0, 1], [0, 1], [uDegree + 1, uDegree + 1], [vDegree + 1, vDegree + 1],
                                         uDegree, vDegree, false, false, default);
        NCollection_Array1<double> flatU = surface.InternalUKnotSequence(), flatV = surface.InternalVKnotSequence();
        var before = new SurfaceCacheBefore(uDegree, false, flatU, vDegree, false, flatV);
        var now = new SurfaceCache(uDegree, false, flatU, vDegree, false, flatV);
        before.BuildCache(0.5, 0.5, flatU, flatV, surface.InternalPoles());
        now.BuildCache(0.5, 0.5, flatU, flatV, surface.InternalPoles());
        // The derivatives' poles are made by the first evaluation that asks for them
        Compare(before, now, 0.5, 0.5, 3, () => "alone");

        var threads = new Thread[8];
        var failures = new System.Collections.Concurrent.ConcurrentQueue<Exception>();
        for (int k = 0; k < threads.Length; k++)
        {
            int own = k;
            threads[k] = new Thread(() =>
            {
                try
                {
                    var r = new Random(own);
                    for (int run = 0; run < 400; run++)
                    {
                        double at = r.Next(2) == 0 ? 0.25 * r.Next(5) : r.NextDouble();
                        for (int i = 0; i < 12; i++)
                        {
                            double t = r.NextDouble();
                            var (u, v) = run % 2 == 0 ? (t, at) : (at, t);
                            Compare(before, now, u, v, 1 + r.Next(2), () => $"thread {own} at ({u:R}, {v:R})");
                        }
                    }
                }
                catch (Exception e)
                {
                    failures.Enqueue(e);
                }
            });
        }

        foreach (Thread thread in threads)
        {
            thread.Start();
        }

        foreach (Thread thread in threads)
        {
            thread.Join();
        }

        Assert.Empty(failures);
    }
}
