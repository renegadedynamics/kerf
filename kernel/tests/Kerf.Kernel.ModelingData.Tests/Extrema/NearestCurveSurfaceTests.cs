// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Extrema;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 96201: the sampled curve/surface extrema (GenExtCS, so ExtCS on a B-spline, Bézier or other sampled pair) add
/// the nearest pair after OCCT's where every extremum OCCT found is further than a pair already in hand. OCCT refines its
/// particle swarm's minimum with a root search of the distance's gradient, which can end at a saddle or at a bound short of
/// the minimum. Checked against a search of both shapes apart from the extrema (<see cref="Searched"/>).
/// </summary>
public class NearestCurveSurfaceTests(ITestOutputHelper output)
{
    // A bicubic Bézier patch over about 30 x 30, its poles' heights from the seed
    private static BezierSurface Patch(Random random, Func<Point3D, Point3D>? map = null)
    {
        map ??= p => p;
        var poles = new Point3D[16];
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                poles[4 * i + j] = map(new Point3D(10 * i + 4 * (random.NextDouble() - 0.5),
                    10 * j + 4 * (random.NextDouble() - 0.5), 16 * (random.NextDouble() - 0.5)));
            }
        }
        return new BezierSurface(new Grid<Point3D>(poles, 4, 4));
    }

    // A cubic Bézier curve with its poles in a box around the patch
    private static BezierCurve3D Arc(Random random, Func<Point3D, Point3D>? map = null)
    {
        map ??= p => p;
        var poles = new Point3D[4];
        for (int i = 0; i < 4; i++)
        {
            poles[i] = map(new Point3D(40 * random.NextDouble() - 5, 40 * random.NextDouble() - 5, 30 * (random.NextDouble() - 0.5)));
        }
        return new BezierCurve3D(poles);
    }

    // The distance from p to the patch, a distance attained (so at least the least): the nearest node of a 41 x 41 grid,
    // the local search from it where it ends in the range, and the local search along each side of the patch from the
    // side's nearest node (the gradient need not vanish on a side)
    private static double Projected(SurfaceAdaptorBase s, Point3D p)
    {
        const int N = 40;
        double u0 = s.FirstUParameter(), u1 = s.LastUParameter(), v0 = s.FirstVParameter(), v1 = s.LastVParameter();
        double best = double.PositiveInfinity, bu = 0, bv = 0;
        for (int i = 0; i <= N; i++)
        {
            for (int j = 0; j <= N; j++)
            {
                double u = u0 + (u1 - u0) * i / N, v = v0 + (v1 - v0) * j / N;
                double d = p.DistanceSquaredTo(s.Value(u, v));
                if (d < best)
                {
                    (best, bu, bv) = (d, u, v);
                }
            }
        }
        var local = new GenLocateExtPS(s);
        local.Perform(p, bu, bv);
        if (local.IsDone)
        {
            local.Point().Parameter(out double u, out double v);
            if (u >= u0 && u <= u1 && v >= v0 && v <= v1)
            {
                best = Math.Min(best, p.DistanceSquaredTo(s.Value(u, v)));
            }
        }
        // Each side: golden section along the side from around each of its nodes nearer than its neighbours
        for (int side = 0; side < 4; side++)
        {
            Func<double, Point3D> at = side switch
            {
                0 => w => s.Value(u0 + (u1 - u0) * w, v0),
                1 => w => s.Value(u0 + (u1 - u0) * w, v1),
                2 => w => s.Value(u0, v0 + (v1 - v0) * w),
                _ => w => s.Value(u1, v0 + (v1 - v0) * w),
            };
            best = Math.Min(best, GoldenMin(w => p.DistanceSquaredTo(at(w)), 0, 1, 4 * N));
        }
        return Math.Sqrt(best);
    }

    // The least of f over [a, b]: f at n + 1 even nodes, then golden section around every node lower than its neighbours
    private static double GoldenMin(Func<double, double> f, double a, double b, int n)
    {
        var values = new double[n + 1];
        for (int i = 0; i <= n; i++)
        {
            values[i] = f(a + (b - a) * i / n);
        }
        double best = values.Min();
        for (int i = 0; i <= n; i++)
        {
            if ((i > 0 && values[i - 1] < values[i]) || (i < n && values[i + 1] < values[i]))
            {
                continue;
            }
            double lo = a + (b - a) * Math.Max(0, i - 1) / n, hi = a + (b - a) * Math.Min(n, i + 1) / n;
            const double R = 0.6180339887498949;
            double x1 = hi - R * (hi - lo), x2 = lo + R * (hi - lo), f1 = f(x1), f2 = f(x2);
            for (int k = 0; k < 60 && hi - lo > 1e-14; k++)
            {
                if (f1 < f2)
                {
                    (hi, x2, f2) = (x2, x1, f1);
                    x1 = hi - R * (hi - lo);
                    f1 = f(x1);
                }
                else
                {
                    (lo, x1, f1) = (x1, x2, f2);
                    x2 = lo + R * (hi - lo);
                    f2 = f(x2);
                }
            }
            best = Math.Min(best, Math.Min(f1, f2));
        }
        return best;
    }

    // The least distance between the curve (one span) and the patch, attained, by sampling the curve at 201 points and
    // refining every local minimum of their distances to the patch by golden section, each distance by Projected
    internal static double Searched(CurveAdaptorBase c, SurfaceAdaptorBase s) =>
        GoldenMin(t => Math.Pow(Projected(s, c.Value(t)), 2), c.FirstParameter(), c.LastParameter(), 200) is var d2
            ? Math.Sqrt(d2)
            : 0;

    private static double Least(ExtCS ext)
    {
        double least = double.PositiveInfinity;
        for (int i = 1; i <= ext.ExtCount; i++)
        {
            least = Math.Min(least, ext.SquareDistance(i));
        }
        return Math.Sqrt(least);
    }

    // The n-th pair (from 0) of the probe's Bézier family, seed 9620
    private static (CurveAdaptorBase C, SurfaceAdaptorBase S) BezierPair(int n)
    {
        var random = new Random(9620);
        (CurveAdaptorBase C, SurfaceAdaptorBase S, double) pair = Pair("bezier", random);
        for (int i = 1; i <= n; i++)
        {
            pair = Pair("bezier", random);
        }
        return (pair.C, pair.S);
    }

    // ExtCS with OCCT's extrema alone (decision 96201 switched off on this thread)
    private static ExtCS AsOcct(CurveAdaptorBase c, SurfaceAdaptorBase s, double tol = 1e-9)
    {
        GenExtCS.t_asOcct = true;
        try
        {
            return new ExtCS(c, s, tol, tol);
        }
        finally
        {
            GenExtCS.t_asOcct = false;
        }
    }

    // OCCT's extrema come first, bit for bit, and in their order; any added one after them is a pair of the curve and
    // the surface at its parameters, inside the ranges, nearer than OCCT's nearest by more than Confusion
    private static void AssertOcctKept(ExtCS occt, ExtCS now, CurveAdaptorBase c, SurfaceAdaptorBase s)
    {
        Assert.True(now.ExtCount >= occt.ExtCount);
        for (int i = 1; i <= occt.ExtCount; i++)
        {
            Assert.Equal(occt.SquareDistance(i), now.SquareDistance(i));
            occt.Points(i, out POnCurv oc, out POnSurf os);
            now.Points(i, out POnCurv nc, out POnSurf ns);
            Assert.Equal(oc.Parameter(), nc.Parameter());
            os.Parameter(out double ou, out double ov);
            ns.Parameter(out double nu, out double nv);
            Assert.Equal((ou, ov), (nu, nv));
        }
        for (int i = occt.ExtCount + 1; i <= now.ExtCount; i++)
        {
            now.Points(i, out POnCurv pc, out POnSurf ps);
            ps.Parameter(out double u, out double v);
            Assert.InRange(pc.Parameter(), c.FirstParameter(), c.LastParameter());
            Assert.InRange(u, s.FirstUParameter(), s.LastUParameter());
            Assert.InRange(v, s.FirstVParameter(), s.LastVParameter());
            Assert.True(c.Value(pc.Parameter()).DistanceTo(pc.Value()) < 1e-12);
            Assert.True(s.Value(u, v).DistanceTo(ps.Value()) < 1e-12);
            Assert.Equal(pc.Value().DistanceSquaredTo(ps.Value()), now.SquareDistance(i));
            Assert.True(Math.Sqrt(now.SquareDistance(i)) + 1e-7 < Least(occt));
        }
    }

    // Pair 54: OCCT's root search ends 12.10 apart, the curve passes within 9.73 of the patch
    [Fact]
    public void A_far_pair_gets_the_nearest_added()
    {
        (CurveAdaptorBase c, SurfaceAdaptorBase s) = BezierPair(54);
        ExtCS occt = AsOcct(c, s), now = new(c, s, 1e-9, 1e-9);
        double searched = Searched(c, s);
        Assert.True(Least(occt) > searched + 2, $"OCCT {Least(occt)} searched {searched}");
        Assert.Equal(occt.ExtCount + 1, now.ExtCount);
        AssertOcctKept(occt, now, c, s);
        Assert.Equal(searched, Least(now), 1e-9);
    }

    // Pairs 22 and 97: the curve crosses the patch, and OCCT's least distance is 0.39 and 0.16
    [Theory]
    [InlineData(22)]
    [InlineData(97)]
    public void A_crossing_the_swarm_left_is_found(int n)
    {
        (CurveAdaptorBase c, SurfaceAdaptorBase s) = BezierPair(n);
        ExtCS occt = AsOcct(c, s), now = new(c, s, 1e-9, 1e-9);
        Assert.True(Searched(c, s) < 1e-12);
        Assert.True(Least(occt) > 0.1);
        AssertOcctKept(occt, now, c, s);
        Assert.True(Least(now) < 1e-12, $"{Least(now)}");
    }

    // Where OCCT's nearest extremum is the least distance, nothing is added: the first 150 pairs less the 21 it got wrong
    [Fact]
    public void Where_OCCT_was_right_its_extrema_are_unchanged()
    {
        int[] wrong = [16, 22, 26, 32, 34, 50, 52, 54, 63, 65, 79, 94, 97, 98, 105, 107, 108, 109, 123, 138, 144];
        var random = new Random(9620);
        int same = 0;
        for (int n = 0; n < 150; n++)
        {
            (CurveAdaptorBase c, SurfaceAdaptorBase s, _) = Pair("bezier", random);
            ExtCS occt = AsOcct(c, s), now = new(c, s, 1e-9, 1e-9);
            AssertOcctKept(occt, now, c, s);
            if (!wrong.Contains(n))
            {
                Assert.Equal(occt.ExtCount, now.ExtCount);
                same++;
            }
            else
            {
                Assert.Equal(occt.ExtCount + 1, now.ExtCount);
            }
        }
        Assert.Equal(129, same);
    }

    // A curve that touches the patch tangentially at an inner point, and one whose nearest point to it is its end above
    // the patch's middle: OCCT is right on both (no refusal, nothing added), and the contact is at distance 0 and 1
    [Fact]
    public void A_tangent_touch_and_a_clamped_end_are_left_alone()
    {
        var flat = new SurfaceAdaptor(FlatPatch());
        // a parabola-like arc touching z = 0 at (15, 15, 0)
        var touching = new CurveAdaptor(new BezierCurve3D([new(5, 5, 4), new(15, 15, -4), new(25, 25, 4)]));
        ExtCS occt = AsOcct(touching, flat), now = new(touching, flat, 1e-9, 1e-9);
        AssertOcctKept(occt, now, touching, flat);
        Assert.True(Least(now) < 1e-7, $"{Least(now)}");
        // a line rising from 1 above the middle: its nearest point is its first end
        var rising = new CurveAdaptor(new BezierCurve3D([new(15, 15, 1), new(17, 15, 3), new(19, 15, 5)]));
        occt = AsOcct(rising, flat);
        now = new ExtCS(rising, flat, 1e-9, 1e-9);
        AssertOcctKept(occt, now, rising, flat);
        Assert.Equal(1.0, Least(now), 1e-9);
    }

    // Two near-equal minima (a W over a flat patch, its two dips' heights 1e-9 apart at most): the least distance is the
    // search's
    [Fact]
    public void Two_nearly_equal_minima_give_the_lower()
    {
        var flat = new SurfaceAdaptor(FlatPatch());
        // a symmetric W over the patch, tilted by 1e-9 at its far end
        var poles = new Point3D[5];
        double[] z = [9, -7, 15, -7, 9];
        for (int i = 0; i < 5; i++)
        {
            poles[i] = new Point3D(3 + 6 * i, 15, z[i] + 1e-9 * i / 4.0);
        }
        var w = new CurveAdaptor(new BezierCurve3D(poles));
        ExtCS now = new(w, flat, 1e-9, 1e-9);
        AssertOcctKept(AsOcct(w, flat), now, w, flat);
        Assert.Equal(Searched(w, flat), Least(now), 1e-9);
    }

    // A flat bicubic patch over [0, 30] x [0, 30] at z = 0
    private static BezierSurface FlatPatch() =>
        new(new Grid<Point3D>(Enumerable.Range(0, 16).Select(k => new Point3D(10 * (k / 4), 10 * (k % 4), 0)).ToArray(), 4, 4));

    // The lowest eigenpair of a symmetric 3 x 3 matrix (the saddle step's)
    [Fact]
    public void The_lowest_eigenpair_is_found()
    {
        double[] m = [2, -1, 0, -1, 2, -1, 0, -1, 2]; // eigenvalues 2 - sqrt 2, 2, 2 + sqrt 2
        Span<double> e = stackalloc double[3];
        double lowest = GenExtCS.LowestEigen(m, e);
        Assert.Equal(2 - Math.Sqrt(2), lowest, 1e-12);
        for (int i = 0; i < 3; i++)
        {
            double me = m[3 * i] * e[0] + m[3 * i + 1] * e[1] + m[3 * i + 2] * e[2];
            Assert.Equal(lowest * e[i], me, 1e-12);
        }
        Assert.Equal(1.0, Math.Sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]), 1e-12);
        double[] saddle = [1, 0, 0, 0, -3, 0, 0, 0, 2];
        Assert.Equal(-3.0, GenExtCS.LowestEigen(saddle, e), 1e-12);
        Assert.Equal(1.0, Math.Abs(e[1]), 1e-12);
    }

    // The pairs of each family the probe measures: (curve, surface, the size of the scene)
    private static (CurveAdaptorBase C, SurfaceAdaptorBase S, double Size) Pair(string family, Random random)
    {
        switch (family)
        {
            case "bezier":
            {
                // the patch drawn first, then the curve
                var patch = new SurfaceAdaptor(Patch(random));
                return (new CurveAdaptor(Arc(random)), patch, 1);
            }
            case "tiny":
            case "huge":
            case "far":
            {
                double k = family == "tiny" ? 1e-3 : family == "huge" ? 1e3 : 1;
                Vector3D shift = family == "far" ? new Vector3D(1e5, -1e5, 1e5) : new Vector3D(0, 0, 0);
                Func<Point3D, Point3D> map = p => new Point3D(k * p.X + shift.X, k * p.Y + shift.Y, k * p.Z + shift.Z);
                var surface = new SurfaceAdaptor(Patch(random, map));
                return (new CurveAdaptor(Arc(random, map)), surface, k);
            }
            case "torus":
            {
                // A Bézier curve against a torus (OCCT's quadric path: the swarm over the curve alone)
                var torus = new SurfaceAdaptor(new ToroidalSurface(new CoordinateSystem(), 10, 3));
                Func<Point3D, Point3D> map = p => new Point3D(p.X - 15, p.Y - 15, p.Z);
                return (new CurveAdaptor(Arc(random, map)), torus, 1);
            }
            default:
            {
                // A circle against a patch (OCCT's conic path: the swarm over the surface alone)
                var centre = new Point3D(30 * random.NextDouble(), 30 * random.NextDouble(), 20 * (random.NextDouble() - 0.5));
                var normal = new Direction3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                var circle = new CircleCurve3D(new Frame3D(centre, normal, normal.IsParallel(new Direction3D(1, 0, 0), 0.1)
                    ? new Direction3D(0, 1, 0).Cross(normal) : new Direction3D(1, 0, 0).Cross(normal)), 2 + 6 * random.NextDouble());
                return (new CurveAdaptor(circle), new SurfaceAdaptor(Patch(random)), 1);
            }
        }
    }

    // The cost of decision 96201 (KERF_GCS_PROBE=1 to run): ExtCS on each family's pairs, OCCT's extrema alone and now,
    // interleaved, median of 7 rounds
    [Theory]
    [InlineData("bezier", 150)]
    [InlineData("torus", 60)]
    [InlineData("circle", 60)]
    public void Probe_cost(string family, int count)
    {
        if (Environment.GetEnvironmentVariable("KERF_GCS_PROBE") != "1")
        {
            return;
        }
        var random = new Random(family == "bezier" ? 9620 : 9620 + family.Length * 31 + family[0]);
        var pairs = Enumerable.Range(0, count).Select(_ => Pair(family, random)).ToList();
        var occt = new List<double>();
        var now = new List<double>();
        for (int round = 0; round < 8; round++)
        {
            foreach (bool asOcct in (bool[])[true, false])
            {
                var watch = System.Diagnostics.Stopwatch.StartNew();
                GenExtCS.t_asOcct = asOcct;
                try
                {
                    foreach ((CurveAdaptorBase c, SurfaceAdaptorBase s, double size) in pairs)
                    {
                        _ = new ExtCS(c, s, 1e-9 * size, 1e-9 * size);
                    }
                }
                finally
                {
                    GenExtCS.t_asOcct = false;
                }
                if (round > 0)
                {
                    (asOcct ? occt : now).Add(watch.Elapsed.TotalMilliseconds);
                }
            }
        }
        occt.Sort();
        now.Sort();
        output.WriteLine($"{family}: {count} pairs, OCCT {occt[3]:F1} ms, now {now[3]:F1} ms, ratio {now[3] / occt[3]:F2}");
    }

    // The review's inputs (lane GCS round 2), each family's pairs as the review drew them
    private static List<(CurveAdaptorBase C, SurfaceAdaptorBase S)> ReviewPairs(string family)
    {
        var pairs = new List<(CurveAdaptorBase, SurfaceAdaptorBase)>();
        switch (family)
        {
            case "seam":
            case "seam-trimmed":
            {
                var r = new Random(3);
                for (int i = 0; i < 30; i++)
                {
                    BSplineSurface surf = ReviewSurface(r, 3, 6, false, uPeriodic: true);
                    double a = (r.NextDouble() - 0.5) * 0.6;
                    var poles = new Point3D[4];
                    for (int k = 0; k < 4; k++)
                    {
                        double ang = a + (k - 1.5) * 0.3, rad = 12 + 3 * r.NextDouble();
                        poles[k] = new Point3D(rad * Math.Cos(ang), rad * Math.Sin(ang), 30 * r.NextDouble());
                    }
                    var c = new CurveAdaptor(new BezierCurve3D(poles));
                    pairs.Add((c, family == "seam" ? new SurfaceAdaptor(surf) : new SurfaceAdaptor(surf, 0.5, 4.5, 0.5, 5.5)));
                }
                break;
            }
            case "pole-offset":
            {
                var r = new Random(4);
                for (int i = 0; i < 20; i++)
                {
                    var poles = new Point3D[16];
                    for (int a = 0; a < 4; a++)
                    {
                        for (int b = 0; b < 4; b++)
                        {
                            poles[4 * a + b] = a == 0 ? new Point3D(0, 15, 0) : new Point3D(10 * a, 10 * b, 8 * (r.NextDouble() - 0.5));
                        }
                    }
                    var bez = new BezierSurface(new Grid<Point3D>(poles, 4, 4));
                    var c = new CurveAdaptor(ReviewCurve(r, 3, 1, false, p => new Point3D(p.X - 10, p.Y, p.Z)));
                    pairs.Add((c, new SurfaceAdaptor(new OffsetSurface(bez, 1.0, true))));
                    _ = ReviewCurve(r, 3, 1, false);
                }
                break;
            }
            case "scale1e-6":
            {
                var r = new Random(7);
                Func<Point3D, Point3D> map = p => new Point3D(1e-6 * p.X, 1e-6 * p.Y, 1e-6 * p.Z);
                for (int i = 0; i < 25; i++)
                {
                    var poles = new Point3D[16];
                    for (int a = 0; a < 4; a++)
                    {
                        for (int b = 0; b < 4; b++)
                        {
                            poles[4 * a + b] = map(new Point3D(10 * a, 10 * b, 16 * (r.NextDouble() - 0.5)));
                        }
                    }
                    pairs.Add((new CurveAdaptor(ReviewCurve(r, 3, 1, false, map)), new SurfaceAdaptor(new BezierSurface(new Grid<Point3D>(poles, 4, 4)))));
                }
                break;
            }
            case "rational":
            {
                var r = new Random(1);
                for (int i = 0; i < 40; i++)
                {
                    var s = new SurfaceAdaptor(ReviewSurface(r, 3, 2, true));
                    pairs.Add((new CurveAdaptor(ReviewCurve(r, 3, 2, true)), s));
                }
                break;
            }
            default:
            {
                // "c25x1-s25x1", "c9x60-s9x30", "c3x400-s3x100"
                int[] n = [.. family.Split('-').SelectMany(x => x[1..].Split('x')).Select(int.Parse)];
                var r = new Random(6);
                for (int i = 0; i < 3; i++)
                {
                    var s = new SurfaceAdaptor(ReviewSurface(r, n[2], n[3], false));
                    pairs.Add((new CurveAdaptor(ReviewCurve(r, n[0], n[1], i == 2)), s));
                }
                break;
            }
        }
        return pairs;
    }

    private static BSplineSurface ReviewSurface(Random r, int deg, int spans, bool rational, double wlo = 1e-3, double whi = 1e3,
        bool uPeriodic = false)
    {
        int nu = uPeriodic ? spans : spans + deg, nv = spans + deg;
        var poles = new Point3D[nu * nv];
        var w = new double[nu * nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                if (uPeriodic)
                {
                    double a = 2 * Math.PI * i / nu;
                    poles[i * nv + j] = new Point3D(10 * Math.Cos(a) + r.NextDouble(), 10 * Math.Sin(a) + r.NextDouble(), 30.0 * j / (nv - 1));
                }
                else
                {
                    poles[i * nv + j] = new Point3D(30.0 * i / (nu - 1), 30.0 * j / (nv - 1), 16 * (r.NextDouble() - 0.5));
                }
                w[i * nv + j] = Math.Exp(Math.Log(wlo) + (Math.Log(whi) - Math.Log(wlo)) * r.NextDouble());
            }
        }
        double[] uk = [.. Enumerable.Range(0, spans + 1).Select(k => (double)k)];
        int[] um = uPeriodic ? [.. Enumerable.Repeat(1, spans + 1)] : ReviewMults(spans, deg);
        return new BSplineSurface(new Grid<Point3D>(poles, nu, nv), uk, uk, um, ReviewMults(spans, deg), deg, deg, uPeriodic, false,
            rational ? new Grid<double>(w, nu, nv) : default);
    }

    private static int[] ReviewMults(int spans, int deg)
    {
        int[] m = [.. Enumerable.Repeat(1, spans + 1)];
        m[0] = m[^1] = deg + 1;
        return m;
    }

    private static BSplineCurve3D ReviewCurve(Random r, int deg, int spans, bool rational, Func<Point3D, Point3D>? map = null)
    {
        map ??= p => p;
        int n = spans + deg;
        var poles = new Point3D[n];
        var w = new double[n];
        for (int i = 0; i < n; i++)
        {
            poles[i] = map(new Point3D(40 * r.NextDouble() - 5, 40 * r.NextDouble() - 5, 30 * (r.NextDouble() - 0.5)));
            w[i] = Math.Exp(Math.Log(1e-3) + Math.Log(1e6) * r.NextDouble());
        }
        double[] k = [.. Enumerable.Range(0, spans + 1).Select(x => (double)x)];
        return rational ? new BSplineCurve3D(poles, k, ReviewMults(spans, deg), deg, false, w) : new BSplineCurve3D(poles, k, ReviewMults(spans, deg), deg);
    }

    // The cost on the review's inputs (KERF_GCS_PROBE=1): total over each family's pairs, OCCT's extrema alone and now,
    // interleaved, median of 5 rounds, and the slowest single call now; and the least distances found, to compare
    // versions (a sum over the pairs)
    [Theory]
    [InlineData("seam")]
    [InlineData("seam-trimmed")]
    [InlineData("pole-offset")]
    [InlineData("scale1e-6")]
    [InlineData("rational")]
    [InlineData("c25x1-s25x1")]
    [InlineData("c9x60-s9x30")]
    [InlineData("c3x400-s3x100")]
    public void Probe_review_cost(string family)
    {
        if (Environment.GetEnvironmentVariable("KERF_GCS_PROBE") != "1")
        {
            return;
        }
        var pairs = ReviewPairs(family);
        double tol = family == "scale1e-6" ? 1e-15 : 1e-9;
        var occt = new List<double>();
        var now = new List<double>();
        double slowest = 0, sumOcct = 0, sumNow = 0;
        for (int round = 0; round < 6; round++)
        {
            foreach (bool asOcct in (bool[])[true, false])
            {
                var watch = System.Diagnostics.Stopwatch.StartNew();
                double sum = 0;
                GenExtCS.t_asOcct = asOcct;
                try
                {
                    foreach ((CurveAdaptorBase c, SurfaceAdaptorBase s) in pairs)
                    {
                        long t0 = watch.ElapsedTicks;
                        var ext = new ExtCS(c, s, tol, tol);
                        if (!asOcct && round > 0)
                        {
                            slowest = Math.Max(slowest, (watch.ElapsedTicks - t0) * 1000.0 / System.Diagnostics.Stopwatch.Frequency);
                        }
                        sum += ext.IsDone && !ext.IsParallel && ext.ExtCount > 0 ? Least(ext) : 0;
                    }
                }
                finally
                {
                    GenExtCS.t_asOcct = false;
                }
                if (round > 0)
                {
                    (asOcct ? occt : now).Add(watch.Elapsed.TotalMilliseconds);
                }
                (sumOcct, sumNow) = asOcct ? (sum, sumNow) : (sumOcct, sum);
            }
        }
        // too far against the search, where the search applies (not the many-span families: it samples 201 points)
        int farOcct = 0, farNow = 0;
        double worstNow = 0;
        if (!family.StartsWith('c'))
        {
            double size = family == "scale1e-6" ? 1e-6 : 1;
            foreach ((CurveAdaptorBase c, SurfaceAdaptorBase s) in pairs)
            {
                double searched = Searched(c, s);
                GenExtCS.t_asOcct = true;
                ExtCS o;
                try
                {
                    o = new ExtCS(c, s, tol, tol);
                }
                finally
                {
                    GenExtCS.t_asOcct = false;
                }
                var n = new ExtCS(c, s, tol, tol);
                double far = Math.Max(1e-6 * size, 2e-7);
                farOcct += o.IsDone && o.ExtCount > 0 && Least(o) - searched > far ? 1 : 0;
                if (n.IsDone && n.ExtCount > 0 && Least(n) - searched > far)
                {
                    farNow++;
                    worstNow = Math.Max(worstNow, Least(n) - searched);
                }
            }
        }
        occt.Sort();
        now.Sort();
        output.WriteLine($"{family}: too far OCCT {farOcct}, now {farNow} (worst {worstNow:G4})");
        output.WriteLine($"{family}: {pairs.Count} pairs, OCCT {occt[2]:F1} ms, now {now[2]:F1} ms, ratio {now[2] / occt[2]:F2}, " +
            $"slowest call now {slowest:F1} ms; least distances summed OCCT {sumOcct:R} now {sumNow:R}");
    }

    // The measurement behind decision 96201 (KERF_GCS_PROBE=1 to run): random curve/surface pairs of each family, ExtCS's
    // least distance with OCCT's extrema alone and now, against Searched
    [Theory]
    [InlineData("bezier", 150)]
    [InlineData("tiny", 60)]
    [InlineData("huge", 60)]
    [InlineData("far", 60)]
    [InlineData("torus", 60)]
    [InlineData("circle", 60)]
    public void Probe_random_pairs(string family, int count)
    {
        if (Environment.GetEnvironmentVariable("KERF_GCS_PROBE") != "1")
        {
            return;
        }
        var random = new Random(family == "bezier" ? 9620 : 9620 + family.Length * 31 + family[0]);
        int farBefore = 0, farAfter = 0, none = 0, added = 0;
        double worstBefore = 0, worstAfter = 0, nearerThanSearch = 0;
        for (int n = 0; n < count; n++)
        {
            (CurveAdaptorBase c, SurfaceAdaptorBase s, double size) = Pair(family, random);
            double far = Math.Max(1e-6 * size, 2e-7);
            GenExtCS.t_asOcct = true;
            ExtCS before;
            try
            {
                before = new ExtCS(c, s, 1e-9 * size, 1e-9 * size);
            }
            finally
            {
                GenExtCS.t_asOcct = false;
            }
            var after = new ExtCS(c, s, 1e-9 * size, 1e-9 * size);
            double searched = Searched(c, s);
            if (before.ExtCount == 0 || after.ExtCount == 0)
            {
                none++;
                output.WriteLine($"{n}: no extremum ({before.ExtCount} -> {after.ExtCount}, searched {searched:R})");
                continue;
            }
            double b = Least(before), a = Least(after);
            if (after.ExtCount > before.ExtCount)
            {
                added++;
            }
            if (b - searched > far)
            {
                farBefore++;
                worstBefore = Math.Max(worstBefore, b - searched);
            }
            if (a - searched > far)
            {
                farAfter++;
                worstAfter = Math.Max(worstAfter, a - searched);
            }
            nearerThanSearch = Math.Max(nearerThanSearch, searched - a);
            if (b - searched > far || a - searched > far || a < b)
            {
                output.WriteLine($"{n}: OCCT {b:R} now {a:R} searched {searched:R} ({before.ExtCount} -> {after.ExtCount})");
            }
        }
        output.WriteLine($"{family}: far before {farBefore} (worst {worstBefore:R}), far after {farAfter} (worst {worstAfter:R}), " +
            $"added {added}, none {none}, now nearer than the search by up to {nearerThanSearch:R}");
    }
}
