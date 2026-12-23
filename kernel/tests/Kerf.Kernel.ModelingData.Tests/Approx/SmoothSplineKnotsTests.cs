// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decisions 83401 and 83402: a spline whose degree passes its knots' multiplicities by four or more is one interval of
/// continuity CN, so a measure that sampled those intervals passed over what lay between two samples of the whole curve.
/// The truth here is this file's own: every knot span sampled 64 times and the best samples refined.
/// </summary>
public class SmoothSplineKnotsTests
{
    private static NCollection_Array1<T> A<T>(params T[] values) => NCollection_Array1<T>.From(values);

    private static double[] Even(int n) => [.. Enumerable.Range(0, n + 1).Select(i => (double)i / n)];

    // Spans whose widths run over four orders of magnitude, in [0, 1]
    private static double[] Uneven(int n, int seed)
    {
        var random = new Random(seed);
        double[] at = new double[n + 1];
        for (int i = 1; i <= n; i++)
        {
            at[i] = at[i - 1] + Math.Pow(10, -4 * random.NextDouble());
        }
        return [.. at.Select(t => t / at[n])];
    }

    private static int[] Clamped(double[] knots, int degree) => [.. knots.Select((_, i) => i == 0 || i == knots.Length - 1 ? degree + 1 : 1)];

    // The mean of the knots a pole counts: with these as the poles' x, x is the parameter
    private static double[] Means(double[] knots, int degree)
    {
        double[] flat = [.. Enumerable.Repeat(knots[0], degree), .. knots, .. Enumerable.Repeat(knots[^1], degree)];
        return [.. Enumerable.Range(0, knots.Length - 1 + degree).Select(i => Enumerable.Range(1, degree).Sum(j => flat[i + j]) / degree)];
    }

    internal sealed record Case(CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface, double First, double Last, double[] Knots);

    // An edge along y = 0.5 of the plane z = 0, all three of the edge's curves the same but for one pole of one of them,
    // 0.01 off. The one with the pole is a spline of the degree and knots given; where rational, the 3D curve and what lies
    // under it have the same weights, so that they still agree at each parameter but for that pole
    internal static Case Bump(string what, int degree, double[] knots, bool rational = false, double first = 0, double last = 1, double place = 0.517, double height = 0.01)
    {
        double[] x = Means(knots, degree);
        int hit = (int)(x.Length * place);
        double[] w = [.. x.Select((_, i) => rational ? 1 + 0.6 * Math.Sin(2.3 * i) : 1.0)];
        int[] m = Clamped(knots, degree);
        double Off(string of, int i) => of == what && i == hit ? height : 0;
        Curve3D curve = new BSplineCurve3D(A(new Point3D(0, .5, 0), new Point3D(1, .5, 0)), A(0.0, 1.0), A(2, 2), 1);
        Curve2D on = new BSplineCurve2D(A(new Point2D(0, .5), new Point2D(1, .5)), A(0.0, 1.0), A(2, 2), 1);
        Surface surface = new PlaneSurface(Point3D.Origin, new Direction3D(0, 0, 1));
        if (what == "curve" || rational)
        {
            curve = new BSplineCurve3D(A([.. x.Select((v, i) => new Point3D(v, .5, Off("curve", i)))]), A(w), A(knots), A(m), degree);
        }
        if (what == "pcurve" || (rational && what == "curve"))
        {
            on = new BSplineCurve2D(A([.. x.Select((v, i) => new Point2D(v, .5 + Off("pcurve", i)))]), A(w), A(knots), A(m), degree);
        }
        if (what == "surface")
        {
            var poles = new NCollection_Array2<Point3D>(1, x.Length, 1, 2);
            var weights = new NCollection_Array2<double>(1, x.Length, 1, 2);
            for (int i = 1; i <= x.Length; i++)
            {
                for (int j = 1; j <= 2; j++)
                {
                    poles[i, j] = new Point3D(x[i - 1], j - 1, Off("surface", i - 1));
                    weights[i, j] = w[i - 1];
                }
            }
            surface = rational
                ? new BSplineSurface(poles, weights, A(knots), A(0.0, 1.0), A(m), A(2, 2), degree, 1)
                : new BSplineSurface(poles, A(knots), A(0.0, 1.0), A(m), A(2, 2), degree, 1);
        }
        return new Case(new CurveAdaptor(curve, first, last), new CurveAdaptor2D(on, first, last), new SurfaceAdaptor(surface), first, last, knots);
    }

    internal static double Truth(Case c)
    {
        double D(double t)
        {
            Point2D uv = c.OnSurface.Value(t);
            return c.Curve.Value(t).DistanceTo(c.Surface.Value(uv.X, uv.Y));
        }
        double[] bounds = [c.First, .. c.Knots.Where(k => k > c.First && k < c.Last), c.Last];
        const int Each = 64;
        var samples = new List<(double Value, double From, double To)>();
        for (int i = 0; i + 1 < bounds.Length; i++)
        {
            double h = (bounds[i + 1] - bounds[i]) / Each;
            for (int k = 0; k <= Each; k++)
            {
                double t = bounds[i] + h * k;
                samples.Add((D(Math.Min(t, c.Last)), Math.Max(t - h, c.First), Math.Min(t + h, c.Last)));
            }
        }
        double best = 0;
        foreach ((double value, double from, double to) in samples.OrderByDescending(s => s.Value).Take(6))
        {
            double a = from, b = to;
            for (int i = 0; i < 60; i++)
            {
                double p = a + (b - a) / 3, q = b - (b - a) / 3;
                (a, b) = D(p) < D(q) ? (p, b) : (a, q);
            }
            best = Math.Max(best, Math.Max(value, D((a + b) / 2)));
        }
        return best;
    }

    private static void Holds(Case c, string name)
    {
        double truth = Truth(c), measured = SameParameterDeviation.Of(c.Curve, c.OnSurface, c.Surface, c.First, c.Last);
        Assert.True(truth > 1e-4, $"{name}: nothing to find ({truth:R})");
        Assert.True(measured >= truth * (1 - 1e-9) - 1e-13 && measured <= truth * (1 + 1e-9) + 1.01e-10, $"{name}: measured {measured:R}, there is {truth:R}");
    }

    public static TheoryData<int> Degrees => [3, 4, 5, 6, 7, 9, 12, 16, 20, 25];

    [Theory]
    [MemberData(nameof(Degrees))]
    public void A_bump_of_one_pole_is_found_whatever_the_degree(int degree)
    {
        foreach (int spans in new[] { 20, 200, 1000 })
        {
            foreach (string what in new[] { "curve", "pcurve", "surface" })
            {
                Holds(Bump(what, degree, Even(spans)), $"{what}, {spans} spans");
            }
        }
    }

    [Theory]
    [MemberData(nameof(Degrees))]
    public void So_is_one_of_a_rational_uneven_or_trimmed_spline(int degree)
    {
        foreach (string what in new[] { "curve", "pcurve", "surface" })
        {
            Holds(Bump(what, degree, Even(200), rational: true), $"{what}, rational");
            Holds(Bump(what, degree, Even(200), first: 0.4137, last: 0.7311), $"{what}, trimmed");
            for (int seed = 0; seed < 4; seed++)
            {
                Holds(Bump(what, degree, Uneven(200, seed), place: 0.13 + 0.21 * seed), $"{what}, uneven {seed}");
                Holds(Bump(what, degree, Uneven(120, 10 + seed), rational: true, place: 0.13 + 0.21 * seed), $"{what}, rational and uneven {seed}");
            }
        }
    }

    [Theory]
    [InlineData(3)]
    [InlineData(5)]
    [InlineData(8)]
    [InlineData(13)]
    public void So_is_one_of_a_periodic_spline(int degree)
    {
        // A closed curve and the same on the plane under it, one pole of one of them off
        const int Spans = 200;
        double[] knots = Even(Spans);
        int[] ones = [.. knots.Select(_ => 1)];
        Point2D Pole(int i) => new(10 * Math.Cos(2 * Math.PI * i / Spans), 10 * Math.Sin(2 * Math.PI * i / Spans));
        foreach (string what in new[] { "curve", "pcurve" })
        {
            var curve = new BSplineCurve3D(A([.. Enumerable.Range(0, Spans).Select(i => new Point3D(Pole(i).X, Pole(i).Y, what == "curve" && i == 77 ? 0.01 : 0))]), A(knots), A(ones), degree, true);
            var on = new BSplineCurve2D(A([.. Enumerable.Range(0, Spans).Select(i => new Point2D(Pole(i).X + (what == "pcurve" && i == 77 ? 0.01 : 0), Pole(i).Y))]), A(knots), A(ones), degree, true);
            var c = new Case(new CurveAdaptor(curve, 0, 1), new CurveAdaptor2D(on, 0, 1), new SurfaceAdaptor(new PlaneSurface(Point3D.Origin, new Direction3D(0, 0, 1))), 0, 1, knots);
            Holds(c, what);
        }
    }

    [Theory]
    [InlineData(5, 200)]
    [InlineData(7, 200)]
    [InlineData(5, 1000)]
    [InlineData(9, 200)]
    public void SameParameter_states_no_less_than_the_bump(int degree, int spans)
    {
        // Seen (review 3 of lane HMV): degree 5, 200 spans, 5.6e-4 stated where the curves are 0.0055 apart
        foreach (string what in new[] { "curve", "pcurve", "surface" })
        {
            Case c = Bump(what, degree, Even(spans));
            var fit = new SameParameter(c.Curve.Curve()!, c.OnSurface.Curve()!, c.Surface.Surface()!, 1e-7);
            Assert.True(fit.IsDone);
            Case made = c with { OnSurface = new CurveAdaptor2D(fit.IsSameParameter ? c.OnSurface.Curve()! : fit.Curve2d()!, 0, 1) };
            Assert.True(fit.TolReached() >= Truth(made) * (1 - 1e-9), $"{what}: {fit.TolReached():R} stated, {Truth(made):R} there");
        }
    }

    // A curve on the surface that crosses knot lines both ways of a spline surface of the degree, a pole of the surface off,
    // away from the grid's samples: the supplement's pieces, proved ones among them, now lie between a smooth surface's lines
    [Theory]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(6)]
    [InlineData(8)]
    [InlineData(11)]
    public void A_bump_of_a_surface_crossed_both_ways_is_found(int degree)
    {
        double[] knots = Even(60);
        double[] x = Means(knots, degree);
        int[] m = Clamped(knots, degree);
        for (int hit = 9; hit < x.Length - 9; hit += 7)
        {
            var poles = new NCollection_Array2<Point3D>(1, x.Length, 1, x.Length);
            for (int i = 1; i <= x.Length; i++)
            {
                for (int j = 1; j <= x.Length; j++)
                {
                    poles[i, j] = new Point3D(x[i - 1], x[j - 1], i - 1 == hit && j == i ? 0.05 : 0.0);
                }
            }
            var surface = new BSplineSurface(poles, A(knots), A(knots), A(m), A(m), degree, degree);
            var on = new BSplineCurve2D(A(new Point2D(.01, .012), new Point2D(.99, .985)), A(0.0, 1.0), A(2, 2), 1);
            var curve = new BSplineCurve3D(A(new Point3D(.01, .012, 0), new Point3D(.99, .985, 0)), A(0.0, 1.0), A(2, 2), 1);
            double[] fine = Even(2000);
            Holds(new Case(new CurveAdaptor(curve, 0, 1), new CurveAdaptor2D(on, 0, 1), new SurfaceAdaptor(surface), 0, 1, fine), $"pole {hit}");
        }
    }

    // What the measure and the other callers read: the bounds of the spans. The same as the intervals of CN, bit for bit,
    // wherever those were the spans (every degree under 5, a knot repeated enough, a single span, a periodic spline)
    [Fact]
    public void The_spans_are_the_intervals_of_CN_where_those_were_the_spans()
    {
        static double[] Read(int count, Action<NCollection_Array1<double>> read)
        {
            var bounds = new NCollection_Array1<double>(1, count + 1);
            read(bounds);
            return bounds.AsSpan().ToArray();
        }
        int compared = 0;
        for (int degree = 1; degree <= 25; degree++)
        {
            foreach (double[] knots in new[] { Even(1), Even(20), Uneven(90, degree) })
            {
                if (degree > 4 && knots.Length > 2)
                {
                    continue;
                }
                foreach ((double first, double last) in new[] { (0.0, 1.0), (0.2137, 0.8), (0.45, 0.4501) })
                {
                    Case c = Bump("curve", degree, knots, first: first, last: last), p = Bump("pcurve", degree, knots, first: first, last: last), s = Bump("surface", degree, knots);
                    var trimmed = new SurfaceAdaptor(s.Surface.Surface()!, first, last, 0, 1);
                    List<CurveAdaptorBase> curves = [c.Curve, new CurveOnSurface(p.OnSurface, s.Surface)];
                    if (degree > 1)
                    {
                        curves.Add(new CurveAdaptor(new OffsetCurve3D(c.Curve.Curve()!, 0.1, new Direction3D(0, 0, 1)), first, last));
                    }
                    foreach (CurveAdaptorBase a in curves)
                    {
                        Assert.Equal(Read(a.NbIntervals(Continuity.CN), t => a.Intervals(t, Continuity.CN)), KnotSpans.Of(a).AsSpan().ToArray());
                        compared++;
                    }
                    Assert.Equal(Read(p.OnSurface.NbIntervals(Continuity.CN), t => p.OnSurface.Intervals(t, Continuity.CN)), KnotSpans.Of(p.OnSurface).AsSpan().ToArray());
                    Assert.Equal(Read(trimmed.NbUIntervals(Continuity.CN), t => trimmed.UIntervals(t, Continuity.CN)),
                                 Read(trimmed.NbUIntervals(KnotSpans.EveryKnot), t => trimmed.UIntervals(t, KnotSpans.EveryKnot)));
                    Assert.Equal(1, trimmed.NbVIntervals(KnotSpans.EveryKnot));
                    // and so the measure's figure is the one it was
                    Assert.Equal(SameParameterSampledMeasure.Of(c.Curve, p.OnSurface, trimmed, first, last), SameParameterDeviation.Of(c.Curve, p.OnSurface, trimmed, first, last), 1e-10);
                }
            }
        }
        Assert.True(compared > 60);
    }

    [Fact]
    public void Every_adaptor_gives_the_knots_of_what_it_is_built_on_and_still_calls_it_CN()
    {
        const int Spans = 12, Degree = 7;
        double[] knots = Even(Spans);
        var plane = new SurfaceAdaptor(new PlaneSurface(Point3D.Origin, new Direction3D(0, 0, 1)));
        Case curve = Bump("curve", Degree, knots), on = Bump("pcurve", Degree, knots), surface = Bump("surface", Degree, knots);
        Curve3D c = curve.Curve.Curve()!;
        Surface s = surface.Surface.Surface()!;
        var offset = new OffsetCurve3D(c, 0.1, new Direction3D(0, 0, 1));
        var iso = new IsoCurve(new SurfaceAdaptor(s));
        iso.Load(IsoType.IsoV, 0.5, 0, 1);
        var offset2d = new OffsetCurveAdaptor2D(on.OnSurface, 0.1);
        CurveAdaptorBase[] curves =
        [
            curve.Curve, new CurveAdaptor(offset, 0, 1), iso, new CurveOnSurface(on.OnSurface, plane), new CurveOnSurface(Bump("curve", 1, Even(1)).OnSurface, surface.Surface),
            new CurveAdaptor(new TrimmedCurve3D(c, 0, 1)),
        ];
        for (int i = 0; i < curves.Length; i++)
        {
            Assert.Equal(1, curves[i].NbIntervals(Continuity.CN));
            double[] found = KnotSpans.Of(curves[i]).AsSpan().ToArray();
            Assert.True(found.Length == Spans + 1 && found.Zip(knots).All(k => Math.Abs(k.First - k.Second) < 1e-9), $"curve {i}: {string.Join(' ', found)}");
        }
        foreach (Curve2DAdaptorBase a in new Curve2DAdaptorBase[] { on.OnSurface, new CurveAdaptor2D(new OffsetCurve2D(on.OnSurface.Curve()!, 0.1), 0, 1), offset2d })
        {
            Assert.Equal(1, a.NbIntervals(Continuity.CN));
            Assert.Equal(Spans + 1, KnotSpans.Of(a).Length());
        }
        (Surface Surface, bool AlongU)[] surfaces =
        [
            (s, true), (new OffsetSurface(s, 0.1), true), (new ExtrusionSurface(c, new Direction3D(0, 1, 0)), true), (new ExtrusionSurface(offset, new Direction3D(0, 1, 0)), true),
            (new RevolutionSurface(c, new Axis3D(new Point3D(0, -5, 0), new Direction3D(1, 0, 0))), false),
        ];
        foreach ((Surface each, bool alongU) in surfaces)
        {
            var a = new SurfaceAdaptor(each);
            Assert.Equal(1, alongU ? a.NbUIntervals(Continuity.CN) : a.NbVIntervals(Continuity.CN));
            Assert.Equal(Spans, alongU ? a.NbUIntervals(KnotSpans.EveryKnot) : a.NbVIntervals(KnotSpans.EveryKnot));
            Assert.Equal(1, alongU ? a.NbVIntervals(KnotSpans.EveryKnot) : a.NbUIntervals(KnotSpans.EveryKnot));
        }
    }

    [Fact]
    public void A_flat_surface_with_one_pole_off_is_not_planar()
    {
        foreach (int degree in new[] { 3, 5, 8 })
        {
            Assert.False(new Kerf.Engine.Geometry.Library.IsPlanarSurface(Bump("surface", degree, Even(200)).Surface.Surface()!, 1e-4).IsPlanar);
            Assert.True(new Kerf.Engine.Geometry.Library.IsPlanarSurface(Bump("surface", degree, Even(200), height: 0).Surface.Surface()!, 1e-4).IsPlanar);
        }
    }

    // Poles at and beside the ends, weights over six orders of magnitude, coordinates a million away, spans down to a
    // millionth of the range, small bumps and large, on each of the three alone; and all three wavy at once
    [Theory]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(6)]
    [InlineData(9)]
    [InlineData(17)]
    [InlineData(25)]
    public void Nothing_is_passed_over_at_the_ends_far_off_or_under_extreme_weights(int degree)
    {
        void Near(Case c, string name, double slack)
        {
            double truth = Truth(c), measured = SameParameterDeviation.Of(c.Curve, c.OnSurface, c.Surface, c.First, c.Last);
            Assert.True(Math.Abs(measured - truth) <= slack + 1e-6 * truth, $"{name}: measured {measured:R}, there is {truth:R}");
        }
        double[] tiny = [0, .2, .4, .5, .5 + 1e-6, .5 + 2e-6, .5 + 3e-6, .7, .7001, .9, .999999, 1];
        foreach (string what in new[] { "curve", "pcurve", "surface" })
        {
            foreach (double place in new[] { 0, 0.006, 0.02, 0.98, 0.994, 0.9999 })
            {
                foreach (double height in new[] { 1e-6, 1e-4, 1.0 })
                {
                    Near(Bump(what, degree, Even(200), place: place, height: height), $"{what} at {place}, {height} high", 1e-12);
                }
            }
            for (int hit = 0; hit < 10; hit++)
            {
                Near(Bump(what, degree, tiny, place: hit / 10.0), $"{what}, tiny spans, {hit}", 1e-11);
            }
        }
        for (int seed = 0; seed < 12; seed++)
        {
            var random = new Random(100 * degree + seed);
            double[] knots = seed % 3 == 0 ? Uneven(80, seed) : Even(80), x = Means(knots, degree);
            int[] m = Clamped(knots, degree);
            double at = seed % 4 == 1 ? 1e6 : 0, height = Math.Pow(10, -4 * random.NextDouble());
            double[] w = [.. x.Select(_ => seed % 2 == 0 ? 1.0 : Math.Pow(10, 6 * random.NextDouble() - 3))];
            var poles = new NCollection_Array2<Point3D>(1, x.Length, 1, 2);
            var weights = new NCollection_Array2<double>(1, x.Length, 1, 2);
            for (int i = 1; i <= x.Length; i++)
            {
                for (int j = 1; j <= 2; j++)
                {
                    poles[i, j] = new Point3D(at + x[i - 1], j - 1, height * random.NextDouble());
                    weights[i, j] = w[i - 1];
                }
            }
            var surface = new BSplineSurface(poles, weights, A(knots), A(0.0, 1.0), A(m), A(2, 2), degree, 1);
            var curve = new BSplineCurve3D(A([.. x.Select(v => new Point3D(at + v, 0.5, height * random.NextDouble()))]), A(w), A(knots), A(m), degree);
            // x of the curve on the surface is the parameter itself, so that it crosses the surface's lines at the knots
            var on = new BSplineCurve2D(A([.. x.Select(v => new Point2D(v, 0.5 + 0.4 * random.NextDouble()))]), A(knots), A(m), degree);
            Near(new Case(new CurveAdaptor(curve, 0, 1), new CurveAdaptor2D(on, 0, 1), new SurfaceAdaptor(surface), 0, 1, knots), $"wavy {seed}", at > 0 ? 1e-8 : 1e-10);
        }
    }

    // Decision 83404: the short ways to an answer agree with the surface's own largest height, on nets of many spans both
    // ways, tilted and far off, rational or not; and what neither way settles is still answered by the grid of every span
    [Theory]
    [InlineData(5)]
    [InlineData(8)]
    public void A_net_is_planar_where_its_bump_is_within_the_tolerance_and_not_where_it_is_over(int degree)
    {
        const double Tolerance = 1e-4;
        double[] knots = Even(60), x = Means(knots, degree);
        int[] m = Clamped(knots, degree);
        var place = Transform3D.Translation(new Vector3D(300, -200, 100)) * Transform3D.Rotation(new Axis3D(Point3D.Origin, new Direction3D(1, 2, 0.5)), 0.7);
        BSplineSurface Net(int hitU, int hitV, double height, bool rational)
        {
            var random = new Random(3);
            var poles = new NCollection_Array2<Point3D>(1, x.Length, 1, x.Length);
            var weights = new NCollection_Array2<double>(1, x.Length, 1, x.Length);
            for (int i = 1; i <= x.Length; i++)
            {
                for (int j = 1; j <= x.Length; j++)
                {
                    poles[i, j] = new Point3D(20 * x[i - 1], 30 * x[j - 1], i == hitU && j == hitV ? height : 0).Transformed(place);
                    weights[i, j] = rational ? Math.Pow(10, 2 * random.NextDouble() - 1) : 1;
                }
            }
            return new BSplineSurface(poles, weights, A(knots), A(knots), A(m), A(m), degree, degree);
        }
        bool Planar(Surface s) => new Kerf.Engine.Geometry.Library.IsPlanarSurface(s, Tolerance).IsPlanar;
        foreach (bool rational in new[] { false, true })
        {
            Assert.True(Planar(Net(1, 1, 0, rational)));
            foreach ((int u, int v) in new[] { (1, 1), (2, 40), (33, 34), (x.Length, 7), (x.Length - 1, x.Length - 1) })
            {
                Assert.True(Planar(Net(u, v, 0.9 * Tolerance, rational)), $"{u} {v}: within");
                Assert.False(Planar(Net(u, v, 1, rational)), $"{u} {v}: a bump of 1");
            }
        }
        // The bump is outside the part asked about: its poles say nothing, and the samples find it flat
        Assert.True(Planar(new TrimmedSurface(Net(33, 34, 1, false), 0, 0.3, 0, 1)));
        Assert.False(Planar(new TrimmedSurface(Net(33, 34, 1, false), 0.3, 1, 0, 1)));
        // The plane given is the plane there is
        Plane3D plane = new Kerf.Engine.Geometry.Library.IsPlanarSurface(Net(1, 1, 0, false), Tolerance).Plan();
        Assert.True(plane.DistanceTo(Point3D.Origin.Transformed(place)) < 1e-9 && plane.DistanceTo(new Point3D(20, 30, 0).Transformed(place)) < 1e-9);
    }

    // With decision 83101's work: a smooth periodic spline over any range of its parameter gives every knot there, as one of
    // degree 4 does, and a bump there is found
    [Theory]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(8)]
    public void A_periodic_spline_gives_its_knots_over_any_range(int degree)
    {
        const int Spans = 40;
        double[] knots = Even(Spans);
        int[] ones = [.. knots.Select(_ => 1)];
        Point2D Pole(int i) => new(10 * Math.Cos(2 * Math.PI * i / Spans), 10 * Math.Sin(2 * Math.PI * i / Spans));
        var curve = new BSplineCurve3D(A([.. Enumerable.Range(0, Spans).Select(i => new Point3D(Pole(i).X, Pole(i).Y, i == 27 ? 0.01 : 0))]), A(knots), A(ones), degree, true);
        var on = new BSplineCurve2D(A([.. Enumerable.Range(0, Spans).Select(Pole)]), A(knots), A(ones), degree, true);
        var plane = new SurfaceAdaptor(new PlaneSurface(Point3D.Origin, new Direction3D(0, 0, 1)));
        foreach ((double first, double last) in new[] { (0.0, 1.0), (0.37, 1.37), (0.9, 1.2), (-2.31, -1.31), (5.0, 6.0), (-3.0, -2.5), (1.5, 2.501) })
        {
            double[] there = [first, .. Enumerable.Range(-4 * Spans, 12 * Spans).Select(i => (double)i / Spans).Where(k => k > first + 1e-9 && k < last - 1e-9), last];
            var a = new CurveAdaptor(curve, first, last);
            var b = new CurveAdaptor2D(on, first, last);
            foreach (double[] found in new[] { KnotSpans.Of(a).AsSpan().ToArray(), KnotSpans.Of(b).AsSpan().ToArray() })
            {
                Assert.True(found.Length == there.Length && found.Zip(there).All(k => Math.Abs(k.First - k.Second) < 1e-9), $"[{first}, {last}]: {string.Join(' ', found)}");
            }
            var c = new Case(a, b, plane, first, last, there);
            double truth = Truth(c), measured = SameParameterDeviation.Of(a, b, plane, first, last);
            Assert.True(Math.Abs(measured - truth) < 1e-9, $"[{first}, {last}]: measured {measured:R}, there is {truth:R}");
        }
    }
}
