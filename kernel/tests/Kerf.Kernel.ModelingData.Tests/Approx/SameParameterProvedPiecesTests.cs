// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 99803: a narrow piece of an edge whose largest distance is proved (bounded from a few of its points, or found
/// on its polynomial) isn't sampled by its width. The measure must still find everything the measure that sampled every
/// piece found (<see cref="SameParameterSampledMeasure"/>, kept for that), must not state more than is there, and must
/// cost what the decision says: the cost is held here in evaluations, which are the same on every machine.
/// </summary>
public class SameParameterProvedPiecesTests(ITestOutputHelper output)
{
    private static NCollection_Array1<T> A<T>(params T[] values) => NCollection_Array1<T>.From(values);

    // A spline surface of the degree and knot multiplicity given, lines by lines spans. Open: 100 by 100 with heights of
    // lift. Periodic in u: a tube of radius 10 and length 50. Weights other than 1 where rational
    private static BSplineSurface Patch(int linesU, int linesV, int degree, int multiplicity, double lift, bool periodic = false, bool rational = false)
    {
        double[] Knots(int n) => [.. Enumerable.Range(0, n + 1).Select(i => (double)i / n)];
        int[] Multiplicities(int n, bool round) => [.. Enumerable.Range(0, n + 1).Select(i => !round && (i == 0 || i == n) ? degree + 1 : multiplicity)];
        int[] mu = Multiplicities(linesU, periodic), mv = Multiplicities(linesV, false);
        int countU = periodic ? linesU * multiplicity : mu.Sum() - degree - 1, countV = mv.Sum() - degree - 1;
        var poles = new NCollection_Array2<Point3D>(1, countU, 1, countV);
        var weights = new NCollection_Array2<double>(1, countU, 1, countV);
        for (int i = 1; i <= countU; i++)
        {
            for (int j = 1; j <= countV; j++)
            {
                double x = (i - 1.0) / (periodic ? countU : countU - 1), y = (j - 1.0) / (countV - 1);
                poles[i, j] = periodic
                    ? new Point3D(10 * Math.Cos(2 * Math.PI * x), 10 * Math.Sin(2 * Math.PI * x), 50 * y)
                    : new Point3D(100 * x, 100 * y, lift * Math.Sin(7 * x) * Math.Cos(5 * y));
                weights[i, j] = rational ? 1.0 + 0.3 * Math.Sin(3.0 * i + 5.0 * j) : 1.0;
            }
        }
        return rational
            ? new BSplineSurface(poles, weights, A(Knots(linesU)), A(Knots(linesV)), A(mu), A(mv), degree, degree, periodic, false)
            : new BSplineSurface(poles, A(Knots(linesU)), A(Knots(linesV)), A(mu), A(mv), degree, degree, periodic, false);
    }

    // A curve on the surface of the degree and spans given over [0, 1]: across the surface (turns of u, 0.05 to 0.95 of v)
    // with a wobble
    private static BSplineCurve2D Path(double turns, int spans, int degree, double wobble)
    {
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => (double)i / spans)];
        int[] multiplicities = [.. knots.Select((_, i) => i == 0 || i == spans ? degree + 1 : 1)];
        Point2D Pole(int i)
        {
            double t = i == 0 ? 0 : Enumerable.Range(1, degree).Sum(j => Math.Clamp(i + j - degree, 0, spans)) / (double)(degree * spans);
            return new Point2D(0.03 + turns * t, 0.05 + 0.9 * t + wobble * Math.Sin(9 * t));
        }
        return new BSplineCurve2D(A([.. Enumerable.Range(0, spans + degree).Select(Pole)]), A(knots), A(multiplicities), degree);
    }

    // A cubic 3D curve of the spans given whose poles lie on the surface along the curve on it (so the curve itself runs
    // beside the surface), each pole moved by up to jitter
    private static CurveAdaptor Lift(Surface surface, BSplineCurve2D onSurface, int spans, double jitter = 0, int seed = 0)
    {
        var adaptor = new SurfaceAdaptor(surface);
        var random = new Random(seed);
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => (double)i / spans)];
        int[] multiplicities = [.. knots.Select((_, i) => i == 0 || i == spans ? 4 : 1)];
        Point3D Pole(int i)
        {
            Point2D uv = onSurface.Value(Enumerable.Range(1, 3).Sum(j => Math.Clamp(i + j - 3, 0, spans)) / (3.0 * spans));
            Point3D on = adaptor.Value(uv.X, uv.Y);
            return new Point3D(on.X + jitter * (2 * random.NextDouble() - 1), on.Y + jitter * (2 * random.NextDouble() - 1), on.Z + jitter * (2 * random.NextDouble() - 1));
        }
        return new CurveAdaptor(new BSplineCurve3D(A([.. Enumerable.Range(0, spans + 3).Select(Pole)]), A(knots), A(multiplicities), 3), 0, 1);
    }

    // A curve of degree 11 on the surface that runs along the knot line v = 0.5, on it and a rounding step under it by turns
    private static BSplineCurve2D Flick()
        => new(A([.. Enumerable.Range(0, 12).Select(i => new Point2D(i / 11.0, i % 2 == 0 ? 0.5 : Math.BitDecrement(0.5)))]), A(0.0, 1.0), A(12, 12), 11);

    private static (CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface) Of(CurveAdaptor curve, Curve2D onSurface, Surface surface)
        => (curve, new CurveAdaptor2D(onSurface, 0, 1), new SurfaceAdaptor(surface));

    // The review's cost shapes (review 3 of lane HMV), by class
    private static (CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface) Shape(string kind, int a, int b, int c, int d)
    {
        switch (kind)
        {
            case "patch":
            {
                // a lines each way, multiplicity b, the curve on the surface of c spans and degree d
                BSplineSurface surface = Patch(a, a, 3, b, 10);
                BSplineCurve2D onSurface = Path(0.9, c, d, 0.03);
                return Of(Lift(surface, onSurface, 40), onSurface, surface);
            }
            case "helix":
            {
                // a turns round a tube of b lines, the 3D curve of c spans a turn
                BSplineSurface surface = Patch(b, 4, 3, 1, 0, periodic: true);
                BSplineCurve2D onSurface = Path(a, 1, 1, 0);
                return Of(Lift(surface, onSurface, c * a), onSurface, surface);
            }
            case "flick":
            {
                // a lines across
                BSplineSurface surface = Patch(a, 4, 3, 1, 10);
                BSplineCurve2D onSurface = Flick();
                return Of(Lift(surface, onSurface, 40), onSurface, surface);
            }
            default:
                throw new ArgumentException(kind);
        }
    }

    // The cost of the supplement beside the base pass's, in evaluations, each weighed by about what it takes: a distance
    // (a point of each curve and of the surface) counts 1, a point of the curve on the surface alone a third, a point
    // read from a span's poles two thirds, a step of arithmetic on a piece's polynomial a seventieth
    private static double Cost(SameParameterDeviation.WorkDone work)
        => (work.Distances + work.Locations / 3.0 + 2.0 * work.Locals / 3.0 + work.Arithmetic / 70.0) / (work.BaseDistances + work.BaseLocations / 3.0);

    // The cost can't creep back: each class of the review's shapes, the supplement's evaluations against the base pass's.
    // Review 3 measured the supplement at 0.4 to 2.1 times the base pass on the patches, 0.4 to 4.5 times on the helixes
    // and up to 10.6 times on the curve along a knot line (1.4 to 3.1, 1.4 to 5.5 and 11.6 times in all); the limits
    // here are what it costs now with a fifth to spare (the weighed count of Cost, not time: 0.06 to 0.16 of the base pass
    // on the patches and the curve along a line, 0.08 to 0.78 on the helixes, the dearest the coarse curve of 200 turns
    // over a tube of 40 lines). Since review 4 the curve along a line costs 0.49 and 0.84 of the base pass at 100 and
    // 1,000 lines: where it is off the line for a few rounding steps of its parameter the piece is one too narrow to
    // prove, and such a piece ends a row (finding 2)
    [Theory]
    [InlineData("patch", 10, 1, 1, 1, 0.18)]
    [InlineData("patch", 10, 3, 20, 7, 0.17)]
    [InlineData("patch", 50, 1, 1, 3, 0.16)]
    [InlineData("patch", 50, 3, 20, 7, 0.19)]
    [InlineData("patch", 200, 1, 1, 1, 0.13)]
    [InlineData("patch", 200, 1, 20, 3, 0.13)]
    [InlineData("patch", 200, 1, 20, 7, 0.14)]
    [InlineData("patch", 200, 3, 200, 3, 0.20)]
    [InlineData("helix", 1, 8, 8, 0, 0.29)]
    [InlineData("helix", 1, 40, 160, 0, 0.10)]
    [InlineData("helix", 10, 8, 8, 0, 0.33)]
    [InlineData("helix", 10, 40, 8, 0, 0.75)]
    [InlineData("helix", 10, 40, 160, 0, 0.16)]
    [InlineData("helix", 200, 8, 8, 0, 0.38)]
    [InlineData("helix", 200, 40, 8, 0, 0.94)]
    [InlineData("helix", 200, 40, 160, 0, 0.18)]
    [InlineData("flick", 5, 0, 0, 0, 0.08)]
    [InlineData("flick", 100, 0, 0, 0, 0.59)]
    [InlineData("flick", 1000, 0, 0, 0, 1.0)]
    public void The_supplement_costs_a_fraction_of_the_base_pass(string kind, int a, int b, int c, int d, double limit)
    {
        var of = Shape(kind, a, b, c, d);
        double sampled = SameParameterSampledMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        SameParameterDeviation.WorkDone work = SameParameterDeviation.LastWork;
        output.WriteLine($"{kind} {a} {b} {c} {d}: {measured:R} (sampled {sampled:R}); base {work.BaseDistances} + {work.BaseLocations}, supplement {work.Distances} + "
                         + $"{work.Locations} + {work.Locals} from poles, {work.Proved} of {work.Pieces} pieces proved: {Cost(work):F3} of the base pass");
        Assert.True(measured >= sampled, $"measured {measured:R} under the sampled {sampled:R}");
        Assert.True(work.Proved > 0, "no piece was proved: the shape no longer reaches the decision");
        Assert.True(Cost(work) <= limit, $"the supplement costs {Cost(work):F3} of the base pass, over {limit}");
    }

    // A random shape of the kinds the pieces are proved on. Kind 0: a patch, its lines 5 to 60, degree 2 to 4, smooth or
    // C0, under a curve of 1 to 12 spans and degree 1 to 5 with a wobble. Kind 1: a tube under a curve of 0.5 to 12 turns
    // of degree 1 to 3. Kind 2: a curve along a knot line. The 3D curve beside each, its poles off the surface by a jitter
    private static (CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface) Random(int kind, int seed, bool rational = false)
    {
        var random = new Random(seed * 7919 + kind);
        int degree = random.Next(2, 5);
        int multiplicity = random.Next(3) == 0 ? degree : 1;
        double jitter = random.Next(3) == 0 ? 0 : Math.Pow(10, -4 * random.NextDouble());
        switch (kind)
        {
            case 0:
            {
                BSplineSurface surface = Patch(random.Next(5, 61), random.Next(5, 61), degree, multiplicity, 1 + 19 * random.NextDouble(), rational: rational);
                BSplineCurve2D onSurface = Path(0.3 + 0.6 * random.NextDouble(), random.Next(1, 13), random.Next(1, 6), 0.1 * random.NextDouble());
                return Of(Lift(surface, onSurface, random.Next(4, 41), jitter, seed), onSurface, surface);
            }
            case 1:
            {
                BSplineSurface surface = Patch(random.Next(5, 41), random.Next(2, 6), degree, multiplicity, 0, periodic: true, rational: rational);
                double turns = 0.5 + 11.5 * random.NextDouble();
                int onDegree = random.Next(1, 4);
                BSplineCurve2D onSurface = Path(turns, onDegree == 1 ? random.Next(1, 4) : random.Next(1, 7), onDegree, 0.05 * random.NextDouble());
                return Of(Lift(surface, onSurface, (int)Math.Ceiling(turns * random.Next(4, 41)), jitter, seed), onSurface, surface);
            }
            default:
            {
                BSplineSurface surface = Patch(random.Next(5, 201), 4, 3, 1, 10, rational: rational);
                BSplineCurve2D onSurface = Flick();
                return Of(Lift(surface, onSurface, random.Next(4, 41), jitter, seed), onSurface, surface);
            }
        }
    }

    // The construction itself: a piece that is proved has no point further than what the measure states, so the measure
    // reads at least what the samples of that piece and the refinements among them read; every other sample, and every
    // bracket that isn't wholly inside proved pieces, is the sampled measure's own, sample for sample. So the measure
    // isn't under the sampled one but for the rounding of the points and of their parameters, which a proved piece's
    // bound holds only the first of (review 4, finding 4: seen with parameters near 1e6 or ranges of 0.001, and once in
    // 39,882 edges with ordinary parameters, by 3.6e-15 of the figure). On these shapes it is never under it at all
    [Theory]
    [InlineData(0, 600)]
    [InlineData(1, 600)]
    [InlineData(2, 200)]
    public void The_measure_is_never_under_the_measure_that_sampled_every_piece(int kind, int count)
    {
        int under = 0, over = 0;
        long proved = 0, pieces = 0;
        string worst = "";
        for (int seed = 0; seed < count; seed++)
        {
            var of = Random(kind, seed);
            double sampled = SameParameterSampledMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
            double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
            proved += SameParameterDeviation.LastWork.Proved;
            pieces += SameParameterDeviation.LastWork.Pieces;
            if (!(measured >= sampled))
            {
                under++;
                worst = $"kind {kind} seed {seed}: {measured:R} under {sampled:R}";
            }
            over += measured > sampled ? 1 : 0;
        }
        output.WriteLine($"kind {kind}: {over} of {count} over the sampled measure, {proved} of {pieces} pieces proved");
        Assert.True(under == 0, $"{under} under the sampled measure, e.g. {worst}");
        Assert.True(proved > pieces / 4, $"only {proved} of {pieces} pieces proved: the shapes no longer reach the decision");
    }

    // The largest distance by 2,000 points on every span of the curves between its crossings of the surface's lines
    // (found here by 200,000 even points), every peak refined
    private static double Dense((CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface) of)
    {
        double D(double t)
        {
            Point2D uv = of.OnSurface.Value(t);
            return of.Curve.Value(t).DistanceTo(of.Surface.Value(uv.X, uv.Y));
        }
        const int n = 200_000;
        double top = 0;
        double[] d = new double[n + 1];
        for (int i = 0; i <= n; i++)
        {
            d[i] = D((double)i / n);
            top = Math.Max(top, d[i]);
        }
        for (int i = 0; i <= n; i++)
        {
            if (d[i] < 0.98 * top || (i > 0 && d[i - 1] > d[i]) || (i < n && d[i + 1] > d[i]))
            {
                continue;
            }
            double low = (double)Math.Max(i - 1, 0) / n, high = (double)Math.Min(i + 1, n) / n;
            for (int step = 0; step < 48; step++)
            {
                double left = high - 0.6180339887498949 * (high - low), right = low + 0.6180339887498949 * (high - low);
                double atLeft = D(left), atRight = D(right);
                top = Math.Max(top, Math.Max(atLeft, atRight));
                if (atLeft > atRight)
                {
                    high = right;
                }
                else
                {
                    low = left;
                }
            }
        }
        return top;
    }

    // Both sides of what a proved piece claims, against an independent dense measure: the figure isn't under the largest
    // distance there is (nothing is proved away that is there), and isn't over it but for the 1e-12 and the rounding a
    // piece's bound is stated with (what is stated is a distance of the curves, not a loose bound)
    [Theory]
    [InlineData(0, 40)]
    [InlineData(1, 40)]
    [InlineData(2, 10)]
    public void The_measure_is_the_largest_distance_there_is(int kind, int count)
    {
        for (int seed = 1000; seed < 1000 + count; seed++)
        {
            var of = Random(kind, seed);
            double dense = Dense(of);
            double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
            Assert.True(measured >= dense * (1 - 1e-9), $"kind {kind} seed {seed}: measured {measured:R} under the dense {dense:R}");
            Assert.True(measured <= dense * (1 + 1e-6) + 1e-9, $"kind {kind} seed {seed}: measured {measured:R} over the dense {dense:R}");
        }
    }

    // The other side of the proofs' conditions: on a rational surface the distance is no polynomial and its derivatives
    // aren't bounded by the control points as read here, so no piece is proved, and the measure is the sampled one bit
    // for bit. (The crossings of a straight curve on the surface are still found without evaluating every middle of the
    // bisection: were one of them placed elsewhere, the samples beside it and so the figure would differ)
    [Theory]
    [InlineData(0, 120)]
    [InlineData(1, 240)]
    [InlineData(2, 40)]
    public void On_a_rational_surface_no_piece_is_proved_and_the_measure_is_the_sampled_one(int kind, int count)
    {
        long pieces = 0;
        for (int seed = 0; seed < count; seed++)
        {
            var of = Random(kind, seed, rational: true);
            double sampled = SameParameterSampledMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
            double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
            Assert.Equal(0, SameParameterDeviation.LastWork.Proved);
            pieces += SameParameterDeviation.LastWork.Pieces;
            Assert.True(measured == sampled, $"kind {kind} seed {seed}: measured {measured:R}, sampled {sampled:R}");
        }
        Assert.True(pieces > 100, $"only {pieces} pieces: the shapes no longer reach the supplement");
    }

    // A straight curve on a surface that runs many turns past the seam: each crossing is placed by a few evaluated middles
    // of its bisection, not all fifty. Fewer than 12 points of the curve on the surface a crossing (the sampled measure
    // spent 40), on a rational tube, where the figure must be the sampled one's bit for bit
    [Theory]
    [InlineData(8, 10)]
    [InlineData(40, 10)]
    [InlineData(40, 200)]
    public void The_crossings_of_a_straight_curve_are_placed_without_every_middle(int lines, int turns)
    {
        BSplineSurface surface = Patch(lines, 4, 3, 1, 0, periodic: true, rational: true);
        BSplineCurve2D onSurface = Path(turns, 1, 1, 0);
        var of = Of(Lift(surface, onSurface, 8 * turns), onSurface, surface);
        double sampled = SameParameterSampledMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        SameParameterDeviation.WorkDone work = SameParameterDeviation.LastWork;
        output.WriteLine($"{lines} lines, {turns} turns: {work.Locations} points of the curve on the surface for {lines * turns} crossings");
        Assert.True(measured == sampled, $"measured {measured:R}, sampled {sampled:R}");
        Assert.True(work.Locations < 12L * lines * turns, $"{work.Locations} points for {lines * turns} crossings");
    }

    // Review 4 (finding 2): a piece narrower than a crossing's own pair was taken as proved with the piece before it, and
    // the pairs beside it left unsampled. A ring of degree 1 periodic in u with a tooth 0.01 high between two knots the
    // width given apart, under a straight curve the turns given past the seam: over a turn the tooth is narrower in the
    // edge's parameter than the pair, and the sampled measure found it at the pair. It is found still: such a piece is
    // never proved, and the pieces round it are (so the rows are there for it to have been lost in)
    [Theory]
    [InlineData(0.0, 300.0, 1e-12)]
    [InlineData(0.0, 3000.0, 1e-11)]
    [InlineData(1000.0, 3.0, 1e-11)]
    [InlineData(1000.0, 300.0, 1e-9)]
    [InlineData(1000.0, 3000.0, 1e-8)]
    [InlineData(1e6, 3.0, 1e-8)]
    public void A_tooth_of_the_surface_narrower_than_a_crossings_pair_is_found_as_it_was(double from, double turns, double width)
    {
        var of = Tooth(from, turns, width);
        double sampled = SameParameterSampledMeasure.Of(of.Curve, of.OnSurface, of.Surface, from, from + 1);
        double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, from, from + 1);
        output.WriteLine($"from {from}, {turns} turns, tooth {width}: sampled {sampled:R}, measured {measured:R}, {SameParameterDeviation.LastWork.Proved} of {SameParameterDeviation.LastWork.Pieces} pieces proved");
        Assert.True(sampled > 0.005, $"the sampled measure reads {sampled:R}: the tooth is no longer reached");
        Assert.True(measured >= sampled, $"measured {measured:R} under the sampled {sampled:R}");
        Assert.True(SameParameterDeviation.LastWork.Proved > 0);
    }

    // All 54 of the review's teeth (the sampled measure itself misses some: a tooth narrower than a rounding step of the
    // edge's parameter is met only by chance): on none is the measure under the sampled one
    [Fact]
    public void No_tooth_of_the_review_reads_under_the_sampled_measure()
    {
        int found = 0;
        foreach (double from in new[] { 0.0, 1000, 1e6 })
        {
            foreach (double turns in new[] { 3.0, 300, 3000 })
            {
                foreach (double width in new[] { 1e-12, 1e-11, 1e-10, 1e-9, 3e-9, 1e-8 })
                {
                    var of = Tooth(from, turns, width);
                    double sampled = SameParameterSampledMeasure.Of(of.Curve, of.OnSurface, of.Surface, from, from + 1);
                    double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, from, from + 1);
                    Assert.True(measured >= sampled, $"from {from}, {turns} turns, tooth {width}: measured {measured:R} under the sampled {sampled:R}");
                    found += sampled > 0.005 ? 1 : 0;
                }
            }
        }
        output.WriteLine($"{found} of 54 teeth found by the sampled measure");
        Assert.True(found >= 36, $"only {found} of 54 teeth are found by the sampled measure");
    }

    private static (CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface) Tooth(double from, double turns, double width)
    {
        const int lines = 10;
        const double at = 0.5043;
        double[] knots = [.. Enumerable.Range(0, lines + 1).Select(i => (double)i / lines), at, at + width, at + 2 * width];
        Array.Sort(knots);
        int count = knots.Length - 1, tooth = Array.IndexOf(knots, at + width);
        var poles = new NCollection_Array2<Point3D>(1, count, 1, 2);
        for (int i = 1; i <= count; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                poles[i, j] = new Point3D(0, j - 1, i - 1 == tooth ? 0.01 : 0);
            }
        }
        var surface = new SurfaceAdaptor(new BSplineSurface(poles, A(knots), A(0.0, 1.0), A([.. knots.Select(_ => 1)]), A(2, 2), 1, 1, true, false));
        var curve = new CurveAdaptor(new BSplineCurve3D(A(new Point3D(0, 0.5, 0), new Point3D(1e-6, 0.5, 0)), A(from, from + 1), A(2, 2), 1), from, from + 1);
        var onSurface = new CurveAdaptor2D(new BSplineCurve2D(A(new Point2D(1.1, 0.5), new Point2D(1.1 + turns, 0.5)), A(from, from + 1), A(2, 2), 1), from, from + 1);
        return (curve, onSurface, surface);
    }

    // A tilted flat patch of cubic splines far from the origin, lines by lines, the plane itself (its poles at the knots'
    // averages); a straight edge across it, the height given off it, and its line on the patch
    private static (CurveAdaptor Curve, CurveAdaptor2D OnSurface, SurfaceAdaptor Surface) Far(double far, int lines, double height)
    {
        double[] knots = [.. Enumerable.Range(0, lines + 1).Select(i => (double)i / lines)];
        int[] multiplicities = [.. knots.Select((_, i) => i == 0 || i == lines ? 4 : 1)];
        double At(int i) => Enumerable.Range(1, 3).Sum(j => Math.Clamp(i + j - 3, 0, lines)) / (3.0 * lines);
        var poles = new NCollection_Array2<Point3D>(1, lines + 3, 1, lines + 3);
        for (int i = 0; i < lines + 3; i++)
        {
            for (int j = 0; j < lines + 3; j++)
            {
                poles[i + 1, j + 1] = new Point3D(far + 100 * At(i), far + 100 * At(j), far + 30 * At(i) + 17 * At(j));
            }
        }
        var surface = new BSplineSurface(poles, A(knots), A(knots), A(multiplicities), A(multiplicities), 3, 3, false, false);
        Point2D a = new(0.03, 0.05), b = new(0.93, 0.87);
        Point3D Up(Point3D p) => new(p.X, p.Y, p.Z + height);
        var line = new BSplineCurve3D(A(Up(surface.Value(a.X, a.Y)), Up(surface.Value(b.X, b.Y))), A(0.0, 1.0), A(2, 2), 1);
        return Of(new CurveAdaptor(line, 0, 1), new BSplineCurve2D(A(a, b), A(0.0, 1.0), A(2, 2), 1), surface);
    }

    // Review 4 (finding 3): a piece that may hold the largest distance of all was stated by its bound after the first
    // four of an edge, and the bound stands over the distance by the rounding of the points, some 5e-14 of the
    // coordinates: nothing at the origin, 4.9e-7 at 1e7 for an edge lying on its face, and enough from 1e5 to carry an
    // edge 9.7e-8 off its face past 1e-7. Such a piece is now sampled, as it was, wherever its bound's excess isn't
    // negligible (1e-10): the figure is then the sampled measure's own
    [Theory]
    [InlineData(0.0, 10, 0.0)]
    [InlineData(1e4, 10, 0.0)]
    [InlineData(1e5, 40, 0.0)]
    [InlineData(1e6, 10, 0.0)]
    [InlineData(1e7, 10, 0.0)]
    [InlineData(1e7, 40, 0.0)]
    [InlineData(1e5, 10, 9.7e-8)]
    [InlineData(3e5, 40, 9e-8)]
    [InlineData(1e6, 10, 8e-8)]
    [InlineData(1e6, 40, 9e-8)]
    public void Far_from_the_origin_the_measure_is_not_over_the_sampled_one_by_the_rounding_of_the_points(double far, int lines, double height)
    {
        var of = Far(far, lines, height);
        double sampled = SameParameterSampledMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        output.WriteLine($"at {far}, {lines} lines, {height} off: sampled {sampled:R}, measured {measured:R}, {SameParameterDeviation.LastWork.Proved} of {SameParameterDeviation.LastWork.Pieces} pieces proved");
        Assert.True(SameParameterDeviation.LastWork.Pieces > 8, "the edge no longer has more pieces than are sampled anyway");
        Assert.True(measured >= sampled, $"measured {measured:R} under the sampled {sampled:R}");
        Assert.True(measured <= sampled + 1e-10, $"measured {measured:R} over the sampled {sampled:R}");
        // (and what is done with it: within 1e-7 where the sampled measure is)
        Assert.Equal(sampled <= 1e-7, measured <= 1e-7);
    }

    // A patch of degree 1 in u and 3 in v, 100 by 100 with heights of lift, whose lines in u are the knots given and in v
    // ten even ones, and which steps up by the step given across its span from the knot at cliff
    private static BSplineSurface Cliff(double[] knots, int cliff, double lift, double step)
    {
        double[] other = [.. Enumerable.Range(0, 11).Select(i => i / 10.0)];
        double[] flatV = [0, 0, 0, .. other, 1, 1, 1];
        int countU = knots.Length, countV = other.Length + 2;
        var poles = new NCollection_Array2<Point3D>(1, countU, 1, countV);
        for (int i = 0; i < countU; i++)
        {
            for (int j = 0; j < countV; j++)
            {
                double x = knots[i], y = (flatV[j + 1] + flatV[j + 2] + flatV[j + 3]) / 3;
                poles[i + 1, j + 1] = new Point3D(100 * x, 100 * y, lift * Math.Sin(7 * x) * Math.Cos(5 * y) + (i > cliff ? step : 0));
            }
        }
        return new BSplineSurface(poles, A(knots), A(other), A([.. knots.Select((_, i) => i == 0 || i == knots.Length - 1 ? 2 : 1)]),
                                  A([.. other.Select((_, i) => i == 0 || i == 10 ? 4 : 1)]), 1, 3, false, false);
    }

    // Review 4 (finding 5): the check of a piece's poles against a sample the base pass has does fail, and the piece is
    // then sampled as it was. Here a surface of degree 1 in u steps up 0.5 over a span 1e-8 to 1e-12 wide: at the piece's
    // end beside that span a rounding step of u is a different point by 5e-9 or more, so the poles' point isn't the
    // sample's. The piece isn't read, and the figure is the sampled measure's bit for bit
    [Theory]
    [InlineData(1e-8, 1)]
    [InlineData(1e-8, 3)]
    [InlineData(1e-10, 3)]
    [InlineData(1e-12, 1)]
    public void A_piece_whose_poles_do_not_give_its_sample_is_sampled_as_it_was(double width, int degree)
    {
        double[] knots = [.. Enumerable.Range(0, 11).Select(i => i / 10.0), 0.5043, 0.5043 + width];
        Array.Sort(knots);
        BSplineSurface surface = Cliff(knots, Array.IndexOf(knots, 0.5043), 10, 0.5);
        BSplineCurve2D onSurface = Path(0.9, degree == 1 ? 1 : 20, degree, degree == 1 ? 0 : 0.03);
        var of = Of(Lift(surface, onSurface, 40), onSurface, surface);
        double sampled = SameParameterSampledMeasure.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        double measured = SameParameterDeviation.Of(of.Curve, of.OnSurface, of.Surface, 0, 1);
        SameParameterDeviation.WorkDone work = SameParameterDeviation.LastWork;
        output.WriteLine($"step {width} wide, degree {degree}: {work.Refused} pieces' poles refused, {work.Proved} of {work.Pieces} proved, measured {measured:R}");
        Assert.True(work.Refused > 0, "no piece's poles were refused: the shape no longer reaches the check's failing side");
        Assert.True(work.Proved > work.Pieces / 2);
        Assert.True(measured == sampled, $"measured {measured:R}, sampled {sampled:R}");
    }

    // Review 4 (finding 6): each condition of a bounded piece's proof, on edges where the figure is wrong without it.
    // The edges are the review's own (SameParameterReviewCases); on each the figure is the sampled measure's bit for bit.
    // Without the check of the poles (0:621, 0:18613: the points read from the poles aren't the curves' own there) the
    // figure is 2.3e-7 and 4.8e-9 of itself over; with the curve on the surface let out of its cell (0:14605, 0:8973)
    // 7.2e-9 and 7.1e-13 over; without the rounding of the points in the bound (1:1589, 1:18340, 1:6580, edges 1e6 from
    // the origin whose distance is that rounding) 4.5%, 0.7% and 0.6% under. (The first and last of those three are also
    // over where a piece's bound is stated however far it stands over what is found)
    [Theory]
    [InlineData(0, 621)]
    [InlineData(0, 18613)]
    [InlineData(0, 14605)]
    [InlineData(0, 8973)]
    [InlineData(1, 1589)]
    [InlineData(1, 18340)]
    [InlineData(1, 6580)]
    public void Each_condition_of_a_bounded_piece_holds_the_figure(int mode, int seed)
    {
        SameParameterReviewCases.Case of = SameParameterReviewCases.Of(mode, seed)!;
        double sampled = SameParameterSampledMeasure.Of(of.C, of.P, of.S, of.F0, of.L0);
        double measured = SameParameterDeviation.Of(of.C, of.P, of.S, of.F0, of.L0);
        SameParameterDeviation.WorkDone work = SameParameterDeviation.LastWork;
        output.WriteLine($"{mode}:{seed} ({of.Say}): measured {measured:R}, {work.Proved} of {work.Pieces} proved, {work.Refused} refused");
        // (far from the origin the rounding is all the distance there is, and nothing is proved under it)
        Assert.True(mode == 1 ? work.Proved == 0 : work.Proved > 0, $"{work.Proved} pieces proved: the edge no longer reaches the decision");
        Assert.True(measured == sampled, $"measured {measured:R}, sampled {sampled:R}");
    }
}
