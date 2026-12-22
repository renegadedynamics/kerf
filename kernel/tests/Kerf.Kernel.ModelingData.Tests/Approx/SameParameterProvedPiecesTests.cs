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
    // here are what it costs now with a fifth to spare (the weighed count of Cost, not time: 0.06 to 0.15 of the base pass
    // on the patches and the curve along a line, 0.08 to 0.80 on the helixes, the dearest the coarse curve of 200 turns
    // over a tube of 40 lines)
    [Theory]
    [InlineData("patch", 10, 1, 1, 1, 0.18)]
    [InlineData("patch", 10, 3, 20, 7, 0.10)]
    [InlineData("patch", 50, 1, 1, 3, 0.13)]
    [InlineData("patch", 50, 3, 20, 7, 0.14)]
    [InlineData("patch", 200, 1, 1, 1, 0.12)]
    [InlineData("patch", 200, 1, 20, 3, 0.12)]
    [InlineData("patch", 200, 1, 20, 7, 0.13)]
    [InlineData("patch", 200, 3, 200, 3, 0.18)]
    [InlineData("helix", 1, 8, 8, 0, 0.15)]
    [InlineData("helix", 1, 40, 160, 0, 0.10)]
    [InlineData("helix", 10, 8, 8, 0, 0.32)]
    [InlineData("helix", 10, 40, 8, 0, 0.75)]
    [InlineData("helix", 10, 40, 160, 0, 0.15)]
    [InlineData("helix", 200, 8, 8, 0, 0.37)]
    [InlineData("helix", 200, 40, 8, 0, 0.97)]
    [InlineData("helix", 200, 40, 160, 0, 0.18)]
    [InlineData("flick", 5, 0, 0, 0, 0.08)]
    [InlineData("flick", 100, 0, 0, 0, 0.17)]
    [InlineData("flick", 1000, 0, 0, 0, 0.14)]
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
    // bracket that isn't wholly inside proved pieces, is the sampled measure's own, sample for sample. So the measure is
    // never under the sampled one, by any amount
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
}
