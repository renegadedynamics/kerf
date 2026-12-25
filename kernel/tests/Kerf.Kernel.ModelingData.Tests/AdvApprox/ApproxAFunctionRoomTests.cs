// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation.Advanced;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// An approximation given room past its segments (decision 83001; GitHub issue 181): OCCT's cuts from the start of the range
/// on, and leaves what remains one piece when the segments run out, so a finer tolerance gave a worse curve.
/// </summary>
public class ApproxAFunctionRoomTests
{
    private const double Last = 10;

    private sealed class Evaluator(Func<double, int, double[]> f) : EvaluatorFunction
    {
        public int Calls;

        public override void Evaluate(int dimension, ReadOnlySpan<double> startEnd, double parameter, int derivativeRequest,
                                      Span<double> result, out int errorCode)
        {
            Calls++;
            f(parameter, derivativeRequest).CopyTo(result);
            errorCode = 0;
        }
    }

    // A wave of 60 radians a unit round a wave of 1, and its derivatives
    private static double[] Wave(double t, int order)
    {
        double Sine(double rate, double phase) => Math.Pow(rate, order) * Math.Sin(rate * t + phase + order * Math.PI / 2);
        return [Sine(1, 0) + 0.1 * Sine(60, 0), Sine(1, 1), 0.1 * Sine(60, 2)];
    }

    private static ApproxAFunction Fit(Evaluator f, double tolerance, int segments, int room)
    {
        NCollection_HArray1<double> within = new(1, 1);
        within[1] = tolerance;
        return new ApproxAFunction(0, 0, 1, null, null, within, 0, Last, Continuity.C2, 8, segments, f, new DichoCutting(), room);
    }

    private static Point3D[] PolesOf(ApproxAFunction fit)
    {
        NCollection_Array1<Point3D> poles = new(1, fit.NbPoles());
        fit.Poles(1, poles);
        return [.. poles];
    }

    // The largest distance of the fit from the function itself, at points of neither's choosing
    private static double Off(ApproxAFunction fit, Func<double, int, double[]> f)
    {
        NCollection_Array1<Point3D> poles = new(1, fit.NbPoles());
        fit.Poles(1, poles);
        BSplineCurve3D curve = new(poles, fit.Knots()!.Array1(), fit.Multiplicities()!.Array1(), fit.Degree());
        double off = 0;
        for (int i = 0; i <= 20011; i++)
        {
            double t = Last * i / 20011;
            double[] at = f(t, 0);
            off = Math.Max(off, curve.Evaluate(t).DistanceTo(new Point3D(at[0], at[1], at[2])));
        }
        return off;
    }

    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-4)]
    [InlineData(1e-6)]
    [InlineData(1e-8)]
    public void A_fit_that_runs_out_of_segments_meets_its_tolerance_in_the_room_it_has(double tolerance)
    {
        var fit = Fit(new Evaluator(Wave), tolerance, 20, 2000);
        Assert.True(fit.MaxError(3, 1) <= tolerance, $"states {fit.MaxError(3, 1):G3}");
        double off = Off(fit, Wave);
        Assert.True(off <= tolerance, $"{off:G3} off");
    }

    [Fact]
    public void Where_even_the_room_runs_out_a_finer_tolerance_is_never_worse()
    {
        double before = double.PositiveInfinity;
        foreach (double tolerance in new[] { 1e-1, 1e-2, 1e-3, 1e-4, 1e-6, 1e-8, 1e-10 })
        {
            var fit = Fit(new Evaluator(Wave), tolerance, 20, 150);
            Assert.True(fit.KnotCount - 1 <= 150);
            double stated = fit.MaxError(3, 1), off = Off(fit, Wave);
            Assert.True(off <= stated * (1 + 1e-6), $"{tolerance}: {off:G3} off, stating {stated:G3}");
            Assert.True(stated <= Math.Max(before, tolerance), $"{tolerance}: states {stated:G3} after {before:G3}");
            before = stated;
        }
        // The room for 150 pieces is enough for this
        Assert.True(before < 1e-4, $"{before:G3}");
    }

    [Fact]
    public void A_tolerance_below_the_functions_own_noise_stops_cutting_and_keeps_the_best_it_reached()
    {
        // A smooth function with a noise of 1e-7 no number of pieces follows
        static double[] Noisy(double t, int order) =>
            [Wave(t, order)[0] + (order == 0 ? 1e-7 * Math.Sin(1e9 * t) : 0), Wave(t, order)[1], Wave(t, order)[2]];
        var f = new Evaluator(Noisy);
        var fit = Fit(f, 1e-12, 100, 100_000);
        Assert.True(Off(fit, Noisy) < 1e-6);
        // Room for 100,000 pieces, and no more than some thousands tried
        Assert.True(f.Calls < 200_000, $"{f.Calls} calls");
    }

    [Fact]
    public void A_fit_within_its_segments_is_the_same_with_room_and_without()
    {
        ApproxAFunction with = Fit(new Evaluator(Wave), 1e-3, 1000, 16_000), without = Fit(new Evaluator(Wave), 1e-3, 1000, 0);
        Assert.Equal(without.Knots()!.Array1().ToArray(), with.Knots()!.Array1().ToArray());
        Assert.Equal(without.Multiplicities()!.Array1().ToArray(), with.Multiplicities()!.Array1().ToArray());
        Assert.Equal(PolesOf(without), PolesOf(with));
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void A_function_that_jumps_is_fitted_as_it_is_without_room(int jumps)
    {
        // No number of pieces follows a jump of 1; four share the cuts, and the cutting stops before one is as short as can be
        double[] Jumping(double t, int order) =>
            [Wave(t, order)[0] + (order == 0 ? Math.Floor(Math.Clamp((t - 1.3) / 1.45 + 1, 0, jumps)) : 0), Wave(t, order)[1], Wave(t, order)[2]];
        ApproxAFunction with = Fit(new Evaluator(Jumping), 1e-4, 20, 2000), without = Fit(new Evaluator(Jumping), 1e-4, 20, 0);
        Assert.True(without.MaxError(3, 1) > 1e-4);
        Assert.Equal(without.MaxError(3, 1), with.MaxError(3, 1));
        Assert.Equal(without.Knots()!.Array1().ToArray(), with.Knots()!.Array1().ToArray());
        Assert.Equal(PolesOf(without), PolesOf(with));
    }

    [Fact]
    public void A_fit_made_again_with_room_is_the_one_more_segments_would_have_made()
    {
        // The same places are cut, whichever piece is cut first
        ApproxAFunction again = Fit(new Evaluator(Wave), 1e-6, 20, 5000), outright = Fit(new Evaluator(Wave), 1e-6, 5000, 0);
        Assert.Equal(outright.Knots()!.Array1().ToArray(), again.Knots()!.Array1().ToArray());
        Assert.Equal(PolesOf(outright), PolesOf(again));
    }
}
