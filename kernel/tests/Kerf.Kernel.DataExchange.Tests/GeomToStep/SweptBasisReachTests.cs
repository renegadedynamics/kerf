// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Exchange.Step.Export;
using Kerf.Geometry;

namespace Kerf.Kernel.DataExchange.Tests.GeomToStep;

/// <summary>
/// A B-spline carried on past its knots for the STEP writer (decision 91151, Swarf's request 67): the same curve where it
/// was, in the same parameter, and past its ends the curve's own evaluation there (its end spans' polynomials).
/// </summary>
public sealed class SweptBasisReachTests
{
    private static BSplineCurve3D Clamped(bool rational)
    {
        Point3D[] poles = [new(20, 0, 0), new(35, 0, 10), new(28, 0, 25), new(30, 0, 40), new(40, 0, 60)];
        double[] weights = [1, 1.2, 0.9, 1.1, 1];
        double[] knots = [0, 0.4, 1];
        int[] mults = [4, 1, 4];
        var p = new NCollection_Array1<Point3D>(poles, 0, 1, poles.Length);
        var k = new NCollection_Array1<double>(knots, 0, 1, knots.Length);
        var m = new NCollection_Array1<int>(mults, 0, 1, mults.Length);
        return rational ? new BSplineCurve3D(p, new NCollection_Array1<double>(weights, 0, 1, weights.Length), k, m, 3) : new BSplineCurve3D(p, k, m, 3);
    }

    [Theory]
    [InlineData(false, -0.3, 1.25)]
    [InlineData(true, -0.1, 1.1)]
    [InlineData(false, 0, 1.5)]
    [InlineData(true, -0.2, 1)]
    public void A_spline_carried_on_past_its_knots_is_its_own_continuation(bool rational, double lo, double hi)
    {
        BSplineCurve3D curve = Clamped(rational);
        BSplineCurve3D continued = SweptBasisReach.Continued(curve, lo, hi)!;
        Assert.NotNull(continued);
        Assert.Equal(lo, continued.FirstParameter, 15);
        Assert.Equal(hi, continued.LastParameter, 15);
        // Its joining knots taken out: the same knots as the curve's, its ends moved, and as smooth as it
        Assert.Equal(curve.Knots.Count, continued.Knots.Count);
        Assert.Equal(curve.Continuity, continued.Continuity);
        for (int i = 0; i <= 40; i++)
        {
            double t = lo + (hi - lo) * i / 40;
            // Evaluating the curve itself past its knots gives its end span's polynomial: the continuation
            Assert.True(continued.Value(t).DistanceTo(curve.Value(t)) <= 1e-10, $"at {t}: {continued.Value(t)} against {curve.Value(t)}");
        }
    }

    [Fact]
    public void A_rational_spline_whose_weight_turns_negative_past_its_knots_is_not_carried_on()
    {
        // Its weight's polynomial, continued 0.75 of a span below its start, falls below zero: no B-spline holds that, and
        // the writer keeps the basis as it was (the reader then warns of the tolerances it grows, decision 91152)
        Assert.Null(SweptBasisReach.Continued(Clamped(true), -0.3, 1.25));
    }
}
