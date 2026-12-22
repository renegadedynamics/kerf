// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Lane KMU: the rule by which a sampled or optimized edge distance is stated (<see cref="SameParameterDeviation.Covering"/>):
/// the figure where the every-span measure finds no more, else the measure with the margin of decision 98103; a measure
/// that couldn't be made leaves the figure.
/// </summary>
public class SameParameterCoveringTests
{
    [Theory]
    [InlineData(1e-7, 1e-7)]
    [InlineData(1e-7, 0.5e-7)]
    [InlineData(0.079, 0.0)]
    public void A_figure_the_measure_does_not_pass_stands(double figure, double measured)
        => Assert.Equal(figure, SameParameterDeviation.Covering(figure, measured));

    [Theory]
    [InlineData(1.41598e-7, 1.41918e-7)]
    [InlineData(1e-7, 1.0076e-7)]
    [InlineData(0.079, 0.2316)]
    [InlineData(0, 1e-12)]
    public void A_measure_past_the_figure_is_stated_with_the_margin(double figure, double measured)
    {
        double stated = SameParameterDeviation.Covering(figure, measured);
        Assert.Equal(SameParameterDeviation.Margin * measured, stated);
        Assert.True(stated > measured);
    }

    [Theory]
    [InlineData(double.PositiveInfinity)]
    [InlineData(double.NaN)]
    [InlineData(2e100)]
    [InlineData(3e100)]
    public void A_measure_that_could_not_be_made_leaves_the_figure(double measured)
    {
        // Precision.Infinite (2e100) is how the measures say a point couldn't be evaluated or a curve is missing
        Assert.False(SameParameterDeviation.IsMeasured(measured));
        Assert.Equal(1e-7, SameParameterDeviation.Covering(1e-7, measured));
    }
}
