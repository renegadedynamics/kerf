// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Figure and FigureBasis: a stated figure and how it was obtained (decision 97601).

namespace Kerf.Kernel.Foundation.Tests.Results;

public class FigureTests
{
    [Fact]
    public void A_default_figure_states_nothing_and_bounds_nothing()
    {
        // Never an exact 0 by omission: the basis has no member at 0
        var none = default(Figure);
        Assert.False(none.IsStated);
        Assert.False(none.IsBound);
        Assert.False(Enum.IsDefined(none.Basis));
        Assert.Equal("(no figure)", none.ToString());
        Assert.False(Enum.IsDefined(default(AssuranceClass)));
    }

    [Theory]
    [InlineData(FigureBasis.Exact, true)]
    [InlineData(FigureBasis.Proved, true)]
    [InlineData(FigureBasis.Measured, false)]
    [InlineData(FigureBasis.AtLeast, false)]
    [InlineData(FigureBasis.Estimate, false)]
    public void Only_exact_and_proved_figures_bound_the_truth(FigureBasis basis, bool bound)
    {
        var figure = new Figure(1e-6, basis);
        Assert.True(figure.IsStated);
        Assert.Equal(bound, figure.IsBound);
    }

    [Fact]
    public void The_larger_of_two_figures_keeps_the_less_sure_basis()
    {
        var measured = new Figure(2e-6, FigureBasis.Measured);
        var proved = new Figure(5e-6, FigureBasis.Proved);
        // The larger value, whichever basis it came with, and the weaker basis, whichever value it came with
        Assert.Equal(new Figure(5e-6, FigureBasis.Measured), measured.Max(proved));
        Assert.Equal(new Figure(5e-6, FigureBasis.Measured), proved.Max(measured));
        Assert.Equal(new Figure(3, FigureBasis.Estimate), new Figure(3, FigureBasis.Exact).Max(new Figure(0, FigureBasis.Estimate)));
        // A figure that states nothing is left out, so a running largest can start from default
        Assert.Equal(measured, default(Figure).Max(measured));
        Assert.Equal(measured, measured.Max(default));
        Assert.False(default(Figure).Max(default).IsStated);
    }

    [Fact]
    public void The_bases_run_from_the_surest_to_the_least_sure()
    {
        // Max takes the numerically larger basis as the weaker: the order is the contract
        Assert.True(FigureBasis.Exact < FigureBasis.Proved && FigureBasis.Proved < FigureBasis.Measured
                    && FigureBasis.Measured < FigureBasis.AtLeast && FigureBasis.AtLeast < FigureBasis.Estimate);
        Assert.True(AssuranceClass.Exact < AssuranceClass.Proved && AssuranceClass.Proved < AssuranceClass.Measured
                    && AssuranceClass.Measured < AssuranceClass.Unverified);
    }

    [Fact]
    public void A_figure_reads_with_its_basis()
    {
        Assert.Equal("1.2E-06 (Measured)", new Figure(1.2e-6, FigureBasis.Measured).ToString());
        Assert.Equal("0 (Exact)", new Figure(0, FigureBasis.Exact).ToString());
        Assert.Equal("Infinity (AtLeast)", new Figure(double.PositiveInfinity, FigureBasis.AtLeast).ToString());
    }
}
