using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Errors;

using Kerf.Modeling;

/// <summary>
/// Where the kernel can't confirm an area, volume or centre to its precision (decision 2460), the layer says so as it says any
/// failure: a property throws a <see cref="ModelingException"/> with <c>measurement.accuracy-unconfirmed</c>, naming the face and why,
/// and an operation whose check needs the measure fails with it. Every confirmation is made to fail on the test's thread.
/// </summary>
public class UnconfirmedMeasureTests
{
    private static void Unconfirmable(Action action)
    {
        MeasureOperations.s_confirmNothing = true;
        try
        {
            action();
        }
        finally
        {
            MeasureOperations.s_confirmNothing = false;
        }
    }

    [Fact]
    public void A_property_that_cant_be_confirmed_throws_with_the_code()
    {
        // Measured on another box: a volume confirmed is kept with its shape (kernel decisions 7701 and 55101), so this one's,
        // centred and so moved, would be read back confirmed rather than integrated again under the switch, which fails only
        // integrations. A shape whose volume can't be confirmed has none kept, so it throws each time, moved or not
        Assert.Equal(1000, new Box(10, 10, 10).Volume, 1e-9);
        var box = new Box(10, 10, 10);
        Part moved = Placement.Translation(40, -7, 3) * box;
        foreach (Action read in new Action[] { () => _ = box.Volume, () => _ = moved.Volume, () => _ = box.Volume, () => _ = box.Area,
                                               () => _ = box.Center(CenterOf.Mass), () => _ = box.StaticMoments,
                                               () => _ = box.MatrixOfInertia, () => _ = box.PrincipalProperties })
        {
            ModelingException e = null!;
            Unconfirmable(() => e = Assert.Throws<ModelingException>(read));
            Assert.Equal(MeasurementDiagnostics.AccuracyUnconfirmed, e.Error.Code);
            Assert.Contains("couldn't be confirmed to", e.Message, StringComparison.Ordinal);
        }
    }

    [Fact]
    public void A_measure_that_cant_be_confirmed_is_a_failed_result()
    {
        // Measure is the result the properties are shorthands of (row 2 of the API review)
        var box = new Box(10, 10, 10);
        var measured = box.Measure();
        Assert.True(measured.IsSuccess);
        Assert.Equal(1000, measured.Value.Mass, 1e-9);
        Assert.Equal(100, new Rectangle(10, 10).Measure().Value.Mass, 1e-9);
        Assert.Equal(40, new Rectangle(10, 10).Measure(Dimension.Length).Value.Mass, 1e-9);
        Result<MassProperties> failed = default;
        Unconfirmable(() => failed = box.Measure());
        Assert.True(failed.IsFailure);
        Assert.Equal(MeasurementDiagnostics.AccuracyUnconfirmed, failed.Error!.Code);
        // Nothing to measure is misuse
        Assert.Throws<InvalidOperationException>(() => new Part().Measure());
    }

    [Fact]
    public void A_Boolean_whose_check_cant_be_confirmed_fails_with_the_code()
    {
        var box = new Box(10, 10, 10);
        var cylinder = new Cylinder(3, 20);
        ModelingException e = null!;
        Unconfirmable(() => e = Assert.Throws<ModelingException>(() => box - cylinder));
        Assert.Equal(MeasurementDiagnostics.AccuracyUnconfirmed, e.Error.Code);
    }
}
