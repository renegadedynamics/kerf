// Lane SHO (0.13.0): a small part's shell that failed at its own size is made on a copy scaled up by a power of two and
// scaled back (kernel decision 99201), under Kerf.Modeling's default tolerance (the offset rule's floor, 1e-6, at this size).
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Offsets;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using Xunit.Abstractions;

public class SmallPartOffsetTests(ITestOutputHelper output)
{
    // A box 10 × 10 × 10, its upright edges rounded by r (none for 0), scaled about the origin
    private static Part Box(double scale, double r)
    {
        Part box = new Box(10, 10, 10);
        if (r > 0)
            box = Kerf.Modeling.Operations.Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis)[1], r).Value;
        return new Part(box.Shape.Transformed(Transform3D.Scale(new Point3D(0, 0, 0), scale), copyGeometry: true).Value.Shape);
    }

    private static Face Top(Part part) => part.Faces().MaxBy(f => f.Center().Z)!;

    // Hollowed by a tenth of its side with its top open: 424 square, 300 + 31π rounded by 2 (10 (84 + 4π) less 9 (60 + π))
    [Theory]
    [InlineData(1e-3, 0.0)]
    [InlineData(1e-4, 0.0)]
    [InlineData(1e-3, 2.0)]
    [InlineData(1e-4, 2.0)]
    public void A_small_box_is_shelled(double scale, double r)
    {
        var part = Box(scale, r);
        double expected = (r == 0 ? 424 : 300 + 31 * Math.PI) * scale * scale * scale;
        int runs = 0;
        Result<Part> made;
        using (OffsetOperations.Scaled.OnRetry(_ => runs++))
            made = Kerf.Modeling.Operations.Hollow(part, -scale, new ModelOffsetOptions { Openings = [Top(part)] });
        output.WriteLine($"SHO modeling box x{scale} r {r}: retries {runs}; " + string.Join(" | ", made.Diagnostics.Select(d => $"{d.Severity} {d.Code}")));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(expected, made.Value.Volume, expected * 1e-6);
        // Said where it ran, never where it didn't
        Assert.Equal(runs > 0, made.Diagnostics.Any(d => d.Code == OffsetDiagnostics.Scaled && d.Severity == Severity.Info));
        // and the same through Offset with the top open
        var offset = Kerf.Modeling.Operations.Offset(part, -scale, new ModelOffsetOptions { Openings = [Top(part)] });
        Assert.True(offset.IsSuccess, offset.Error?.Message);
        Assert.Equal(expected, offset.Value.Volume, expected * 1e-6);
    }

    // A box of 10 shelled is never scaled, and says nothing of it
    [Fact]
    public void A_box_of_ten_is_never_scaled()
    {
        var part = Box(1, 2);
        int runs = 0;
        Result<Part> made;
        using (OffsetOperations.Scaled.OnRetry(_ => runs++))
            made = Kerf.Modeling.Operations.Hollow(part, -1, new ModelOffsetOptions { Openings = [Top(part)] });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(300 + 31 * Math.PI, made.Value.Volume, 1e-6);
        Assert.Equal(0, runs);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == OffsetDiagnostics.Scaled);
    }
}
