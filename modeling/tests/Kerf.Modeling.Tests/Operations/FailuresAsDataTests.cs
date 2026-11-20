using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Fillets;
using Kerf.Modeling;

/// <summary>
/// Failures a program can explain without reading Kerf's sentences (Swarf's request 14): the numbers, shapes and codes
/// that were only in a message's words, or in an exception with no code.
/// </summary>
public class FailuresAsDataTests
{
    [Fact]
    public void A_fillet_too_large_says_the_most_that_fits_as_a_number_and_names_its_edges()
    {
        var box = new Box(40, 30, 20);
        var r = Fillet(box, box.Edges(), 20);
        Assert.Equal(ModelingDiagnostics.FilletFailed, r.Error!.Code);
        // Before: "the most that fits is 10" in the words only, and the layer's error named no edge
        var tooLarge = r.Diagnostics.Where(d => d.Code == FilletOperations.TooLarge).ToList();
        Assert.Equal(2, tooLarge.Count);
        Assert.All(tooLarge, d => Assert.True(d.TryGetValue(DiagnosticValue.Limit, out double most) && most == 10));
        Assert.Equal(12, r.Error.Shapes.Length);
        Assert.All(r.Error.Shapes, s => Assert.Equal(ShapeType.Edge, s.Type));
    }

    [Fact]
    public void A_fillet_that_fails_for_another_reason_names_its_edges()
    {
        // A box's vertical edge filleted at 2, then a top edge ending at it at 4: the walk fails along the top edge and the two
        // tangent edges it runs on to. Before, modeling.fillet-failed named no edge; the kernel's contour errors did
        Part box = new Box(10, 10, 10);
        Part rounded = Fillet(box, box.Edges().ParallelTo(Axis.Z).GroupBy(Axis.X).Last().GroupBy(Axis.Y).Last(), 2).Value;
        var top = rounded.Edges().GroupBy(Axis.Z).Last().ParallelTo(Axis.X).GroupBy(Axis.Y).Last();
        var r = Fillet(rounded, top, 4);
        Assert.Equal(ModelingDiagnostics.FilletFailed, r.Error!.Code);
        Assert.Equal(3, r.Error.Shapes.Length);
        Assert.Contains(r.Error.Shapes, s => s.IsSame(top[0]));
        Assert.All(r.Diagnostics.Skip(1), d => Assert.NotEqual(FilletOperations.TooLarge, d.Code));
    }

    [Fact]
    public void A_fillet_the_kernel_names_no_edge_for_names_those_given()
    {
        // The same rounded corner, its second top edge filleted after the first: "there are no suitable edges", naming none
        Part box = new Box(10, 10, 10);
        Part a = Fillet(box, box.Edges().ParallelTo(Axis.Z).GroupBy(Axis.X).Last().GroupBy(Axis.Y).Last(), 2).Value;
        Part b = Fillet(a, a.Edges().GroupBy(Axis.Z).Last().ParallelTo(Axis.X).GroupBy(Axis.Y).Last(), 2).Value;
        var third = b.Edges().GroupBy(Axis.Z).Last().ParallelTo(Axis.Y).GroupBy(Axis.X).Last();
        var r = Fillet(b, third, 2);
        Assert.Equal(ModelingDiagnostics.FilletFailed, r.Error!.Code);
        Assert.All(r.Diagnostics.Skip(1), d => Assert.Empty(d.Shapes));
        Assert.Equal(third.Count, r.Error.Shapes.Length);
        Assert.True(r.Error.Shapes[0].IsSame(third[0]));
    }
}
