// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A diagnostic compares by what it says: its severity, code, message, values and the sub-shapes it names, each shape by the
/// kernel's own sameness (<c>IsSame</c>), not by which array holds them. Two diagnostics naming the same edge, made apart, were
/// unequal while two carrying the same values were equal: half by content (Swarf's request 14, the review of decision 31401).
/// </summary>
public class DiagnosticEqualityTests
{
    private static readonly Solid Box = Solid.Box(10, 10, 10).Value;

    private static Diagnostic Failed() => Diagnostic.Error(new DiagnosticCode("fillet.too-large"), "Too large.");

    [Fact]
    public void Two_diagnostics_naming_the_same_shapes_made_apart_are_equal()
    {
        var edges = Box.AllEdges();
        // Each WithShapes makes an array of its own
        Diagnostic one = Failed().WithShapes(edges[0], edges[1]), two = Failed().WithShapes([edges[0], edges[1]]);
        Assert.Equal(one, two);
        Assert.Equal(one.GetHashCode(), two.GetHashCode());
        // The same edge the other way round is the same edge, as IsSame says
        Diagnostic reversed = Failed().WithShapes(edges[0].Reversed(), edges[1]);
        Assert.True(edges[0].Reversed().IsSame(edges[0]));
        Assert.Equal(one, reversed);
        Assert.Equal(one.GetHashCode(), reversed.GetHashCode());
    }

    [Fact]
    public void Other_shapes_another_order_or_another_copy_make_another_diagnostic()
    {
        var edges = Box.AllEdges();
        Diagnostic one = Failed().WithShapes(edges[0], edges[1]);
        Assert.NotEqual(one, Failed().WithShapes(edges[1], edges[0]));
        Assert.NotEqual(one, Failed().WithShapes(edges[0], edges[2]));
        Assert.NotEqual(one, Failed().WithShapes(edges[0]));
        Assert.NotEqual(one, Failed());
        // An equal box made again has edges of its own: not the same edges
        Solid again = Solid.Box(10, 10, 10).Value;
        var copy = again.AllEdges();
        Assert.NotEqual(one, Failed().WithShapes(copy[0], copy[1]));
        // A diagnostic naming none equals one given none
        Assert.Equal(Failed(), Failed().WithShapes([]));
        Assert.Equal(Failed().GetHashCode(), Failed().WithShapes([]).GetHashCode());
    }

    [Fact]
    public void Shapes_and_values_together()
    {
        Edge edge = Box.AllEdges()[0];
        Diagnostic one = Failed().WithShapes(edge).WithValue(DiagnosticValue.Limit, 5);
        Assert.Equal(one, Failed().WithValue(DiagnosticValue.Limit, 5).WithShapes([edge]));
        Assert.NotEqual(one, Failed().WithShapes(edge).WithValue(DiagnosticValue.Limit, 4));
    }
}
