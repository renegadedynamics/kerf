// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Topology.Brep;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.DataExchange.Tests;

/// <summary>A STEP write says a piece of the model that has no STEP form and is left out (decision 83501).</summary>
public class StepLeftOutTests
{
    private static Shape Group(params Shape[] shapes) => Compound.Create(shapes);

    // An edge between two points with no curve at all, which only the engine can make
    private static Edge Curveless(double x)
    {
        var builder = new BrepBuilder();
        Edge edge = new();
        builder.MakeEdge(ref edge);
        builder.Add(edge, (Shape)ShapeFactory.VertexAt(new Point3D(x, 0, 0)));
        builder.Add(edge, ((Shape)ShapeFactory.VertexAt(new Point3D(x + 5, 0, 0))).Reversed());
        return edge;
    }

    [Fact]
    public void An_edge_without_a_curve_is_left_out_and_said()
    {
        Shape box = Solid.Box(10, 10, 10).Value.Shape;
        Result written = Step.Write(Group(box, Curveless(30), Curveless(40)), new MemoryStream());
        Assert.True(written.IsSuccess, written.Error?.Message);
        Diagnostic warned = Assert.Single(written.Diagnostics);
        Assert.Equal(ExchangeDiagnostics.PartNotWritten, warned.Code);
        Assert.True(warned.TryGetValue("count", out double count));
        Assert.Equal(2, count);
        Assert.Contains("2 edges", warned.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Ordinary_models_and_empty_compounds_say_nothing()
    {
        Shape box = Solid.Box(10, 10, 10).Value.Shape, line = ShapeFactory.Line(new Point3D(30, 0, 0), new Point3D(40, 0, 0)).Value;
        foreach (Shape model in new[] { box, line, Group(box, line), Group(box, Group()), Group(box, ShapeFactory.VertexAt(new Point3D(30, 0, 0))) })
        {
            Assert.Empty(Step.Write(model, new MemoryStream()).Diagnostics);
        }
    }
}
