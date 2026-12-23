// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>A STEP write keeps every loose point, however deep (GitHub issue 129, decision 83501).</summary>
public class StepNestedPointTests
{
    private static Shape Point(double x) => ShapeFactory.VertexAt(new Point3D(x, 3, 0));

    private static Shape Line(double x) => ShapeFactory.Line(new Point3D(x, 0, 0), new Point3D(x + 5, 1, 2)).Value;

    private static Shape Group(params Shape[] shapes) => Compound.Create(shapes);

    private static string Kinds(IEnumerable<Shape> shapes)
    {
        var all = shapes.ToList();
        return $"{all.Sum(s => s.AllSolids().Length)} solids, {all.Sum(s => s.AllFaces().Length)} faces, {all.Sum(s => s.AllEdges().Length)} edges, {all.Sum(s => s.AllVertices().Length)} vertices";
    }

    private static IEnumerable<Shape> Shapes(ModelNode node) => node.Shape is { } s ? [s] : node.Children.SelectMany(Shapes);

    private static void RoundTrips(ModelNode model)
    {
        var stream = new MemoryStream();
        Result written = Step.Write(model, stream);
        Assert.True(written.IsSuccess, written.Error?.Message);
        Assert.Empty(written.Diagnostics);
        stream.Position = 0;
        Result<ModelNode> read = Step.Read(stream);
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(Kinds(Shapes(model)), Kinds(Shapes(read.Value)));
    }

    [Fact]
    public void STEP_keeps_a_point_in_a_compound_within_a_compound_beside_other_shapes()
    {
        Shape box = Fixtures.Box();
        Shape[] models =
        [
            Group(box, Group(Line(50), Point(30))),
            Group(Group(box, Point(30))),
            Group(Group(Group(box, Point(30))), Line(50)),
            Group(box, Group(Line(50), Group(Line(60), Group(Point(30), Point(35))))),
            Group(Line(50), Group(Point(30), Line(60))),
            Group(Group(Line(50), Point(30))),
            Group(Group(box.AllFaces()[0], Point(30))),
            Group(box, Group(Point(30))),
            Group(Group(Point(30), Point(35))),
        ];
        foreach (Shape model in models)
        {
            RoundTrips(ModelNode.Part(model));
        }

        RoundTrips(ModelNode.Assembly([ModelNode.Part(models[0], "a"), ModelNode.Part(models[3], "b")], "both"));
    }

    [Fact]
    public void STEP_puts_a_nested_point_where_its_compounds_are_placed()
    {
        Shape nested = Group(Line(0), Point(1)).Moved(Placement.Translation(100, 0, 0));
        var stream = new MemoryStream();
        Assert.True(Step.Write(Group(Fixtures.Box(), nested), stream).IsSuccess);
        stream.Position = 0;
        Shape read = Step.Read(stream).Value.Shape!.Value;
        Assert.Contains(read.AllVertices(), v => v.Point.DistanceTo(new Point3D(101, 3, 0)) < 1e-9);
    }
}
