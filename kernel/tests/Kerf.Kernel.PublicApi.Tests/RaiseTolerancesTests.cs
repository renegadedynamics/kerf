// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// <see cref="HealingOperations.RaiseTolerances{TShape}"/> (lane TRA of 0.13.0): it only raises, raises an edge's vertices
/// with it and a face's edges and vertices with the face, leaves its input as it was, shares what it didn't change, maps
/// what it did in its history, and keeps the shape valid.
/// </summary>
public class RaiseTolerancesTests
{
    // Every vertex's, edge's and face's tolerance, in the shape's order
    private static double[] Tolerances(Shape shape) =>
        [.. shape.AllVertices().Select(v => v.Tolerance), .. shape.AllEdges().Select(e => e.Tolerance), .. shape.AllFaces().Select(f => f.Tolerance)];

    [Fact]
    public void An_edge_raised_takes_its_vertices_with_it_and_nothing_else()
    {
        Solid box = Fixtures.Box();
        double[] before = Tolerances(box);
        Edge edge = box.AllEdges()[3];
        double volume = box.IntegrateVolume().Value;

        ShapeWithHistory<Shape> raised = box.RaiseTolerances([(edge, 0.05)]).Value;

        // The input is as it was
        Assert.Equal(before, Tolerances(box));
        // The edge and its two vertices are at 0.05; every other edge, vertex and face as it was, and the very same sub-shape
        Edge now = Assert.Single(raised.History.Modified(edge)).As<Edge>();
        Assert.Equal(0.05, now.Tolerance);
        Assert.All(now.AllVertices(), v => Assert.Equal(0.05, v.Tolerance));
        Assert.Contains(raised.Shape.AllEdges(), e => e.IsSame(now));
        var ends = edge.AllVertices();
        foreach (Edge other in box.AllEdges().Where(e => !e.IsSame(edge)))
        {
            Edge kept = Assert.Single(raised.Shape.AllEdges(), e => e.IsSame(other) || raised.History.Modified(other).Any(m => m.IsSame(e)));
            Assert.Equal(other.Tolerance, kept.Tolerance);
            // An edge not touching the raised one is shared; one meeting it at a vertex is rebuilt to hold the raised vertex
            bool touches = other.AllVertices().Any(v => ends.Any(w => w.IsSame(v)));
            Assert.Equal(touches, !kept.IsSame(other));
        }
        Assert.Equal(box.AllVertices().Length - 2, raised.Shape.AllVertices().Count(v => box.AllVertices().Any(w => w.IsSame(v))));
        // The history maps the edge, its vertices, the faces holding them (rebuilt) and the solid; the faces away are the input's
        foreach (Vertex v in ends)
        {
            Assert.Equal(0.05, Assert.Single(raised.History.Modified(v)).As<Vertex>().Tolerance);
        }
        Assert.Single(raised.History.Modified(box));
        foreach (Face face in box.AllFaces())
        {
            bool holds = face.AllVertices().Any(v => ends.Any(w => w.IsSame(v)));
            Assert.Equal(holds, raised.History.Modified(face).Count == 1);
            Assert.Equal(face.Tolerance, (holds ? raised.History.Modified(face)[0].As<Face>() : face).Tolerance);
        }
        Assert.False(raised.History.HasRemoved);
        Assert.False(raised.History.HasGenerated);
        // Valid, the same volume
        Assert.True(raised.Shape.Validate().IsValid);
        Assert.Equal(volume, raised.Shape.IntegrateVolume().Value, 1e-9);
    }

    [Fact]
    public void A_tolerance_is_never_lowered()
    {
        Solid box = Fixtures.Box();
        Edge edge = box.AllEdges()[0];
        ShapeWithHistory<Shape> high = box.RaiseTolerances([(edge, 0.1)]).Value;
        Edge raisedEdge = high.History.Modified(edge)[0].As<Edge>();

        // Asked lower than it is: nothing changes, the shape itself comes back with an empty history
        ShapeWithHistory<Shape> again = high.Shape.RaiseTolerances([(raisedEdge, 0.01)]).Value;
        Assert.True(again.Shape.IsSame(high.Shape));
        Assert.False(again.History.HasModified);
        Assert.Equal(0.1, raisedEdge.Tolerance);
        ShapeWithHistory<Shape> none = box.RaiseTolerances([(edge, edge.Tolerance / 2)]).Value;
        Assert.True(none.Shape.IsSame(box));
        Assert.False(none.History.HasModified);
        Assert.Empty(box.RaiseTolerances([]).Value.History.Entries);

        // A vertex above the edge's new value keeps its own: an edge raised to less than its vertex leaves the vertex
        Vertex corner = raisedEdge.AllVertices()[0];
        Edge beside = high.Shape.AllEdges().First(e => !e.IsSame(raisedEdge) && e.AllVertices().Any(v => v.IsSame(corner)));
        ShapeWithHistory<Shape> lower = high.Shape.RaiseTolerances([(beside, 0.02)]).Value;
        Edge besideNow = lower.History.Modified(beside)[0].As<Edge>();
        Assert.Equal(0.02, besideNow.Tolerance);
        Assert.Equal(0.1, besideNow.AllVertices().Single(v => v.Point.DistanceTo(corner.Point) < 1e-12).Tolerance);
        Assert.Equal(0.02, besideNow.AllVertices().Single(v => v.Point.DistanceTo(corner.Point) > 1e-12).Tolerance);
    }

    [Fact]
    public void A_part_given_twice_takes_the_larger_and_a_face_takes_its_edges_and_vertices()
    {
        Solid box = Fixtures.Box();
        Edge edge = box.AllEdges()[5];
        ShapeWithHistory<Shape> twice = box.RaiseTolerances([(edge, 0.03), (edge, 0.07), (edge, 0.02)]).Value;
        Assert.Equal(0.07, twice.History.Modified(edge)[0].As<Edge>().Tolerance);

        Face face = box.AllFaces()[2];
        ShapeWithHistory<Shape> raised = box.RaiseTolerances([(face, 0.04)]).Value;
        Face now = raised.History.Modified(face)[0].As<Face>();
        Assert.Equal(0.04, now.Tolerance);
        Assert.All(now.AllEdges(), e => Assert.Equal(0.04, e.Tolerance));
        Assert.All(now.AllVertices(), v => Assert.Equal(0.04, v.Tolerance));
        // The other faces keep their own tolerance (those beside it are rebuilt to hold its edges)
        Assert.All(raised.Shape.AllFaces().Where(f => !f.IsSame(now)), f => Assert.Equal(face.Tolerance, f.Tolerance));
        Assert.True(raised.Shape.Validate().IsValid);

        Vertex vertex = box.AllVertices()[1];
        ShapeWithHistory<Shape> one = box.RaiseTolerances([(vertex, 0.5)]).Value;
        Assert.Equal(0.5, one.History.Modified(vertex)[0].As<Vertex>().Tolerance);
        Assert.Equal(box.AllEdges().Select(e => e.Tolerance), one.Shape.AllEdges().Select(e => e.Tolerance));
    }

    [Fact]
    public void Misuse_throws()
    {
        Solid box = Fixtures.Box();
        Edge edge = box.AllEdges()[0];
        Edge foreign = Fixtures.Cylinder().AllEdges()[0];
        Assert.ThrowsAny<ArgumentNullException>(() => box.RaiseTolerances(null!));
        Assert.ThrowsAny<ArgumentException>(() => default(Shape).RaiseTolerances([(edge, 0.1)]));
        Assert.ThrowsAny<ArgumentException>(() => box.RaiseTolerances([(default(Shape), 0.1)]));
        Assert.ThrowsAny<ArgumentException>(() => box.RaiseTolerances([(foreign, 0.1)]));
        Assert.ThrowsAny<ArgumentException>(() => box.RaiseTolerances([(box.AllShells()[0], 0.1)]));
        foreach (double bad in (double[])[0, -1, double.NaN, double.PositiveInfinity])
        {
            Assert.ThrowsAny<ArgumentOutOfRangeException>(() => box.RaiseTolerances([(edge, bad)]));
        }
    }

    [Fact]
    public void Raising_one_shape_on_many_threads_gives_each_the_same()
    {
        Solid box = Fixtures.Box();
        double[] before = Tolerances(box);
        Edge[] edges = [.. box.AllEdges()];
        var results = new ShapeWithHistory<Shape>[32];
        Parallel.For(0, results.Length, i => results[i] = box.RaiseTolerances([(edges[i % edges.Length], 0.01 * (1 + i % 3))]).Value);
        Assert.Equal(before, Tolerances(box));
        for (int i = 0; i < results.Length; i++)
        {
            Assert.Equal(0.01 * (1 + i % 3), results[i].History.Modified(edges[i % edges.Length])[0].As<Edge>().Tolerance);
            Assert.Equal(edges.Length - 1, results[i].Shape.AllEdges().Count(e => e.Tolerance == edges[0].Tolerance));
        }
    }
}
