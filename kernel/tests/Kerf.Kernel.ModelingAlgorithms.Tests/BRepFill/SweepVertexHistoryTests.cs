// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 57003: in the history of a sweep through two or more sections, a section's vertex generates the edge along the
/// path through it. A reversed edge of a section gave its two vertices each other's edge (OCCT's
/// <c>BRepFill_PipeShell::BuildHistory</c> counted the edge's orientation twice with NSections' signed indices); one section
/// (ShapeLaw, unsigned indices) mapped them right.
/// </summary>
public class SweepVertexHistoryTests
{
    // Rectangles at even steps from z = 0 to 10 (or one at z = 0), their edges built forward, the first reversed, or all
    // reversed, or an open polyline of three edges, forward or the first and last reversed
    private static Wire Section(string theHow, double z, double w)
    {
        Point3D[] p = [new(-w, -0.6, z), new(w, -0.6, z), new(w, 0.6, z), new(-w, 0.6, z)];
        Edge Forward(int k) => Edge.Line(p[k], p[(k + 1) % 4]).Value;
        Edge Reversed(int k) => Edge.Line(p[(k + 1) % 4], p[k]).Value.Reversed();
        return theHow switch
        {
            "forward" => Wire.FromEdges(Enumerable.Range(0, 4).Select(Forward)).Value,
            "first reversed" => Wire.FromEdges(Enumerable.Range(0, 4).Select(k => k == 0 ? Reversed(k) : Forward(k))).Value,
            "all reversed" => Wire.FromEdges(Enumerable.Range(0, 4).Select(Reversed)).Value,
            "open forward" => Wire.FromEdges(Enumerable.Range(0, 3).Select(Forward)).Value,
            _ => Wire.FromEdges(Enumerable.Range(0, 3).Select(k => k == 1 ? Forward(k) : Reversed(k))).Value,
        };
    }

    [Theory]
    [InlineData("forward", 1)]
    [InlineData("forward", 3)]
    [InlineData("first reversed", 1)]
    [InlineData("first reversed", 2)]
    [InlineData("first reversed", 3)]
    [InlineData("all reversed", 2)]
    [InlineData("all reversed", 3)]
    [InlineData("open", 3)]
    // sections built differently along one sweep (review 1, N1), the pattern of each in turn
    [InlineData("forward,first reversed", 2)]
    [InlineData("first reversed,forward,all reversed", 3)]
    [InlineData("all reversed,first reversed,forward", 3)]
    [InlineData("first reversed,all reversed", 4)]
    [InlineData("open forward,open,open forward", 3)]
    public void Each_sections_vertex_generates_the_edge_along_the_path_through_it(string theHow, int theCount)
    {
        string[] hows = theHow.Split(',');
        Wire path = Wire.FromEdges([Edge.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10)).Value]).Value;
        List<Wire> sections = [.. Enumerable.Range(0, theCount).Select(i => Section(hows[i % hows.Length], theCount == 1 ? 0 : 10.0 * i / (theCount - 1), i % 2 == 0 ? 0.8 : 1.1))];
        var made = Sweeps.Sweep([.. sections.Select(s => s.AsShape())], path, new SweepOptions { MakeSolid = !theHow.StartsWith("open", StringComparison.Ordinal) });
        Assert.True(made.IsSuccess, made.Diagnostics.FirstOrDefault()?.Message);
        ShapeHistory history = made.Value.History;
        for (int s = 0; s < theCount; s++)
        {
            foreach (Vertex vertex in sections[s].AllVertices())
            {
                // the edge along the path through the corner runs straight up at its corner's quadrant: its ends have the
                // corner's signs of x and y
                List<Edge> generated = [.. history.Generated(vertex).Where(g => g.Type == ShapeKind.Edge).Select(g => (Edge)g)];
                Edge along = Assert.Single(generated);
                Assert.All(along.AllVertices(), end => Assert.True(
                    Math.Sign(end.Point.X) == Math.Sign(vertex.Point.X) && Math.Sign(end.Point.Y) == Math.Sign(vertex.Point.Y),
                    $"section {s} of {theCount} ({theHow}), vertex {vertex.Point}: generates the edge through {end.Point}"));
            }
        }
    }
}
