// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A point just inside a solid is no distance from it (decision 2792): OCCT classifies the other shape's vertices with a
/// tolerance of 0.001, so a point up to that far inside was given its distance to the boundary, with no warning.
/// </summary>
public class InsideDistanceTests
{
    [Theory]
    [InlineData(5, 5, 1e-4)]
    [InlineData(5, 5, 5e-4)]
    [InlineData(5, 5, 9.9e-4)]
    [InlineData(1e-4, 1e-4, 1e-4)]
    public void A_point_just_inside_a_box_is_no_distance_from_it(double x, double y, double z)
    {
        Solid box = Primitives.Box(10, 10, 10).Value.Shape;
        Result<DistanceResult> result = box.Distance(Vertex.VertexAt(new Point3D(x, y, z)));
        Assert.Empty(result.Diagnostics);
        Assert.Equal(0, result.Value.Value);
        Assert.True(result.Value.IsInside);
        Assert.Equal(new Point3D(x, y, z), result.Value.Solutions[0].PointOnB);
    }

    [Theory]
    // On the floor, and outside it: its distance, as before
    [InlineData(0, 0)]
    [InlineData(-1e-4, 1e-4)]
    [InlineData(-9.9e-4, 9.9e-4)]
    public void A_point_on_or_just_outside_a_box_keeps_its_distance(double z, double expected)
    {
        Solid box = Primitives.Box(10, 10, 10).Value.Shape;
        Result<DistanceResult> result = box.Distance(Vertex.VertexAt(new Point3D(5, 5, z)));
        Assert.Empty(result.Diagnostics);
        Assert.Equal(expected, result.Value.Value, 12);
        Assert.False(result.Value.IsInside);
    }

    // The review's nit (decision 2795): a vertex 1.1e-7 inside a box at its corner or edge is within the classifier's
    // margin of them, on the boundary to it, and reads as its distance to the boundary where 0 is right; the allowance
    // covers that
    [Theory]
    [InlineData(1.1e-7, 1.1e-7, 1.1e-7)]
    [InlineData(5, 1.1e-7, 1.1e-7)]
    [InlineData(5, 5, 1.1e-7)]
    public void A_vertex_inside_by_the_models_tolerance_is_within_the_allowance_of_0(double x, double y, double z)
    {
        Solid box = Primitives.Box(10, 10, 10).Value.Shape;
        DistanceResult result = box.Distance(Vertex.VertexAt(new Point3D(x, y, z))).Value;
        Assert.True(result.Value <= result.Uncertainty, $"{result.Value} with an allowance of {result.Uncertainty}");
    }
}
