// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// <c>Edge.FromCurves</c>: one edge carrying its curve on two surfaces, which faces built on them share with no sewing
/// (decision 3208), and <c>construction.curves-apart</c> where a curve on a surface isn't the edge's.
/// </summary>
public class EdgeFromCurvesTests
{
    [Fact]
    public void An_edge_on_two_surfaces_is_shared_by_faces_built_on_each()
    {
        // The x-axis from 0 to 1, on the plane z = 0 (its parameters x, y) and the plane y = 0 (x, −z as its frame has it)
        var line = new LineCurve3D(Point3D.Origin, Direction3D.UnitX);
        var floor = new PlaneSurface(new CoordinateSystem(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX));
        var wall = new PlaneSurface(new CoordinateSystem(Point3D.Origin, Direction3D.UnitY, Direction3D.UnitX));
        var (start, end) = (Vertex.At(Point3D.Origin), Vertex.At(new Point3D(1, 0, 0)));
        var along = new LineCurve2D(new Point2D(0, 0), new Direction2D(1, 0));
        var edge = Edge.FromCurves(line, new Interval(0, 1), start, end, [(along, floor), (along, wall)]).Value;
        Assert.True(edge.TryGetCurve(out _, out var range));
        Assert.Equal(1, range.Max - range.Min, 12);
        Assert.True(edge.FirstVertex.IsSame(start));
        Assert.True(edge.LastVertex.IsSame(end));
        Assert.Equal(1e-7, edge.Tolerance, 15);
    }

    [Fact]
    public void A_curve_on_a_surface_off_the_edge_fails_saying_how_far()
    {
        var line = new LineCurve3D(Point3D.Origin, Direction3D.UnitX);
        var floor = new PlaneSurface(new CoordinateSystem(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX));
        var off = new LineCurve2D(new Point2D(0, 1e-4), new Direction2D(1, 0));
        var result = Edge.FromCurves(line, new Interval(0, 1), Vertex.At(Point3D.Origin), Vertex.At(new Point3D(1, 0, 0)), [(off, floor)]);
        Assert.Equal(ShapeFactory.CurvesApart, result.Error!.Code);
        Assert.True(result.Error.TryGetValue("largest", out var largest));
        Assert.Equal(1e-4, largest, 9);
        KernelAssert.Throws<ArgumentException>(() => Edge.FromCurves(line, new Interval(1, 0), Vertex.At(Point3D.Origin), Vertex.At(Point3D.Origin), []));
    }
}
