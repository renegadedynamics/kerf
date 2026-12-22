// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// <c>Edge.FromCurves</c>: one edge carrying its curve on two surfaces, which faces built on them share with no sewing
/// (decision 2927), and <c>construction.curves-apart</c> where a curve on a surface isn't the edge's.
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
        var (start, end) = (Vertex.VertexAt(Point3D.Origin), Vertex.VertexAt(new Point3D(1, 0, 0)));
        var along = new LineCurve2D(new Point2D(0, 0), new Direction2D(1, 0));
        var edge = Edge.FromCurves(line, new Interval(0, 1), start, end, [(along, floor), (along, wall)]).Value;
        Assert.True(edge.TryGetCurve(out _, out var range));
        Assert.Equal(1, range.Maximum - range.Minimum, 12);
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
        var result = Edge.FromCurves(line, new Interval(0, 1), Vertex.VertexAt(Point3D.Origin), Vertex.VertexAt(new Point3D(1, 0, 0)), [(off, floor)]);
        Assert.Equal(ConstructionDiagnostics.CurvesApart, result.Error!.Code);
        Assert.True(result.Error.TryGetValue("largest", out var largest));
        Assert.Equal(1e-4, largest, 9);
        KernelAssert.Throws<ArgumentException>(() => Edge.FromCurves(line, new Interval(1, 0), Vertex.VertexAt(Point3D.Origin), Vertex.VertexAt(Point3D.Origin), []));
    }

    [Fact]
    public void A_degenerate_edge_closes_a_cone_face_at_its_apex()
    {
        // A cone from its apex at the origin, half-angle 45°, cut to a quarter turn and a generatrix of length √2: its face is
        // bounded by the two rulings, the arc at the top and, at the apex, the degenerate edge v = 0 from u = 0 to π/2
        var cone = new ConicalSurface(new CoordinateSystem(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX), Angle.FromRadians(Math.PI / 4), 0);
        var apex = Vertex.VertexAt(Point3D.Origin);
        var length = Math.Sqrt(2);
        var (a, b) = (Vertex.VertexAt(new Point3D(1, 0, 1)), Vertex.VertexAt(new Point3D(0, 1, 1)));
        Edge Ruling(Vertex top, double u)
        {
            var line = new LineCurve3D(Point3D.Origin, new Direction3D(top.Point - Point3D.Origin));
            return Edge.FromCurves(line, new Interval(0, length), apex, top, [(new LineCurve2D(new Point2D(u, 0), new Direction2D(0, 1)), cone)]).Value;
        }
        var arc = Edge.FromCurves(new CircleCurve3D(new Frame3D(new Point3D(0, 0, 1), Direction3D.UnitZ, Direction3D.UnitX), 1), new Interval(0, Math.PI / 2), a, b,
                                  [(new LineCurve2D(new Point2D(0, length), new Direction2D(1, 0)), cone)]).Value;
        var bottom = Edge.Degenerate(apex, new LineCurve2D(new Point2D(0, 0), new Direction2D(1, 0)), cone, new Interval(0, Math.PI / 2)).Value;
        Assert.True(bottom.IsDegenerate);
        Assert.True(bottom.FirstVertex.IsSame(apex));
        Assert.True(bottom.LastVertex.IsSame(apex));
        var wire = Wire.FromEdges([bottom, Ruling(b, Math.PI / 2), arc.Reversed(), Ruling(a, 0).Reversed()]).Value;
        var face = Face.FromSurface(cone, boundary: wire).Value;
        // A quarter of the cone's side, π·r·l / 4
        Assert.True(Kerf.Healing.HealingOperations.Validate(face).IsValid);
        Assert.Equal(Math.PI * length / 4, Kerf.Measurement.MeasureOperations.IntegrateArea(face).Value, 1e-9);
    }

    [Fact]
    public void A_degenerate_edge_off_its_point_fails_saying_how_far()
    {
        var cone = new ConicalSurface(new CoordinateSystem(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX), Angle.FromRadians(Math.PI / 4), 0);
        var off = new LineCurve2D(new Point2D(0, 1e-3), new Direction2D(1, 0));
        var result = Edge.Degenerate(Vertex.VertexAt(Point3D.Origin), off, cone, new Interval(0, 1));
        Assert.Equal(ConstructionDiagnostics.CurvesApart, result.Error!.Code);
        Assert.True(result.Error.TryGetValue("largest", out var largest));
        Assert.Equal(1e-3, largest, 9);
        KernelAssert.Throws<ArgumentException>(() => Edge.Degenerate(Vertex.VertexAt(Point3D.Origin), off, cone, new Interval(1, 1)));
    }
}
