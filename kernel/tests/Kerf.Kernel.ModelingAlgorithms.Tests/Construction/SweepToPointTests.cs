// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>
/// Decision 93804: a sweep through a closed section and a point (a vertex section at its start or end) came back an open
/// shell, a success with MakeSolid asked: half the cone's volume by the divergence theorem, and no cap. The point closes
/// the sweep by itself, so it is now the solid.
/// </summary>
public class SweepToPointTests
{
    private static Wire Ring(double z) =>
        ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(5, 0, z), Direction3D.UnitZ), 5)).Value]).Value;

    private static readonly Wire Path = ShapeFactory.FromEdges([Edge.Line(new Point3D(5, 0, 0), new Point3D(5, 0, 10)).Value]).Value;

    // A cone of radius 5 and height 10: π·25·10/3
    private static readonly double Cone = Math.PI * 25 * 10 / 3;

    private static void IsTheCone(Result<ShapeWithHistory<Shape>> swept)
    {
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(ShapeKind.Solid, swept.Value.Shape.Type);
        Assert.True(swept.Value.Shape.Validate().IsValid);
        Assert.Equal(Cone, swept.Value.Shape.IntegrateVolume().Value, 1e-6 * Cone);
    }

    [Fact]
    public void A_sweep_to_a_point_is_the_solid_cone()
    {
        // Silent on base: a Shell, volume 130.89969 (half of 261.79939)
        IsTheCone(Sweeps.Sweep([Ring(0), Vertex.VertexAt(new Point3D(5, 0, 10))], Path));
    }

    [Fact]
    public void A_sweep_from_a_point_is_the_solid_cone()
    {
        IsTheCone(Sweeps.Sweep([Vertex.VertexAt(new Point3D(5, 0, 0)), Ring(10)], Path));
    }

    [Fact]
    public void A_sweep_from_a_point_through_a_ring_to_a_point_is_solid()
    {
        // The section law blends the radius as 5(1 - t²) over t from -1 to 1 (the sweep's own shape, not two cones):
        // π · 25 · 5 · 16/15
        var swept = Sweeps.Sweep([Vertex.VertexAt(new Point3D(5, 0, 0)), Ring(5), Vertex.VertexAt(new Point3D(5, 0, 10))], Path);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(ShapeKind.Solid, swept.Value.Shape.Type);
        Assert.Equal(Math.PI * 125 * 16 / 15, swept.Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Fact]
    public void Asked_for_no_solid_it_is_the_shell_as_before()
    {
        var swept = Sweeps.Sweep([Ring(0), Vertex.VertexAt(new Point3D(5, 0, 10))], Path, new SweepOptions { MakeSolid = false });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(ShapeKind.Shell, swept.Value.Shape.Type);
    }

    [Fact]
    public void A_loft_to_a_point_was_already_the_cone()
    {
        Assert.Equal(Cone, Sweeps.Loft([Ring(0), Vertex.VertexAt(new Point3D(5, 0, 10))]).Value.Shape.IntegrateVolume().Value, 1e-6 * Cone);
    }
}
