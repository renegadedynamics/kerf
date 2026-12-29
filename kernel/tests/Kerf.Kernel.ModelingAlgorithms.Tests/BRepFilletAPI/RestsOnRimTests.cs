// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>An inside edge's round that reaches over a hole's mouth is its ball's, at rest on the rim, and says so (decision 95007).</summary>
public class RestsOnRimTests
{
    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    // An L of legs 5 thick with a hole of radius 4 through its upright, or 3 deep, the hole's middle at a height
    private static Shape Holed(double height, double deep = 10) => Box(0, 0, 0, 40, 30, 5).Fuse(Box(0, 0, 0, 5, 30, 30)).Value.Shape
        .Cut(Solid.Cylinder(4, deep, new Frame3D(new Point3D(5 - deep, 15, height), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape).Value.Shape;

    private static Edge Foot(Shape shape) => Assert.Single(shape.AllEdges(), static e => e.AllVertices().Length == 2
        && e.AllVertices().All(static v => Math.Abs(v.Point.X - 5) + Math.Abs(v.Point.Z - 5) < 1e-6));

    // The volumes are of what the ball can't reach, integrated on a grid apart from the kernel, good to 0.02
    [Theory]
    [InlineData(14, 6, 9729.122)]
    [InlineData(14, 8, 9894.743)]
    [InlineData(12, 5, 9653.516)]
    [InlineData(10.5, 3, 9553.736)]
    public void A_round_over_a_holes_mouth_is_the_balls_and_says_where_it_rests(double height, double radius, double volume)
    {
        Shape part = Holed(height);
        Result<ShapeWithHistory<Shape>> made = part.Fillet([new EdgeFillet(Foot(part), radius)]);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value, 0.03);
        Diagnostic said = Assert.Single(made.Diagnostics);
        Assert.Equal(FilletDiagnostics.RestsOnRim, said.Code);
        Assert.Equal(Severity.Info, said.Severity);
        Assert.Contains($"The fillet with a radius of {radius} on the edge at (5, 15, 5) rests on the rim of the hollow at (5, ", said.Message, StringComparison.Ordinal);
        Assert.NotEmpty(said.Shapes);
    }

    [Fact]
    public void A_pockets_rim_is_said_too()
    {
        Shape part = Holed(14, deep: 3);
        Assert.Equal(FilletDiagnostics.RestsOnRim, Assert.Single(part.Fillet([new EdgeFillet(Foot(part), 8)]).Diagnostics).Code);
    }

    // The hole's rim is 5 above the floor's inside edge
    [Theory]
    [InlineData(3)]
    [InlineData(5)]
    [InlineData(5.0000001)]
    public void One_that_is_clear_of_the_hole_or_only_grazes_it_says_nothing(double radius)
    {
        Shape part = Holed(14);
        Result<ShapeWithHistory<Shape>> made = part.Fillet([new EdgeFillet(Foot(part), radius)]);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.Empty(made.Diagnostics);
    }
}
