// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A closed loft, its last section the first's own wire, where the sections have different numbers of edges (decision
/// 2951; OCCT #1783, upstream's f24a3e5ecc). 8.0.1 matched the sections into a cycle of edge history and recursed for
/// ever: a stack overflow, which kills the process and can't be caught. Each loft is built, valid, and measured two ways.
/// </summary>
public class ClosedLoftTests
{
    // Upstream's capsule: two half circles of radius 5 joined by two lines 10 long, in the plane z = 0
    private static Wire Capsule(double x)
    {
        var left = new Circle3D(new Frame3D(new Point3D(x, 0, 0), Direction3D.UnitZ, Direction3D.UnitX), 5);
        var right = new Circle3D(new Frame3D(new Point3D(x + 10, 0, 0), Direction3D.UnitZ, Direction3D.UnitX), 5);
        return ShapeFactory.FromEdgesInAnyOrder([
            ShapeFactory.Arc(left, Angle.FromRadians(0.5 * Math.PI), Angle.FromRadians(1.5 * Math.PI)).Value,
            ShapeFactory.Line(new Point3D(x, -5, 0), new Point3D(x + 10, -5, 0)).Value,
            ShapeFactory.Arc(right, Angle.FromRadians(1.5 * Math.PI), Angle.FromRadians(2.5 * Math.PI)).Value,
            ShapeFactory.Line(new Point3D(x + 10, 5, 0), new Point3D(x, 5, 0)).Value]).Value;
    }

    private static Wire UprightCircle() =>
        ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(50, 0, 15), Direction3D.UnitX, new Direction3D(0, 0, -1)), 3)).Value]).Value;

    // The volume of a mesh of the shape, a measure independent of the integration over its faces: inside it, by about 1e-3
    // of the capsule ring's 13798.107 at this deflection (5.5e-5 at 1e-3, which takes 100 s)
    private static double MeshVolume(Shape shape) =>
        shape.Mesh(new MeshOptions { LinearDeflection = 0.02, AngularDeflection = Angle.FromRadians(0.1) }).Value
              .ToTriangleMesh()!.Measure(Dimension.Volume).Value.Mass;

    [Fact]
    public void Upstreams_capsule_ring_builds_valid_with_the_history_of_its_first_section()
    {
        Wire first = Capsule(0);
        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft([first, UprightCircle(), Capsule(90), first], new LoftOptions { MaxDegree = 5 });

        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Shape made = loft.Value.Shape;
        Assert.True(made.Validate().IsValid);
        // Every edge of the first section generates faces (upstream's gtest)
        foreach (Edge edge in first.SubShapes<Edge>())
        {
            IReadOnlyList<Shape> generated = loft.Value.History.Generated(edge);
            Assert.NotEmpty(generated);
            Assert.All(generated, face => Assert.Equal(ShapeKind.Face, face.Type));
        }
        double volume = made.IntegrateVolume().Value;
        Assert.True(volume > 0);
        Assert.Equal(13798.107, volume, 1e-2);
        Assert.Equal(volume, MeshVolume(made), volume * 3e-3);
    }

    [Fact]
    public void Without_a_maximum_degree_the_capsule_ring_is_the_same()
    {
        Wire first = Capsule(0);
        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft([first, UprightCircle(), Capsule(90), first]);

        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Assert.True(loft.Value.Shape.Validate().IsValid);
        Assert.Equal(13798.107, loft.Value.Shape.IntegrateVolume().Value, 1e-2);
    }

    // The same sections ending on a copy of the first, not the first itself, aren't closed: the loft is open there, and it
    // crosses itself, which is said
    [Fact]
    public void Ending_on_a_copy_of_the_first_section_crosses_itself_and_says_so()
    {
        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft([Capsule(0), UprightCircle(), Capsule(90), Capsule(0)], new LoftOptions { MaxDegree = 5 });

        Assert.True(loft.IsFailure);
        Assert.Equal("construction.loft-folds", loft.Error!.Code.Value);
    }

    // A ring of square sections (r 10 to 14, z -2 to 2) in n planes through the z axis, one of them with a side cut in
    // two: ruled, each piece between neighbouring sections is a solid of flat faces, so the ring's volume is exact,
    // n sin(2 pi / n) (14² - 10²) 2
    [Theory]
    [InlineData(3, 1)]
    [InlineData(4, 2)]
    [InlineData(5, 0)]
    public void A_ruled_ring_of_squares_closed_on_its_first_section_has_its_exact_volume(int n, int cut)
    {
        Wire Square(int k)
        {
            double t = 2 * Math.PI * k / n, c = Math.Cos(t), s = Math.Sin(t);
            Point3D at(double r, double z) => new(r * c, r * s, z);
            return k == cut
                ? Wire.Polygon([at(10, -2), at(14, -2), at(14, -0.5), at(14, 2), at(10, 2)], closed: true).Value
                : Wire.Polygon([at(10, -2), at(14, -2), at(14, 2), at(10, 2)], closed: true).Value;
        }
        var sections = new List<Shape>();
        for (int k = 0; k < n; k++)
        {
            sections.Add(Square(k));
        }
        sections.Add(sections[0]);

        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft(sections, new LoftOptions { Ruled = true });

        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Assert.True(loft.Value.Shape.Validate().IsValid);
        Assert.Equal(n * Math.Sin(2 * Math.PI / n) * (14 * 14 - 10 * 10) * 2, loft.Value.Shape.IntegrateVolume().Value, 1e-6);
    }
}
