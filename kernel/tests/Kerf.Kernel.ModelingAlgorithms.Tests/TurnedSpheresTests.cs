// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The inputs of a Boolean with their spheres turned (decision 2820): a sphere whose pole lies on the other input within ten
/// times their tolerances is remade on its sphere turned, the same solid, its poles as far from the other input as they go.
/// </summary>
public class TurnedSpheresTests
{
    private static Shape Sphere(double r, double x, double y, double z) => Solid.Sphere(r, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ)).Value.Shape;

    private static Direction3D Axis(Shape shape)
    {
        Face face = shape.SubShapes<Face>().Single(f => Tool.Surface(f) is SphericalSurface);
        return ((SphericalSurface)Tool.Surface(face)!).Axis.Direction;
    }

    // Spheres of radius 100, 1e-3 apart along x (OCCT #1766): both turned to the one axis along the move, each valid, of its
    // volume, with its seam and two poles, and the history from each sphere's face to its turned one
    [Fact]
    public void Spheres_whose_poles_lie_on_each_other_are_turned_to_the_line_of_the_move()
    {
        Shape a = Sphere(100, 0, 0, 0), b = Sphere(100, 1e-3, 0, 0);
        (Shape[] arguments, Shape[] tools, ShapeHistory history) = TurnedSpheres.Turn([a], [b], 0)!.Value;
        foreach ((Shape before, Shape after) in new[] { (a, arguments[0]), (b, tools[0]) })
        {
            Assert.True(after.Validate().IsValid);
            Assert.Equal(before.IntegrateVolume().Value, after.IntegrateVolume().Value, 1e-9 * before.IntegrateVolume().Value);
            Assert.True(Axis(after).IsParallel(Direction3D.UnitX, Angle.FromRadians(1e-12)), Axis(after).ToString());
            Face face = after.SubShapes<Face>().Single();
            Assert.Equal(2, face.SubShapes<Edge>().Count(e => Tool.Degenerated(e)));
            Assert.Single(face.SubShapes<Edge>().Where(e => !Tool.Degenerated(e)).Select(e => (Shape)e).Distinct(ShapeHasher.Instance));
            Assert.Contains(history.Modified(before.SubShapes<Face>().Single()), f => f.IsSame(face));
        }
        Assert.True(Axis(arguments[0]).IsEqual(Axis(tools[0]), Angle.FromRadians(0)));
    }

    // A sphere cut by a plane, its face bounded by the plane's circle: the circle is cut where the new seam crosses it, the face
    // remade with the seam's pieces inside it and the pole it holds
    [Fact]
    public void A_sphere_cut_by_a_plane_is_turned_with_its_circle()
    {
        Shape slab = Solid.Box(new Point3D(-200, -200, 50), new Point3D(200, 200, 200)).Value.Shape;
        Shape a = BooleanOperations.Cut([Sphere(100, 0, 0, 0)], [slab]).Value.Shape;
        Shape b = BooleanOperations.Cut([Sphere(100, 1e-4, 0, 0)], [slab]).Value.Shape;
        (Shape[] arguments, Shape[] tools, _) = TurnedSpheres.Turn([a], [b], 0)!.Value;
        foreach ((Shape before, Shape after) in new[] { (a, arguments[0]), (b, tools[0]) })
        {
            Assert.True(after.Validate().IsValid);
            Assert.Equal(before.IntegrateVolume().Value, after.IntegrateVolume().Value, 1e-9 * before.IntegrateVolume().Value);
            Assert.Equal(before.IntegrateArea().Value, after.IntegrateArea().Value, 1e-9 * before.IntegrateArea().Value);
            Assert.True(Axis(after).IsParallel(Direction3D.UnitX, Angle.FromRadians(1e-12)));
            Assert.True(after.SubShapes<Edge>().All(e => e.Tolerance <= 1e-7));
        }
    }

    // Nothing is turned where no pole lies on the other input: spheres 1e-2 apart along their diagonal, a block cut by a ball at
    // its corner (its poles off the block's edges), a ball over a block's face, its pole 1e-5 off (a hundred times the tolerances)
    [Fact]
    public void Spheres_whose_poles_lie_off_the_other_input_are_not_turned()
    {
        double s = 1e-2 / Math.Sqrt(3);
        Shape block = Solid.Box(40, 40, 20).Value.Shape;
        Assert.Null(TurnedSpheres.Turn([Sphere(100, 0, 0, 0)], [Sphere(100, s, s, s)], 0));
        Assert.Null(TurnedSpheres.Turn([block], [Sphere(8, 37, 38, 18)], 0));
        Assert.Null(TurnedSpheres.Turn([block], [Sphere(5, 20, 20, 25 + 1e-5)], 0));
        Assert.False(TurnedSpheres.HasPoles([block]));
        Assert.True(TurnedSpheres.HasPoles([block, Sphere(1, 0, 0, 0)]));
    }
}
