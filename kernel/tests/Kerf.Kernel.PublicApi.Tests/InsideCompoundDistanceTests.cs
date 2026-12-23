// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A shape inside a solid that a compound holds is no distance from the compound, as from the solid itself (decision 82451):
/// OCCT looks for a solid's inside only where the shape given is itself a solid, so the distance was to the outer's skin.
/// </summary>
public class InsideCompoundDistanceTests
{
    private static Shape At(Shape shape, double x, double y, double z) => shape.Moved(Placement.At(new Point3D(x, y, z)));

    private static Shape Box(double size, double x, double y, double z) => At(Primitives.Box(size, size, size).Value.Shape, x, y, z);

    private static Shape Cylinder(double radius, double height, double x, double y, double z) => At(Primitives.Cylinder(radius, height).Value.Shape, x, y, z);

    private static Shape Together(params Shape[] shapes) => Compound.Create(shapes);

    private static Shape Point(double x, double y, double z) => Vertex.VertexAt(new Point3D(x, y, z));

    // The cylinder of 30 × 80 of issue 146, and the one of 4 × 10 inside it, 26 from its side
    private static Shape Outer => Cylinder(30, 80, 0, 0, 0);

    private static Shape Inner => Cylinder(4, 10, 0, 0, 30);

    private static void Inside(Shape a, Shape b)
    {
        foreach ((Shape one, Shape other) in new[] { (a, b), (b, a) })
        {
            Result<DistanceResult> result = one.Distance(other);
            Assert.Empty(result.Diagnostics);
            Assert.Equal(0, result.Value.Value);
            Assert.True(result.Value.IsInside);
        }
    }

    private static void Apart(double expected, Shape a, Shape b)
    {
        foreach ((Shape one, Shape other) in new[] { (a, b), (b, a) })
        {
            Result<DistanceResult> result = one.Distance(other);
            Assert.Empty(result.Diagnostics);
            Assert.Equal(expected, result.Value.Value, 9);
            Assert.False(result.Value.IsInside);
        }
    }

    [Fact]
    public void A_shape_inside_a_compounds_solid_is_inside_it()
    {
        Inside(Together(Outer), Inner);
        Inside(Together(Outer), Together(Inner));
        Inside(Together(Together(Box(5, 200, 0, 0)), Together(Together(Outer))), Inner);
        Inside(Together(Box(10, 100, 0, 0), Outer, Box(5, -200, 0, 0)), Inner);
        Inside(At(Together(Outer), 500, -20, 3), At(Inner, 500, -20, 3));
        var mirror = new Placement(Transform3D.Mirror(new Frame3D(new Point3D(100, 0, 0), new Direction3D(1, 0.3, 0.2))));
        Inside(Together(Outer).Moved(mirror), Inner.Moved(mirror));
        Apart(Outer.Moved(mirror).Distance(Inner).Value.Value, Together(Outer).Moved(mirror), Inner);
        // Loose faces beside the solid, and faces alone, which enclose nothing
        Inside(Together([.. Box(10, 100, 0, 0).AllFaces(), Outer]), Inner);
        Apart(26, Together([.. Outer.AllFaces()]), Inner);
    }

    [Fact]
    public void The_point_inside_is_the_solution()
    {
        DistanceSolution found = Together(Outer).Distance(Point(1, 2, 40)).Value.Solutions[0];
        Assert.Equal(new Point3D(1, 2, 40), found.PointOnA);
        Assert.Equal(new Point3D(1, 2, 40), found.PointOnB);
    }

    [Fact]
    public void One_of_several_inner_shapes_inside_is_enough()
    {
        Inside(Together(Outer), Together(Cylinder(4, 10, 0, 0, 200), Inner));
        Inside(Outer, Together(Cylinder(4, 10, 0, 0, 200), Inner));
    }

    [Fact]
    public void Round_shapes_with_only_a_seams_vertices_are_found()
    {
        Inside(Together(Outer), At(Primitives.Sphere(5).Value.Shape, 0, 0, 40));
        Inside(Together(Outer), At(ShapeFactory.Circle(new Circle3D(Frame3D.XY, 5)).Value, 0, 0, 40));
        Inside(Together(Outer), At(Primitives.Torus(10, 2).Value.Shape, 0, 0, 40));
    }

    [Fact]
    public void A_shape_in_a_cavity_is_not_inside()
    {
        Shape hollow = BooleanOperations.Cut(Outer, Cylinder(10, 40, 0, 0, 20)).Value.Shape;
        Apart(6, Together(hollow), Inner);
        Inside(Together(hollow), Cylinder(2, 5, 20, 0, 30));
        // The cavity filled by another solid of the compound
        Inside(Together(hollow, Cylinder(10, 40, 0, 0, 20)), Inner);
    }

    [Fact]
    public void Shapes_that_overlap_touch_or_stand_apart_are_as_bare_solids()
    {
        Shape box = Together(Box(10, 0, 0, 0));
        Inside(box, Together(Box(10, 5, 5, 5)));
        Apart(0, box, Together(At(Primitives.Box(2, 2, 30).Value.Shape, 4, 4, -10)));
        Apart(0, box, Together(Box(3, 2, 2, 10)));
        Apart(2, box, Together(Box(3, 2, 2, 12)));
        Inside(box, Point(5, 5, 5e-4));
        Apart(5e-4, box, Point(5, 5, -5e-4));
        // In the solid's box and out of the solid
        Apart(Math.Sqrt(3 * 13 * 13) - 15, Together(At(Primitives.Sphere(15).Value.Shape, 0, 0, 0)), Point(13, 13, 13));
        // Within the allowance of 0 where it reads as on the boundary, as against a bare solid (decision 2795)
        DistanceResult near = box.Distance(Point(1.1e-7, 1.1e-7, 1.1e-7)).Value;
        Assert.True(near.Value <= near.Uncertainty);
    }

    [Fact]
    public void Each_solid_of_a_composite_solid_has_an_inside()
    {
        // OCCT classifies it whole, which finds the first solid's inside only
        Shape both = CompositeSolid.Create([(Solid)Box(10, 0, 0, 0), (Solid)Box(10, 10, 0, 0)]);
        foreach (Shape shape in new[] { both, Together(both) })
        {
            Inside(shape, Point(5, 5, 5));
            Inside(shape, Point(15, 4, 3));
            Apart(5, shape, Point(25, 5, 5));
        }
    }

    [Fact]
    public void A_solid_without_faces_holds_nothing()
    {
        Apart(10, Together(Solid.Create([]), Box(10, 0, 0, 0)), Point(20, 5, 5));
    }

    public static TheoryData<string> Kinds => ["forward", "reversed", "shell reversed", "half-space", "ball inside out", "cylinder turned", "mirrored", "scaled"];

    /// <summary>
    /// A compound answers as its solid does, for points about it near and far: for one inside out or a half-space, whose inside
    /// reaches past its faces' box, too.
    /// </summary>
    [Theory]
    [MemberData(nameof(Kinds))]
    public void A_compound_answers_as_its_solid(string kind)
    {
        Shape box = Box(10, 0, 0, 0);
        Shape solid = kind switch
        {
            "forward" => box,
            "reversed" => box.Reversed(),
            "shell reversed" => Solid.Create([(Shell)box.AllShells()[0].AsShape().Reversed()]),
            "half-space" => Solid.HalfSpace(box.AllFaces()[0], new Point3D(50, 5, 5)).Value.Shape,
            "ball inside out" => Solid.Create([(Shell)Primitives.Sphere(6).Value.Shape.AllShells()[0].AsShape().Reversed()]),
            "cylinder turned" => Cylinder(4, 12, 0, 0, 0).Transformed(Transform3D.Rotation(new Axis3D(Point3D.Origin, new Direction3D(1, 2, 0.5)), Angle.FromRadians(0.7))).Value.Shape,
            "mirrored" => Cylinder(4, 12, 1, 2, 3).Transformed(Transform3D.Mirror(new Frame3D(new Point3D(3, 0, 0), new Direction3D(1, 0.3, 0.2)))).Value.Shape,
            _ => box.Transformed(Transform3D.Scale(Point3D.Origin, 1.5)).Value.Shape,
        };
        Shape compound = Together(solid);
        var random = new Random(146);
        int inside = 0;
        for (int i = 0; i < 60; i++)
        {
            double reach = i % 3 == 0 ? 200 : 15;
            Shape point = Point((random.NextDouble() - 0.4) * reach, (random.NextDouble() - 0.4) * reach, (random.NextDouble() - 0.4) * reach);
            DistanceResult bare = solid.Distance(point).Value, held = compound.Distance(point).Value;
            Assert.Equal(bare.IsInside, held.IsInside);
            Assert.Equal(bare.Value, held.Value, 12);
            Assert.Equal(bare.Uncertainty, held.Uncertainty, 12);
            inside += held.IsInside ? 1 : 0;
        }

        Assert.InRange(inside, 1, 59);
    }

    [Fact]
    public void Of_many_solids_the_one_that_holds_the_point_is_found()
    {
        Shape cube = Box(6, 0, 0, 0);
        Shape many = Together([.. from x in Enumerable.Range(0, 5) from y in Enumerable.Range(0, 5) from z in Enumerable.Range(0, 5) select At(cube, 10 * x, 10 * y, 10 * z)]);
        Inside(many, Box(2, 32, 12, 42));
        Apart(1, many, Box(2, 37, 12, 42));
        Apart(954, many, Box(2, 1000, 12, 42));
    }
}
