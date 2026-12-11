// Ported from build123d tests/test_direct_api/test_empty_shapes.py. build123d's Box(1, 1, 1) is a Part and
// Rectangle(1, 1) a Sketch, so they are written here as a Part around a centred box solid and a Sketch around
// Face.MakeRect. Omitted:
// - test_setting_wrapped_to_none_empties: shapes are immutable.
// - test_is_null_is_deprecated: is_null is IsEmpty, without a deprecated alias.
// - TestEmptyShapeCopying: copy.copy, copy.deepcopy and pickle have no counterpart (shapes are immutable).
// - test_moving_keeps_the_zero's move/locate "is" checks: those are mutators; the copies are checked instead.
// - test_face_without_a_surface's uv_face: phase 7.
// - test_a_boolean_that_leaves_nothing_returns_a_typed_zero's _bool_op_list checks: the method is private.
// - TestEmptyShapeBuilders: builders aren't ported yet.
// - test_split_sides_that_have_nothing's last check (Box.split is a Part): the split here is always a list.
// - TestEmptyShapeExport: the exporters aren't ported yet.
// - test_a_kernel_empty_is_the_zero_of_any_class's Face(empty): the Face constructor takes a TopoDS_Face, and
//   Shape.Cast is static, so Solid.cast's class-specific result is checked through the internal CastLike.
using Ops = Kerf.Modeling.Operations;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

file static class Zeros
{
    // Each class with its zero and its dimension
    public static readonly (Type Class, Func<IShape> Zero, int? Dim)[] Classes =
    [
        (typeof(Vertex), () => default(Vertex), 0),
        (typeof(Edge), () => default(Edge), 1),
        (typeof(Wire), () => default(Wire), 1),
        (typeof(Face), () => default(Face), 2),
        (typeof(Shell), () => default(Shell), 2),
        (typeof(Solid), () => default(Solid), 3),
        (typeof(Compound), () => default(Compound), null),
        (typeof(Part), () => new Part(), 3),
        (typeof(Sketch), () => new Sketch(), 2),
        (typeof(Curve), () => new Curve(), 1),
    ];

    public static Solid Box(double l, double w, double h) => global::Kerf.Construction.Primitives.Box(l, w, h, Frame3D.At(new Point3D(-l / 2, -w / 2, -h / 2))).Value.Shape;

    public static Part BoxPart(double l, double w, double h) => new([Box(l, w, h)]);

    public static Sketch Rectangle(double w, double h) => new([global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-w * 0.5, w * 0.5), new Interval(-h * 0.5, h * 0.5)), checkResult: true).Value]);
}

public class EmptyShapeDefinitionTests
{
    // The no-argument constructor of every class is its zero

    [Fact]
    public void WhatAZeroIs()
    {
        foreach (var (cls, make, dim) in Zeros.Classes)
        {
            var zero = make();
            Assert.IsType(cls, zero);
            Assert.True(zero.IsEmpty);
            Assert.Equal(dim, zero.Dim);
        }
    }

    [Fact]
    public void ShapeTypeIsTheClass()
    {
        Assert.Equal(ShapeKind.Solid, default(Solid).ShapeType);
        Assert.Equal(ShapeKind.Face, default(Face).ShapeType);
        Assert.Equal(ShapeKind.Vertex, default(Vertex).ShapeType);
        Assert.Equal(ShapeKind.Compound, new Part().ShapeType);
    }

    [Fact]
    public void VertexZeroIsNotTheOrigin()
    {
        Assert.True(default(Vertex).IsEmpty);
        Assert.False(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)).IsEmpty);
        Assert.Equal(0, global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)).X);
    }

    [Fact]
    public void EveryZeroHasARepr()
    {
        Assert.Equal("Vertex()", default(Vertex).Describe());
        foreach (var (_, make, _) in Zeros.Classes)
            Assert.NotNull(make().ToString());
    }

    [Fact]
    public void AKernelEmptyIsTheZeroOfAnyClass()
    {
        var empty = (global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape - global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape);
        Assert.True((empty).IsEmpty);
        Check.Is<Solid>((empty));
        Assert.True((empty).IsEmpty);
        Check.Is<Compound>((empty));
    }
}

public class EmptyShapeEqualityTests
{
    [Fact]
    public void ZerosOfOneClassAreEqual()
    {
        foreach (var (_, make, _) in Zeros.Classes)
        {
            Assert.True(make().IsSame(make()));
            Assert.Equal(make().GetHashCode(), make().GetHashCode());
        }
    }

    [Fact]
    public void ZerosOfDifferentClassesAreNot()
    {
        // Objects' classes differ; kernel shapes' zeros are all the one nothing, which has no type
        Assert.False(new Part().Equals(new Sketch()));
    }

    [Fact]
    public void AZeroIsNotAShape()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        Check.NotSame(default(Solid), box);
        Check.NotSame(box, default(Solid));
    }
}

public class EmptyShapePlacementTests
{
    // Nothing is nothing wherever it is put

    [Fact]
    public void MovingKeepsTheZero()
    {
        var loc = Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30));
        foreach (var (cls, make, _) in Zeros.Classes)
        {
            var zero = make().AsShape();
            Shape[] placed =
            [
                zero.Moved(loc),
                zero.Located(loc),
                loc * zero,
                Frame3D.XZ * zero,
                zero.Rotated(Axis3D.ZAxis, Angle.FromDegrees(30)),
                zero.Translated(new Vector3D(1, 2, 3)),
                zero.Mirrored(Frame3D.XY),
                zero.Scaled(2),
            ];
            foreach (var p in placed)
            {
                Assert.True(p.IsEmpty);
            }
        }
    }

    [Fact]
    public void AZeroHasNoPlace()
    {
        foreach (var (_, make, _) in Zeros.Classes)
        {
            Assert.Contains("no placement", Assert.Throws<InvalidOperationException>(() => make().Placement).Message);
            Assert.Contains("no position", Assert.Throws<InvalidOperationException>(() => make().Position).Message);
            Assert.Contains("no center", Assert.Throws<InvalidOperationException>(() => make().Center()).Message);
        }
    }
}

public class EmptyShapeQueriesTests
{
    [Fact]
    public void SelectorsFindNothing()
    {
        foreach (var (_, make, _) in Zeros.Classes)
        {
            var zero = make();
            Assert.Empty(zero.Vertices());
            Assert.Empty(zero.Edges());
            Assert.Empty(zero.Wires());
            Assert.Empty(zero.Faces());
            Assert.Empty(zero.Shells());
            Assert.Empty(zero.Solids());
            Assert.Empty(zero.TopLevelShapes());
        }
    }

    [Fact]
    public void AmountsAreZero()
    {
        foreach (var (_, make, _) in Zeros.Classes)
        {
            var zero = make();
            Assert.Equal(0, zero.Volume);
            Assert.Equal(0, zero.Area);
            Assert.Equal((0.0, 0.0, 0.0), zero.StaticMoments);
            Assert.Equal(3, zero.MatrixOfInertia.Length);
            Assert.All(zero.MatrixOfInertia, row => Assert.Equal<double>([0.0, 0.0, 0.0], row));
        }
    }

    [Fact]
    public void DirectionsRaise()
    {
        Assert.Contains("no principal axes",
                        Assert.Throws<InvalidOperationException>(() => default(Solid).PrincipalProperties).Message);
        Assert.Contains("no radius of gyration",
                        Assert.Throws<InvalidOperationException>(() => default(Solid).RadiusOfGyration(Axis3D.ZAxis)).Message);
    }

    [Fact]
    public void BoundingBoxIsEmpty()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.BoxWithWarnings();
        static (double, double, double) Size(BoundingBox b) => (b.Size.X, b.Size.Y, b.Size.Z);
        foreach (var (_, make, _) in Zeros.Classes)
        {
            var empty = make().BoxWithWarnings();
            Assert.True(empty.IsEmpty);
            Assert.Equal((0.0, 0.0, 0.0), Size(empty));
            // The bounding box of nothing adds nothing
            Assert.Equal((1.0, 1.0, 1.0), Size(box.Union(empty)));
            Assert.Equal((1.0, 1.0, 1.0), Size(empty.Union(box)));
        }
        Assert.False(box.IsEmpty);
    }

    [Fact]
    public void Validity()
    {
        foreach (var (_, make, _) in Zeros.Classes)
        {
            Assert.True(make().IsValid);
            Assert.True(make().AsShape().Clean().IsEmpty);
            Assert.True(make().AsShape().Fix().IsEmpty);
        }
    }
}

public class EmptyShapeAlgebraTests
{
    // The zero is the identity for + and absorbs - and &

    private static (Type Class, Func<Shape> Zero, Shape Other)[] Others() =>
    [
        (typeof(Vertex), () => default(Vertex), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3))),
        (typeof(Edge), () => default(Edge), global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value),
        (typeof(Wire), () => default(Wire), global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value),
        (typeof(Face), () => default(Face), global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value),
        (typeof(Solid), () => default(Solid), global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape),
        (typeof(Part), () => new Part(), Zeros.BoxPart(1, 1, 1)),
        (typeof(Sketch), () => new Sketch(), Zeros.Rectangle(1, 1)),
        (typeof(Curve), () => new Curve(), new Curve() + global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value),
    ];

    private static (double, double, double) Size(Shape shape) =>
        (shape.Volume, shape.Area, shape.Edges().Sum(e => e.Length));

    [Fact]
    public void IdentityForAddition()
    {
        foreach (var (cls, zero, other) in Others())
        {
            if (cls == typeof(Vertex))
                continue;   // Vertex + is vector arithmetic
            // Adding nothing gives the shape itself back
            Check.Same(other, other + zero());
            Check.Same(other, other - zero());
            // Nothing plus the shape is the shape's geometry, in a shape of the same dimension
            var total = zero() + other;
            Assert.Equal(other.Dim, total.Dim);
            Assert.Equal(Size(other), Size(total));
            Assert.True((zero() + zero()).IsEmpty);
        }
    }

    [Fact]
    public void Absorption()
    {
        foreach (var (cls, zero, other) in Others())
        {
            if (cls == typeof(Vertex))
                continue;   // Vertex - and & are not boolean operations
            foreach (var result in new[] { zero() - other, zero() & other, other & zero() })
            {
                Assert.True(result.IsEmpty);
            }
        }
    }

    [Fact]
    public void AnUntypedEmptyCompoundIsTheIdentityForAnything()
    {
        var box = Zeros.BoxPart(1, 1, 1);
        Assert.Equal(Size(box), Size(default(Compound) + box));
        Assert.Equal(Size(Zeros.Rectangle(1, 1)), Size(default(Compound) + Zeros.Rectangle(1, 1)));
        Assert.True((default(Compound) - box).IsEmpty);
        Assert.True((default(Compound) & box).IsEmpty);
    }

    [Fact]
    public void ABooleanThatLeavesNothingReturnsATypedZero()
    {
        var box = Zeros.BoxPart(1, 1, 1);
        var apart = Placement.Translation(5, 0, 0) * Zeros.BoxPart(1, 1, 1);
        // An object's zero keeps its class; a kernel shape's zero is the default shape, which has none
        (IShape Result, Type Class, int? Dim)[] cases =
        [
            (box - box, typeof(Part), 3),
            (box & apart, typeof(Part), 3),
            (global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape - global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, typeof(Shape), null),
            (Zeros.Rectangle(1, 1) - Zeros.Rectangle(1, 1), typeof(Sketch), 2),
            (global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value & Placement.Translation(5, 0, 0) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value, typeof(Shape), null),
        ];
        foreach (var (result, cls, dim) in cases)
        {
            Assert.True(result.IsEmpty);
            Assert.IsType(cls, result);
            Assert.Equal(dim, result.Dim);
        }
        // And the zero carries on through the next operation
        Assert.True(((box - box) - apart).IsEmpty);
        Assert.True(((box - box) & apart).IsEmpty);
        Check.AlmostEqual(1, ((box - box) + apart).Volume, 5);
    }

    [Fact]
    public void IntersectFindsNothingAsAnEmptyList()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var apart = Placement.Translation(5, 0, 0) * global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        Assert.Empty(box.Intersect(apart));
        Assert.Empty(box.Intersect(default(Solid)));
        Assert.Empty(default(Solid).Intersect(box));
        Assert.Empty(box.Intersect());
        Assert.Single(box.Intersect(box));
    }

    [Fact]
    public void FuseCutAndIntersectMethods()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        Check.Same(box, box.Fuse(default(Solid)));
        Check.Same(box, box.Cut(default(Solid)));
        Check.Same(box, default(Solid).Fuse(box));
        Assert.True(default(Solid).Cut(box).IsEmpty);
    }
}

public class EmptyShapeGeometryQueriesTests
{
    // What needs real geometry says so; what asks about its kind says null

    [Fact]
    public void VertexHasNoCoordinates()
    {
        Func<double>[] coordinates = [() => default(Vertex).X, () => default(Vertex).Y, () => default(Vertex).Z];
        foreach (var coordinate in coordinates)
            Assert.Contains("empty Vertex has no position",
                            Assert.Throws<InvalidOperationException>(() => coordinate()).Message);
        // Its point, which the arithmetic of positions reads since VertexOperators went (decision 3112), throws too
        Assert.Throws<InvalidOperationException>(() => default(Vertex).Point);
    }

    [Fact]
    public void FaceWithoutASurface()
    {
        Action[] asked = [() => default(Face).AsSurface(), () => default(Face).OuterWire(), () => default(Face).NormalAt()];
        foreach (var ask in asked)
            Assert.Contains("An empty Face has no", Assert.Throws<InvalidOperationException>(ask).Message);
        Assert.Contains("An empty Face has no center",
                        Assert.Throws<InvalidOperationException>(() => default(Face).CenterPlacement).Message);
        Assert.Empty(default(Face).InnerWires());
    }

    [Fact]
    public void ProbesOfAKindAnswerNone()
    {
        var empty = default(Face);
        Assert.Null(empty.PolygonKind);
        Assert.False(empty.TryGetPlane(out _));
        Assert.Null(empty.Length);
        Assert.Null(empty.Width);
        Assert.Null(empty.Radius);
        Assert.Null(empty.AxisOfRotation);
        Assert.Null(default(Edge).CommonPlane());
        Assert.Null(default(Wire).CommonPlane());
    }

    [Fact]
    public void NothingMeetsNothing()
    {
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        foreach (var zero in new Shape[] { default(Edge), default(Wire), default(Face), default(Shell) })
        {
            Assert.Empty(zero.Intersect(line));
            Assert.Empty(line.Intersect(zero));
        }
    }

    [Fact]
    public void OrientedBoundingBoxOfNothing()
    {
        var box = default(Solid).OrientedBoxOf();
        Assert.True(box.IsEmpty);
        Assert.Equal((0.0, 0.0, 0.0), (box.Size.X, box.Size.Y, box.Size.Z));
        Assert.Equal(Frame3D.XY, box.Frame);
        Assert.False(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.OrientedBounds().Value.IsEmpty);
    }
}

public class EmptyShapeOperationsTests
{
    // An operation on nothing gives nothing, of the dimension it would make

    [Fact]
    public void OperationsOnAZero()
    {
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        (string Name, Func<IShape> Operation, Type Class)[] cases =
        [
            ("extrude", () => Ops.Extrude(new Sketch(), 1).Value, typeof(Part)),
            ("revolve", () => Ops.Revolve(new Sketch(), Axis3D.XAxis).Value, typeof(Part)),
            ("offset part", () => Ops.Offset(new Part(), 1).Value, typeof(Part)),
            ("offset sketch", () => Ops.Offset(new Sketch(), 1).Value, typeof(Sketch)),
            ("mirror", () => Ops.Mirror(new Part(), Frame3D.XY), typeof(Part)),
            ("scale", () => Ops.Scale(new Part(), 2), typeof(Part)),
            ("split", () => Ops.Split(new Part(), Frame3D.XY).Value, typeof(Part)),
            ("project", () => Ops.Project(default(Face), Frame3D.XY).Value, typeof(Assembly)),   // a null shape has no dimension
            ("section", () => Ops.Section(new Part(), Frame3D.XY).Value, typeof(Sketch)),
            ("thicken", () => Ops.Thicken(new Sketch(), 1).Value, typeof(Part)),
            ("sweep", () => Ops.Sweep(new Sketch(), line).Value.Shape, typeof(Part)),
            ("loft", () => Ops.Loft([default(Face), default(Face)]).Value, typeof(Part)),
            ("make_face", () => Ops.FillOutline(new Curve()).Value, typeof(Sketch)),
            ("make_hull", () => Ops.ConvexHull(new Curve().Edges()).Value, typeof(Sketch)),
            ("trace", () => Ops.Trace(new Curve(), 1).Value, typeof(Sketch)),
            ("bounding_box", () => Ops.BoundingBox(new Part()).Value, typeof(Part)),
        ];
        foreach (var (name, operation, cls) in cases)
        {
            var result = operation();
            Assert.True(cls == result.GetType(), $"{name} gave a {result.GetType().Name}");
            Assert.True(result.IsEmpty, $"{name} gave something");
        }
    }

    [Fact]
    public void AnEmptySectionIsNoSection()
    {
        // a loft through one real section and one empty one has one section
        var e = Assert.Throws<ArgumentException>(() => Ops.Loft([new Rectangle(1, 1), default(Face)]));
        Assert.Contains("More than one", e.Message);
    }

    [Fact]
    public void OperationsThatNeedSomething()
    {
        Assert.Contains("empty path", Assert.Throws<ArgumentException>(() => Ops.Sweep(new Rectangle(1, 1), new Curve())).Message);
        Assert.Contains("empty tool",
                        Assert.Throws<ArgumentException>(() => global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Split(default(Face))).Message);
    }

    [Fact]
    public void SplitSidesThatHaveNothing()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var beyond = Frame3D.XY.Offset(5);
        Assert.Empty(box.Split(beyond));
        var (top, bottom) = box.SplitBoth(beyond);
        Assert.Empty(top);
        Check.AlmostEqual(1, bottom.Sum(s => s.Volume), 5);
        Assert.Empty(default(Solid).Split(beyond));
        Assert.Empty(default(Solid).Split(beyond, Keep.All));
    }

    [Fact]
    public void SplitByPerimeterOutsideTheFace()
    {
        var face = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        var elsewhere = Placement.Translation(10, 0, 0) * global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value;
        Assert.True(face.SplitByPerimeter(elsewhere, Keep.Inside).IsEmpty);
        Assert.True(default(Face).SplitByPerimeter(global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value, Keep.Inside).IsEmpty);
    }

    [Fact]
    public void TrimAndCommonVertexFindNothing()
    {
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var apart = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 5, 0), new Point3D(1, 5, 0)).Value;
        Assert.True(line.TrimToOther(apart).IsEmpty);
        Assert.True(default(Edge).TrimToOther(line).IsEmpty);
        Assert.True((line.FindCommonVertex(apart) ?? default).IsEmpty);
    }
}

public class EmptyShapeContainersTests
{
    [Fact]
    public void ACompoundOfNothingIsNothing()
    {
        // Compound.Make, deleted (decision 3039), skipped empty shapes; a Part's compound does the same
        Assert.True(new Part(new List<Shape>()).IsEmpty);
        Assert.True(new Part(new List<Shape> { default(Solid), default(Face) }).IsEmpty);
        Assert.True(new Assembly([]).IsEmpty);
    }

    [Fact]
    public void ZerosAddNothingToACompound()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        // Compound.Make, deleted (decision 3039), skipped empty shapes; a Part's compound does the same
        var mixed = new Part(new List<Shape> { default(Solid), box, default(Face) });
        Assert.False(mixed.IsEmpty);
        Assert.Single(mixed.Solids());
        Check.AlmostEqual(1, mixed.Volume, 5);
    }
}
