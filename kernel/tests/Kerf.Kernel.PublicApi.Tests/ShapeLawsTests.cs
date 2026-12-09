// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// What every kind of shape keeps (question 49): its orientation, its placement, sameness and equality, and its
/// sub-shapes, for each of the eight types through their own members.
/// </summary>
public class ShapeLawsTests
{
    private static Solid Box() => Solid.Box(10, 10, 10).Value.Shape;

    private static Placement Moved => new(Transform3D.Translation(new Vector3D(1, 0, 0)));

    private static CompositeSolid MakeCompSolid()
    {
        Solid a = Box();
        Solid b = a.Moved(new Placement(Transform3D.Translation(new Vector3D(20, 0, 0))));
        return CompositeSolid.Create([a, b]);
    }

    public static IEnumerable<object[]> Shapes =>
    [
        [(Shape)Box(), ShapeKind.Solid],
        [(Shape)Box().AllShells()[0], ShapeKind.Shell],
        [(Shape)Box().AllFaces()[0], ShapeKind.Face],
        [(Shape)Box().AllWires()[0], ShapeKind.Wire],
        [(Shape)Box().AllEdges()[0], ShapeKind.Edge],
        [(Shape)Box().AllVertices()[0], ShapeKind.Vertex],
        [(Shape)Compound.Create([Box()]), ShapeKind.Compound],
        [(Shape)MakeCompSolid(), ShapeKind.CompositeSolid],
    ];

    [Theory]
    [MemberData(nameof(Shapes))]
    public void A_shape_keeps_its_laws(Shape general, ShapeKind type)
    {
        general = general.Oriented(Orientation.Forward);
        object shape = type switch
        {
            ShapeKind.Solid => (Solid)general,
            ShapeKind.Shell => (Shell)general,
            ShapeKind.Face => (Face)general,
            ShapeKind.Wire => (Wire)general,
            ShapeKind.Edge => (Edge)general,
            ShapeKind.Vertex => (Vertex)general,
            ShapeKind.Compound => (Compound)general,
            _ => (CompositeSolid)general,
        };
        Assert.Equal(type, (ShapeKind)Get(shape, "Type"));
        Assert.Equal(Orientation.Forward, (Orientation)Get(shape, "Orientation"));
        Assert.True(((Placement)Get(shape, "Placement")).IsIdentity);
        Assert.Equal(general.ChildCount, (int)Get(shape, "ChildCount"));

        // orientation
        var reversedTyped = Call(shape, "Reversed");
        Assert.IsType(shape.GetType(), reversedTyped);   // a typed shape's Reversed keeps its type
        var reversed = ((IShape)reversedTyped).AsShape();
        Assert.Equal(Orientation.Reversed, reversed.Orientation);
        // Moved, Located, Oriented and WithComplementedOrientation keep the type too (decision 52006)
        Shape Typed(object result)
        {
            Assert.IsType(shape.GetType(), result);
            return ((IShape)result).AsShape();
        }
        Assert.Equal(Orientation.Reversed, Typed(Call(shape, "WithComplementedOrientation")).Orientation);
        Assert.Equal(Orientation.Reversed, ((Shape)Call(shape, "WithComposedOrientation", Orientation.Reversed)).Orientation);
        Assert.Equal(Orientation.Reversed, general.WithComposedOrientation(Orientation.Reversed).Orientation);
        Assert.Equal(Orientation.Internal, Typed(Call(shape, "Oriented", Orientation.Internal)).Orientation);

        // the same TShape: same, partner, not equal
        Assert.True((bool)Call(shape, "IsSame", general));
        Assert.True((bool)Call(shape, "SharesGeometryWith", reversed));
        Assert.False((bool)Call(shape, "IsSameAndOriented", reversed));
        var moved = Typed(Call(shape, "Moved", Moved, true));
        Assert.True((bool)Call(shape, "SharesGeometryWith", moved));
        Assert.False((bool)Call(shape, "IsSame", moved));
        Assert.Equal(Moved, Typed(Call(shape, "Located", Moved, true)).Placement);

        // equality, on its own type
        Assert.True((bool)Call(shape, "Equals", shape));
        Assert.True(shape.Equals(shape));
        Assert.False(shape.Equals("something else"));
        Assert.Equal(shape.GetHashCode(), general.GetHashCode());
        Assert.False((bool)Call(null, shape.GetType(), "op_Inequality", shape, shape));
        // A shape's text is OCCT's (the replays read it): COMPSOLID for ShapeKind.CompositeSolid (renamed in unit R1)
        Assert.Contains(type == ShapeKind.CompositeSolid ? "CompSolid" : type.ToString(), shape.ToString(), StringComparison.OrdinalIgnoreCase);
    }

    private static object Get(object target, string property) => target.GetType().GetProperty(property)!.GetValue(target)!;

    private static object Call(object target, string name, params object[] arguments) => Call(target, target.GetType(), name, arguments);

    private static object Call(object? target, Type type, string name, params object[] arguments)
    {
        var method = type.GetMethods().Single(m => m.Name == name && m.GetParameters()
            .Select(p => p.ParameterType.IsByRef ? p.ParameterType.GetElementType()! : p.ParameterType)
            .SequenceEqual(arguments.Select(a => a.GetType())));
        return method.Invoke(target, arguments)!;
    }

    [Fact]
    public void Each_type_explores_its_sub_shapes()
    {
        Solid box = Box();
        Assert.Equal(1, Count(box.SubShapes<Shell>()));
        Assert.Equal(6, Count(box.AllShells()[0].SubShapes<Face>()));
        Assert.Equal(4, Count(box.AllWires()[0].SubShapes<Edge>()));
        Assert.Equal(0, Count(box.AllVertices()[0].SubShapes<Edge>()));
        Assert.Equal(8, Count(box.AllFaces()[0].SubShapes<Vertex>()));
        Assert.Equal(1, Count(Compound.Create([box]).SubShapes<Solid>()));
        Assert.Equal(2, Count(MakeCompSolid().SubShapes<Solid>()));
        // avoiding wires, no edges are reached
        Assert.Equal(0, Count(box.AllFaces()[0].SubShapes<Edge>(ShapeKind.Wire)));
    }

    private static int Count<T>(SubShapes<T> shapes) where T : struct, IShape<T>
    {
        int n = 0;
        foreach (T _ in shapes)
        {
            n++;
        }
        return n;
    }

    [Fact]
    public void A_vertex_edge_and_face_read_back()
    {
        Solid box = Box();
        Assert.Equal(1, box.AllFaces()[0].ChildCount);
        Assert.Equal(1e-7, box.AllFaces()[0].Tolerance, 12);
        Assert.Equal(0, box.AllVertices()[0].ChildCount);
        Assert.Equal(2, box.AllEdges()[0].ChildCount);
        Assert.Throws<InvalidCastException>(() => (CompositeSolid)(Shape)box);
        Assert.Equal(ShapeKind.CompositeSolid, ((CompositeSolid)(Shape)MakeCompSolid()).Type);
        Assert.Equal(1000, box.Oriented(Orientation.Forward).IntegrateVolume().Value, 6);
    }

    [Fact]
    public void A_placement_compares_and_prints()
    {
        Placement here = new(), there = Moved;
        Assert.True(here != there);
        Assert.False(here.Equals((object)there));
        Assert.True(there.Equals((object)Moved));
        Assert.False(string.IsNullOrEmpty(there.ToString()));
    }

    [Fact]
    public void TheDimensionInterfacesSayWhatEachShapeIs()
    {
        Solid box = Box();
        Face face = box.AllFaces()[0];
        Edge edge = box.AllEdges()[0];

        Assert.True(((object)edge) is IShape1D);
        Assert.True(((object)Wire.Create([edge])) is IShape1D);
        Assert.True(((object)face) is IShape2D);
        Assert.True(((object)box.AllShells()[0]) is IShape2D);
        Assert.True(((object)box) is IShape3D);
        Assert.True(((object)MakeCompSolid()) is IShape3D);
        Assert.True(((object)Compound.Create([box])) is IShape3D);
        Assert.False(((object)box.AllVertices()[0]) is IShape1D or IShape2D or IShape3D);
        Assert.False(((object)(Shape)edge) is IShape1D);
        // Non-generic, as modelling objects implement it
        Assert.True(AsShapeOf<IShape>(face).IsSame(face));
        Assert.True(AsShapeOf(edge).IsSame(edge));
    }

    private static Shape AsShapeOf<T>(T shape) where T : IShape => shape.AsShape();

    [Fact]
    public void ATypedComparerComparesAsShapeComparerDoes()
    {
        Edge edge = Box().AllEdges()[0];
        Edge reversed = (Edge)edge.Reversed();

        Assert.True(ShapeComparer<Edge>.Same.Equals(edge, reversed));
        Assert.False(ShapeComparer<Edge>.Equal.Equals(edge, reversed));
        Assert.Equal(ShapeComparer<Edge>.Same.GetHashCode(edge), ShapeComparer<Edge>.Same.GetHashCode(reversed));
        Assert.Single(new[] { edge, reversed }.Distinct(ShapeComparer<Edge>.Same));
        Assert.Equal(2, new[] { edge, reversed }.Distinct(ShapeComparer<Edge>.Equal).Count());
        Assert.True(ShapeComparer<IShape>.Same.Equals(null, null));
        Assert.False(ShapeComparer<IShape>.Same.Equals(edge, null));
    }
}
