// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// The value semantics of the shape structs (docs/phase3-design.md, sections 2 and 3): copies, the -ed forms,
/// identity, equality and hashing, the subtypes and their conversions, and TopTools_ShapeMapHasher.
/// </summary>
public class TopoDS_ShapeTests
{
    private static readonly Placement theLoc = new(Transform3D.Translation(new Vector3D(1, 2, 3)));

    [Fact]
    public void A_new_shape_is_OCCTs_null_shape()
    {
        Shape aShape = new();
        Assert.True(aShape.IsDefault);
        Assert.Equal(External, aShape.Orientation);
        Assert.True(aShape.Placement.IsIdentity);
        Assert.Equal(0, aShape.ChildCount);
        Assert.Equal(External, new Edge().Orientation);
        // default differs only in the orientation
        Assert.Equal(Forward, default(Shape).Orientation);
        Assert.True(default(Face).IsDefault);
        Assert.Equal("NULL", aShape.ToString());

        // queries that need the TShape throw on a null shape (OCCT: undefined behaviour)
        EngineAssert.Throws<NullObjectException>(() => aShape.Type);
        EngineAssert.Throws<NullObjectException>(() => aShape.Free());
    }

    [Fact]
    public void Copies_are_independent_values_sharing_the_TShape()
    {
        Edge anEdge = TestShapes.Edge(new Point3D(), new Point3D(1, 0, 0));
        Edge aCopy = anEdge;
        aCopy.Reverse();
        aCopy.Move(theLoc);
        Assert.Equal(Forward, anEdge.Orientation);
        Assert.True(anEdge.Placement.IsIdentity);
        Assert.True(aCopy.SharesGeometryWith(anEdge));
        Assert.False(aCopy.IsSame(anEdge));

        // the -ed forms leave their shape unchanged
        Shape aRev = anEdge.Reversed();
        Assert.Equal(Reversed, aRev.Orientation);
        Assert.Equal(Forward, anEdge.Orientation);
        Assert.Equal(Internal, anEdge.Oriented(Internal).Orientation);
        Assert.Equal(External, anEdge.Oriented(Internal).WithComplementedOrientation().Orientation);
        Assert.Equal(Reversed, anEdge.WithComposedOrientation(Reversed).Orientation);
        Assert.Equal(theLoc, anEdge.Located(theLoc).Placement);
        Assert.Equal(theLoc * theLoc, anEdge.Moved(theLoc).Moved(theLoc).Placement);
        // a Moved shape's location is the new position times the old one
        var aRot = new Placement(Transform3D.Rotation(Constants.OZ(), Angle.FromRadians(0.5)));
        Assert.Equal(aRot * theLoc, anEdge.Located(theLoc).Moved(aRot).Placement);
    }

    [Fact]
    public void Scaled_or_mirrored_locations_are_refused_when_asked()
    {
        Vertex aV = TestShapes.Vertex(new Point3D());
        var aScale = new Placement(Transform3D.Scale(new Point3D(), 2.0));
        EngineAssert.Throws<DomainErrorException>(() => aV.Located(aScale, true));
        EngineAssert.Throws<DomainErrorException>(() => aV.Moved(aScale, true));
        // a scale is refused without the check too (decision 2452), where OCCT allows it; the internal forms allow it
        EngineAssert.Throws<DomainErrorException>(() => aV.Located(aScale));
        EngineAssert.Throws<DomainErrorException>(() => aV.Moved(aScale));
        Assert.Equal(aScale, ((Shape)aV).LocatedAny(aScale).Placement);
        var aMirror = new Placement(Transform3D.Mirror(new Point3D()));
        EngineAssert.Throws<DomainErrorException>(() => aV.Moved(aMirror, true));
        Assert.Equal(aMirror, aV.Moved(aMirror).Placement); // a mirror without the check, as in OCCT
    }

    [Fact]
    public void Equality_is_IsEqual_and_the_hash_ignores_the_orientation()
    {
        Edge anEdge = TestShapes.Edge(new Point3D(), new Point3D(1, 0, 0));
        Shape aShape = anEdge;
        Shape aReversed = anEdge.Reversed();
        Shape aMoved = anEdge.Moved(theLoc);
        Edge anOther = TestShapes.Edge(new Point3D(), new Point3D(1, 0, 0));

        Assert.True(aShape == anEdge && aShape.Equals(anEdge) && anEdge.Equals(aShape) && aShape.IsSameAndOriented(anEdge));
        Assert.True(aShape != aReversed && aShape.IsSame(aReversed) && aShape.IsNotEqual(aReversed));
        Assert.False(aShape.IsSame(aMoved));
        Assert.True(aShape.SharesGeometryWith(aMoved));
        Assert.False(aShape.SharesGeometryWith(anOther)); // geometrically equal, but another TShape

        // the hash ignores the orientation, so it agrees with IsSame and IsEqual
        Assert.Equal(aShape.GetHashCode(), aReversed.GetHashCode());
        Assert.Equal(aShape.GetHashCode(), anEdge.GetHashCode());
        Assert.Equal(aShape.GetHashCode(), ShapeCasts.Edge(aReversed).GetHashCode());
        // equal locations built separately (from the same datum) hash the same
        Assert.Equal(aMoved.GetHashCode(), anEdge.Moved(theLoc).GetHashCode());
        Assert.True(aMoved == anEdge.Moved(theLoc));

        // boxed values compare across the shape types
        object aBoxedEdge = anEdge, aBoxedShape = aShape;
        Assert.True(aBoxedEdge.Equals(aBoxedShape) && aBoxedShape.Equals(aBoxedEdge));
        Assert.False(aBoxedEdge.Equals(aReversed));
        Assert.False(aBoxedEdge.Equals("EDGE"));
        Assert.Equal("EDGE FORWARD", aShape.ToString());
        Assert.Equal("EDGE REVERSED", aReversed.ToString());

        // null shapes are equal when their orientations are
        Assert.True(new Shape() == new Shape());
        Assert.True(new Shape() == new Face());
        Assert.True(new Shape().IsSame(default(Shape)));
    }

    [Fact]
    public void Map_hashers_choose_IsSame_or_IsEqual()
    {
        Edge anEdge = TestShapes.Edge(new Point3D(), new Point3D(1, 0, 0));
        var aSame = new IndexedSet<Shape>(ShapeHasher.Instance);
        Assert.Equal(1, aSame.Add(anEdge) + 1);
        Assert.Equal(1, aSame.Add(anEdge.Reversed()) + 1);
        Assert.Equal(2, aSame.Add(anEdge.Moved(theLoc)) + 1);
        Assert.True(ShapeHasher.Instance.Equals(anEdge, anEdge.Reversed()));
        Assert.Equal(anEdge.GetHashCode(), ShapeHasher.Instance.GetHashCode(anEdge.Reversed()));

        var anEqual = new IndexedSet<Shape>(EqualityComparer<Shape>.Default);
        Assert.Equal(1, anEqual.Add(anEdge) + 1);
        Assert.Equal(2, anEqual.Add(anEdge.Reversed()) + 1);
    }

    [Fact]
    public void Narrowing_checks_the_type()
    {
        Shape anEdge = TestShapes.Edge(new Point3D(), new Point3D(1, 0, 0));
        Edge aNarrowed = ShapeCasts.Edge(anEdge);
        Assert.True(aNarrowed.IsSameAndOriented(anEdge));
        EngineAssert.Throws<TypeMismatchException>(() => ShapeCasts.Face(anEdge));
        EngineAssert.Throws<TypeMismatchException>(() => ShapeCasts.Vertex(anEdge));
        // a null shape narrows to any type
        Assert.True(ShapeCasts.Solid(new Shape()).IsDefault);
        Assert.Equal(External, ShapeCasts.Compound(new Shape()).Orientation);
    }

    [Fact]
    public void AsShapeRef_writes_through_to_the_subtype_variable()
    {
        Edge anEdge = TestShapes.Edge(new Point3D(), new Point3D(1, 0, 0));
        ReverseInPlace(ref ShapeCasts.AsShapeRef(ref anEdge));
        Assert.Equal(Reversed, anEdge.Orientation);

        static void ReverseInPlace(ref Shape theShape) => theShape.Reverse();
    }

    [Fact]
    public void Each_subtype_converts_to_the_same_shape()
    {
        var aBuilder = new BrepBuilder();
        Wire aW = new();
        aBuilder.MakeWire(ref aW);
        Shell aSh = new();
        aBuilder.MakeShell(ref aSh);
        Solid aSo = new();
        aBuilder.MakeSolid(ref aSo);
        CompositeSolid aCs = new();
        aBuilder.MakeCompSolid(ref aCs);
        Compound aC = new();
        aBuilder.MakeCompound(ref aC);
        Face aF = new();
        aBuilder.MakeFace(ref aF);
        Shape[] aShapes = [TestShapes.Vertex(new Point3D()), TestShapes.Edge(new Point3D(), new Point3D(1, 0, 0)), aW, aF, aSh, aSo, aCs, aC];
        ShapeKind[] aTypes = [ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Wire, ShapeKind.Face, ShapeKind.Shell, ShapeKind.Solid, ShapeKind.CompositeSolid, ShapeKind.Compound];
        for (int i = 0; i < aShapes.Length; i++)
        {
            Assert.Equal(aTypes[i], aShapes[i].Type);
            Assert.Equal(Forward, aShapes[i].Orientation);
        }

        Assert.True(ShapeCasts.Wire(aShapes[2]) == aW);
        Assert.True(ShapeCasts.Face(aShapes[3]) == aF);
        Assert.True(ShapeCasts.Shell(aShapes[4]) == aSh);
        Assert.True(ShapeCasts.Solid(aShapes[5]) == aSo);
        Assert.True(ShapeCasts.CompSolid(aShapes[6]) == aCs);
        Assert.True(ShapeCasts.Compound(aShapes[7]) == aC);
    }

    [Fact]
    public void HShape_holds_a_shape()
    {
        Vertex aV = TestShapes.Vertex(new Point3D());
        var aH = new TopoDS_HShape(aV);
        Assert.True(aH.Shape() == aV);
        aH.ChangeShape().Reverse();
        Assert.Equal(Reversed, aH.Shape().Orientation);
        Assert.True(new TopoDS_HShape().Shape().IsDefault);
    }

    [Fact]
    public void Generated_subtypes_are_up_to_date()
    {
        // tools/gen-topods-subtypes.cs copies TopoDS_Shape's members into the subtypes: each has them all, but for the
        // casts only Shape has (TryAs, As); the vertex's, edge's, wire's and face's own data come beside them (unit 10L1).
        // Reversed (unit 10Q), Moved, Located, Oriented and WithComplementedOrientation (decision 3042) return the subtype, as do
        // the forms of Moved and Located that leave a mirror in the placement (decision 82904)
        string[] aTyped = ["public Shape Reversed", "public Shape Moved", "public Shape Located", "public Shape Oriented",
                           "public Shape WithComplementedOrientation", "internal Shape MovedAsPlacement", "internal Shape LocatedAsPlacement"];
        string[] aShapeMembers = [.. Members(typeof(Shape)).Where(m => !m.Contains(" TryAs(") && !m.Contains(" As("))];
        foreach (Type aType in new[] { typeof(Vertex), typeof(Edge), typeof(Wire), typeof(Face),
                                       typeof(Shell), typeof(Solid), typeof(CompositeSolid), typeof(Compound) })
        {
            string[] anExpected = [.. aShapeMembers.Select(m => aTyped.Any(n => m.StartsWith(n + "(", StringComparison.Ordinal))
                                                                ? m.Replace(" Shape ", $" {aType.Name} ", StringComparison.Ordinal)
                                                                : m)
                                                   .Order(StringComparer.Ordinal)];
            Assert.Equal(anExpected, Members(aType).Intersect(anExpected));
        }

        static string[] Members(Type theType)
            => [.. theType.GetMethods(System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic
                                     | System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.DeclaredOnly)
                          .Where(m => m.Name != "Equals" && !m.IsSpecialName)
                          .Select(m => (m.IsPublic ? "public " : m.IsAssembly ? "internal " : "private ") + m.ReturnType.Name + " " + m.Name + "("
                                       + string.Join(", ", m.GetParameters().Select(p => p.ParameterType.Name)) + ")")
                          .Order(StringComparer.Ordinal)];
    }
}
