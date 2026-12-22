// Port of: src/ModelingData/TKBRep/GTests/TopExp_Test.cxx
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// OCCT's TopExp GTests, on BRepPrimAPI_MakeBox's (frozen) box: 6 faces, 12 edges and 8 vertices.
/// </summary>
public class TopExpTests
{
    private static Shape MakeBox() => new MakeBox(10.0, 20.0, 30.0).Shape();

    [Fact]
    public void MapShapes_Faces()
    {
        Shape aBox = MakeBox();
        var aFaceMap = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(aBox, ShapeKind.Face, aFaceMap);
        Assert.Equal(6, aFaceMap.Count);
    }

    [Fact]
    public void MapShapes_Edges()
    {
        Shape aBox = MakeBox();
        var anEdgeMap = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(aBox, ShapeKind.Edge, anEdgeMap);
        Assert.Equal(12, anEdgeMap.Count);
    }

    [Fact]
    public void MapShapes_Vertices()
    {
        Shape aBox = MakeBox();
        var aVertexMap = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(aBox, ShapeKind.Vertex, aVertexMap);
        Assert.Equal(8, aVertexMap.Count);
    }

    [Fact]
    public void FirstVertex_LastVertex()
    {
        Shape aBox = MakeBox();
        var anExp = new Explorer(aBox, ShapeKind.Edge);
        Assert.True(anExp.More());
        Edge anEdge = ShapeCasts.Edge(anExp.Current());

        Vertex aFirstVertex = Exploration.FirstVertex(anEdge);
        Vertex aLastVertex = Exploration.LastVertex(anEdge);
        Assert.False(aFirstVertex.IsDefault);
        Assert.False(aLastVertex.IsDefault);
        Assert.False(aFirstVertex.IsSame(aLastVertex));
    }

    [Fact]
    public void Vertices()
    {
        Shape aBox = MakeBox();
        var anExp = new Explorer(aBox, ShapeKind.Edge);
        Assert.True(anExp.More());
        Edge anEdge = ShapeCasts.Edge(anExp.Current());

        Exploration.Vertices(anEdge, out Vertex aV1, out Vertex aV2);
        Assert.False(aV1.IsDefault);
        Assert.False(aV2.IsDefault);
    }

    [Fact]
    public void CommonVertex()
    {
        Shape aBox = MakeBox();
        var anEdgeMap = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(aBox, ShapeKind.Edge, anEdgeMap);
        Assert.True(anEdgeMap.Count >= 2);

        // Find two adjacent edges (sharing a common vertex)
        bool isFound = false;
        for (int i = 1; i <= anEdgeMap.Count && !isFound; ++i)
        {
            Edge anEdge1 = ShapeCasts.Edge(anEdgeMap[i - 1]);
            for (int j = i + 1; j <= anEdgeMap.Count && !isFound; ++j)
            {
                Edge anEdge2 = ShapeCasts.Edge(anEdgeMap[j - 1]);
                Vertex aCommonVertex = new();
                if (Exploration.CommonVertex(anEdge1, anEdge2, ref aCommonVertex))
                {
                    Assert.False(aCommonVertex.IsDefault);
                    isFound = true;
                }
            }
        }

        Assert.True(isFound);
    }

    [Fact]
    public void Explorer_NestedFaceEdge_Terminates()
    {
        Shape aBox = MakeBox();

        int aTotalEdgeRefs = 0;
        int aFaceCount = 0;
        for (var aFaceExp = new Explorer(aBox, ShapeKind.Face); aFaceExp.More(); aFaceExp.Next())
        {
            ++aFaceCount;
            int anEdgeCount = 0;
            for (var anEdgeExp = new Explorer(ShapeCasts.Face(aFaceExp.Current()), ShapeKind.Edge); anEdgeExp.More();
                 anEdgeExp.Next())
            {
                Assert.False(anEdgeExp.Current().IsDefault);
                ++anEdgeCount;
                // Guard against infinite loop
                Assert.True(anEdgeCount < 100);
            }

            Assert.Equal(4, anEdgeCount);
            aTotalEdgeRefs += anEdgeCount;
        }

        Assert.Equal(6, aFaceCount);
        Assert.Equal(24, aTotalEdgeRefs);
    }

    [Fact]
    public void Explorer_ReInit_Terminates()
    {
        Shape aBox = MakeBox();

        var anExp = new Explorer();
        for (var aFaceExp = new Explorer(aBox, ShapeKind.Face); aFaceExp.More(); aFaceExp.Next())
        {
            Face aFace = ShapeCasts.Face(aFaceExp.Current());
            anExp.Init(aFace, ShapeKind.Edge);
            int anEdgeCount = 0;
            for (; anExp.More(); anExp.Next())
            {
                ++anEdgeCount;
                Assert.True(anEdgeCount < 100);
            }

            Assert.Equal(4, anEdgeCount);
        }
    }

    [Fact]
    public void MapShapesAndAncestors()
    {
        Shape aBox = MakeBox();

        var anEdgeFaceMap = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(aBox, ShapeKind.Edge, ShapeKind.Face, anEdgeFaceMap);

        Assert.Equal(12, anEdgeFaceMap.Count);

        // Each edge of a box is shared by exactly 2 faces
        for (int i = 0; i < anEdgeFaceMap.Count; ++i)
        {
            NCollection_List<Shape> aFaceList = anEdgeFaceMap.ValueAt(i);
            Assert.Equal(2, aFaceList.Extent());
        }
    }

    // Additions

    [Fact]
    public void Explorer_with_a_type_to_avoid_and_depth()
    {
        Shape aBox = MakeBox();
        var aBuilder = new Builder();
        Compound aCompound = new();
        aBuilder.MakeCompound(ref aCompound);
        aBuilder.Add(aCompound, aBox);
        Vertex aFree = TestShapes.Frozen(TestShapes.Vertex(new Point3D(50, 0, 0)));
        aBuilder.Add(aCompound, aFree);

        int aCount = 0;
        for (var anExp = new Explorer(aCompound, ShapeKind.Vertex, ShapeKind.Edge); anExp.More(); anExp.Next())
        {
            Assert.True(anExp.Current().IsSame(aFree));
            Assert.Equal(1, anExp.Depth());
            aCount++;
        }

        Assert.Equal(1, aCount);

        var anEdgeExp = new Explorer(aCompound, ShapeKind.Edge);
        Assert.Equal(5, anEdgeExp.Depth()); // iterators on the compound, solid, shell, face and wire
        Assert.True(anEdgeExp.ExploredShape().IsSameAndOriented(aCompound));

        // a shape simpler than the type to find, and SHAPE, find nothing
        Assert.False(new Explorer(aFree, ShapeKind.Edge).More());
        Assert.False(new Explorer(aCompound, ShapeKind.Shape).More());
        // the shape itself when it has the type to find
        var aSelf = new Explorer(aFree, ShapeKind.Vertex);
        Assert.True(aSelf.More() && aSelf.Current().IsSameAndOriented(aFree) && aSelf.Depth() == 0);
    }

    [Fact]
    public void Vertices_of_wires()
    {
        Shape aBox = MakeBox();
        var aWireExp = new Explorer(aBox, ShapeKind.Wire);
        Wire aClosed = ShapeCasts.Wire(aWireExp.Current());
        Exploration.Vertices(aClosed, out Vertex aV1, out Vertex aV2);
        Assert.True(aV1.IsSame(aV2));
        Assert.Equal(Forward, aV1.Orientation);
        Assert.Equal(Reversed, aV2.Orientation);

        // an open wire of two segments
        Vertex aA = TestShapes.Vertex(new Point3D(0, 0, 0));
        Vertex aB = TestShapes.Vertex(new Point3D(1, 0, 0));
        Vertex aC = TestShapes.Vertex(new Point3D(1, 1, 0));
        var aBuilder = new BrepBuilder();
        Wire aWire = new();
        aBuilder.MakeWire(ref aWire);
        aBuilder.Add(aWire, TestShapes.Edge(aA, aB));
        aBuilder.Add(aWire, TestShapes.Edge(aC, aB).Reversed());
        Exploration.Vertices(aWire, out Vertex aFirst, out Vertex aLast);
        Assert.True(aFirst.IsSame(aA));
        Assert.True(aLast.IsSame(aC));
    }

    // Every face of the shape, in the order a recursive walk over Iterator visits them
    private static void WalkFaces(in Shape theShape, List<Shape> theFaces)
    {
        for (var anIt = new Iterator(theShape); anIt.More(); anIt.Next())
        {
            Shape aChild = anIt.Value();
            if (aChild.Type == ShapeKind.Face)
            {
                theFaces.Add(aChild);
            }
            else
            {
                WalkFaces(aChild, theFaces);
            }
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(12)]
    [InlineData(40)]
    public void Explorer_NestedDeeperThanItsInlineLevels_VisitsInOrder(int theCompounds)
    {
        Shape aNested = MakeBox().Reversed();
        for (int i = 0; i < theCompounds; i++)
        {
            aNested = Builder.MakeCompound([MakeBox(), aNested, MakeBox().Reversed()]);
        }
        var anExpected = new List<Shape>();
        WalkFaces(aNested, anExpected);
        var aFound = new List<Shape>();
        for (var anExp = new Explorer(aNested, ShapeKind.Face); anExp.More(); anExp.Next())
        {
            aFound.Add(anExp.Current());
        }
        Assert.Equal(6 + 12 * theCompounds, aFound.Count);
        Assert.Equal(anExpected.Count, aFound.Count);
        for (int i = 0; i < aFound.Count; i++)
        {
            Assert.True(anExpected[i].IsSameAndOriented(aFound[i]), $"face {i}");
        }
    }

    [Fact]
    public void Explorer_InitAgain_RestartsAtAnyDepth()
    {
        Shape aBox = MakeBox();
        var anExp = new Explorer(aBox, ShapeKind.Vertex);
        anExp.Next();
        Assert.True(anExp.Depth() > 0);
        anExp.ReInit();
        int aCount = 0;
        for (; anExp.More(); anExp.Next())
        {
            aCount++;
        }
        Assert.Equal(48, aCount);
        Assert.Equal(0, anExp.Depth());
        Assert.False(anExp.More());
        Assert.True(anExp.Current().IsSame(aBox));
    }

    [Fact]
    public void Explorer_AShapeOfTheTypeToFind_IsItself()
    {
        Shape aBox = MakeBox();
        var anExp = new Explorer(aBox, ShapeKind.Solid);
        Assert.True(anExp.More());
        Assert.True(anExp.Current().IsSameAndOriented(aBox));
        anExp.Next();
        Assert.False(anExp.More());
    }

    [Fact]
    public void Explorer_AndIterator_AllocateNothing_OnAPlainShape()
    {
        Shape aBox = MakeBox();
        var anUnused = new Explorer(aBox, ShapeKind.Vertex);
        anUnused.Next();
        long aBefore = GC.GetAllocatedBytesForCurrentThread();
        int aCount = 0;
        for (var anExp = new Explorer(aBox, ShapeKind.Vertex); anExp.More(); anExp.Next())
        {
            aCount++;
        }
        for (var anIt = new Iterator(aBox); anIt.More(); anIt.Next())
        {
            aCount++;
        }
        long anAllocated = GC.GetAllocatedBytesForCurrentThread() - aBefore;
        Assert.Equal(49, aCount);
        Assert.Equal(0, anAllocated);
    }
}
