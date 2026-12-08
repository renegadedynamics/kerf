// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Measurement;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Kernel.ModelingData.Tests;
using static Kerf.Engine.Construction.Api.EdgeError;
using static Kerf.Engine.Construction.Api.FaceError;
using static Kerf.Engine.Construction.Api.ShellError;
using static Kerf.Engine.Construction.Api.WireError;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.SurfaceKind;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Known answers of BRepBuilderAPI: the makers over BRepLib's (results, errors, freezing at publication, the internal
/// accessors, Add after a public read, Modified answering the copies of frozen inputs), the modifications (Transform
/// as a location or a modifier, Copy, GTransform, NurbsConvert, their ModifiedShape and Modified, histories through
/// <see cref="History.IAlgorithm"/>), Collect, FindPlane and the package statics. Inputs are frozen, as
/// callers hold them, and checked unchanged with <see cref="ShapeSnapshot"/>.
/// </summary>
public class BRepBuilderAPITests
{
    private static int Count(in Shape theS, ShapeKind theType)
    {
        var aMap = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(theS, theType, aMap);
        return aMap.Count;
    }

    private static Shape Box10() => TestShapes.Frozen(TestShapes.Box(10.0, 10.0, 10.0));

    private static bool AllFrozen(in Shape theS)
    {
        for (var anExp = new Explorer(theS, ShapeKind.Vertex); anExp.More(); anExp.Next())
        {
            if (!anExp.Current().TShape()!.IsFrozen)
            {
                return false;
            }
        }
        return theS.TShape()!.IsFrozen;
    }

    // ------------------------------------------------------------ makers

    [Fact]
    public void Vertex_is_frozen_when_read_and_not_through_the_internal_accessor()
    {
        var aMV = new MakeVertex(new Point3D(1, 2, 3));
        Assert.True(aMV.IsDone);
        Vertex anInternal = aMV.InternalVertex();
        Assert.False(anInternal.TShape()!.IsFrozen);
        Vertex aV = aMV.Vertex();
        Assert.True(aV.TShape()!.IsFrozen);
        Assert.True(aV.IsSame(anInternal));
        Assert.True(aV.IsSame((Vertex)aMV));
        Assert.Equal(new Point3D(1, 2, 3), Tool.Pnt(aV));
        Assert.Equal(global::Kerf.Engine.Foundation.Precision.Confusion(), Tool.Tolerance(aV));
    }

    [Fact]
    public void Edge_maker_maps_BRepLib_errors()
    {
        var aSame = new MakeEdge(new Point3D(1, 1, 1), new Point3D(1, 1, 1));
        Assert.False(aSame.IsDone);
        Assert.Equal(EdgeError.LineThroughIdenticPoints, aSame.Error());
        EngineAssert.Throws<global::Kerf.Engine.Foundation.NotDoneException>(() => aSame.Shape());

        var aCirc = new Circle3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 1);
        var aOff = new MakeEdge(aCirc, new Point3D(0, 0, 0), new Point3D(1, 0, 0));
        Assert.Equal(EdgeError.PointProjectionFailed, aOff.Error());

        var aLine = new MakeEdge(new Line3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)), 0, 2);
        Assert.Equal(EdgeError.EdgeDone, aLine.Error());
        Assert.True(aLine.Vertex1().TShape()!.IsFrozen);
        Assert.True(aLine.Edge().TShape()!.IsFrozen);
        Assert.Equal(new Point3D(2, 0, 0), Tool.Pnt(aLine.Vertex2()));
    }

    [Fact]
    public void Edge_maker_Init_after_a_public_read_makes_a_new_edge()
    {
        var aME = new MakeEdge(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)), 0, 1);
        Edge aFirst = aME.Edge();
        aME.Init(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(0, 1, 0)), 0, 3);
        Assert.True(aME.IsDone);
        Edge aSecond = aME.Edge();
        Assert.False(aSecond.IsSame(aFirst));
        Tool.Range(aFirst, out double f, out double l);
        Assert.Equal(1.0, l - f);
        Tool.Range(aSecond, out f, out l);
        Assert.Equal(3.0, l - f);
    }

    [Fact]
    public void Edge2d_lies_in_the_default_plane()
    {
        var aME = new MakeEdge2d(new Point2D(0, 0), new Point2D(3, 4));
        Assert.True(aME.IsDone);
        Assert.Equal(EdgeError.EdgeDone, aME.Error());
        Edge anE = aME.Edge();
        Curve2D? aC = Tool.CurveOnSurface(anE, BRepBuilderApi.Plane(), new Placement(), out double f, out double l);
        Assert.NotNull(aC);
        Assert.Equal(5.0, l - f, 1e-12);
        Assert.True(BRepBuilderApi.Plane().IsFrozen);
        Assert.Equal(global::Kerf.Engine.Foundation.Precision.Confusion(), BRepBuilderApi.Precision());
        Assert.Equal(EdgeError.LineThroughIdenticPoints,
                     new MakeEdge2d(new Point2D(1, 1), new Point2D(1, 1)).Error());
    }

    [Fact]
    public void Polygon_adds_points_closes_and_reports_coincident_points()
    {
        var aMP = new MakePolygon();
        aMP.Add(new Point3D(0, 0, 0));
        Assert.False(aMP.IsDone);
        aMP.Add(new Point3D(1, 0, 0));
        Assert.True(aMP.Added());
        Assert.True(aMP.IsDone);
        aMP.Add(new Point3D(1, 0, 0));
        Assert.False(aMP.Added());
        aMP.Add(new Point3D(1, 1, 0));
        // the internal accessors don't freeze: the maker goes on in place
        Assert.False(aMP.InternalLastVertex().TShape()!.IsFrozen);
        aMP.Close();
        Wire aW = aMP.Wire();
        Assert.True(aW.ClosedFlag);
        Assert.Equal(3, Count(aW, ShapeKind.Edge));
        Assert.Equal(3, Count(aW, ShapeKind.Vertex));
        Assert.True(AllFrozen(aW));
        Assert.True(aMP.FirstVertex().IsSame(aMP.LastVertex()) || Tool.Pnt(aMP.FirstVertex()).DistanceTo(new Point3D(0, 0, 0)) == 0);
        Assert.True(aMP.Shape().IsSame(aW));
    }

    [Fact]
    public void Wire_Add_after_a_public_read_leaves_the_published_wire_unchanged()
    {
        Edge e1 = new MakeEdge(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Edge();
        Edge e2 = new MakeEdge(new Point3D(1, 0, 0), new Point3D(1, 1, 0)).Edge();
        Edge e3 = new MakeEdge(new Point3D(5, 5, 5), new Point3D(6, 6, 6)).Edge();
        var aMW = new MakeWire(e1);
        Wire aFirst = aMW.Wire();
        Assert.Equal(1, Count(aFirst, ShapeKind.Edge));
        aMW.Add(e2);
        Assert.True(aMW.IsDone);
        Assert.Equal(WireError.WireDone, aMW.Error());
        Wire aSecond = aMW.Wire();
        Assert.Equal(1, Count(aFirst, ShapeKind.Edge));
        Assert.Equal(2, Count(aSecond, ShapeKind.Edge));
        aMW.Add(e3);
        Assert.Equal(WireError.DisconnectedWire, aMW.Error());
        Assert.False(aMW.IsDone);
        Assert.Equal(WireError.EmptyWire, new MakeWire().Error());
    }

    [Fact]
    public void Wire_Modified_answers_the_copy_of_a_frozen_vertex_that_had_to_move()
    {
        Edge e1 = new MakeEdge(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Edge();
        Edge e2 = new MakeEdge(new Point3D(1 + 5e-8, 0, 0), new Point3D(1, 1, 0)).Edge();
        ShapeSnapshot s1 = ShapeSnapshot.Of(e1), s2 = ShapeSnapshot.Of(e2);
        var aMW = new MakeWire(e1, e2);
        Wire aW = aMW.Wire();
        s1.AssertUnchanged(e1);
        s2.AssertUnchanged(e2);
        IReadOnlyList<Shape> aModified = aMW.Modified(e1);
        Shape aCopy = Assert.Single(aModified);
        Assert.True(aCopy.TShape()!.IsFrozen);
        Assert.True(new Explorer(aW, ShapeKind.Edge).Current().IsSame(aCopy));
        Assert.False(aMW.IsDeleted(e1));

        // a wire of edges that meet exactly copies nothing, and Modified is empty as in OCCT
        var aPlain = new MakeWire(new MakeEdge(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Edge());
        Assert.Empty(aPlain.Modified(aPlain.Edge()));
    }

    [Fact]
    public void Face_from_a_frozen_wire_answers_its_replacements_in_Modified()
    {
        var aV = new Vertex[4];
        Point3D[] aP = [new(0, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        for (int i = 0; i < 4; i++)
        {
            aV[i] = TestShapes.Vertex(aP[i]);
        }
        var aB = new BrepBuilder();
        Vertex aOff = new();
        aB.MakeVertex(ref aOff, new Point3D(0, 1.0001, 0), global::Kerf.Engine.Foundation.Precision.Confusion());
        var anEdges = new[]
        {
            TestShapes.Edge(aV[0], aV[1]), TestShapes.Edge(aV[1], aV[2]),
            TestShapes.Edge(new LineCurve3D(aP[2], new Direction3D(-1, 0, 0)), 0, 1, aV[2], aOff),
            TestShapes.Edge(new LineCurve3D(aP[3], new Direction3D(0, -1, 0)), 0, 1, aOff, aV[0]),
        };
        Wire aWire = new MakeWire(TestShapes.Frozen(anEdges[0]), TestShapes.Frozen(anEdges[1]),
                                                        TestShapes.Frozen(anEdges[2]), TestShapes.Frozen(anEdges[3])).Wire();
        ShapeSnapshot aSnap = ShapeSnapshot.Of(aWire);
        var aMF = new MakeFace(aWire, true);
        Assert.True(aMF.IsDone);
        Assert.Equal(FaceError.FaceDone, aMF.Error());
        Face aF = aMF.Face();
        aSnap.AssertUnchanged(aWire);
        Assert.Empty(aMF.Modified(anEdges[0]));
        Assert.Single(aMF.Modified(anEdges[2]));
        Vertex aNewOff = ShapeCasts.Vertex(Assert.Single(aMF.Modified(aOff)));
        Assert.True(aNewOff.TShape()!.IsFrozen);
        Assert.Equal(1e-4, Tool.Tolerance(aNewOff), 1e-9);
        Assert.True(AllFrozen(aF));

        // the history through BRepTools_History.IAlgorithm
        var anArgs = new NCollection_List<Shape>();
        anArgs.Append(aWire);
        var aHistory = new History(anArgs, aMF);
        Assert.True(aHistory.Modified(aOff)[0].IsSame(aNewOff));
        Assert.Empty(aHistory.Modified(anEdges[0]));
    }

    [Fact]
    public void Face_maker_maps_BRepLib_errors_and_adds_holes()
    {
        Wire aSkew = new MakePolygon(new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0.5),
                                                           new Point3D(0, 1, 0), true).Wire();
        var aNotPlanar = new MakeFace(aSkew, true);
        Assert.False(aNotPlanar.IsDone);
        Assert.Equal(FaceError.NotPlanar, aNotPlanar.Error());
        Assert.Equal(FaceError.NoFace, new MakeFace().Error());

        var aSquare = new MakeFace(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), -2, 2, -2, 2);
        Face aBefore = aSquare.Face();
        Wire aHole = new MakePolygon(new Point3D(-1, -1, 0), new Point3D(-1, 1, 0), new Point3D(1, 1, 0),
                                                           new Point3D(1, -1, 0), true).Wire();
        aSquare.Add(aHole);
        Assert.True(aSquare.IsDone);
        Face anAfter = aSquare.Face();
        Assert.Equal(1, Count(aBefore, ShapeKind.Wire));
        Assert.Equal(2, Count(anAfter, ShapeKind.Wire));
        var aProps = new Properties();
        MassPropertiesBuilder.SurfaceProperties(anAfter, aProps);
        Assert.Equal(12.0, aProps.Mass(), 1e-9);
    }

    [Fact]
    public void Shell_and_solid_makers()
    {
        var aSurf = new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 2);
        var aMS = new MakeShell(aSurf, 0, Math.PI, 0, 1);
        Assert.True(aMS.IsDone);
        Assert.Equal(ShellError.ShellDone, aMS.Error());
        Shell aShell = aMS.Shell();
        Assert.True(AllFrozen(aShell));
        Assert.Equal(1, Count(aShell, ShapeKind.Face));

        Shape aBox = Box10();
        Shell aBoxShell = ShapeCasts.Shell(new Explorer(aBox, ShapeKind.Shell).Current());
        var aSolid = new MakeSolid(aBoxShell);
        Assert.True(aSolid.IsDone);
        Solid aS = aSolid.Solid();
        Assert.True(aS.TShape()!.IsFrozen);
        Assert.True(new Iterator(aS).Value().IsSame(aBoxShell));
        Assert.False(aSolid.IsDeleted(new Explorer(aBox, ShapeKind.Face).Current()));
        // Add after the public read: the published solid keeps one shell
        aSolid.Add(ShapeCasts.Shell(aShell));
        Assert.Equal(1, Count(aS, ShapeKind.Shell));
        Assert.Equal(2, Count(aSolid.Solid(), ShapeKind.Shell));
    }

    // ------------------------------------------------------------ modifications

    [Fact]
    public void Transform_by_a_rigid_motion_moves_the_input_and_shares_its_TShapes()
    {
        Shape aBox = Box10();
        ShapeSnapshot aSnap = ShapeSnapshot.Of(aBox);
        var aTrsf = new Transform3D();
        aTrsf = aTrsf.WithRotation(new Axis3D(new Point3D(1, 2, 3), new Direction3D(0, 1, 0)), Angle.FromRadians(0.3));
        var aT = new Transform(aBox, aTrsf);
        Assert.True(aT.IsDone);
        Shape aR = aT.Shape();
        Assert.True(aR.SharesGeometryWith(aBox));
        Assert.Equal(aTrsf, aR.Placement.Transform);
        Shape aFace = new Explorer(aBox, ShapeKind.Face).Current();
        Shape aImage = aT.ModifiedShape(aFace);
        Assert.True(aImage.SharesGeometryWith(aFace));
        Assert.True(Assert.Single(aT.Modified(aFace)).IsSameAndOriented(aImage));
        aSnap.AssertUnchanged(aBox);

        // with copyGeom the modifier builds new shapes
        var aCopied = new Transform(aBox, aTrsf, true);
        Shape aR2 = aCopied.Shape();
        Assert.False(aR2.SharesGeometryWith(aBox));
        Assert.True(AllFrozen(aR2));
        Assert.Equal(Count(aBox, ShapeKind.Edge), Count(aR2, ShapeKind.Edge));
        Assert.Equal(Count(aBox, ShapeKind.Vertex), Count(aR2, ShapeKind.Vertex));
        aSnap.AssertUnchanged(aBox);
    }

    [Fact]
    public void Transform_by_a_scaling_rebuilds_the_geometry()
    {
        Shape aBox = Box10();
        ShapeSnapshot aSnap = ShapeSnapshot.Of(aBox);
        var aTrsf = new Transform3D();
        aTrsf = aTrsf.WithScale(new Point3D(0, 0, 0), 0.5);
        var aT = new Transform(aTrsf);
        Assert.False(aT.IsDone);
        aT.Perform(aBox);
        Assert.True(aT.IsDone);
        Shape aR = aT.Shape();
        Assert.True(AllFrozen(aR));
        var aProps = new Properties();
        MassPropertiesBuilder.VolumeProperties(aR, aProps);
        Assert.Equal(125.0, aProps.Mass(), 1e-9);
        for (var anExp = new Explorer(aBox, ShapeKind.Vertex); anExp.More(); anExp.Next())
        {
            Vertex aV = ShapeCasts.Vertex(aT.ModifiedShape(anExp.Current()));
            Point3D anOld = Tool.Pnt(ShapeCasts.Vertex(anExp.Current()));
            Assert.True(Tool.Pnt(aV).IsEqual(new Point3D(anOld.X / 2, anOld.Y / 2, anOld.Z / 2), 1e-12));
        }
        aSnap.AssertUnchanged(aBox);

        // the same framework reused on another shape
        Edge anE = new MakeEdge(new Point3D(0, 0, 0), new Point3D(4, 0, 0)).Edge();
        aT.Perform(anE);
        var aLProps = new Properties();
        MassPropertiesBuilder.LinearProperties(aT.Shape(), aLProps);
        Assert.Equal(2.0, aLProps.Mass(), 1e-12);
    }

    [Fact]
    public void Copy_makes_new_TShapes_and_can_be_reused()
    {
        Shape aBox = Box10();
        ShapeSnapshot aSnap = ShapeSnapshot.Of(aBox);
        var aC = new Copy();
        Assert.False(aC.IsDone);
        aC.Perform(aBox, false);
        Shape aFirst = aC.Shape();
        Assert.False(aFirst.SharesGeometryWith(aBox));
        Assert.True(AllFrozen(aFirst));
        Shape aFirstVertex = aC.ModifiedShape(new Explorer(aBox, ShapeKind.Vertex).Current());

        // OCCT: copying the same shape again ("on force la copie") gives the same result, since the modifier keeps the
        // images of the shapes it already rebuilt; only the vertices are made again, so ModifiedShape of a vertex is
        // then not in the result (occt-issues.md)
        aC.Perform(aBox, false);
        Shape aSecond = aC.Shape();
        Assert.True(aSecond.SharesGeometryWith(aFirst));
        Shape aSecondVertex = aC.ModifiedShape(new Explorer(aBox, ShapeKind.Vertex).Current());
        Assert.False(aSecondVertex.IsSame(aFirstVertex));
        var aResultVertices = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(aSecond, ShapeKind.Vertex, aResultVertices);
        Assert.True(aResultVertices.Contains(aFirstVertex));
        Assert.False(aResultVertices.Contains(aSecondVertex));
        Assert.True(new Copy(aBox, false).Shape().SharesGeometryWith(aFirst) == false);
        // copyGeom false shares the surfaces
        Face aF = ShapeCasts.Face(new Explorer(aBox, ShapeKind.Face).Current());
        Face aFc = ShapeCasts.Face(aC.ModifiedShape(aF));
        Assert.Same(Tool.Surface(aF), Tool.Surface(aFc));
        var aDeep = new Copy(aBox);
        Face aFd = ShapeCasts.Face(aDeep.ModifiedShape(aF));
        Assert.NotSame(Tool.Surface(aF), Tool.Surface(aFd));
        aSnap.AssertUnchanged(aBox);

        // the history of every sub-shape, as BRepTools.CopyForWrite records it
        var anArgs = new NCollection_List<Shape>();
        anArgs.Append(aBox);
        var aHistory = new History(anArgs, aDeep);
        Assert.True(aHistory.Modified(aF)[0].IsSame(aFd));
        EngineAssert.Throws<global::Kerf.Engine.Foundation.NullObjectException>(() => new Copy(new Shape()));
    }

    [Fact]
    public void Copy_reused_on_a_shape_with_continuities_does_not_write_into_its_published_result()
    {
        // a box whose first edge is G1 between its two faces: the modifier sets the continuity on the copied edge,
        // and a second Perform on the same shape sets it again on the first result's edge, published (frozen) since
        Shape aBox = TestShapes.Box(10.0, 10.0, 10.0);
        var aMEF = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(aBox, ShapeKind.Edge, ShapeKind.Face, aMEF);
        Edge anE = ShapeCasts.Edge(aMEF.KeyAt(0));
        Face aF1 = ShapeCasts.Face(aMEF.ValueAt(0).First()), aF2 = ShapeCasts.Face(aMEF.ValueAt(0).Last());
        new BrepBuilder().Continuity(anE, aF1, aF2, Continuity.G1);
        TestShapes.Frozen(aBox);

        var aC = new Copy(aBox);
        Shape aFirst = aC.Shape();
        Edge aCopiedE = ShapeCasts.Edge(aC.ModifiedShape(anE));
        Assert.Equal(Continuity.G1,
                     Tool.Continuity(aCopiedE, ShapeCasts.Face(aC.ModifiedShape(aF1)), ShapeCasts.Face(aC.ModifiedShape(aF2))));
        aC.Perform(aBox);
        Assert.True(aC.Shape().SharesGeometryWith(aFirst));
    }

    [Fact]
    public void NurbsConvert_converts_curves_and_surfaces_and_keeps_the_input()
    {
        Face aCyl = TestShapes.Frozen(TestShapes.CylinderFace(2, 3));
        ShapeSnapshot aSnap = ShapeSnapshot.Of(aCyl);
        var aNC = new NurbsConvert(aCyl);
        Assert.True(aNC.IsDone);
        Shape aR = aNC.Shape();
        Assert.True(AllFrozen(aR));
        Face aRF = ShapeCasts.Face(new Explorer(aR, ShapeKind.Face).Current());
        Assert.Equal(SurfaceKind.BSplineSurface, new FaceSurfaceAdaptor(aRF).GetType());
        for (var anExp = new Explorer(aCyl, ShapeKind.Edge); anExp.More(); anExp.Next())
        {
            Edge anE = ShapeCasts.Edge(aNC.ModifiedShape(anExp.Current()));
            if (!Tool.Degenerated(anE))
            {
                Assert.Equal(BSplineCurve, new EdgeCurveAdaptor(anE).GetType());
            }
            Assert.True(Assert.Single(aNC.Modified(anExp.Current())).IsSameAndOriented(anE));
        }
        for (var anExp = new Explorer(aCyl, ShapeKind.Vertex); anExp.More(); anExp.Next())
        {
            Vertex aV = ShapeCasts.Vertex(aNC.ModifiedShape(anExp.Current()));
            Assert.True(Tool.Tolerance(aV) >= Tool.Tolerance(ShapeCasts.Vertex(anExp.Current())));
        }
        aSnap.AssertUnchanged(aCyl);
    }

    // OCCT: NurbsConvertModification keeps a B-spline face's surface (NewSurface is false) but copies its
    // triangulation, and BRepTools_Modifier then makes the face from the triangulation alone (occt-issues.md)
    [Fact]
    public void NurbsConvert_of_a_meshed_Bezier_face_keeps_its_surface_and_mesh()
    {
        var aPoles = new NCollection_Array2<Point3D>(1, 2, 1, 2);
        aPoles[1, 1] = new Point3D(0, 0, 0);
        aPoles[1, 2] = new Point3D(0, 1, 0);
        aPoles[2, 1] = new Point3D(1, 0, 0);
        aPoles[2, 2] = new Point3D(1, 1, 0.5);
        var aSurf = new global::Kerf.Geometry.BezierSurface(aPoles);
        Face aF = new MakeFace(aSurf, 0, 1, 0, 1, global::Kerf.Engine.Foundation.Precision.Confusion()).InternalFace();
        var aTri = new Triangulation(4, 2, true);
        (double u, double v)[] aUV = [(0, 0), (1, 0), (1, 1), (0, 1)];
        for (int i = 0; i < 4; i++)
        {
            aTri.SetNode(i + 1, aSurf.Value(aUV[i].u, aUV[i].v));
            aTri.SetUVNode(i + 1, new Point2D(aUV[i].u, aUV[i].v));
        }
        aTri.SetTriangle(1, new Triangle1(1, 2, 3));
        aTri.SetTriangle(2, new Triangle1(1, 3, 4));
        new BrepBuilder().UpdateFace(aF, aTri);
        TestShapes.Frozen(aF);

        // the face keeps its surface (OCCT's modifier made it a bare triangulation: occt-issues.md, unit 4H's
        // BRepTools_Modifier::Rebuild row; decision 1476), and the mesh; its area is the surface's
        Face aConverted = ShapeCasts.Face(new NurbsConvert(aF).Shape());
        Surface? aConvertedSurface = Tool.Surface(aConverted);
        Assert.NotNull(aConvertedSurface);
        Assert.NotNull(Tool.Triangulation(aConverted, out _));
        Assert.NotNull(Tool.Surface(aF));
        for (int i = 0; i <= 4; i++)
        {
            Point3D aP = aSurf.Value(0.25 * i, 0.5);
            Assert.True(new ProjectPointOnSurface(aP, aConvertedSurface).LowerDistance() < 1e-9);
        }
        var aBefore = new Properties();
        MassPropertiesBuilder.SurfaceProperties(aF, aBefore);
        var anAfter = new Properties();
        MassPropertiesBuilder.SurfaceProperties(aConverted, anAfter);
        Assert.Equal(aBefore.Mass(), anAfter.Mass(), 1e-9);
        Assert.True(new Analyzer(aConverted).IsValid());

        // without the mesh the face keeps its surface
        Face aBare = new MakeFace(aSurf, 0, 1, 0, 1, global::Kerf.Engine.Foundation.Precision.Confusion()).Face();
        Assert.NotNull(Tool.Surface(ShapeCasts.Face(new NurbsConvert(aBare).Shape())));
    }

    [Fact]
    public void GTransform_by_an_affinity_turns_a_circle_into_a_B_spline_ellipse()
    {
        Edge aCircle = new MakeEdge(new Circle3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 1)).Edge();
        ShapeSnapshot aSnap = ShapeSnapshot.Of(aCircle);
        var aG = new GeneralTransform3D();
        aG = aG.WithValue(1, 1, 3.0);
        var aGT = new GTransform(aCircle, aG);
        Assert.True(aGT.IsDone);
        Edge anE = ShapeCasts.Edge(aGT.Shape());
        Assert.True(anE.TShape()!.IsFrozen);
        var aC = new EdgeCurveAdaptor(anE);
        Assert.Equal(BSplineCurve, aC.GetType());
        Point3D aP = aC.Value(aC.FirstParameter());
        Assert.Equal(3.0, aP.X, 1e-9);
        Assert.True(aGT.ModifiedShape(aCircle).IsSame(anE));
        // Modified: OCCT's list of the last converted shape's image
        Assert.True(Assert.Single(aGT.Modified(aCircle)).IsSame(anE));
        var aProps = new Properties();
        MassPropertiesBuilder.LinearProperties(anE, aProps);
        Assert.Equal(13.364893591540853, aProps.Mass(), 1e-3); // the perimeter of the ellipse (3, 1), by Gauss integration
        aSnap.AssertUnchanged(aCircle);
    }

    // ------------------------------------------------------------ helpers

    [Fact]
    public void Collect_records_images_against_the_initial_shapes()
    {
        Shape aBox = Box10();
        var aT = new Transform(aBox, Transform3D.Translation(new Vector3D(1, 0, 0)), true);
        var aCollect = new Collect();
        aCollect.Add(aBox, aT);
        Shape aF = new Explorer(aBox, ShapeKind.Face).Current();
        Assert.True(aCollect.Modification().ContainsKey(aF));
        Shape aImage = aCollect.Modification().GetValue(aF).First();
        Assert.True(aImage.IsSame(aT.ModifiedShape(aF)));

        // a second modification of the image is recorded against the initial face
        var aNew = new MakeVertex(new Point3D(0, 0, 0)).Vertex();
        aCollect.AddModif(aImage, aNew);
        Assert.True(aCollect.Modification().GetValue(aF).First().IsSame(aNew));
        Assert.False(aCollect.Modification().ContainsKey(aImage));
        aCollect.AddGenerated(aF, aNew);
        Assert.True(aCollect.Generated().ContainsKey(aF));

        // Filter keeps only images in the shape: the vertex isn't one of the transformed box's
        aCollect.Filter(aT.Shape());
        Assert.Equal(0, aCollect.Modification().GetValue(aF).Extent());
        Shape anE = new Explorer(aBox, ShapeKind.Edge).Current();
        Assert.Equal(1, aCollect.Modification().GetValue(anE).Extent());
    }

    [Fact]
    public void FindPlane_finds_the_plane_of_planar_edges_only()
    {
        Wire aSquare = new MakePolygon(new Point3D(0, 0, 1), new Point3D(1, 0, 1), new Point3D(1, 1, 1),
                                                             new Point3D(0, 1, 1), true).Wire();
        var aFP = new FindPlane(aSquare);
        Assert.True(aFP.Found());
        PlaneSurface aPl = aFP.Plane()!;
        Assert.True(aPl.IsFrozen);
        Assert.True(aPl.Plane.Axis.Direction.IsParallel(new Direction3D(0, 0, 1), Angle.FromRadians(1e-12)));
        Assert.Equal(0.0, aPl.Plane.DistanceTo(new Point3D(0.3, 0.7, 1)), 1e-12);

        Wire aSkew = new MakePolygon(new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0.5),
                                                           new Point3D(0, 1, 0), true).Wire();
        Assert.False(new FindPlane(aSkew).Found());
        Assert.True(new FindPlane(aSkew, 0.5).Found());

        // a conic gives its own plane
        Edge aCirc = new MakeEdge(new Circle3D(new Frame3D(new Point3D(0, 0, 5), new Direction3D(1, 0, 0)), 2)).Edge();
        var aFC = new FindPlane(aCirc);
        Assert.True(aFC.Found());
        Assert.True(aFC.Plane()!.Plane.Axis.Direction.IsParallel(new Direction3D(1, 0, 0), Angle.FromRadians(1e-12)));
        Assert.False(new FindPlane().Found());
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(1.0e-16)]
    [InlineData(1.0e-12)]
    [InlineData(1.0e-8)]
    [InlineData(1.0e-6)]
    public void Revolving_an_arc_that_ends_at_the_axis_is_valid(double theGap)
    {
        // OCCT #1566: a quarter disk whose arc is tangent to the axis, ending theGap from it, as an arc through three
        // points usually does. Natively, invalid with volume 0.5655 for any gap up to 1e-7.
        double r = 1 - theGap;
        Circle3D aCircle = new(new Frame3D(new Point3D(1, 0, 1), new Direction3D(0, -1, 0), new Direction3D(-1, 0, 0)), r);
        Point3D aStart = new(theGap, 0, 1), anEnd = new(1, 0, theGap), aCorner = new(1, 0, 1);
        var aWire = new MakeWire();
        aWire.Add(new MakeEdge(aCircle, aStart, anEnd).Edge());
        aWire.Add(new MakeEdge(anEnd, aCorner).Edge());
        aWire.Add(new MakeEdge(aCorner, aStart).Edge());
        Face aFace = new MakeFace(aWire.Wire(), true).Face();
        Shape aSolid = new ApiMakeRevol(aFace, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), M_PI / 2).Shape();
        Assert.True(new Analyzer(aSolid).IsValid());
        double anExpected = M_PI * r * r / 4 * (1 - 4 * r / (3 * M_PI)) * (M_PI / 2);
        Assert.Equal(anExpected, MassPropertiesBuilder.VolumeProperties(aSolid).Mass(), 1.0e-5);
    }

    [Fact]
    public void A_parabola_of_focal_zero_projects_and_inverts_as_the_line_it_evaluates_as()
    {
        // OCCT #1617: natively the parameter is 0 whatever the point, and the projection of (1, 2, 0) is u = 0 at 2.236
        Frame3D aFrame = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        Parabola3D aParabola = new(aFrame, 0.0);
        Assert.Equal(2.0, Kerf.Engine.Geometry.ElCLib.Parameter(aParabola, Kerf.Engine.Geometry.ElCLib.Value(2.0, aParabola)), 1.0e-12);
        var aProjection = new ProjectPointOnCurve(new Point3D(1, 2, 0), new ParabolaCurve3D(aParabola));
        Assert.Equal(1, aProjection.NbPoints());
        Assert.Equal(1.0, aProjection.LowerDistanceParameter(), 1.0e-9);
        Assert.Equal(2.0, aProjection.LowerDistance(), 1.0e-9);
    }

    private static Shape RingOffset(double theHoleOffCentre, double theOffset)
    {
        var anOuter = new MakeWire();
        anOuter.Add(new MakeEdge(new Circle3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 5)).Edge());
        var aHole = new MakeWire();
        aHole.Add(new MakeEdge(new Circle3D(new Frame3D(new Point3D(theHoleOffCentre, 0, 0), new Direction3D(0, 0, -1)), 2)).Edge());
        var aFace = new MakeFace(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), anOuter.Wire(), true);
        aFace.Add(aHole.Wire());
        var anOffset = new Kerf.Engine.Offsets.Api.MakeWireOffset(aFace.Face());
        anOffset.Perform(theOffset);
        Assert.True(anOffset.IsDone);
        return anOffset.Shape();
    }

    [Theory]
    [InlineData(-0.2)]
    [InlineData(-1.0)]
    [InlineData(-2.0)]
    [InlineData(0.2)]
    public void Offsetting_a_ring_of_concentric_circles_matches_a_hole_a_hair_off_centre(double theOffset)
    {
        // OCCT #1606: natively an inward offset of concentric circles crashes, and only a hole 1e-7 or more off centre works
        Shape aRing = RingOffset(0.0, theOffset), aNear = RingOffset(1.0e-5, theOffset);
        Assert.Equal(MassPropertiesBuilder.LinearProperties(aNear).Mass(), MassPropertiesBuilder.LinearProperties(aRing).Mass(), 1.0e-3);
    }

    [Fact]
    public void Offsetting_a_circle_until_it_collapses_fails_without_the_general_algorithm()
    {
        // OCCT e177d7e68c: the case is settled once the circle is recognised
        var aWire = new MakeWire();
        aWire.Add(new MakeEdge(new Circle3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 1)).Edge());
        var anOffset = new Kerf.Engine.Offsets.Api.MakeWireOffset(new MakeFace(aWire.Wire(), true).Face());
        anOffset.Perform(-2.0);
        Assert.False(anOffset.IsDone);
    }
}
