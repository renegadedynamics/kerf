// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Curves;
using Kerf.Engine.Exchange.Brep;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Offsets.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Kernel.TestHarness;
using Xunit.Abstractions;
using static Kerf.Geometry.JoinKind;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// BRepOffsetAPI_MakeOffset (and through it BRepFill_OffsetWire, TrimEdgeTool, OffsetAncestors, the medial axis and
/// BRepAlgo_FaceRestrictor) against native OCCT, unit 5O2.
/// </summary>
/// <remarks>
/// <para>Inputs: planar faces and wires built by the port and written to a BRep file that both sides read (the port's
/// copy frozen, as a caller's): random polygons and profiles of segments and arcs of circles in random planes (as a face,
/// sometimes with a hole, or as a wire), random open polylines and arc chains (closed around, or open with
/// IsOpenResult), and build123d.NET's own uses: <c>Offset2D</c> (an empty maker, <c>Init(join)</c>, <c>AddWire</c>,
/// the face's outer wire outwards and its holes inwards; a straight line through <c>Init(plane face, join)</c>), and the
/// slot objects (two collinear segments, and an arc split in two halves, offset by half the height). Curves that aren't
/// lines or circles run through <c>SetApprox</c>, and <c>ConvertFace</c> is compared on its own.</para>
/// <para>Each case performs one or two offsets (the second with another distance or sign on the same maker) with
/// both join types. Compared: IsDone; the result as BRep text (the Free column masked, then canonically); for every
/// edge and vertex of the input, Generated as indices in the result (in order, else as a set: native lists follow
/// BRepFill_OffsetWire's map iterated by address, occt-issues.md); and the input left unchanged. A port's exception
/// where native succeeds or fails is a difference.</para>
/// </remarks>
public sealed class BRepOffsetAPIMakeOffsetOracleTests(ITestOutputHelper output) : IDisposable
{
    private readonly string myDirectory = Directory.CreateTempSubdirectory("occtnet-mkoffset-").FullName;
    private int myFileNumber;
    private readonly List<string> myDifferences = [];
    private int myCases, myPerforms, myIdentical, myFreeMasked, myCanonical, myNotDone, myEmpty, myHistory, myHistoryOrder, myRefused, myCrossing, myLeftOpen, myIncomplete;

    public void Dispose()
    {
        try
        {
            Directory.Delete(myDirectory, true);
        }
        catch (IOException)
        {
        }
    }

    private string NewFile() => Path.Combine(myDirectory, $"s{myFileNumber++}.brep");

    private string NativeText(N.TopoDS_Shape theShape)
    {
        string aFile = NewFile();
        Assert.True(N.BRepTools.Write(theShape, aFile, true, false, N.TopTools_FormatVersion.TopTools_FormatVersion_VERSION_3));
        string aText = File.ReadAllText(aFile);
        File.Delete(aFile);
        return aText;
    }

    private string PortText(in Shape theShape)
    {
        string aFile = NewFile();
        Assert.True(BrepTools.Write(theShape, aFile, true, false, FormatVersion.FormatVersion_VERSION_3));
        string aText = File.ReadAllText(aFile);
        File.Delete(aFile);
        return aText;
    }

    // Writes the port's shape and reads it on both sides (the port's frozen)
    private (N.TopoDS_Shape N, Shape P) Both(in Shape theShape)
    {
        string aFile = NewFile();
        Assert.True(BrepTools.Write(theShape, aFile, true, false, FormatVersion.FormatVersion_VERSION_3));
        var aNShape = new N.TopoDS_Shape();
        using (var aBuilder = new N.BRep_Builder())
        {
            Assert.True(N.BRepTools.Read(aNShape, aFile, aBuilder));
        }
        Assert.True(BrepTools.Read(out Shape aPShape, aFile));
        File.Delete(aFile);
        aPShape.TShape()!.FreezeGraph();
        return (aNShape, aPShape);
    }

    // ---- inputs ----

    private static Point3D OnPlane(in Frame3D theAx, double theU, double theV)
        => theAx.Origin.Translated(new Vector3D(theAx.XDirection) * theU + new Vector3D(theAx.YDirection) * theV);

    private static Edge Segment(in Point3D theA, in Point3D theB) => new MakeEdge(theA, theB).Edge();

    private static Edge Arc(in Point3D theA, in Point3D theM, in Point3D theB)
        => new MakeEdge(new MakeArcOfCircle(theA, theM, theB).Value()).Edge();

    // An arc through a point beside the middle of the chord (theBulge: the offset, relative to the chord's length)
    private static Edge Bulge(in Frame3D theAx, in Point3D theA, in Point3D theB, double theBulge)
    {
        var aSide = new Vector3D(theA, theB);
        Vector3D aNormal = new Vector3D(theAx.ZDirection).Cross(aSide);
        return Arc(theA, theA.Translated(aSide * 0.5).Translated(aNormal * theBulge), theB);
    }

    // A closed polygon around (theU, theV), some sides arcs
    private static Wire ClosedProfile(Oracle theOracle, in Frame3D theAx, double theRadius, double theU, double theV, bool theArcs)
    {
        int aNb = theOracle.Int(3, 8);
        var aPoints = new Point3D[aNb];
        for (int i = 0; i < aNb; i++)
        {
            double anAngle = 2.0 * Math.PI * (i + 0.3 * theOracle.Real(-1.0, 1.0)) / aNb;
            double r = theRadius * theOracle.Real(0.6, 1.4);
            aPoints[i] = OnPlane(theAx, theU + r * Math.Cos(anAngle), theV + r * Math.Sin(anAngle));
        }
        var aWire = new MakeWire();
        for (int i = 0; i < aNb; i++)
        {
            Point3D a = aPoints[i], b = aPoints[(i + 1) % aNb];
            aWire.Add(theArcs && theOracle.Int(0, 9) < 4 ? Bulge(theAx, a, b, theOracle.Real(-0.3, 0.3)) : Segment(a, b));
        }
        return aWire.Wire();
    }

    // An open chain of segments and arcs
    private static Wire OpenProfile(Oracle theOracle, in Frame3D theAx, double theSize, bool theArcs)
    {
        int aNb = theOracle.Int(1, 5);
        var aWire = new MakeWire();
        double u = 0, v = 0, anAngle = theOracle.Angle();
        Point3D a = OnPlane(theAx, u, v);
        for (int i = 0; i < aNb; i++)
        {
            anAngle += theOracle.Real(-1.5, 1.5);
            double aLength = theSize * theOracle.Real(0.3, 1.0);
            u += aLength * Math.Cos(anAngle);
            v += aLength * Math.Sin(anAngle);
            Point3D b = OnPlane(theAx, u, v);
            aWire.Add(theArcs && theOracle.Bool() ? Bulge(theAx, a, b, theOracle.Real(-0.4, 0.4)) : Segment(a, b));
            a = b;
        }
        return aWire.Wire();
    }

    // ---- the comparison ----

    private sealed record Spine(Shape Shape, bool IsFace, JoinKind Join, bool IsOpenResult, bool IsApprox,
                                bool IsBuild123d, Shape PlaneFace);

    private static N.GeomAbs_JoinType ToNative(JoinKind theJoin) => (N.GeomAbs_JoinType)(int)theJoin;

    private void Compare(Spine theSpine, double[] theOffsets, double theAlt, string theWhat)
    {
        (N.TopoDS_Shape aNIn, Shape aPIn) = Both(theSpine.Shape);
        string anInputText = PortText(aPIn);
        N.TopoDS_Shape? aNPlane = null;
        Shape aPPlane = new();
        if (!theSpine.PlaneFace.IsDefault)
        {
            (aNPlane, aPPlane) = Both(theSpine.PlaneFace);
        }
        myCases++;

        // the makers, as the case builds them
        using var aN = new N.BRepOffsetAPI_MakeOffset();
        var aP = new MakeWireOffset();
        if (theSpine.IsFace)
        {
            aN.Init(N.TopoDS.Face(aNIn), ToNative(theSpine.Join), theSpine.IsOpenResult);
            aP.Init(ShapeCasts.Face(aPIn), theSpine.Join, theSpine.IsOpenResult);
        }
        else if (aNPlane is not null)
        {
            // build123d.NET's straight line: the plane's face, then the wire
            aN.Init(N.TopoDS.Face(aNPlane), ToNative(theSpine.Join), theSpine.IsOpenResult);
            aP.Init(ShapeCasts.Face(aPPlane), theSpine.Join, theSpine.IsOpenResult);
            aN.AddWire(N.TopoDS.Wire(aNIn));
            aP.AddWire(ShapeCasts.Wire(aPIn));
        }
        else
        {
            aN.Init(ToNative(theSpine.Join), theSpine.IsOpenResult);
            aP.Init(theSpine.Join, theSpine.IsOpenResult);
            aN.AddWire(N.TopoDS.Wire(aNIn));
            aP.AddWire(ShapeCasts.Wire(aPIn));
        }
        aN.SetApprox(theSpine.IsApprox);
        aP.SetApprox(theSpine.IsApprox);

        foreach (double anOffset in theOffsets)
        {
            string aWhat = $"{theWhat} offset {anOffset}";
            myPerforms++;
            aN.Perform(anOffset, theAlt);
            try
            {
                aP.Perform(anOffset, theAlt);
            }
            catch (Exception e)
            {
                myDifferences.Add($"{aWhat}: native IsDone {aN.IsDone()}, the port throws {Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(e).GetType())} {e.StackTrace?.Split('\n')[0]}");
                return;
            }
            bool isDone = aN.IsDone();
            // A deliberate difference (Kerf decisions 2279, 2281): native gives, done, a parallel that isn't at the
            // offset from the spine (more than 2% nearer; or further, with round corners), and the port refuses it.
            // Native's calls are made as recorded; its parallel is put to the port's check, and nothing of the port's
            // is compared
            bool isRefused = isDone && !aP.IsDone;
            if (isDone != aP.IsDone && !isRefused)
            {
                // In a known item (decision 2994) the port's outcome is pinned by its snapshot
                if (Tape.PortOnly(aWhat + " done", aP.IsDone, isDone))
                {
                    continue;
                }
                myDifferences.Add($"{aWhat}: IsDone native {isDone}, port {aP.IsDone}");
                return;
            }
            if (!isDone)
            {
                myNotDone++;
                continue;
            }

            N.TopoDS_Shape aNRes = aN.Shape();
            Shape aPRes = isRefused ? new Shape() : aP.Shape();
            string aNT = NativeText(aNRes), aPT = isRefused ? "" : PortText(aPRes);
            BRepTextDiff aDiff = isRefused ? default! : BRepTextComparison.Compare(aNT, aPT);
            if (isRefused)
            {
                string aTextFile = NewFile();
                File.WriteAllText(aTextFile, aNT);
                Assert.True(BrepTools.Read(out Shape aNP, aTextFile));
                File.Delete(aTextFile);
                if (!global::Kerf.Engine.Construction.Filling.OffsetWire.KeepsItsDistance(aPIn, aNP, anOffset, theAlt, theSpine.Join, theSpine.IsOpenResult))
                {
                    myRefused++;
                }
                else if (aP.RefusedBecause?.Code == global::Kerf.Engine.Construction.Filling.OffsetWire.CrossesItselfCode
                         && global::Kerf.Engine.Construction.Filling.OffsetWire.Crossing(PlaneOf(theSpine, aPIn, aPPlane), aNP) is not null)
                {
                    // Kerf decision 2422: native's parallel crosses itself, and the port refuses it
                    myRefused++;
                    myCrossing++;
                }
                else if (!theSpine.IsOpenResult && LeftOpen(aNP))
                {
                    // Kerf decision 2442: native's parallel has a wire marked closed that isn't, and the port, as upstream
                    // 8f817f5da5, leaves it open, so isn't done
                    myRefused++;
                    myLeftOpen++;
                }
                else if (aP.RefusedBecause?.Code == global::Kerf.Engine.Construction.Filling.OffsetWire.IncompleteCode
                         && (HasNothingOutside(aPIn, aNP, anOffset)
                             || global::Kerf.Engine.Construction.Filling.OffsetWire.Crossing(PlaneOf(theSpine, aPIn, aPPlane), aPIn) is not null))
                {
                    // Kerf decision 83307: native's parallel outside a wire is nothing at all, or the spine crosses itself, and
                    // the port, finding nothing along one of its sides, refuses it
                    myRefused++;
                    myIncomplete++;
                }
                else if (!Tape.PortOnly(aWhat + " done", false, true))
                {
                    myDifferences.Add($"{aWhat}: the port refuses a parallel of native's that keeps its distance and doesn't cross itself ({aP.RefusedBecause?.Message})");
                }
            }
            else if (aDiff.IsIdentical)
            {
                myIdentical++;
            }
            else if (aDiff.IsIdenticalMaskingFree)
            {
                myIdentical++;
                myFreeMasked++;
            }
            else
            {
                string aTextFile = NewFile();
                File.WriteAllText(aTextFile, aNT);
                Assert.True(BrepTools.Read(out Shape aNP, aTextFile));
                File.Delete(aTextFile);
                CanonicalComparison aCanon = CanonicalShapeComparer.Compare(aNP, aPRes);
                if (aCanon.IsIdentical)
                {
                    myCanonical++;
                }
                else if (!Tape.PortOnly(aWhat + " result", Tape.TextOf(aPT), Tape.TextOf(aNT), false))
                {
                    myDifferences.Add($"{aWhat}: {aDiff}; canonically {aCanon}");
                    continue;
                }
            }

            // Generated, as indices of the result's edges and vertices
            var aNResMap = new N.TopTools_IndexedMapOfShape();
            N.TopExp.MapShapes(aNRes, aNResMap);
            IndexedSet<Shape> aPResMap = new(ShapeHasher.Instance);
            if (!isRefused)
            {
                Exploration.MapShapes(aPRes, aPResMap);
            }
            if (aNResMap.Extent() <= 1)
            {
                myEmpty++;
            }
            var aNInMap = new N.TopTools_IndexedMapOfShape();
            N.TopExp.MapShapes(aNIn, aNInMap);
            IndexedSet<Shape> aPInMap = new(ShapeHasher.Instance);
            Exploration.MapShapes(aPIn, aPInMap);
            var aNH = new List<string>();
            var aPH = new List<string>();
            for (int i = 1; i <= aNInMap.Extent(); i++)
            {
                N.TopoDS_Shape aNS = aNInMap.FindKey(i);
                if (aNS.ShapeType() is not (N.TopAbs_ShapeEnum.TopAbs_EDGE or N.TopAbs_ShapeEnum.TopAbs_VERTEX))
                {
                    continue;
                }
                aNH.Add($"{i}:" + string.Join(",", aN.Generated(aNS).Select(s => aNResMap.FindIndex(s))));
                if (!isRefused)
                {
                    aPH.Add($"{i}:" + string.Join(",", aP.Generated(aPInMap[i - 1]).Select(s => (aPResMap.IndexOf(s) + 1))));
                }
            }
            static string Sorted(string theEntry)
            {
                string[] aParts = theEntry.Split(':');
                return aParts[0] + ":" + string.Join(",", aParts[1].Split(',', StringSplitOptions.RemoveEmptyEntries).Select(int.Parse).Order());
            }
            if (isRefused)
            {
            }
            else if (aNH.SequenceEqual(aPH))
            {
                myHistory++;
            }
            else if (aNH.Select(Sorted).SequenceEqual(aPH.Select(Sorted)))
            {
                // the same shapes in another order: native's lists follow addresses (occt-issues.md, 5O2)
                myHistory++;
                myHistoryOrder++;
            }
            else if (!Tape.PortOnly(aWhat + " Generated", string.Join(" ", aPH), string.Join(" ", aNH), false))
            {
                myDifferences.Add($"{aWhat}: Generated native [{string.Join(" ", aNH)}], port [{string.Join(" ", aPH)}]");
            }
        }

        if (PortText(aPIn) != anInputText)
        {
            myDifferences.Add($"{theWhat}: the input changed");
        }
    }

    // The plane the port's offset works in: the spine's face, the plane's face given with a wire, or the wire's own plane
    private static Face PlaneOf(Spine theSpine, Shape theSpineShape, Shape thePlaneFace) =>
        theSpine.IsFace ? ShapeCasts.Face(theSpineShape)
        : !thePlaneFace.IsDefault ? ShapeCasts.Face(thePlaneFace)
        : new MakeFace(ShapeCasts.Wire(theSpineShape), true).Face();

    // An offset outwards of a wire that came to nothing, which none does
    private static bool HasNothingOutside(in Shape theSpine, in Shape theParallel, double theOffset) =>
        theSpine.Type == ShapeKind.Wire && theOffset > 0 && !new Explorer(theParallel, ShapeKind.Edge).More();

    // A wire of the shape marked closed whose ends aren't joined (decision 2442)
    private static bool LeftOpen(in Shape theShape)
    {
        for (Explorer anExp = new(theShape, ShapeKind.Wire); anExp.More(); anExp.Next())
        {
            if (anExp.Current().ClosedFlag && !global::Kerf.Engine.Topology.Brep.Tool.IsClosed(anExp.Current()))
            {
                return true;
            }
        }
        return false;
    }

    private void Report()
    {
        output.WriteLine($"{myCases} cases, {myPerforms} offsets; {myNotDone} not done on both sides; "
                         + $"results: {myIdentical} identical BRep text ({myFreeMasked} with the Free column masked), "
                         + $"{myCanonical} canonically identical, {myEmpty} empty; Generated identical: {myHistory} "
                         + $"({myHistoryOrder} in another order); refused by the port, native's not being at the offset "
                         + $"from the spine, crossing itself, left open or lacking a side: {myRefused} ({myCrossing} crossing, {myLeftOpen} left open, {myIncomplete} lacking a side); differences: {myDifferences.Count}");
        foreach (string aDiff in myDifferences.Take(30))
        {
            output.WriteLine("  " + aDiff);
        }
    }

    private static JoinKind Join(Oracle theOracle) => theOracle.Bool() ? global::Kerf.Geometry.JoinKind.Arc : Intersection;

    [Fact]
    public void Random_closed_profiles_both_joins_and_signs()
    {
        Tape.AcceptOtherArguments(Tape.WireKeepsCallersEdges); // plan 3.2's second level (unit 10H3)
        var anOracle = new Oracle(output, 5995);
        foreach (int i in Tape.Budget(300))
        {
            Frame3D anAx = anOracle.Bool() ? new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)) : anOracle.Ax2();
            double aSize = anOracle.Real(1.0, 50.0);
            bool isArcs = i % 2 == 1;
            bool isFace = anOracle.Int(0, 2) > 0;
            bool isHole = isFace && anOracle.Int(0, 3) == 0;
            Shape aShape;
            try
            {
                Wire anOuter = ClosedProfile(anOracle, anAx, aSize, 0, 0, isArcs);
                if (isFace)
                {
                    var aMaker = new MakeFace(anOuter, true);
                    if (isHole)
                    {
                        Wire aHole = ClosedProfile(anOracle, anAx, aSize * 0.2, 0, 0, isArcs);
                        // a hole runs the other way to the outer wire
                        aMaker.Add(ShapeCasts.Wire(aHole.Reversed()));
                    }
                    aShape = aMaker.Face();
                }
                else
                {
                    aShape = anOuter;
                }
            }
            catch (Exception caught) when (Refusal.IsFailure(caught))
            {
                continue; // a degenerate arc
            }
            JoinKind aJoin = Join(anOracle);
            double d1 = aSize * anOracle.Real(0.02, 0.6) * (anOracle.Bool() ? 1 : -1);
            double[] anOffsets = anOracle.Int(0, 2) == 0 ? [d1, -d1 * anOracle.Real(0.3, 1.2)] : [d1];
            double anAlt = anOracle.Int(0, 4) == 0 ? anOracle.Real(-5, 5) : 0.0;
            Compare(new Spine(aShape, isFace, aJoin, false, false, false, new Shape()), anOffsets, anAlt,
                    $"{(isArcs ? "arcs" : "polygon")} #{i} {(isFace ? isHole ? "face with a hole" : "face" : "wire")} {aJoin} alt {anAlt}");
        }
        Report();
        if (myCases > 119)
        {
            Assert.Equal(2, myIncomplete); // #49 and #119: another is a fault, not a known refusal
        }
        Assert.Empty(myDifferences);
    }

    [Fact]
    public void Random_open_wires_closed_around_or_open()
    {
        Tape.AcceptOtherArguments(Tape.WireKeepsCallersEdges); // plan 3.2's second level (unit 10H3)
        var anOracle = new Oracle(output, 5996);
        foreach ((string anItem, Tape.TapePoint anEnd, string aCause) in s_openWiresKnown)
        {
            Tape.KnownItem(anItem, anEnd, aCause);
        }
        foreach (int i in Tape.Budget(300))
        {
            Tape.Item($"open wire #{i}", () =>
            {
                Frame3D anAx = anOracle.Bool() ? new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)) : anOracle.Ax2();
                double aSize = anOracle.Real(1.0, 50.0);
                bool isArcs = i % 2 == 1;
                Wire aWire;
                try
                {
                    aWire = OpenProfile(anOracle, anAx, aSize, isArcs);
                }
                catch (Exception caught) when (Refusal.IsFailure(caught))
                {
                    return;
                }
                // a single segment has no plane: give it one, as build123d.NET does
                Shape aPlane = new();
                if (!isArcs && new MakeFace(aWire, true).Error() != FaceError.FaceDone)
                {
                    aPlane = new MakeFace(new Plane3D(anAx.Origin, anAx.ZDirection)).Face();
                }
                JoinKind aJoin = Join(anOracle);
                bool isOpen = anOracle.Bool();
                double d1 = aSize * anOracle.Real(0.02, 0.5) * (anOracle.Bool() ? 1 : -1);
                double[] anOffsets = anOracle.Int(0, 2) == 0 ? [d1, -d1 * anOracle.Real(0.3, 1.2)] : [d1];
                Compare(new Spine(aWire, false, aJoin, isOpen, false, false, aPlane), anOffsets, 0.0,
                        $"open {(isArcs ? "arcs" : "polyline")} #{i} {aJoin} {(isOpen ? "open result" : "closed result")}");
            }, anOracle);
        }
        Report();
        Assert.Empty(myDifferences);
    }

    // TrimEdgeTool's intersections of a bisector line with a parallel circle (Geom2dInt_GInter, IntCurve_IntConicConic):
    // bit-identical since decision 916 fixed the port's angle in LineCircleGeometricIntersection
    [Fact]
    public void Line_circle_and_circle_circle_intersections()
    {
        var anOracle = new Oracle(output, 2);
        int aSame = 0, aDiff = 0;
        foreach (int i in Tape.Budget(2000))
        {
            double cx = anOracle.Real(-10, 10), cy = anOracle.Real(-10, 10), r = anOracle.Real(1, 10);
            double dx = anOracle.Real(-1, 1), dy = anOracle.Real(-1, 1);
            var aC = new CircleCurve2D(new Axis2D(new Point2D(cx, cy), new Direction2D(dx, dy)), r);
            var aNC = new N.Geom2d_Circle(new N.gp_Ax2d(new N.gp_Pnt2d(cx, cy), new N.gp_Dir2d(dx, dy)), r);
            double px = cx + anOracle.Real(-r, r), py = cy + anOracle.Real(-r, r), ex = anOracle.Real(-1, 1), ey = anOracle.Real(-1, 1);
            Curve2D aL;
            N.Geom2d_Curve aNL;
            if (i % 2 == 0)
            {
                aL = new LineCurve2D(new Point2D(px, py), new Direction2D(ex, ey));
                aNL = new N.Geom2d_Line(new N.gp_Pnt2d(px, py), new N.gp_Dir2d(ex, ey));
            }
            else
            {
                double r2 = anOracle.Real(1, 10);
                aL = new CircleCurve2D(new Axis2D(new Point2D(px, py), new Direction2D(ex, ey)), r2);
                aNL = new N.Geom2d_Circle(new N.gp_Ax2d(new N.gp_Pnt2d(px, py), new N.gp_Dir2d(ex, ey)), r2);
            }
            var aP = new CurveCurveIntersection2D(aC, aL, 1e-7);
            var aN = new N.Geom2dAPI_InterCurveCurve(aNC, aNL, 1e-7);
            string sp = "", sn = "";
            for (int k = 1; k <= aP.NbPoints(); k++)
            {
                sp += $"{aP.Point(k).X:R},{aP.Point(k).Y:R};";
            }
            for (int k = 1; k <= aN.NbPoints(); k++)
            {
                sn += $"{aN.Point(k).X():R},{aN.Point(k).Y():R};";
            }
            if (sp == sn)
            {
                aSame++;
            }
            else
            {
                aDiff++;
                output.WriteLine($"{(i % 2 == 0 ? "line" : "circle")} #{i}: native {sn} port {sp}");
            }
        }
        output.WriteLine($"{aSame} identical, {aDiff} different");
        Assert.Equal(0, aDiff);
    }

    // Decision 2967's causes: the side of one circle or arc's offset (#1760, upstream da3425a05d), and a wire's on a plane
    // face with no wire of its own, which kept no sign in native OCCT
    private const string SideOfOneCircle =
        "decision 2967 (#1760, upstream da3425a05d): one circle or arc is offset to the side asked, where native 8.0.1 flipped an arc's sign again and read no circle's sense";
    private const string SideOnAPlane =
        "decision 2967: a wire offset with an open result on a plane face with no wire of its own goes to the side asked, where native made one domain for both signs";

    // The known items and where the recording's item ends (KERF_TAPE_POINTS, from the base f96dabdeb)
    // Every open single arc: the even items (the odd ones are closed around, whose side 8.0.1 had right)
    private static readonly (string Item, Tape.TapePoint End)[] s_singleArcsKnown =
    [
        ("single arc #0", new Tape.TapePoint(37, 1802, 3282168754, 15, 4)),
        ("single arc #2", new Tape.TapePoint(116, 6159, 4041703804, 50, 12)),
        ("single arc #4", new Tape.TapePoint(195, 10306, 1709461859, 85, 20)),
        ("single arc #6", new Tape.TapePoint(274, 14546, 1056749228, 120, 28)),
        ("single arc #8", new Tape.TapePoint(353, 18877, 2620571506, 155, 36)),
        ("single arc #10", new Tape.TapePoint(432, 23207, 2351989598, 190, 44)),
        ("single arc #12", new Tape.TapePoint(511, 27572, 4239306798, 225, 52)),
        ("single arc #14", new Tape.TapePoint(590, 31807, 2757863607, 260, 60)),
        ("single arc #16", new Tape.TapePoint(669, 36111, 3595336590, 295, 68)),
        ("single arc #18", new Tape.TapePoint(748, 40306, 891344459, 330, 76)),
        ("single arc #20", new Tape.TapePoint(827, 44699, 2646367536, 365, 84)),
        ("single arc #22", new Tape.TapePoint(906, 49017, 2904482295, 400, 92)),
        ("single arc #24", new Tape.TapePoint(985, 53170, 3012600809, 435, 100)),
        ("single arc #26", new Tape.TapePoint(1064, 57577, 4101149220, 470, 108)),
        ("single arc #28", new Tape.TapePoint(1143, 61891, 3363378973, 505, 116)),
        ("single arc #30", new Tape.TapePoint(1222, 66145, 3599174275, 540, 124)),
        ("single arc #32", new Tape.TapePoint(1301, 70488, 4139181035, 575, 132)),
        ("single arc #34", new Tape.TapePoint(1380, 74837, 1989800657, 610, 140)),
        ("single arc #36", new Tape.TapePoint(1459, 79111, 4011010156, 645, 148)),
        ("single arc #38", new Tape.TapePoint(1538, 83452, 679832329, 680, 156)),
        ("single arc #40", new Tape.TapePoint(1617, 87791, 3411405427, 715, 164)),
        ("single arc #42", new Tape.TapePoint(1696, 92084, 1928768235, 750, 172)),
        ("single arc #44", new Tape.TapePoint(1775, 96435, 1941482702, 785, 180)),
        ("single arc #46", new Tape.TapePoint(1854, 100784, 4160183331, 820, 188)),
        ("single arc #48", new Tape.TapePoint(1933, 105113, 941159910, 855, 196)),
        ("single arc #50", new Tape.TapePoint(2012, 109402, 3682571213, 890, 204)),
        ("single arc #52", new Tape.TapePoint(2091, 113737, 2415842206, 925, 212)),
        ("single arc #54", new Tape.TapePoint(2170, 118083, 2048007134, 960, 220)),
        ("single arc #56", new Tape.TapePoint(2249, 122336, 2627843663, 995, 228)),
        ("single arc #58", new Tape.TapePoint(2328, 126678, 1430954072, 1030, 236)),
        ("single arc #60", new Tape.TapePoint(2407, 131026, 4168518059, 1065, 244)),
        ("single arc #62", new Tape.TapePoint(2486, 135395, 4267935617, 1100, 252)),
        ("single arc #64", new Tape.TapePoint(2565, 139658, 2382851021, 1135, 260)),
        ("single arc #66", new Tape.TapePoint(2644, 144031, 436946693, 1170, 268)),
        ("single arc #68", new Tape.TapePoint(2723, 148379, 2193556901, 1205, 276)),
        ("single arc #70", new Tape.TapePoint(2802, 152729, 629455836, 1240, 284)),
        ("single arc #72", new Tape.TapePoint(2881, 157016, 3076017768, 1275, 292)),
        ("single arc #74", new Tape.TapePoint(2960, 161379, 1183629696, 1310, 300)),
        ("single arc #76", new Tape.TapePoint(3039, 165671, 3964233177, 1345, 308)),
        ("single arc #78", new Tape.TapePoint(3118, 170048, 895240480, 1380, 316)),
        ("single arc #80", new Tape.TapePoint(3197, 174394, 2428392251, 1415, 324)),
        ("single arc #82", new Tape.TapePoint(3276, 178734, 484089319, 1450, 332)),
        ("single arc #84", new Tape.TapePoint(3355, 183065, 2441334301, 1485, 340)),
        ("single arc #86", new Tape.TapePoint(3434, 187399, 1951251777, 1520, 348)),
        ("single arc #88", new Tape.TapePoint(3513, 191748, 2185545017, 1555, 356)),
        ("single arc #90", new Tape.TapePoint(3592, 196103, 788104062, 1590, 364)),
        ("single arc #92", new Tape.TapePoint(3671, 200490, 867873799, 1625, 372)),
        ("single arc #94", new Tape.TapePoint(3750, 204815, 598750250, 1660, 380)),
        ("single arc #96", new Tape.TapePoint(3829, 209165, 172906055, 1695, 388)),
        ("single arc #98", new Tape.TapePoint(3908, 213547, 1371896615, 1730, 396)),
        ("single arc #100", new Tape.TapePoint(3987, 217912, 83969385, 1765, 404)),
        ("single arc #102", new Tape.TapePoint(4066, 222294, 4162455103, 1800, 412)),
        ("single arc #104", new Tape.TapePoint(4145, 226668, 3190781507, 1835, 420)),
        ("single arc #106", new Tape.TapePoint(4224, 231014, 312790529, 1870, 428)),
        ("single arc #108", new Tape.TapePoint(4303, 235421, 2436625855, 1905, 436)),
        ("single arc #110", new Tape.TapePoint(4382, 239772, 2541578421, 1940, 444)),
        ("single arc #112", new Tape.TapePoint(4461, 244015, 726929068, 1975, 452)),
        ("single arc #114", new Tape.TapePoint(4540, 248206, 1983364694, 2010, 460)),
        ("single arc #116", new Tape.TapePoint(4619, 252494, 92440649, 2045, 468)),
        ("single arc #118", new Tape.TapePoint(4698, 256674, 2162369910, 2080, 476)),
        ("single arc #120", new Tape.TapePoint(4777, 261040, 3887225825, 2115, 484)),
        ("single arc #122", new Tape.TapePoint(4856, 265382, 3192402373, 2150, 492)),
        ("single arc #124", new Tape.TapePoint(4935, 269737, 1765982144, 2185, 500)),
        ("single arc #126", new Tape.TapePoint(5014, 273953, 2436052947, 2220, 508)),
        ("single arc #128", new Tape.TapePoint(5093, 278134, 3008667338, 2255, 516)),
        ("single arc #130", new Tape.TapePoint(5172, 282439, 2708710470, 2290, 524)),
        ("single arc #132", new Tape.TapePoint(5251, 286809, 2146742971, 2325, 532)),
        ("single arc #134", new Tape.TapePoint(5330, 291158, 3994227815, 2360, 540)),
        ("single arc #136", new Tape.TapePoint(5409, 295479, 1070075854, 2395, 548)),
        ("single arc #138", new Tape.TapePoint(5488, 299757, 1527103885, 2430, 556)),
        ("single arc #140", new Tape.TapePoint(5567, 304103, 1711376540, 2465, 564)),
        ("single arc #142", new Tape.TapePoint(5646, 308284, 3713977473, 2500, 572)),
        ("single arc #144", new Tape.TapePoint(5725, 312651, 829254967, 2535, 580)),
        ("single arc #146", new Tape.TapePoint(5804, 316801, 1348701389, 2570, 588)),
        ("single arc #148", new Tape.TapePoint(5883, 321150, 2578673526, 2605, 596)),
        ("single arc #150", new Tape.TapePoint(5962, 325477, 1057311650, 2640, 604)),
        ("single arc #152", new Tape.TapePoint(6041, 329826, 3739895259, 2675, 612)),
        ("single arc #154", new Tape.TapePoint(6120, 334177, 2774728058, 2710, 620)),
        ("single arc #156", new Tape.TapePoint(6199, 338507, 791057076, 2745, 628)),
        ("single arc #158", new Tape.TapePoint(6278, 342888, 4105468581, 2780, 636)),
        ("single arc #160", new Tape.TapePoint(6357, 347239, 3218512983, 2815, 644)),
        ("single arc #162", new Tape.TapePoint(6436, 351589, 605932760, 2850, 652)),
        ("single arc #164", new Tape.TapePoint(6515, 355939, 2752649704, 2885, 660)),
        ("single arc #166", new Tape.TapePoint(6594, 360259, 650142153, 2920, 668)),
        ("single arc #168", new Tape.TapePoint(6673, 364554, 2951904127, 2955, 676)),
        ("single arc #170", new Tape.TapePoint(6752, 368818, 1870049047, 2990, 684)),
        ("single arc #172", new Tape.TapePoint(6831, 373165, 4143616195, 3025, 692)),
        ("single arc #174", new Tape.TapePoint(6910, 377435, 3408047860, 3060, 700)),
        ("single arc #176", new Tape.TapePoint(6989, 381690, 3743422087, 3095, 708)),
        ("single arc #178", new Tape.TapePoint(7068, 386022, 1888973444, 3130, 716)),
        ("single arc #180", new Tape.TapePoint(7147, 390279, 1591285876, 3165, 724)),
        ("single arc #182", new Tape.TapePoint(7226, 394546, 1330180654, 3200, 732)),
        ("single arc #184", new Tape.TapePoint(7305, 398864, 792500143, 3235, 740)),
        ("single arc #186", new Tape.TapePoint(7384, 403236, 622287423, 3270, 748)),
        ("single arc #188", new Tape.TapePoint(7463, 407520, 3607377938, 3305, 756)),
        ("single arc #190", new Tape.TapePoint(7542, 411872, 4239048391, 3340, 764)),
        ("single arc #192", new Tape.TapePoint(7621, 416238, 2383851836, 3375, 772)),
        ("single arc #194", new Tape.TapePoint(7700, 420591, 3129771527, 3410, 780)),
        ("single arc #196", new Tape.TapePoint(7779, 424838, 1571497993, 3445, 788)),
        ("single arc #198", new Tape.TapePoint(7858, 429185, 1647541452, 3480, 796)),
    ];

    // Each with its cause: a wire of one arc (#13, #29: the side of one circle) or one segment on its plane's face (the
    // rest: the side on a plane with no wire)
    private static readonly (string Item, Tape.TapePoint End, string Cause)[] s_openWiresKnown =
    [
        ("open wire #13", new Tape.TapePoint(1279, 99792, 1146139445, 612, 286), SideOfOneCircle),
        ("open wire #29", new Tape.TapePoint(2409, 162277, 794697796, 1120, 610), SideOfOneCircle),
        ("open wire #56", new Tape.TapePoint(4623, 274263, 373546835, 2108, 1186), SideOnAPlane),
        ("open wire #102", new Tape.TapePoint(8199, 466987, 3109935744, 3717, 2151), SideOnAPlane),
        ("open wire #108", new Tape.TapePoint(8638, 491673, 3890379866, 3918, 2277), SideOnAPlane),
        ("open wire #142", new Tape.TapePoint(11145, 622816, 2908676827, 5035, 3008), SideOnAPlane),
    ];

    [Fact]
    public void Single_arcs_closed_around_and_open()
    {
        var anOracle = new Oracle(output, 1);
        // Known items (decision 2994): each runs in port-only mode, its comparisons made with its snapshot
        foreach ((string anItem, Tape.TapePoint anEnd) in s_singleArcsKnown)
        {
            Tape.KnownItem(anItem, anEnd, SideOfOneCircle);
        }
        foreach (int i in Tape.Budget(200))
        {
            Tape.Item($"single arc #{i}", () =>
            {
                Frame3D anAx = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
                double r = anOracle.Real(5, 20), a0 = anOracle.Angle(), a1 = a0 + anOracle.Real(0.3, 3.0);
                Point3D P(double t) => new(r * Math.Cos(t), r * Math.Sin(t), 0);
                Wire aW = new MakeWire(Arc(P(a0), P((a0 + a1) / 2), P(a1))).Wire();
                Compare(new Spine(aW, false, global::Kerf.Geometry.JoinKind.Arc, i % 2 == 0, false, false, new Shape()), [anOracle.Real(0.5, 3)], 0.0, $"single arc #{i} {(i % 2 == 0 ? "open" : "closed")}");
            }, anOracle);
        }
        Report();
        Assert.Empty(myDifferences);
    }

    [Fact]
    public void Build123d_Offset2D_and_slots()
    {
        Tape.AcceptOtherArguments(Tape.WireKeepsCallersEdges); // plan 3.2's second level (unit 10H3)
        var anOracle = new Oracle(output, 5997);
        Frame3D anXY = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        foreach (int i in Tape.Budget(120))
        {
            double h = anOracle.Real(0.5, 20.0);
            double c = anOracle.Real(1.0, 60.0);
            JoinKind aJoin = i % 4 == 3 ? Intersection : global::Kerf.Geometry.JoinKind.Arc;
            switch (i % 6)
            {
                case 0:
                {
                    // SlotCenterToCenter: two collinear segments (the centre one) offset by h / 2
                    var aW = new MakeWire(Segment(new Point3D(-c / 2, 0, 0), new Point3D(0, 0, 0)),
                                                         Segment(new Point3D(0, 0, 0), new Point3D(c / 2, 0, 0))).Wire();
                    Compare(new Spine(aW, false, aJoin, false, false, true, new Shape()), [h / 2], 0.0, $"SlotCenterToCenter #{i} {c} {h}");
                    break;
                }
                case 1:
                {
                    // SlotArc: an arc split in two halves (build123d.NET's workaround for one edge)
                    double r = anOracle.Real(5.0, 40.0), a0 = anOracle.Angle(), a1 = a0 + anOracle.Real(0.3, 4.0);
                    Point3D P(double t) => new(r * Math.Cos(t), r * Math.Sin(t), 0);
                    double am = (a0 + a1) / 2;
                    Wire aW;
                    try
                    {
                        aW = new MakeWire(Arc(P(a0), P((a0 + am) / 2), P(am)), Arc(P(am), P((am + a1) / 2), P(a1))).Wire();
                    }
                    catch (Exception caught) when (Refusal.IsFailure(caught))
                    {
                        continue;
                    }
                    Compare(new Spine(aW, false, aJoin, false, false, true, new Shape()), [Math.Min(h, r * 0.9) / 2], 0.0, $"SlotArc #{i} r {r} h {h}");
                    break;
                }
                case 2:
                {
                    // Offset2D of a face: the outer wire outwards, a hole inwards (each its own maker)
                    Wire anOuter = ClosedProfile(anOracle, anXY, c, 0, 0, true);
                    double d = c * anOracle.Real(0.02, 0.3);
                    Compare(new Spine(anOuter, false, aJoin, false, false, true, new Shape()), [d], 0.0, $"Offset2D outer #{i}");
                    Compare(new Spine(anOuter.Reversed(), false, aJoin, false, false, true, new Shape()), [-d], 0.0, $"Offset2D hole #{i}");
                    break;
                }
                case 3:
                {
                    // a straight line: a plane through it
                    Wire aW = new MakeWire(Segment(new Point3D(0, 0, 0), new Point3D(c, anOracle.Real(-5, 5), 0))).Wire();
                    Shape aPlane = new MakeFace(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Face();
                    Compare(new Spine(aW, false, aJoin, false, false, true, aPlane), [h / 2, -h / 3], 0.0, $"line #{i}");
                    break;
                }
                case 4:
                {
                    // a rectangle, as Offset2D's (Kind.Intersection keeps the corners)
                    var aW = new MakePolygon(new Point3D(-c / 2, -h / 2, 0), new Point3D(c / 2, -h / 2, 0), new Point3D(c / 2, h / 2, 0),
                                                            new Point3D(-c / 2, h / 2, 0), true).Wire();
                    double d = Math.Min(c, h) * anOracle.Real(0.05, 0.45) * (anOracle.Bool() ? 1 : -1);
                    Compare(new Spine(aW, false, aJoin, false, false, true, new Shape()), [d], 0.0, $"rectangle #{i} {c}x{h}");
                    break;
                }
                default:
                {
                    // SlotOverall: as the centre-to-centre slot, from the overall width
                    double w = c + h;
                    var aW = new MakeWire(Segment(new Point3D(-(w / 2 - h / 2), 0, 0), new Point3D(0, 0, 0)),
                                                         Segment(new Point3D(0, 0, 0), new Point3D(w / 2 - h / 2, 0, 0))).Wire();
                    Compare(new Spine(aW, false, aJoin, false, false, true, new Shape()), [h / 2], 0.0, $"SlotOverall #{i} {w} {h}");
                    break;
                }
            }
        }
        Report();
        Assert.Empty(myDifferences);
    }

    [Fact]
    public void Approximated_curves_and_ConvertFace()
    {
        var anOracle = new Oracle(output, 5998);
        int aConverted = 0;
        foreach (int i in Tape.Budget(60))
        {
            // an ellipse, or a closed B-spline through points around the origin
            Wire aW;
            if (i % 2 == 0)
            {
                double a = anOracle.Real(5, 30), b = a * anOracle.Real(0.3, 0.95);
                var anEllipse = new EllipseCurve3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), a, b);
                aW = new MakeWire(new MakeEdge(anEllipse).Edge()).Wire();
            }
            else
            {
                int aNb = anOracle.Int(4, 8);
                var aPoints = new NCollection_HArray1<Point3D>(1, aNb);
                for (int k = 1; k <= aNb; k++)
                {
                    double t = 2 * Math.PI * (k - 1) / aNb, r = anOracle.Real(10, 20);
                    aPoints[k] = new Point3D(r * Math.Cos(t), r * Math.Sin(t), 0);
                }
                var anInterp = new ApiInterpolate(aPoints, true, 1.0e-7);
                anInterp.Perform();
                aW = new MakeWire(new MakeEdge(anInterp.Curve()).Edge()).Wire();
            }
            bool isFace = i % 4 < 2;
            Shape aShape = isFace ? new MakeFace(aW, true).Face() : aW;
            Compare(new Spine(aShape, isFace, i % 3 == 0 ? Intersection : global::Kerf.Geometry.JoinKind.Arc, false, true, false, new Shape()),
                    [anOracle.Real(-3, 3)], 0.0, $"approx #{i} {(i % 2 == 0 ? "ellipse" : "B-spline")} {(isFace ? "face" : "wire")}");

            if (isFace)
            {
                (N.TopoDS_Shape aNF, Shape aPF) = Both(aShape);
                string aNT = NativeText(N.BRepOffsetAPI_MakeOffset.ConvertFace(N.TopoDS.Face(aNF), 0.1));
                string aPT = PortText(MakeWireOffset.ConvertFace(ShapeCasts.Face(aPF), 0.1));
                BRepTextDiff aDiff = BRepTextComparison.Compare(aNT, aPT);
                if (aDiff.IsIdentical || aDiff.IsIdenticalMaskingFree)
                {
                    aConverted++;
                }
                else
                {
                    myDifferences.Add($"ConvertFace #{i}: {aDiff}");
                }
            }
        }
        output.WriteLine($"ConvertFace: {aConverted} identical");
        Report();
        Assert.Empty(myDifferences);
    }
}
