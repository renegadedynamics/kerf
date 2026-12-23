// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Extrema;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Text;
using Xunit.Abstractions;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// BRepExtrema_DistShapeShape against native OCCT: IsDone, NbSolution, Value, InnerSolution, and for each solution
/// the points, the support types, the supports (by their place in the TopExp maps of the inputs, with their
/// orientation, or for a support built by the algorithm, such as the trimmed copy of an infinite edge, its BRep
/// text) and the parameters on edges and faces. Solutions are compared in order: OCCT splits the work by the number
/// of threads of its default pool, and the port takes the same number (the machine's logical processors), so the
/// order is OCCT's in both modes.
/// </summary>
/// <remarks>
/// Inputs: pairs of the random scenes of <see cref="ClassificationScenes"/> (built identically on both sides), their
/// vertices, edges and faces against each other, points inside solids (inner solutions), infinite lines and planes
/// (trimmed by the algorithm); and random native shapes (primitives, sweeps, Booleans, fillets, lofts) read by both
/// sides from native OCCT's BRep file. Each computation runs with a random deflection, in single- or multi-threaded
/// mode, with a random (obsolete) flag and algorithm.
/// </remarks>
public sealed class BRepExtremaOracleTests(ITestOutputHelper output) : IDisposable
{
    private readonly string myDirectory = Directory.CreateTempSubdirectory("occtnet-brepextrema-").FullName;
    private int myFileNumber;
    private int myNbComputations;
    private int myNbSolutions;
    private int myNbInner;
    private int myNbBuiltSupports;
    private int myNbRacingInner;
    private int myNbScaledPairs;
    private int myNbScaledDiffer;
    private readonly int[] mySupportKinds = new int[3];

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
        Assert.True(N.BRepTools.Write(theShape, aFile));
        return File.ReadAllText(aFile, Encoding.Latin1);
    }

    private string PortText(in Shape theShape)
    {
        string aFile = NewFile();
        Assert.True(BrepTools.Write(theShape, aFile));
        return File.ReadAllText(aFile, Encoding.Latin1);
    }

    /// <summary>The vertex, edge and face maps of an input, on both sides.</summary>
    private sealed class Maps
    {
        public readonly N.TopTools_IndexedMapOfShape[] NM = new N.TopTools_IndexedMapOfShape[3];
        public readonly IndexedSet<Shape>[] PM = new IndexedSet<Shape>[3];

        public Maps(N.TopoDS_Shape theN, in Shape theP)
        {
            ShapeKind[] aTypes = [ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face];
            for (int i = 0; i < 3; i++)
            {
                NM[i] = new N.TopTools_IndexedMapOfShape();
                N.TopExp.MapShapes(theN, TwinShapes.ToNative(aTypes[i]), NM[i]);
                PM[i] = new IndexedSet<Shape>(ShapeHasher.Instance);
                Exploration.MapShapes(theP, aTypes[i], PM[i]);
                int aNCount = NM[i].Extent();
                if (!Tape.PortOnly($"an input's {aTypes[i]} map", PM[i].Count, aNCount))
                {
                    Assert.Equal(aNCount, PM[i].Count);
                }
            }
        }
    }

    private void CompareSupport(Oracle theOracle, N.TopoDS_Shape theN, in Shape theP, Maps theMaps1, Maps theMaps2, string theWhat)
    {
        theOracle.Same((int)theN.ShapeType(), (int)theP.Type, theWhat + " type");
        int aKind = theP.Type switch
        {
            ShapeKind.Vertex => 0,
            ShapeKind.Edge => 1,
            _ => 2,
        };

        // the support may come from either input (an inner solution's vertex is the other shape's)
        int aNIndex = theMaps1.NM[aKind].FindIndex(theN);
        int aPIndex = theMaps1.PM[aKind].IndexOf(theP) + 1;
        int aNIndex2 = theMaps2.NM[aKind].FindIndex(theN);
        int aPIndex2 = theMaps2.PM[aKind].IndexOf(theP) + 1;
        theOracle.Same(aNIndex, aPIndex, theWhat + " index in shape 1");
        theOracle.Same(aNIndex2, aPIndex2, theWhat + " index in shape 2");
        theOracle.Same((int)theN.Orientation(), (int)theP.Orientation, theWhat + " orientation");
        if (aPIndex == 0 && aPIndex2 == 0)
        {
            // built by the algorithm (the trimmed copy of an infinite edge or face): compare it as a file
            myNbBuiltSupports++;
            Assert.True(theP.TShape()!.IsFrozen, theWhat + ": a support built by the algorithm is frozen");
            string aNText = NativeText(theN), aPText = PortText(theP);
            if (!Tape.PortOnly(theWhat + " built", Tape.TextOf(aPText), Tape.TextOf(aNText), aNText == aPText))
            {
                Assert.True(aNText == aPText, theWhat + ": the built support differs from native OCCT's");
            }
        }
    }

    /// <summary>Runs both sides on the pair with the same settings and compares everything.</summary>
    private void Compare(Oracle theOracle, Twin<N.TopoDS_Shape, Shape> theS1, Twin<N.TopoDS_Shape, Shape> theS2, string theWhat)
    {
        double aDeflection = theOracle.Int(0, 3) switch
        {
            0 => global::Kerf.Engine.Foundation.Precision.Confusion(),
            1 => 1e-5,
            2 => 1e-3,
            _ => theOracle.Real(1e-7, 1e-1),
        };
        bool aMulti = theOracle.Bool();
        int aFlag = theOracle.Int(0, 2);
        int anAlgo = theOracle.Int(0, 1);
        string aWhat = $"{theWhat} (deflection {aDeflection:R}, {(aMulti ? "multi" : "single")}-threaded)";

        using var aN = new N.BRepExtrema_DistShapeShape();
        aN.SetDeflection(aDeflection);
        aN.SetMultiThread(aMulti);
        aN.SetFlag((N.Extrema_ExtFlag)aFlag);
        aN.SetAlgo((N.Extrema_ExtAlgo)anAlgo);
        aN.LoadS1(theS1.N);
        aN.LoadS2(theS2.N);
        bool aNDone = aN.Perform();

        // A shape placed with a scale (decision 2452): the port is compared with native's recordings as OCCT classifies
        // it, and its own inner solution with that for the geometry the scale makes. The distances under a scale aren't
        // the geometry's either, which is why the public layer refuses such a placement
        bool aScaled = ClassificationScenes.HasScale(theS1.P) || ClassificationScenes.HasScale(theS2.P);
        var aP = new DistanceShapeShape();
        aP.SetDeflection(aDeflection);
        aP.SetMultiThread(aMulti);
        aP.LoadS1(theS1.P);
        aP.LoadS2(theS2.P);
        bool aPDone;
        using (aScaled ? UndoneFixes.Scope() : null)
        {
            aPDone = aP.Perform();
        }

        if (aScaled)
        {
            var aFixed = new DistanceShapeShape();
            aFixed.SetDeflection(aDeflection);
            aFixed.LoadS1(theS1.P);
            aFixed.LoadS2(theS2.P);
            var aBaked = new DistanceShapeShape();
            aBaked.SetDeflection(aDeflection);
            aBaked.LoadS1(ClassificationScenes.HasScale(theS1.P) ? ClassificationScenes.Baked(theS1.P) : theS1.P);
            aBaked.LoadS2(ClassificationScenes.HasScale(theS2.P) ? ClassificationScenes.Baked(theS2.P) : theS2.P);
            Assert.Equal(aBaked.Perform(), aFixed.Perform());
            Assert.Equal(aBaked.InnerSolution(), aFixed.InnerSolution());
            myNbScaledPairs++;
            myNbScaledDiffer += aFixed.InnerSolution() != aP.InnerSolution() ? 1 : 0;
        }

        myNbComputations++;
        theOracle.Same(aNDone, aPDone, aWhat + " Perform");
        theOracle.Same(aN.IsDone(), aP.IsDone, aWhat + " IsDone");
        theOracle.Same(aN.InnerSolution(), aP.InnerSolution(), aWhat + " InnerSolution");
        if (aMulti && aP.InnerSolution())
        {
            // OCCT's threads race to an inner point: which vertices (and how many) are found depends on the
            // scheduling, on both sides. Each solution must be a vertex of one input, at distance 0.
            myNbInner++;
            myNbRacingInner++;
            theOracle.Same(aN.Value(), aP.Value(), aWhat + " Value");
            var aMapsA = new Maps(theS1.N, theS1.P);
            var aMapsB = new Maps(theS2.N, theS2.P);
            for (int i = 1; i <= aP.SolutionCount; i++)
            {
                Shape aV = aP.SupportOnShape1(i);
                Assert.True(aP.SupportOnShape2(i).IsSame(aV), aWhat);
                Assert.True(aMapsA.PM[0].Contains(aV) || aMapsB.PM[0].Contains(aV), aWhat);
                Assert.Equal(Tool.Pnt(ShapeCasts.Vertex(aV)), aP.PointOnShape1(i));
            }
            return;
        }

        theOracle.Same(aN.NbSolution(), aP.SolutionCount, aWhat + " NbSolution");
        if (!aP.IsDone)
        {
            return;
        }

        if (aP.InnerSolution())
        {
            myNbInner++;
        }

        double aNValue = aN.Value(); // one native call, as the recording has it
        if (Tape.IsPortOnly || aP.Value() < aNValue - 1e-9 * Math.Max(1.0, aNValue))
        {
            Witnessed(aP, aWhat);
        }
        theOracle.Same(aNValue, aP.Value(), aWhat + " Value");
        if (Environment.GetEnvironmentVariable("KERF_DEBUG") == "1")
        {
            output.WriteLine($"{aWhat}: value {aN.Value():R} / {aP.Value():R}");
            for (int i = 1; i <= aP.SolutionCount; i++)
            {
                using N.gp_Pnt a1 = aN.PointOnShape1(i);
                using N.gp_Pnt a2 = aN.PointOnShape2(i);
                output.WriteLine($"  N {i}: {a1.X():R} {a1.Y():R} {a1.Z():R} | {a2.X():R} {a2.Y():R} {a2.Z():R} {aN.SupportTypeShape1(i)} {aN.SupportTypeShape2(i)}");
                output.WriteLine($"  P {i}: {aP.PointOnShape1(i)} | {aP.PointOnShape2(i)} {aP.SupportTypeShape1(i)} {aP.SupportTypeShape2(i)}");
            }
        }
        var aMaps1 = new Maps(theS1.N, theS1.P);
        var aMaps2 = new Maps(theS2.N, theS2.P);
        for (int i = 1; i <= aP.SolutionCount; i++)
        {
            myNbSolutions++;
            string aSol = $"{aWhat} solution {i}";
            using (N.gp_Pnt aNP = aN.PointOnShape1(i))
            {
                SamePoint(theOracle, aNP, aP.PointOnShape1(i), aSol + " PointOnShape1");
            }
            using (N.gp_Pnt aNP = aN.PointOnShape2(i))
            {
                SamePoint(theOracle, aNP, aP.PointOnShape2(i), aSol + " PointOnShape2");
            }

            for (int aSide = 1; aSide <= 2; aSide++)
            {
                SupportType aType = aSide == 1 ? aP.SupportTypeShape1(i) : aP.SupportTypeShape2(i);
                N.BRepExtrema_SupportType aNType = aSide == 1 ? aN.SupportTypeShape1(i) : aN.SupportTypeShape2(i);
                theOracle.Same((int)aNType, (int)aType, $"{aSol} SupportTypeShape{aSide}");
                mySupportKinds[(int)aType]++;
                using (N.TopoDS_Shape aNS = aSide == 1 ? aN.SupportOnShape1(i) : aN.SupportOnShape2(i))
                {
                    CompareSupport(theOracle, aNS, aSide == 1 ? aP.SupportOnShape1(i) : aP.SupportOnShape2(i), aMaps1, aMaps2,
                                   $"{aSol} SupportOnShape{aSide}");
                }

                if (aType == SupportType.IsOnEdge)
                {
                    double aNT = 0;
                    double aPT;
                    if (aSide == 1)
                    {
                        aN.ParOnEdgeS1(i, ref aNT);
                        aP.ParOnEdgeS1(i, out aPT);
                    }
                    else
                    {
                        aN.ParOnEdgeS2(i, ref aNT);
                        aP.ParOnEdgeS2(i, out aPT);
                    }
                    theOracle.Same(aNT, aPT, $"{aSol} ParOnEdgeS{aSide}");
                }
                else if (aType == SupportType.IsInFace)
                {
                    double aNU = 0, aNV = 0;
                    double aPU, aPV;
                    if (aSide == 1)
                    {
                        aN.ParOnFaceS1(i, ref aNU, ref aNV);
                        aP.ParOnFaceS1(i, out aPU, out aPV);
                    }
                    else
                    {
                        aN.ParOnFaceS2(i, ref aNU, ref aNV);
                        aP.ParOnFaceS2(i, out aPU, out aPV);
                    }
                    theOracle.Same(aNU, aPU, $"{aSol} ParOnFaceS{aSide} U");
                    theOracle.Same(aNV, aPV, $"{aSol} ParOnFaceS{aSide} V");
                }
            }
        }
    }

    // Lane GCS (fix/extcs-far-feet): where the port's least distance is below native's (and throughout known items, whose
    // native answers past their divergence aren't native's, less the classification), it must be a pair of the shapes',
    // apart from native: each solution's points on their supports (a vertex's point, the edge's curve at its parameter, the
    // face's surface at its parameters, inside or on the face) and the nearest as far apart as the value. Native's value then isn't the
    // least distance, and the difference is the port's nearer pair
    private void Witnessed(DistanceShapeShape theP, string theWhat)
    {
        myNbWitnessed++;
        double aValue = theP.Value(), aLeast = double.PositiveInfinity;
        for (int i = 1; i <= theP.SolutionCount; i++)
        {
            Point3D aP1 = theP.PointOnShape1(i), aP2 = theP.PointOnShape2(i);
            // (a solution may be further than the value, as native's can: pair 408's first two are)
            aLeast = Math.Min(aLeast, aP1.DistanceTo(aP2));
            for (int aSide = 1; aSide <= 2; aSide++)
            {
                Point3D aPoint = aSide == 1 ? aP1 : aP2;
                Shape aSupport = aSide == 1 ? theP.SupportOnShape1(i) : theP.SupportOnShape2(i);
                SupportType aType = aSide == 1 ? theP.SupportTypeShape1(i) : theP.SupportTypeShape2(i);
                double aScale = Math.Max(1.0, Math.Max(Math.Abs(aPoint.X), Math.Max(Math.Abs(aPoint.Y), Math.Abs(aPoint.Z))));
                Point3D anAt;
                if (aType == SupportType.IsVertex)
                {
                    anAt = Tool.Pnt(ShapeCasts.Vertex(aSupport));
                }
                else if (aType == SupportType.IsOnEdge)
                {
                    double aT;
                    if (aSide == 1)
                    {
                        theP.ParOnEdgeS1(i, out aT);
                    }
                    else
                    {
                        theP.ParOnEdgeS2(i, out aT);
                    }
                    var aCurve = new EdgeCurveAdaptor(ShapeCasts.Edge(aSupport));
                    Assert.True(aT >= aCurve.FirstParameter() - 1e-9 && aT <= aCurve.LastParameter() + 1e-9, $"{theWhat} solution {i}: edge parameter {aT:R} out of range");
                    anAt = aCurve.Value(aT);
                }
                else if (Tool.Surface(ShapeCasts.Face(aSupport)) is null)
                {
                    continue; // a face of a mesh alone: no surface to evaluate
                }
                else
                {
                    double aU, aV;
                    if (aSide == 1)
                    {
                        theP.ParOnFaceS1(i, out aU, out aV);
                    }
                    else
                    {
                        theP.ParOnFaceS2(i, out aU, out aV);
                    }
                    Face aFace = ShapeCasts.Face(aSupport);
                    var aSurface = new FaceSurfaceAdaptor(aFace, false);
                    anAt = aSurface.Value(aU, aV);
                    // a periodic surface's parameters into the face's own period, for the classifier
                    BRepToolsUV(aFace, out double aUMin, out double aVMin);
                    if (aSurface.IsUPeriodic)
                    {
                        aU = aUMin + ((aU - aUMin) % aSurface.UPeriod() + aSurface.UPeriod()) % aSurface.UPeriod();
                    }
                    if (aSurface.IsVPeriodic)
                    {
                        aV = aVMin + ((aV - aVMin) % aSurface.VPeriod() + aSurface.VPeriod()) % aSurface.VPeriod();
                    }
                    // (not in a known item: pair 291's port solution, of decision 2852's search credit, has a face point the
                    // classifier puts out of its face, with this lane's change and without it; an open item)
                    if (!Tape.IsPortOnly)
                    {
                        Containment aState = new FaceClassifier(aFace, new Point2D(aU, aV), Math.Max(1e-7, Tool.Tolerance(aFace))).State();
                        // (a face narrower than the plain classifier's 1e-5 at an edge's end, pair 231's of 8e-7 a side, has every
                        // point out by it, as by native's: there the face's own four sides tell, decision 89555)
                        Assert.True(aState is Containment.In or Containment.On || InNarrowRectangle(aFace, aU, aV), $"{theWhat} solution {i}: face point ({aU:R}, {aV:R}) {aState}");
                    }
                }
                Assert.True(anAt.DistanceTo(aPoint) <= 1e-7 * aScale, $"{theWhat} solution {i}: point on shape {aSide} {anAt.DistanceTo(aPoint):R} off its support");
            }
        }
        Assert.True(Math.Abs(aLeast - aValue) <= 1e-9 * Math.Max(1.0, aValue), $"{theWhat}: the nearest solution's points {aLeast:R} apart, value {aValue:R}");
    }

    // Whether the face's boundary is four straight sides along its parameters, under 1e-5 long, with the point between them
    private static bool InNarrowRectangle(Face theFace, double theU, double theV)
    {
        double aU0 = double.PositiveInfinity, aU1 = double.NegativeInfinity, aV0 = aU0, aV1 = aU1;
        int aCount = 0;
        for (var anExp = new Explorer(theFace, ShapeKind.Edge); anExp.More(); anExp.Next(), aCount++)
        {
            if (Tool.CurveOnSurface(ShapeCasts.Edge(anExp.Current()), theFace, out double aFirst, out double aLast) is not LineCurve2D aLine)
            {
                return false;
            }

            Point2D aP = aLine.Evaluate(aFirst), aQ = aLine.Evaluate(aLast);
            if (aP.X != aQ.X && aP.Y != aQ.Y)
            {
                return false;
            }

            (aU0, aU1) = (Math.Min(aU0, Math.Min(aP.X, aQ.X)), Math.Max(aU1, Math.Max(aP.X, aQ.X)));
            (aV0, aV1) = (Math.Min(aV0, Math.Min(aP.Y, aQ.Y)), Math.Max(aV1, Math.Max(aP.Y, aQ.Y)));
        }

        return aCount == 4 && aU1 - aU0 < 1e-5 && aV1 - aV0 < 1e-5 && theU >= aU0 && theU <= aU1 && theV >= aV0 && theV <= aV1;
    }

    private static void BRepToolsUV(Face theFace, out double theUMin, out double theVMin)
    {
        BrepTools.UVBounds(theFace, out theUMin, out _, out theVMin, out _);
        theUMin -= 1e-9;
        theVMin -= 1e-9;
    }

    private void Summary(Oracle theOracle, string theWhat)
    {
        output.WriteLine($"{myNbComputations} computations, {myNbSolutions} solutions ({myNbInner} inner); supports: "
                         + $"{mySupportKinds[0]} vertices, {mySupportKinds[1]} on edges, {mySupportKinds[2]} in faces; "
                         + $"{myNbBuiltSupports} built by the algorithm; {myNbRacingInner} multi-threaded inner solutions checked as valid, not compared; "
                         + $"{myNbScaledPairs} pairs with a shape placed with a scale, {myNbScaledDiffer} with an inner solution otherwise than native, as their geometry has it; "
                         + $"{myNbOriginPoints} native points at the origin (intended differences); "
                         + $"{myNbWitnessed} port values below native's witnessed by the port's own points");
        theOracle.Report(theWhat);
    }

    private static Twin<N.TopoDS_Shape, Shape> Pick(Oracle theOracle, Twin<N.TopoDS_Shape, Shape> theShape, ShapeKind theType)
    {
        List<Twin<N.TopoDS_Shape, Shape>> aList = ClassificationScenes.Explore(theShape, theType);
        return aList.Count == 0 ? theShape : aList[theOracle.Int(0, aList.Count - 1)];
    }

    private static Twin<N.TopoDS_Shape, Shape> PointVertex(in Point3D theP)
    {
        using var aNP = Oracle.ToNative(theP);
        using var aNMaker = new N.BRepBuilderAPI_MakeVertex(aNP);
        return new(aNMaker.Vertex(), new MakeVertex(theP).Vertex());
    }

    // A direction that native OCCT and the port normalise to the same numbers.
    private static Direction3D Dir(Oracle theOracle)
    {
        while (true)
        {
            Direction3D aD = Oracle.Settled(theOracle.Dir());
            using var aND = Oracle.ToNative(aD);
            if (aND.X() == aD.X && aND.Y() == aD.Y && aND.Z() == aD.Z)
            {
                return aD;
            }
        }
    }

    /// <summary>An infinite line through a point of the shape's box, as an edge.</summary>
    private static Twin<N.TopoDS_Shape, Shape> InfiniteLine(Oracle theOracle, in Point3D theP)
    {
        Direction3D aD = Dir(theOracle);
        using var aNP = Oracle.ToNative(theP);
        using var aND = Oracle.ToNative(aD);
        using var aNL = new N.gp_Lin(aNP, aND);
        using var aNMaker = new N.BRepBuilderAPI_MakeEdge(aNL);
        return new(aNMaker.Edge(), new MakeEdge(new Line3D(theP, aD)).Edge());
    }

    /// <summary>An infinite horizontal plane at the point's height, as a face.</summary>
    private static Twin<N.TopoDS_Shape, Shape> InfinitePlane(in Point3D theP)
    {
        using var aNP = Oracle.ToNative(theP);
        using var aND = new N.gp_Dir(0, 0, 1);
        using var aNPl = new N.gp_Pln(aNP, aND);
        using var aNMaker = new N.BRepBuilderAPI_MakeFace(aNPl);
        return new(aNMaker.Face(), new MakeFace(new Plane3D(theP, new Direction3D(0, 0, 1))).Face());
    }

    [Fact]
    public void DistShapeShape_on_twin_scenes_matches_native_OCCT()
    {
        var anOracle = new Oracle(output, 31011);
        // Known items (decision 2994): each runs its whole body in port-only mode, every comparison it makes of the port's
        // value with native's made with its snapshot of the port's own value (Recorded/Snapshots), and is passed over to
        // where the recording's item ends; the items after it are compared as before
        Tape.KnownItem("pair 17", new Tape.TapePoint(6092, 27457, 3095896306, 3278, 1759), KnownCauses.DistancePairs);
        Tape.KnownItem("pair 52", new Tape.TapePoint(20941, 83792, 224227053, 11322, 6807), KnownCauses.DistancePairs);
        Tape.KnownItem("pair 117", new Tape.TapePoint(48544, 195324, 1772020502, 26063, 16273), KnownCauses.PointJustInside);
        Tape.KnownItem("pair 159", new Tape.TapePoint(67500, 264936, 1272787347, 36314, 22610), KnownCauses.DistancePairs);
        Tape.KnownItem("pair 231", new Tape.TapePoint(95814, 375521, 2910344821, 51483, 32582), KnownCauses.NarrowFace);
        Tape.KnownItem("pair 291", new Tape.TapePoint(120929, 470559, 3817942847, 65159, 39180), KnownCauses.SearchCredit);
        Tape.KnownItem("pair 332", new Tape.TapePoint(140660, 542150, 2797696787, 75792, 45114), KnownCauses.DistancePairs);
        Tape.KnownItem("pair 408", new Tape.TapePoint(175368, 672878, 460000141, 94463, 55271), KnownCauses.NearerFoot);
        Tape.KnownItem("pair 431", new Tape.TapePoint(185155, 710072, 135515537, 99764, 57906), KnownCauses.DistancePairs);
        Tape.KnownItem("pair 444", new Tape.TapePoint(190678, 730113, 646061523, 102748, 59238), KnownCauses.DistancePairs);
        Tape.KnownItem("pair 455", new Tape.TapePoint(196234, 750507, 1291964327, 105802, 60581), KnownCauses.DistancePairs);
        // Known differences from native's recording, each listed by its whole text, native's value and the port's (decision
        // 2994), grouped by the decision that made them, bisected on Windows x64
        // decision 2735's search over the whole face, now from the point/surface extrema's nearest point where OCCT's ended further
        // (lane EXT, branch fix/extps-far-feet): every value is the port's nearer point, native's a far foot
        anOracle.Known("decision 2735 (1f2cd1ea2) with the extrema's added nearest point (lane EXT, fix/extps-far-feet): a point's distance to a face searched over the whole face, from a nearer foot than native's sampled search ends at",
            "pair 209: revolved cylinder / B-spline face and edge (vertex, shape) (deflection 1E-05, multi-threaded) Value: native 202.4986717849205, port 202.23118569736673 (relative difference 1.32E-003)",
            "pair 209: revolved cylinder / B-spline face and edge (vertex, shape) (deflection 1E-05, multi-threaded) solution 1 ParOnFaceS2 U: native 1.3560752911113267, port 2.496309256224303 (relative difference 8.41E-001)",
            "pair 209: revolved cylinder / B-spline face and edge (vertex, shape) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.X: native 94.46438529070471, port 93.85200387281935 (relative difference 5.28E-003)",
            "pair 209: revolved cylinder / B-spline face and edge (vertex, shape) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.Y: native 107.12136035039595, port 109.14364224285329 (relative difference 1.74E-002)",
            "pair 209: revolved cylinder / B-spline face and edge (vertex, shape) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.Z: native -116.07157668926877, port -114.3986907174349 (relative difference 1.44E-002)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) Value: native 310.2104636148911, port 307.3817864465211 (relative difference 9.12E-003)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) solution 1 ParOnFaceS2 U: native 0.3391060013010353, port -1.6214862091566837 (relative difference 1.96E+000)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) solution 1 ParOnFaceS2 V: native 2.5914011915608968, port 3.756849519050144 (relative difference 4.50E-001)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) solution 1 PointOnShape2.X: native -75.8935860684331, port -76.36769921247381 (relative difference 5.25E-003)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) solution 1 PointOnShape2.Y: native 71.53583209968029, port 69.64133143356084 (relative difference 2.10E-002)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) solution 1 PointOnShape2.Z: native -90.35957457337219, port -87.35194485874283 (relative difference 3.33E-002)",
            "pair 309: B-spline face and edge / cylinder (shape, point) (deflection 1E-05, single-threaded) Value: native 0.8024629140624565, port 0.8016349417894095 (relative difference 8.28E-004)",
            "pair 309: B-spline face and edge / cylinder (shape, point) (deflection 1E-05, single-threaded) solution 1 ParOnFaceS1 V: native 4.011364447998026, port 4.0027509280504425 (relative difference 2.15E-003)",
            "pair 309: B-spline face and edge / cylinder (shape, point) (deflection 1E-05, single-threaded) solution 1 PointOnShape1.X: native 4.886380218683828, port 4.890983111413545 (relative difference 4.95E-004)",
            "pair 309: B-spline face and edge / cylinder (shape, point) (deflection 1E-05, single-threaded) solution 1 PointOnShape1.Y: native 9.304405213308048, port 9.278149488107449 (relative difference 2.82E-003)",
            "pair 309: B-spline face and edge / cylinder (shape, point) (deflection 1E-05, single-threaded) solution 1 PointOnShape1.Z: native -0.17808960558091114, port -0.15644739146880116 (relative difference 2.33E-003)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) Value: native 144.33223247392226, port 142.46286647441855 (relative difference 1.30E-002)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) solution 1 ParOnFaceS1 U: native 3.8985928299404393, port 4.933541793252127 (relative difference 2.65E-001)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) solution 1 ParOnFaceS1 V: native 1.4805567167334333, port 0.49072159011416217 (relative difference 6.69E-001)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) solution 1 PointOnShape1.X: native 36.27391071717306, port 38.27073934111771 (relative difference 3.58E-002)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) solution 1 PointOnShape1.Y: native -53.918070000860624, port -52.93463939761189 (relative difference 1.77E-002)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) solution 1 PointOnShape1.Z: native 55.70249938392199, port 54.858402194035754 (relative difference 1.52E-002)");
        // the curve/surface extrema's nearer pair (lane GCS, fix/extcs-far-feet): every value is the port's nearer pair, witnessed by
        // its own points (Witnessed), native's a far one; pairs 290 and 344 were decision 2719's and are nearer again
        anOracle.Known(KnownCauses.NearerPair,
            "pair 44: cylinder / B-spline face and edge (faces) (deflection 1E-07, multi-threaded) Value: native 162.0428547342199, port 162.04180863192911 (relative difference 6.46E-006)",
            "pair 44: cylinder / B-spline face and edge (faces) (deflection 1E-07, multi-threaded) solution 1 ParOnEdgeS1: native 4.80659692561485, port 4.826919283692811 (relative difference 4.23E-003)",
            "pair 44: cylinder / B-spline face and edge (faces) (deflection 1E-07, multi-threaded) solution 1 ParOnFaceS2 V: native -1.7381347727170076, port -1.738420264673615 (relative difference 1.64E-004)",
            "pair 44: cylinder / B-spline face and edge (faces) (deflection 1E-07, multi-threaded) solution 1 PointOnShape1.X: native 64.11141366925659, port 64.10508018574137 (relative difference 4.28E-005)",
            "pair 44: cylinder / B-spline face and edge (faces) (deflection 1E-07, multi-threaded) solution 1 PointOnShape1.Y: native -148.0420114622275, port -148.04872316967595 (relative difference 4.53E-005)",
            "pair 44: cylinder / B-spline face and edge (faces) (deflection 1E-07, multi-threaded) solution 1 PointOnShape1.Z: native 27.76404594727012, port 27.7399617089644 (relative difference 1.63E-004)",
            "pair 44: cylinder / B-spline face and edge (faces) (deflection 1E-07, multi-threaded) solution 1 PointOnShape2.X: native 7.191715293302262, port 7.191838030187338 (relative difference 1.71E-005)",
            "pair 44: cylinder / B-spline face and edge (faces) (deflection 1E-07, multi-threaded) solution 1 PointOnShape2.Y: native 1.0022739889405385, port 1.0014243000659275 (relative difference 1.18E-004)",
            "pair 44: cylinder / B-spline face and edge (faces) (deflection 1E-07, multi-threaded) solution 1 PointOnShape2.Z: native -0.587950129842586, port -0.5881895067115264 (relative difference 3.33E-005)",
            "pair 80: B-spline face and edge / cylinder (shapes) (deflection 1E-05, multi-threaded) Value: native 28.71739533278886, port 27.957436742708836 (relative difference 2.65E-002)",
            "pair 80: B-spline face and edge / cylinder (shapes) (deflection 1E-05, multi-threaded) solution 1 ParOnEdgeS2: native 4.1133412990889076, port 4.262113225821689 (relative difference 3.62E-002)",
            "pair 80: B-spline face and edge / cylinder (shapes) (deflection 1E-05, multi-threaded) solution 1 ParOnFaceS1 U: native 2.2969583866235386, port 3.1416944894668157 (relative difference 3.68E-001)",
            "pair 80: B-spline face and edge / cylinder (shapes) (deflection 1E-05, multi-threaded) solution 1 PointOnShape1.X: native -13.388914863503599, port -12.303992485752465 (relative difference 4.16E-002)",
            "pair 80: B-spline face and edge / cylinder (shapes) (deflection 1E-05, multi-threaded) solution 1 PointOnShape1.Y: native -26.081234309777592, port -25.453277595851766 (relative difference 2.41E-002)",
            "pair 80: B-spline face and edge / cylinder (shapes) (deflection 1E-05, multi-threaded) solution 1 PointOnShape1.Z: native -14.132833106918298, port -14.483531483386066 (relative difference 1.34E-002)",
            "pair 80: B-spline face and edge / cylinder (shapes) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.X: native -2.4572013074369403, port -1.8965968649289355 (relative difference 1.56E-001)",
            "pair 80: B-spline face and edge / cylinder (shapes) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.Y: native -3.599031085898796, port -3.9234912201351246 (relative difference 9.02E-002)",
            "pair 84: B-spline face and edge / revolved cylinder (faces) (deflection 1E-07, single-threaded) Value: native 24.908358935263415, port 24.908144336212903 (relative difference 8.62E-006)",
            "pair 84: B-spline face and edge / revolved cylinder (faces) (deflection 1E-07, single-threaded) solution 1 ParOnEdgeS2: native 0.6107432701932723, port 0.6257819327250213 (relative difference 1.50E-002)",
            "pair 84: B-spline face and edge / revolved cylinder (faces) (deflection 1E-07, single-threaded) solution 1 ParOnFaceS1 V: native 0.01595937322101536, port 0.015567866161264377 (relative difference 3.92E-004)",
            "pair 84: B-spline face and edge / revolved cylinder (faces) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.X: native 1.0618285479399732, port 1.0617855258108053 (relative difference 4.05E-005)",
            "pair 84: B-spline face and edge / revolved cylinder (faces) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.Y: native 0.7398021550107339, port 0.7387012558238124 (relative difference 1.04E-003)",
            "pair 84: B-spline face and edge / revolved cylinder (faces) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.Z: native 0.018667068576215775, port 0.018146519091979812 (relative difference 4.90E-004)",
            "pair 84: B-spline face and edge / revolved cylinder (faces) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.X: native -11.698931290498928, port -11.718730973244298 (relative difference 1.03E-003)",
            "pair 84: B-spline face and edge / revolved cylinder (faces) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.Y: native -8.525282925807144, port -8.497446599534532 (relative difference 1.44E-003)",
            "pair 180: cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) Value: native 149.58763113146475, port 149.58433912712252 (relative difference 2.20E-005)",
            "pair 180: cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 ParOnEdgeS1: native 2.61807309079228, port 2.649399054793108 (relative difference 1.20E-002)",
            "pair 180: cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 ParOnFaceS2 U: native -0.3629533590666072, port -0.3635578632185039 (relative difference 6.05E-004)",
            "pair 180: cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 PointOnShape1.X: native -2.4785960517481405, port -2.522192499360541 (relative difference 1.76E-002)",
            "pair 180: cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 PointOnShape1.Y: native 1.4307563276132222, port 1.3524226606043592 (relative difference 3.16E-002)",
            "pair 180: cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.X: native -110.97239366449031, port -110.97052729012391 (relative difference 1.68E-005)",
            "pair 180: cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.Y: native 59.50641651615471, port 59.50341054635284 (relative difference 2.71E-005)",
            "pair 180: cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.Z: native 85.04571100739622, port 85.04643320633758 (relative difference 6.51E-006)",
            "pair 228: revolved cylinder / B-spline face and edge (faces) (deflection 0.08534054624210542, single-threaded) Value: native 86.18621604883674, port 86.08522782133527 (relative difference 1.17E-003)",
            "pair 228: revolved cylinder / B-spline face and edge (faces) (deflection 0.08534054624210542, single-threaded) solution 1 ParOnEdgeS1: native 0.5515011994377166, port 0.5799215382541296 (relative difference 2.84E-002)",
            "pair 228: revolved cylinder / B-spline face and edge (faces) (deflection 0.08534054624210542, single-threaded) solution 1 ParOnFaceS2 U: native 2.8742048610103526, port 3.7431957496065627 (relative difference 3.02E-001)",
            "pair 228: revolved cylinder / B-spline face and edge (faces) (deflection 0.08534054624210542, single-threaded) solution 1 PointOnShape1.X: native 2.1005042678288515, port 2.0629369773550907 (relative difference 1.79E-002)",
            "pair 228: revolved cylinder / B-spline face and edge (faces) (deflection 0.08534054624210542, single-threaded) solution 1 PointOnShape1.Y: native 1.2921727031989065, port 1.3513398911897154 (relative difference 2.82E-002)",
            "pair 228: revolved cylinder / B-spline face and edge (faces) (deflection 0.08534054624210542, single-threaded) solution 1 PointOnShape2.X: native 68.22620853448791, port 67.02804476208055 (relative difference 1.76E-002)",
            "pair 228: revolved cylinder / B-spline face and edge (faces) (deflection 0.08534054624210542, single-threaded) solution 1 PointOnShape2.Y: native 40.87375276190757, port 43.90714368055916 (relative difference 4.45E-002)",
            "pair 228: revolved cylinder / B-spline face and edge (faces) (deflection 0.08534054624210542, single-threaded) solution 1 PointOnShape2.Z: native -38.58436979025509, port -37.13764644415271 (relative difference 2.12E-002)",
            "pair 275: box / B-spline face and edge (edge, face) (deflection 0.001, single-threaded) Value: native 0.7476062055708941, port 0.7121694764228705 (relative difference 3.54E-002)",
            "pair 275: box / B-spline face and edge (edge, face) (deflection 0.001, single-threaded) solution 1 ParOnEdgeS1: native 9.976220565253184, port 10.203662152170978 (relative difference 2.28E-002)",
            "pair 275: box / B-spline face and edge (edge, face) (deflection 0.001, single-threaded) solution 1 PointOnShape1.X: native 9.976220565253184, port 10.203662152170978 (relative difference 2.28E-002)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) Value: native 6.665894526467618, port 5.906987417820254 (relative difference 1.14E-001)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 ParOnEdgeS1: native -0.43932834724083686, port -0.445226949356906 (relative difference 5.90E-003)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 ParOnFaceS2 V: native -1.1376174805395387, port -0.38486958848539266 (relative difference 6.62E-001)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.X: native 1.6440758663957884, port 1.6798621809299452 (relative difference 1.84E-002)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.Y: native 1.9429764610199527, port 1.8987296375691871 (relative difference 2.28E-002)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.Z: native 0.530775949898453, port 0.5525207260482627 (relative difference 1.12E-002)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.X: native -1.1295222796127546, port 0.1978337569083899 (relative difference 2.05E-001)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.Y: native 3.1498377367350057, port 2.960238929098214 (relative difference 2.93E-002)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.Z: native 6.470876035219268, port 6.17117627063155 (relative difference 4.63E-002)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) Value: native 33.35178006586385, port 32.21454119070503 (relative difference 3.41E-002)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 ParOnEdgeS2: native -0.35983609470165023, port -0.37843801987292697 (relative difference 1.86E-002)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 ParOnFaceS1 U: native 2.909283952875413, port 3.8276214942464706 (relative difference 3.16E-001)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 ParOnFaceS1 V: native 0.4458763117541636, port 1.3468473015410753 (relative difference 9.01E-001)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.X: native 6.882055664072678, port 8.246931227028359 (relative difference 1.98E-001)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.Y: native 3.181572568386438, port 4.872941761103092 (relative difference 2.46E-001)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.Z: native 0.2273643049092621, port 0.3170330321940519 (relative difference 1.30E-002)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.X: native 33.128742640167104, port 33.315997202930205 (relative difference 5.65E-003)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.Y: native 4.30994865759321, port 4.3648820273284406 (relative difference 1.66E-003)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.Z: native 20.774369530537033, port 20.54227643074004 (relative difference 7.01E-003)");
        // the face with a corner line inside it (lane CFD, fix/corner-face-distance): the port's nearer pair, on the line, its points
        // square to the cap; native's are not
        anOracle.Known(KnownCauses.Creases,
            "pair 260: revolved cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) Value: native 5.964362166195263, port 5.96292958825963 (relative difference 2.40E-004)",
            "pair 260: revolved cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 PointOnShape1.X: native 3.0715253635979725, port 2.9946060037680926 (relative difference 1.12E-002)",
            "pair 260: revolved cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 PointOnShape1.Y: native 2.301550886356557, port 2.1958642008229456 (relative difference 1.54E-002)",
            "pair 260: revolved cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.X: native 2.9946060065675066, port 2.9946060037680926 (relative difference 9.35E-010)",
            "pair 260: revolved cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.Y: native 2.1958642439117786, port 2.1958642008229456 (relative difference 1.44E-008)",
            "pair 260: revolved cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 PointOnShape2.Z: native -0.9027565215083588, port -0.9027565652051739 (relative difference 1.46E-008)",
            "pair 260: revolved cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 ParOnFaceS1 U: native -0.46089571471722646, port -0.5378150745471064 (relative difference 7.69E-002)",
            "pair 260: revolved cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 ParOnFaceS1 V: native 0.5502326189257631, port 0.4445459333921522 (relative difference 1.06E-001)",
            "pair 260: revolved cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 ParOnFaceS2 U: native 1.8167824459759074, port 1.8167824398804373 (relative difference 3.36E-009)",
            "pair 260: revolved cylinder / B-spline face and edge (faces) (deflection 1E-05, multi-threaded) solution 1 ParOnFaceS2 V: native -1.1146613471867408, port -1.1146613781874353 (relative difference 2.78E-008)");
        anOracle.Known(KnownCauses.DistancePairs,
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) Value: native 11.680683026016691, port 7.877574629186704 (relative difference 3.26E-001)",
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) solution 1 ParOnFaceS1 U: native 4.489843619922836, port 6.227918320208751 (relative difference 3.87E-001)",
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) solution 1 ParOnFaceS1 V: native 1.5669997034603174, port 3.3215564374446664 (relative difference 1.12E+000)",
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) solution 1 ParOnFaceS2 U: native 1.484600308111217, port 0.8421907410222063 (relative difference 4.33E-001)",
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) solution 1 ParOnFaceS2 V: native -0.220089312512469, port 0.5472990956261286 (relative difference 7.67E-001)",
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) solution 1 PointOnShape1.X: native 0.36988212050273717, port 2.373687099325412 (relative difference 1.87E-001)",
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) solution 1 PointOnShape1.Y: native 1.21439707447127, port 2.6091562844971756 (relative difference 1.30E-001)",
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) solution 1 PointOnShape1.Z: native 10.72970573809003, port 10.357166680490476 (relative difference 3.47E-002)",
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) solution 1 PointOnShape2.X: native 3.1297750467069645, port 3.949189038752773 (relative difference 2.62E-001)",
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) solution 1 PointOnShape2.Y: native 0.1316939129196928, port 3.4512374101935546 (relative difference 1.06E+000)",
            "pair 128: holed face / natural surface (shapes) (deflection 0.04033463479525356, single-threaded) solution 1 PointOnShape2.Z: native -0.5684844202551793, port 2.6848218593153623 (relative difference 1.04E+000)",
            // (pair 364: two faces without an edge, so the least, 6.377879426971, on the first one's boundary, is measured by
            // nothing; which inner point is given is chance, and the distance states the boundary's in its uncertainty)
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) Value: native 16.472647663569038, port 6.729471026582436 (relative difference 5.91E-001)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 ParOnFaceS1 U: native 0.8853202408576945, port -1.192049331633397 (relative difference 2.08E+000)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 ParOnFaceS1 V: native 1.0107473653644674, port -0.014694006142529692 (relative difference 1.01E+000)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 ParOnFaceS2 U: native 0.10549245124007006, port 1.3744467859455345 (relative difference 1.27E+000)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 ParOnFaceS2 V: native 5.361614013572963, port 1.9634954084936207 (relative difference 6.34E-001)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 PointOnShape1.X: native 7.841367382801576, port 1.1653981463432248 (relative difference 8.51E-001)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 PointOnShape1.Y: native 2.735597340195308, port 1.3946506960203053 (relative difference 1.71E-001)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 PointOnShape1.Z: native -0.32463630360225293, port 0.1421051937310805 (relative difference 5.95E-002)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 PointOnShape2.X: native -7.675553918647099, port -2.8448258699198687 (relative difference 6.29E-001)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 PointOnShape2.Y: native -1.3853240895579224, port -3.9979679817073586 (relative difference 3.40E-001)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 PointOnShape2.Z: native -4.011271753783814, port -0.20938795502421836 (relative difference 4.95E-001)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) Value: native 143.5829105129022, port 141.06236395021287 (relative difference 1.76E-002)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 ParOnFaceS1 U: native 1.6926107392051573, port 1.3929086771760644 (relative difference 1.77E-001)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 ParOnFaceS1 V: native -0.6841107601673504, port -0.786119151178803 (relative difference 1.02E-001)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 ParOnFaceS2 U: native 1.9563071632354092, port 1.4899435844225546 (relative difference 2.38E-001)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 ParOnFaceS2 V: native 0.9563497406227282, port -0.06966898252473619 (relative difference 1.03E+000)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 PointOnShape1.X: native -17.77674306666429, port -17.155663413171514 (relative difference 4.28E-003)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 PointOnShape1.Y: native 145.1906917036319, port 145.05895553532733 (relative difference 9.07E-004)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 PointOnShape1.Z: native 52.93536422883192, port 53.69559373947923 (relative difference 5.24E-003)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 PointOnShape2.X: native 11.579832214353985, port 10.906724681491799 (relative difference 2.35E-002)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 PointOnShape2.Y: native 6.7466656968297585, port 8.93251640931604 (relative difference 7.62E-002)",
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 PointOnShape2.Z: native 28.697061025969763, port 29.598177518665146 (relative difference 3.14E-002)");
        anOracle.Known(KnownCauses.LooseBoxes,
            "pair 400: natural surface / box (shapes) (deflection 0.001, single-threaded) Value: native 11.34852906921358, port 11.348105472820183 (relative difference 3.73E-005)",
            "pair 400: natural surface / box (shapes) (deflection 0.001, single-threaded) solution 1 ParOnEdgeS2: native 3.0940918116909364, port 3.233159255411354 (relative difference 4.49E-002)",
            "pair 400: natural surface / box (shapes) (deflection 0.001, single-threaded) solution 1 ParOnFaceS1 U: native 4.237652289564033, port 4.236660712284334 (relative difference 2.34E-004)",
            "pair 400: natural surface / box (shapes) (deflection 0.001, single-threaded) solution 1 ParOnFaceS1 V: native 0.97865017003688, port 0.9744306547816548 (relative difference 4.22E-003)",
            "pair 400: natural surface / box (shapes) (deflection 0.001, single-threaded) solution 1 PointOnShape1.X: native -0.8585167860943641, port -0.8519565625980938 (relative difference 6.56E-003)",
            "pair 400: natural surface / box (shapes) (deflection 0.001, single-threaded) solution 1 PointOnShape1.Y: native 0.6828545915471578, port 0.6819382365312823 (relative difference 9.16E-004)",
            "pair 400: natural surface / box (shapes) (deflection 0.001, single-threaded) solution 1 PointOnShape1.Z: native 0.801462360089233, port 0.7983877845301832 (relative difference 3.07E-003)",
            "pair 400: natural surface / box (shapes) (deflection 0.001, single-threaded) solution 1 PointOnShape2.X: native -0.9503076196225573, port -0.8959649332229151 (relative difference 5.31E-003)",
            "pair 400: natural surface / box (shapes) (deflection 0.001, single-threaded) solution 1 PointOnShape2.Y: native -10.232229472851579, port -10.232137175213897 (relative difference 9.02E-006)",
            "pair 400: natural surface / box (shapes) (deflection 0.001, single-threaded) solution 1 PointOnShape2.Z: native 3.9065591934866375, port 3.906525328511406 (relative difference 3.31E-006)");
        const int Pairs = 800;
        foreach (int k in Tape.Budget(Pairs))
        {
            Tape.Item($"pair {k}", () =>
            {
                int aScene1 = anOracle.Int(0, 3 * ClassificationScenes.Kinds - 1);
                int aScene2 = anOracle.Int(0, 3 * ClassificationScenes.Kinds - 1);
                if (!ClassificationScenes.HasSurfaces(aScene1) || !ClassificationScenes.HasSurfaces(aScene2))
                {
                    return;
                }

                Twin<N.TopoDS_Shape, Shape> aShape1 = ClassificationScenes.Scene(anOracle, aScene1);
                Twin<N.TopoDS_Shape, Shape> aShape2 = ClassificationScenes.Scene(anOracle, aScene2);
                string aWhat = $"pair {k}: {ClassificationScenes.Name(aScene1)} / {ClassificationScenes.Name(aScene2)}";
                List<Point3D> aPoints = ClassificationScenes.SamplePoints(anOracle, aShape1.P, 3, 1);
                int aCase = k % 8;
                switch (aCase)
                {
                    case 0:
                        Compare(anOracle, aShape1, aShape2, aWhat + " (shapes)");
                        break;
                    case 1:
                        Compare(anOracle, Pick(anOracle, aShape1, ShapeKind.Vertex), aShape2, aWhat + " (vertex, shape)");
                        break;
                    case 2:
                        Compare(anOracle, Pick(anOracle, aShape1, ShapeKind.Edge), Pick(anOracle, aShape2, ShapeKind.Edge), aWhat + " (edges)");
                        break;
                    case 3:
                        Compare(anOracle, Pick(anOracle, aShape1, ShapeKind.Edge), Pick(anOracle, aShape2, ShapeKind.Face), aWhat + " (edge, face)");
                        break;
                    case 4:
                        Compare(anOracle, Pick(anOracle, aShape1, ShapeKind.Face), Pick(anOracle, aShape2, ShapeKind.Face), aWhat + " (faces)");
                        break;
                    case 5:
                        // points in and around the first shape: inner solutions for the solids
                        Compare(anOracle, aShape1, PointVertex(aPoints[anOracle.Int(0, aPoints.Count - 1)]), aWhat + " (shape, point)");
                        break;
                    case 6:
                        Compare(anOracle, InfiniteLine(anOracle, aPoints[0]), Pick(anOracle, aShape2, ShapeKind.Edge), aWhat + " (infinite line, edge)");
                        break;
                    default:
                        Compare(anOracle, Pick(anOracle, aShape2, ShapeKind.Edge), InfinitePlane(aPoints[0]), aWhat + " (edge, infinite plane)");
                        break;
                }
            }, anOracle);
        }

        Summary(anOracle, "BRepExtrema_DistShapeShape on twin scenes");
    }

    /// <summary>The native shape written to a file and read back by both sides.</summary>
    private Twin<N.TopoDS_Shape, Shape> ReadBoth(N.TopoDS_Shape theShape)
    {
        string aFile = NewFile();
        Assert.True(N.BRepTools.Write(theShape, aFile));
        var aNShape = new N.TopoDS_Shape();
        using (var aBuilder = new N.BRep_Builder())
        {
            Assert.True(N.BRepTools.Read(aNShape, aFile, aBuilder));
        }

        Assert.True(BrepTools.Read(out Shape aPShape, aFile));
        return new(aNShape, aPShape);
    }

    [Fact]
    public void DistShapeShape_on_native_shapes_matches_native_OCCT()
    {
        var anOracle = new Oracle(output, 31012);
        const int Pairs = 160;
        foreach (int k in Tape.Budget(Pairs))
        {
            Twin<N.TopoDS_Shape, Shape> aShape1 = ReadBoth(BRepToolsIOOracleTests.NativeShape(anOracle, k, out string aWhat1));
            Twin<N.TopoDS_Shape, Shape> aShape2 = ReadBoth(BRepToolsIOOracleTests.NativeShape(anOracle, k + 5, out string aWhat2));
            (N.TopLoc_Location aNL, Placement aL) = ClassificationScenes.RandomLocation(anOracle, false);
            if (k % 4 != 1)
            {
                aShape2 = new(aShape2.N.Moved(aNL), aShape2.P.Moved(aL));
            }
            string aWhat = $"pair {k}: {aWhat1} / {aWhat2}";
            switch (k % 4)
            {
                case 0:
                    Compare(anOracle, aShape1, aShape2, aWhat + " (shapes)");
                    break;
                case 1:
                    Compare(anOracle, aShape1, aShape2, aWhat + " (shapes, overlapping)");
                    break;
                case 2:
                    Compare(anOracle, Pick(anOracle, aShape1, ShapeKind.Edge), Pick(anOracle, aShape2, ShapeKind.Face), aWhat + " (edge, face)");
                    break;
                default:
                    Compare(anOracle, Pick(anOracle, aShape1, ShapeKind.Face), Pick(anOracle, aShape2, ShapeKind.Face), aWhat + " (faces)");
                    break;
            }
        }

        Summary(anOracle, "BRepExtrema_DistShapeShape on native shapes");
    }

    /// <summary>
    /// Plan 3.2's third level (occt-issues.md, unit 4A's Extrema_ExtCS row; Kerf unit 10K1, decision 1430): where an
    /// edge's range clipped to the face's box is shorter than Precision::Confusion, native reported the origin as the
    /// point on the edge, the port the range's middle. Native's origin is accepted for any port point.
    /// </summary>
    private void SamePoint(Oracle theOracle, N.gp_Pnt theNative, in Point3D thePort, string theWhat)
    {
        // native's coordinates read once each, in the recorded order
        double x = theNative.X(), y = theNative.Y(), z = theNative.Z();
        if (x == 0.0 && y == 0.0 && z == 0.0 && thePort.DistanceTo(new Point3D(0, 0, 0)) > 0.0 && !Tape.IsPortOnly)
        {
            myNbOriginPoints++;
            return;
        }
        theOracle.Same(x, y, z, thePort, theWhat);
    }

    private int myNbOriginPoints;
    private int myNbWitnessed;
}
